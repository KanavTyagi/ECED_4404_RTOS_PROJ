#include <stdlib.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

#include "motor_l298n.h"

static const char *TAG = "MOTOR";

/* LEDC resources: servos (Node B) use TIMER_0 + CHANNEL_0/1, so use separate ones. */
#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_1
#define MOTOR_LEDC_RES      LEDC_TIMER_10_BIT      /* duty 0..1023 */
#define MOTOR_LEDC_MAX_DUTY ((1U << 10) - 1U)
#define MOTOR_PWM_FREQ_HZ   1000                   /* L298N is slow; keep PWM <= ~1-2 kHz */

typedef struct {
    gpio_num_t     en;
    gpio_num_t     in_a;
    gpio_num_t     in_b;
    ledc_channel_t ch;
    bool           invert;
} motor_hw_t;

static const motor_hw_t s_motors[MOTOR_COUNT] = {
    [MOTOR_LEFT]  = { PIN_MOTOR_L_EN, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, LEDC_CHANNEL_2, MOTOR_L_INVERT },
    [MOTOR_RIGHT] = { PIN_MOTOR_R_EN, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, LEDC_CHANNEL_3, MOTOR_R_INVERT },
};

static void set_pwm(const motor_hw_t *m, uint32_t duty) {
    ledc_set_duty(MOTOR_LEDC_MODE, m->ch, duty);
    ledc_update_duty(MOTOR_LEDC_MODE, m->ch);
}

void motor_init(void) {
    gpio_config_t dir_cfg = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_L_IN1) | (1ULL << PIN_MOTOR_L_IN2) |
                        (1ULL << PIN_MOTOR_R_IN3) | (1ULL << PIN_MOTOR_R_IN4),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));

    ledc_timer_config_t timer_conf = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .duty_resolution = MOTOR_LEDC_RES,
        .timer_num       = MOTOR_LEDC_TIMER,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        const motor_hw_t *m = &s_motors[i];
        gpio_set_level(m->in_a, 0);
        gpio_set_level(m->in_b, 0);

        ledc_channel_config_t ch_conf = {
            .gpio_num   = m->en,
            .speed_mode = MOTOR_LEDC_MODE,
            .channel    = m->ch,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = MOTOR_LEDC_TIMER,
            .duty       = 0,            /* start stopped */
            .hpoint     = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));
    }

    ESP_LOGI(TAG, "L298N ready: L(EN=%d IN1=%d IN2=%d) R(EN=%d IN3=%d IN4=%d) @ %d Hz",
             PIN_MOTOR_L_EN, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2,
             PIN_MOTOR_R_EN, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, MOTOR_PWM_FREQ_HZ);
}

void motor_set(motor_id_t motor, int speed_pct) {
    if (motor >= MOTOR_COUNT) {
        return;
    }
    const motor_hw_t *m = &s_motors[motor];

    if (speed_pct > 100)  speed_pct = 100;
    if (speed_pct < -100) speed_pct = -100;
    if (m->invert)        speed_pct = -speed_pct;

    int mag = abs(speed_pct);
    if (mag < MOTOR_MIN_SPEED_PCT) {
        /* Coast: EN low first, then release direction pins */
        set_pwm(m, 0);
        gpio_set_level(m->in_a, 0);
        gpio_set_level(m->in_b, 0);
        return;
    }

    bool forward = speed_pct > 0;
    gpio_set_level(m->in_a, forward ? 1 : 0);
    gpio_set_level(m->in_b, forward ? 0 : 1);
    set_pwm(m, ((uint32_t)mag * MOTOR_LEDC_MAX_DUTY) / 100U);
}

void motor_drive(int left_pct, int right_pct) {
    motor_set(MOTOR_LEFT,  left_pct);
    motor_set(MOTOR_RIGHT, right_pct);
}

void motor_coast_all(void) {
    motor_drive(0, 0);
}

void motor_brake_all(void) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
        const motor_hw_t *m = &s_motors[i];
        gpio_set_level(m->in_a, 1);
        gpio_set_level(m->in_b, 1);
        set_pwm(m, MOTOR_LEDC_MAX_DUTY);
    }
}
