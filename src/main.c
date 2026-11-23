#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

#include "msg.h"
#include "espnow_link.h"
#include "motor_l298n.h"

/* Uncomment ONLY if not using platformio.ini build_flags */
// #ifndef BUILD_NODE_A
// #define BUILD_NODE_A
// #endif // BUILD_NODE_A

/* Uncomment to build the standalone L298N drive-motor test (no ESP-NOW, no servos).
 * Or use the [env:drive_test] environment in platformio.ini. */
#ifndef BUILD_DRIVE_TEST
#define BUILD_DRIVE_TEST
#endif // BUILD_DRIVE_TEST

#if !defined(BUILD_NODE_A) && !defined(BUILD_DRIVE_TEST) && !defined(BUILD_NODE_B)
#define BUILD_NODE_B
#endif

#if (defined(BUILD_NODE_A) + defined(BUILD_NODE_B) + defined(BUILD_DRIVE_TEST)) != 1
    #error "Define exactly one of BUILD_NODE_A, BUILD_NODE_B or BUILD_DRIVE_TEST!"
#endif

/* ============================================================================
 * NODE A: HANDHELD CONTROLLER (4 D-Pad Buttons -> ESP-NOW at 20 Hz)
 * ============================================================================ */
#ifdef BUILD_NODE_A

static const char *TAG = "NODE_A_TX";
static const uint8_t s_peer_mac[6] = NODE_B_MAC_ADDR;

#define PIN_BTN_UP      GPIO_NUM_13   /* Active-low: 360-MG90S Up    */
#define PIN_BTN_DOWN    GPIO_NUM_14   /* Active-low: 360-MG90S Down  */
#define PIN_BTN_LEFT    GPIO_NUM_27   /* Active-low: 180-MG90S Left  */
#define PIN_BTN_RIGHT   GPIO_NUM_26   /* Active-low: 180-MG90S Right */

static void on_data_sent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    link_set_led(status == ESP_NOW_SEND_SUCCESS);
}

static void init_buttons(void) {
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_UP)   |
                        (1ULL << PIN_BTN_DOWN) |
                        (1ULL << PIN_BTN_LEFT) |
                        (1ULL << PIN_BTN_RIGHT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));
}

static void vTaskControllerTx(void *pvParameters) {
    (void)pvParameters;
    const TickType_t xPeriod = pdMS_TO_TICKS(50); /* 20 Hz (50 ms) */

    CraneMsg_t msg = {0};
    uint32_t seq = 0;

    for (;;) {
        uint8_t mask = 0;

        if (gpio_get_level(PIN_BTN_UP)    == 0) mask |= BTN_UP_MASK;
        if (gpio_get_level(PIN_BTN_DOWN)  == 0) mask |= BTN_DOWN_MASK;
        if (gpio_get_level(PIN_BTN_LEFT)  == 0) mask |= BTN_LEFT_MASK;
        if (gpio_get_level(PIN_BTN_RIGHT) == 0) mask |= BTN_RIGHT_MASK;

        msg.button_mask = mask;
        msg.seq_num     = ++seq;

        esp_now_send(s_peer_mac, (const uint8_t *)&msg, sizeof(msg));

        if (seq % 20 == 0) {
            ESP_LOGI(TAG, "Seq:%lu | Mask:0x%02X (U:%d D:%d L:%d R:%d)",
                     (unsigned long)msg.seq_num, mask,
                     (mask & BTN_UP_MASK) ? 1 : 0,
                     (mask & BTN_DOWN_MASK) ? 1 : 0,
                     (mask & BTN_LEFT_MASK) ? 1 : 0,
                     (mask & BTN_RIGHT_MASK) ? 1 : 0);
        }

        vTaskDelay(xPeriod);
    }
}

#endif /* BUILD_NODE_A */

/* ============================================================================
 * NODE B: CRANE CONTROLLER (ESP-NOW RX + Dual MG90S Servo PWM Control)
 * ============================================================================ */
#ifdef BUILD_NODE_B

static const char *TAG = "NODE_B_RX";

/* Servo 1 (Left/Right): 180-Degree Positional MG90S on GPIO 18 */
#define PIN_SERVO_180_PWM       GPIO_NUM_18
#define SERVO_180_MIN_US        500     /* 0 degrees */
#define SERVO_180_MAX_US        2400    /* 180 degrees */
#define SERVO_180_STEP_DEG      0.4f    /* 0.4 deg per 20 ms = 20 deg/s */

/* Servo 2 (Up/Down): 360-Degree Continuous MG90S on GPIO 19 */
#define PIN_SERVO_360_PWM       GPIO_NUM_19
#define SERVO_360_STOP_US       1500    /* Neutral stop (adjust +/-10 if it creeps) */
#define SERVO_360_UP_US         1650    /* Spin Up (swap with DOWN_US if inverted) */
#define SERVO_360_DOWN_US       1350    /* Spin Down */

static QueueHandle_t     s_rx_queue    = NULL;
static SemaphoreHandle_t s_cmd_mutex   = NULL;
static uint8_t           s_active_mask = 0;

static uint32_t pulse_us_to_duty(float pulse_us) {
    if (pulse_us < 500.0f)  pulse_us = 500.0f;
    if (pulse_us > 2500.0f) pulse_us = 2500.0f;
    return (uint32_t)((pulse_us / 20000.0f) * 65535.0f);
}

static float angle_to_pulse_us(float angle_deg) {
    if (angle_deg < 0.0f)   angle_deg = 0.0f;
    if (angle_deg > 180.0f) angle_deg = 180.0f;
    return SERVO_180_MIN_US + (angle_deg / 180.0f) * (SERVO_180_MAX_US - SERVO_180_MIN_US);
}

static void init_servos_pwm(void) {
    ledc_timer_config_t timer_conf = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_16_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    /* Channel 0: 180-deg Pivot MG90S (boots at 90 deg) */
    ledc_channel_config_t ch0_conf = {
        .gpio_num   = PIN_SERVO_180_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = pulse_us_to_duty(angle_to_pulse_us(90.0f)),
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch0_conf));

    /* Channel 1: 360-deg Lift MG90S (boots stopped at 1500 us) */
    ledc_channel_config_t ch1_conf = {
        .gpio_num   = PIN_SERVO_360_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_1,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = pulse_us_to_duty((float)SERVO_360_STOP_US),
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch1_conf));
}

static void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    (void)recv_info;
    if (len != sizeof(CraneMsg_t)) {
        return;
    }

    CraneMsg_t rx_pkt;
    memcpy(&rx_pkt, data, sizeof(CraneMsg_t));

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueOverwriteFromISR(s_rx_queue, &rx_pkt, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* Task 1 (Core 0): Receives button bitmasks and updates shared state under mutex */
static void vTaskReceiver(void *pvParameters) {
    (void)pvParameters;
    CraneMsg_t incoming;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &incoming, portMAX_DELAY) == pdTRUE) {
            link_set_led(true);

            if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                s_active_mask = incoming.button_mask;
                xSemaphoreGive(s_cmd_mutex);
            }
        }
    }
}

/* Task 2 (Core 1): Drives 180-deg (Left/Right) and 360-deg (Up/Down) servos at 50 Hz */
static void vTaskServoControl(void *pvParameters) {
    (void)pvParameters;
    const TickType_t xPeriod = pdMS_TO_TICKS(20); /* 50 Hz (20 ms) */

    float    current_angle_180 = 90.0f;
    float    last_angle_180    = -1.0f;
    uint32_t target_pulse_360  = SERVO_360_STOP_US;
    uint32_t last_pulse_360    = 0;

    uint8_t  mask    = 0;
    uint32_t log_div = 0;

    for (;;) {
        if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            mask = s_active_mask;
            xSemaphoreGive(s_cmd_mutex);
        }

        /* 1. Left / Right -> 180-deg MG90S (if both pressed, hold position safely) */
        bool left  = (mask & BTN_LEFT_MASK)  != 0;
        bool right = (mask & BTN_RIGHT_MASK) != 0;

        if (left && !right) {
            if (current_angle_180 > 0.0f) {
                current_angle_180 -= SERVO_180_STEP_DEG;
                if (current_angle_180 < 0.0f) current_angle_180 = 0.0f;
            }
        } else if (right && !left) {
            if (current_angle_180 < 180.0f) {
                current_angle_180 += SERVO_180_STEP_DEG;
                if (current_angle_180 > 180.0f) current_angle_180 = 180.0f;
            }
        }

        if (current_angle_180 != last_angle_180) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                          pulse_us_to_duty(angle_to_pulse_us(current_angle_180)));
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            last_angle_180 = current_angle_180;
        }

        /* 2. Up / Down -> 360-deg MG90S (if both pressed, stop safely) */
        bool up   = (mask & BTN_UP_MASK)   != 0;
        bool down = (mask & BTN_DOWN_MASK) != 0;

        if (up && !down) {
            target_pulse_360 = SERVO_360_UP_US;
        } else if (down && !up) {
            target_pulse_360 = SERVO_360_DOWN_US;
        } else {
            target_pulse_360 = SERVO_360_STOP_US;
        }

        if (target_pulse_360 != last_pulse_360) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1,
                          pulse_us_to_duty((float)target_pulse_360));
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
            last_pulse_360 = target_pulse_360;
        }

        if (++log_div % 25 == 0) {
            ESP_LOGI(TAG, "Mask:0x%02X | 180-MG90S: %.1f deg | 360-MG90S: %lu us",
                     mask, current_angle_180, (unsigned long)target_pulse_360);
        }

        vTaskDelay(xPeriod);
    }
}

#endif /* BUILD_NODE_B */

/* ============================================================================
 * DRIVE TEST: STANDALONE L298N MOTOR CHECK (motors only, nothing else wired)
 * Cycles: forward -> reverse -> spin left -> spin right -> brake, forever.
 * Speed is ramped to avoid current spikes that can brown-out the ESP32.
 * ============================================================================ */
#ifdef BUILD_DRIVE_TEST

static const char *TAG = "DRIVE_TEST";

#define DRIVE_TEST_SPEED_PCT    70      /* Cruise speed for each step */
#define DRIVE_RAMP_STEP_PCT     5       /* % change per ramp tick */
#define DRIVE_RAMP_TICK_MS      40      /* 5% / 40 ms -> 0..70% in ~0.56 s */
#define DRIVE_HOLD_MS           2000    /* Time held at cruise speed */
#define DRIVE_PAUSE_MS          1000    /* Stopped time between steps */

typedef struct {
    const char *name;
    int         left;   /* -1, 0, +1 direction multiplier */
    int         right;
} drive_step_t;

static const drive_step_t s_steps[] = {
    { "FORWARD",    +1, +1 },
    { "REVERSE",    -1, -1 },
    { "SPIN LEFT",  -1, +1 },
    { "SPIN RIGHT", +1, -1 },
};

static void ramp_to(int left_dir, int right_dir, int from_pct, int to_pct) {
    int step = (to_pct > from_pct) ? DRIVE_RAMP_STEP_PCT : -DRIVE_RAMP_STEP_PCT;
    for (int s = from_pct; (step > 0) ? (s < to_pct) : (s > to_pct); s += step) {
        motor_drive(left_dir * s, right_dir * s);
        vTaskDelay(pdMS_TO_TICKS(DRIVE_RAMP_TICK_MS));
    }
    motor_drive(left_dir * to_pct, right_dir * to_pct);
}

static void vTaskDriveTest(void *pvParameters) {
    (void)pvParameters;

    ESP_LOGI(TAG, "Starting in 3 s - lift the wheels off the ground!");
    vTaskDelay(pdMS_TO_TICKS(3000));

    for (;;) {
        for (size_t i = 0; i < sizeof(s_steps) / sizeof(s_steps[0]); i++) {
            const drive_step_t *st = &s_steps[i];
            ESP_LOGI(TAG, "%-10s  L:%+d%%  R:%+d%%", st->name,
                     st->left * DRIVE_TEST_SPEED_PCT, st->right * DRIVE_TEST_SPEED_PCT);

            link_set_led(true);
            ramp_to(st->left, st->right, 0, DRIVE_TEST_SPEED_PCT);
            vTaskDelay(pdMS_TO_TICKS(DRIVE_HOLD_MS));
            ramp_to(st->left, st->right, DRIVE_TEST_SPEED_PCT, 0);
            link_set_led(false);

            vTaskDelay(pdMS_TO_TICKS(DRIVE_PAUSE_MS));
        }

        ESP_LOGI(TAG, "BRAKE test (forward then hard stop)");
        ramp_to(+1, +1, 0, DRIVE_TEST_SPEED_PCT);
        vTaskDelay(pdMS_TO_TICKS(DRIVE_HOLD_MS));
        motor_brake_all();
        vTaskDelay(pdMS_TO_TICKS(500));
        motor_coast_all();

        ESP_LOGI(TAG, "Cycle complete, repeating in 3 s");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

#endif /* BUILD_DRIVE_TEST */

/* ============================================================================
 * MAIN ENTRY POINT
 * ============================================================================ */
void app_main(void) {
    link_init_led();

#ifdef BUILD_NODE_A
    init_buttons();
    link_init_espnow(on_data_sent, NULL);
    link_add_peer(s_peer_mac);
    xTaskCreatePinnedToCore(vTaskControllerTx, "CtrlTxTask", 3072, NULL, 2, NULL, 1);
#endif

#ifdef BUILD_NODE_B
    s_rx_queue  = xQueueCreate(1, sizeof(CraneMsg_t));
    s_cmd_mutex = xSemaphoreCreateMutex();
    if (s_rx_queue == NULL || s_cmd_mutex == NULL) {
        ESP_LOGE(TAG, "RTOS primitive creation failed!");
        vTaskSuspend(NULL);
    }

    init_servos_pwm();
    link_init_espnow(NULL, on_data_recv);

    xTaskCreatePinnedToCore(vTaskReceiver,     "RxTask",    3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(vTaskServoControl, "ServoTask", 3072, NULL, 2, NULL, 1);
#endif

#ifdef BUILD_DRIVE_TEST
    motor_init();
    xTaskCreatePinnedToCore(vTaskDriveTest, "DriveTest", 3072, NULL, 2, NULL, 1);
#endif
}