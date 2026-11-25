#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "limit_switches.h"
#include "esp_err.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

#include "msg.h"
#include "espnow_link.h"

/* Uncomment ONLY if not using platformio.ini build_flags */
// #ifndef BUILD_NODE_A
// #define BUILD_NODE_A
// #endif // BUILD_NODE_A

/* Default to Node B unless a build flag explicitly selects Node A. */
#if !defined(BUILD_NODE_A) && !defined(BUILD_NODE_B)
#define BUILD_NODE_B
#endif

#if defined(BUILD_NODE_A) && defined(BUILD_NODE_B)
#error "Select only one build target: BUILD_NODE_A or BUILD_NODE_B"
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
#define SERVO_360_UP_US         1350    /* Spin Up (swap with DOWN_US if inverted) */
#define SERVO_360_DOWN_US       1650    /* Spin Down */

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

static void on_data_recv(
    const esp_now_recv_info_t *recv_info,
    const uint8_t *data,
    int len)
{
    (void)recv_info;

    if (len != sizeof(CraneMsg_t)) {
        return;
    }

    CraneMsg_t rx_pkt;
    memcpy(&rx_pkt, data, sizeof(CraneMsg_t));

    xQueueOverwrite(s_rx_queue, &rx_pkt);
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

    const TickType_t xPeriod = pdMS_TO_TICKS(20); /* 50 Hz */

    /* 180-degree servo */
    float current_angle_180 = 90.0f;
    float last_angle_180 = -1.0f;

    /* 360-degree servo */
    uint32_t target_pulse_360 = SERVO_360_STOP_US;
    uint32_t last_pulse_360 = 0;

    uint8_t mask = 0;
    uint32_t log_div = 0;

    /* Automatic back-off distance */
    const float BACKOFF_DEG = 2.0f;

    /* Directional lock flags */
    bool left_locked = false;
    bool right_locked = false;

    /* Previous limit states for edge detection */
    bool prev_left_limit = false;
    bool prev_right_limit = false;

    for (;;) {

        /* ==========================================
         * 1. Read controller commands
         * ========================================== */

        if (xSemaphoreTake(
                s_cmd_mutex,
                pdMS_TO_TICKS(5)) == pdTRUE) {

            mask = s_active_mask;
            xSemaphoreGive(s_cmd_mutex);
        }

        /* Read limit-switch states */
        uint8_t limits = limits_get_mask();

        bool left_limit =
            (limits & LIMIT_LEFT) != 0;

        bool right_limit =
            (limits & LIMIT_RIGHT) != 0;

        /* Read controller buttons */
        bool left =
            (mask & BTN_LEFT_MASK) != 0;

        bool right =
            (mask & BTN_RIGHT_MASK) != 0;

        /* ==========================================
         * 2. Reset directional locks
         * ========================================== */

        /*
         * Unlock only when:
         * - Corresponding button is released
         * - Corresponding limit switch is released
         */

        if (!left && !left_limit) {
            left_locked = false;
        }

        if (!right && !right_limit) {
            right_locked = false;
        }

        /* ==========================================
         * 3. RIGHT limit detection and back-off
         * ========================================== */

        if (right_limit &&
            !prev_right_limit &&
            right && !left) {

            /* Move target 2 degrees toward LEFT */
            current_angle_180 -= BACKOFF_DEG;

            if (current_angle_180 < 0.0f) {
                current_angle_180 = 0.0f;
            }

            right_locked = true;

            ESP_LOGW(
                TAG,
                "RIGHT LIMIT HIT! "
                "Backing off LEFT by %.1f deg. "
                "New target = %.1f deg",
                BACKOFF_DEG,
                current_angle_180
            );
        }

        /* ==========================================
         * 4. LEFT limit detection and back-off
         * ========================================== */

        if (left_limit &&
            !prev_left_limit &&
            left && !right) {

            /* Move target 2 degrees toward RIGHT */
            current_angle_180 += BACKOFF_DEG;

            if (current_angle_180 > 180.0f) {
                current_angle_180 = 180.0f;
            }

            left_locked = true;

            ESP_LOGW(
                TAG,
                "LEFT LIMIT HIT! "
                "Backing off RIGHT by %.1f deg. "
                "New target = %.1f deg",
                BACKOFF_DEG,
                current_angle_180
            );
        }

        /* Lock movement while a limit is active */
        if (right_limit) {
            right_locked = true;
        }

        if (left_limit) {
            left_locked = true;
        }

        /* Save previous limit states */
        prev_right_limit = right_limit;
        prev_left_limit = left_limit;

        /* ==========================================
         * 5. LEFT / RIGHT movement control
         * ========================================== */

        bool block_left =
            left_limit || left_locked;

        bool block_right =
            right_limit || right_locked;

        if (left && !right && !block_left) {

            if (current_angle_180 > 0.0f) {

                current_angle_180 -= SERVO_180_STEP_DEG;

                if (current_angle_180 < 0.0f) {
                    current_angle_180 = 0.0f;
                }
            }

        } else if (right && !left && !block_right) {

            if (current_angle_180 < 180.0f) {

                current_angle_180 += SERVO_180_STEP_DEG;

                if (current_angle_180 > 180.0f) {
                    current_angle_180 = 180.0f;
                }
            }
        }

        /* ==========================================
         * 6. Update 180-degree servo PWM
         * ========================================== */

        if (current_angle_180 != last_angle_180) {

            ESP_ERROR_CHECK(
                ledc_set_duty(
                    LEDC_LOW_SPEED_MODE,
                    LEDC_CHANNEL_0,
                    pulse_us_to_duty(
                        angle_to_pulse_us(current_angle_180)
                    )
                )
            );

            ESP_ERROR_CHECK(
                ledc_update_duty(
                    LEDC_LOW_SPEED_MODE,
                    LEDC_CHANNEL_0
                )
            );

            last_angle_180 = current_angle_180;
        }

        /* ==========================================
         * 7. UP / DOWN servo control
         * ========================================== */

        bool up =
            (mask & BTN_UP_MASK) != 0;

        bool down =
            (mask & BTN_DOWN_MASK) != 0;

        if (up && !down &&
            !(limits & LIMIT_UP)) {

            target_pulse_360 = SERVO_360_UP_US;

        } else if (down && !up &&
                   !(limits & LIMIT_DOWN)) {

            target_pulse_360 = SERVO_360_DOWN_US;

        } else {

            target_pulse_360 = SERVO_360_STOP_US;
        }


        /* Update 360-degree servo PWM */

        if (target_pulse_360 != last_pulse_360) {

            esp_err_t set_result = ledc_set_duty(
                LEDC_LOW_SPEED_MODE,
                LEDC_CHANNEL_1,
                pulse_us_to_duty((float)target_pulse_360)
            );

            esp_err_t update_result = ESP_FAIL;

            if (set_result == ESP_OK) {
                update_result = ledc_update_duty(
                    LEDC_LOW_SPEED_MODE,
                    LEDC_CHANNEL_1
                );
            }

            ESP_LOGW(
                TAG,
                "PWM UPDATE | requested=%lu us | set=%s | update=%s",
                (unsigned long)target_pulse_360,
                esp_err_to_name(set_result),
                esp_err_to_name(update_result)
            );

            if (set_result == ESP_OK &&
                update_result == ESP_OK) {

                last_pulse_360 = target_pulse_360;
            }
        }

        /* Read back the configured LEDC duty */
        uint32_t actual_duty = ledc_get_duty(
            LEDC_LOW_SPEED_MODE,
            LEDC_CHANNEL_1
        );

        if (++log_div % 25 == 0) {

            ESP_LOGI(
                TAG,
                "LIFT PWM DEBUG | "
                "UP:%d DOWN:%d | "
                "TOP:%d BOTTOM:%d | "
                "Requested:%lu us | "
                "LEDC duty:%lu | "
                "Expected duty:%lu",

                !!(mask & BTN_UP_MASK),
                !!(mask & BTN_DOWN_MASK),
                !!(limits & LIMIT_UP),
                !!(limits & LIMIT_DOWN),
                (unsigned long)target_pulse_360,
                (unsigned long)actual_duty,
                (unsigned long)pulse_us_to_duty(
                    (float)target_pulse_360
                )
            );
        }






        /* ==========================================
         * 8. Debug logging
         * ========================================== */


        if (++log_div % 25 == 0) {

            int raw_top = gpio_get_level(GPIO_NUM_25);
            int raw_bottom = gpio_get_level(GPIO_NUM_26);

            ESP_LOGI(
                TAG,
                "LIFT DEBUG | "
                "UP:%d DOWN:%d | "
                "TOP_LIMIT:%d BOTTOM_LIMIT:%d | "
                "RAW_TOP:%d RAW_BOTTOM:%d | "
                "PWM:%lu us",

                !!(mask & BTN_UP_MASK),
                !!(mask & BTN_DOWN_MASK),

                !!(limits & LIMIT_UP),
                !!(limits & LIMIT_DOWN),

                raw_top,
                raw_bottom,

                (unsigned long)target_pulse_360
            );
        }


        /* ==========================================
         * 9. FreeRTOS delay
         * ========================================== */

        vTaskDelay(xPeriod);
    }
}


#endif /* BUILD_NODE_B */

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

    /* Initialize all six limit switches */
    limits_init();

    /* Initialize both servo motors */
    init_servos_pwm();

    /* Initialize wireless communication */
    link_init_espnow(NULL, on_data_recv);

    /* Task 1: ESP-NOW receiver */
    xTaskCreatePinnedToCore(
        vTaskReceiver,
        "RxTask",
        3072,
        NULL,
        3,
        NULL,
        0
    );

    /* Task 2: Servo control */
    xTaskCreatePinnedToCore(
        vTaskServoControl,
        "ServoTask",
        3072,
        NULL,
        2,
        NULL,
        1
    );

#endif /* BUILD_NODE_B */
}
