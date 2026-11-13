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

/* Uncomment ONLY if not using platformio.ini build_flags */
#ifndef BUILD_NODE_A
#define BUILD_NODE_A
#endif // BUILD_NODE_A

// #ifndef BUILD_NODE_B
// #define BUILD_NODE_B
// #endif // BUILD_NODE_B

#if !defined(BUILD_NODE_A) && !defined(BUILD_NODE_B)
    #error "You must define either BUILD_NODE_A or BUILD_NODE_B!"
#endif


/* ============================================================================
 * NODE A: HANDHELD CONTROLLER (2 Buttons -> ESP-NOW at 20 Hz)
 * ============================================================================ */
#ifdef BUILD_NODE_A

static const char *TAG = "NODE_A_TX";
static const uint8_t s_peer_mac[6] = NODE_B_MAC_ADDR;

#define PIN_BTN_LEFT    GPIO_NUM_27   /* Active-low button: Move Left (CCW) */
#define PIN_BTN_RIGHT   GPIO_NUM_26   /* Active-low button: Move Right (CW) */

static void on_data_sent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    link_set_led(status == ESP_NOW_SEND_SUCCESS);
}

static void init_buttons(void) {
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_LEFT) | (1ULL << PIN_BTN_RIGHT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));
}

static void vTaskControllerTx(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(50); /* 20 Hz (50 ms) */

    CraneMsg_t msg = {0};
    uint32_t seq = 0;

    for (;;) {
        bool left_pressed  = (gpio_get_level(PIN_BTN_LEFT)  == 0);
        bool right_pressed = (gpio_get_level(PIN_BTN_RIGHT) == 0);

        /* Determine command (if both pressed simultaneously, stop safely) */
        if (left_pressed && !right_pressed) {
            msg.cmd = CMD_SERVO_LEFT;
        } else if (right_pressed && !left_pressed) {
            msg.cmd = CMD_SERVO_RIGHT;
        } else {
            msg.cmd = CMD_STOP;
        }

        msg.seq_num = ++seq;
        esp_now_send(s_peer_mac, (const uint8_t *)&msg, sizeof(msg));

        /* Print status once per second (every 20 packets) */
        if (seq % 20 == 0) {
            ESP_LOGI(TAG, "Seq:%lu | Cmd:%u (0=Stop, 1=Left, 2=Right)",
                     (unsigned long)msg.seq_num, msg.cmd);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

#endif /* BUILD_NODE_A */

/* ============================================================================
 * NODE B: CRANE CONTROLLER (ESP-NOW RX + 50 Hz Servo Control)
 * ============================================================================ */
#ifdef BUILD_NODE_B

static const char *TAG = "NODE_B_RX";

#define PIN_SERVO_PWM   GPIO_NUM_18
#define SERVO_MIN_US    500           /* 0 degrees */
#define SERVO_MAX_US    2400          /* 180 degrees */
#define SERVO_STEP_DEG  0.4f          /* 0.4 deg per 20 ms = 20 deg/s */

static QueueHandle_t     s_rx_queue   = NULL;
static SemaphoreHandle_t s_cmd_mutex  = NULL;
static uint8_t           s_active_cmd = CMD_STOP;

/* Convert angle (0.0 to 180.0 deg) to 16-bit LEDC duty cycle at 50 Hz */
static uint32_t angle_to_duty(float angle_deg) {
    if (angle_deg < 0.0f)   angle_deg = 0.0f;
    if (angle_deg > 180.0f) angle_deg = 180.0f;
    float pulse_us = SERVO_MIN_US + (angle_deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    return (uint32_t)((pulse_us / 20000.0f) * 65535.0f);
}

static void init_servo_pwm(void) {
    ledc_timer_config_t timer_conf = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_16_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 50,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch_conf = {
        .gpio_num   = PIN_SERVO_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = angle_to_duty(90.0f), /* Start at center (90 deg) */
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));
}

static void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    (void)recv_info;
    if (len != sizeof(CraneMsg_t)) {
        return;
    }

    CraneMsg_t rx_pkt;
    memcpy(&rx_pkt, data, sizeof(CraneMsg_t));

    /* Overwrite length-1 mailbox so servo always gets the newest button state */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueOverwriteFromISR(s_rx_queue, &rx_pkt, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* Task 1: Receives packets from queue and updates shared command under mutex */
static void vTaskReceiver(void *pvParameters) {
    (void)pvParameters;
    CraneMsg_t incoming;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &incoming, portMAX_DELAY) == pdTRUE) {
            link_set_led(true);

            if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                s_active_cmd = incoming.cmd;
                xSemaphoreGive(s_cmd_mutex);
            }
        }
    }
}

/* Task 2: Moves servo smoothly at 50 Hz; stops at 0 deg and 180 deg limits */
/* Task 2: Moves servo smoothly at 50 Hz; stops at 0 deg and 180 deg limits */
static void vTaskServoControl(void *pvParameters) {
    (void)pvParameters;
    const TickType_t xPeriod = pdMS_TO_TICKS(20); /* 50 Hz (20 ms) */

    float current_angle = 90.0f;
    float last_applied_angle = -1.0f; /* Force initial 90.0 deg PWM write on boot */
    uint8_t cmd = CMD_STOP;
    uint32_t log_div = 0;

    for (;;) {
        if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            cmd = s_active_cmd;
            xSemaphoreGive(s_cmd_mutex);
        }

        if (cmd == CMD_SERVO_LEFT) {
            if (current_angle > 0.0f) {
                current_angle -= SERVO_STEP_DEG;
                if (current_angle < 0.0f) current_angle = 0.0f;
            }
        } else if (cmd == CMD_SERVO_RIGHT) {
            if (current_angle < 180.0f) {
                current_angle += SERVO_STEP_DEG;
                if (current_angle > 180.0f) current_angle = 180.0f;
            }
        }

        /* Only touch LEDC hardware registers when the servo angle actually changes */
        if (current_angle != last_applied_angle) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, angle_to_duty(current_angle));
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            last_applied_angle = current_angle;
        }

        if (++log_div % 25 == 0) {
            ESP_LOGI(TAG, "Cmd:%u | Servo Angle: %.1f deg", cmd, current_angle);
        }

        /* Guaranteed 20 ms yield so IDLE1 always runs and feeds task_wdt */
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
    xTaskCreate(vTaskControllerTx, "CtrlTxTask", 3072, NULL, 2, NULL);
#endif

#ifdef BUILD_NODE_B
    s_rx_queue  = xQueueCreate(1, sizeof(CraneMsg_t));
    s_cmd_mutex = xSemaphoreCreateMutex();
    if (s_rx_queue == NULL || s_cmd_mutex == NULL) {
        ESP_LOGE(TAG, "RTOS primitive creation failed!");
        vTaskSuspend(NULL);
    }

    init_servo_pwm();
    link_init_espnow(NULL, on_data_recv);

    /* Core 0: Wireless RX handoff | Core 1: Deterministic Servo PWM control */
    xTaskCreatePinnedToCore(vTaskReceiver,     "RxTask",    3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(vTaskServoControl, "ServoTask", 3072, NULL, 2, NULL, 1);
#endif
}