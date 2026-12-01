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
#include "drive_config.h"
#include "espnow_link.h"
#include "motor_l298n.h"

/* ============================================================================
 * BUILD SELECT - uncomment EXACTLY ONE, then upload to that board
 * ============================================================================ */
#define BUILD_NODE_A           /* Handheld controller: joystick + buttons -> ESP-NOW */
// #define BUILD_NODE_B           /* Crane: ESP-NOW -> servos + L298N drive motors      */
// #define BUILD_DRIVE_TEST    /* Motors only, no ESP-NOW (wiring/direction check)   */

#if (defined(BUILD_NODE_A) + defined(BUILD_NODE_B) + defined(BUILD_DRIVE_TEST)) != 1
    #error "Define exactly one of BUILD_NODE_A, BUILD_NODE_B or BUILD_DRIVE_TEST!"
#endif

/* ============================================================================
 * NODE A: HANDHELD CONTROLLER (4 D-Pad Buttons + Joystick -> ESP-NOW at 20 Hz)
 * ============================================================================ */
#ifdef BUILD_NODE_A

#include "esp_adc/adc_oneshot.h"

static const char *TAG = "NODE_A_TX";
static const uint8_t s_peer_mac[6] = NODE_B_MAC_ADDR;

#define PIN_BTN_UP      GPIO_NUM_13   /* Active-low: 360-MG90S Up    */
#define PIN_BTN_DOWN    GPIO_NUM_14   /* Active-low: 360-MG90S Down  */
#define PIN_BTN_LEFT    GPIO_NUM_27   /* Active-low: 180-MG90S Left  */
#define PIN_BTN_RIGHT   GPIO_NUM_26   /* Active-low: 180-MG90S Right */
/* Controller PCB (ESP32_Controller rev 1) */
#define PIN_ESTOP_BTN   GPIO_NUM_25   /* Active-low: dedicated E-STOP button (SW_Estop1) */
#define PIN_JOY_SW      GPIO_NUM_32   /* Active-low: joystick press (logged only, no action) */
#define PIN_ESTOP_LED   GPIO_NUM_23   /* Red E-STOP LED (D1 via 330 R): on = E-STOP       */
#define PIN_SPARE_1     GPIO_NUM_33   /* Active-low: spare button SW5 (not used yet)     */
#define PIN_SPARE_2     GPIO_NUM_18   /* Active-low: spare button SW7 (not used yet)     */
#define PIN_SPARE_3     GPIO_NUM_19   /* Active-low: spare button SW8 (not used yet)     */
#define ESTOP_DEBOUNCE_SAMPLES 2      /* 2 x 50 ms stable reads = 100 ms debounce */

/* Analog joystick module (VCC -> 3.3V, GND -> GND). Must be ADC1 pins:
 * ADC2 cannot be used while Wi-Fi / ESP-NOW is running. */
#define JOY_ADC_UNIT        ADC_UNIT_1
#define JOY_X_CHANNEL       ADC_CHANNEL_6   /* GPIO 34 <- VRx (left / right) */
#define JOY_Y_CHANNEL       ADC_CHANNEL_7   /* GPIO 35 <- VRy (up / down)    */
#define JOY_X_INVERT        0               /* Set 1 if LEFT/RIGHT come out swapped   */
#define JOY_Y_INVERT        1               /* 1 = this joystick reads "up" as low; flip if FORWARD/REVERSE swap */
#define JOY_DEADZONE_PCT    35              /* Stick must move >35% to send a command */
#define JOY_CAL_SAMPLES     32              /* Samples averaged for the centre at boot */

static adc_oneshot_unit_handle_t s_adc = NULL;
static int s_joy_x_center = 2048;
static int s_joy_y_center = 2048;

static volatile uint32_t s_tx_ok   = 0;
static volatile uint32_t s_tx_fail = 0;
static volatile bool     s_estop   = false;   /* true = everything stopped */

static void on_data_sent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    bool ok = (status == ESP_NOW_SEND_SUCCESS);
    if (ok) s_tx_ok++; else s_tx_fail++;
    if (!s_estop) {
        link_set_led(ok);       /* While E-STOP is active the TX task blinks the LED */
    }
}

static int joy_read_raw(adc_channel_t ch) {
    int raw = 0;
    if (adc_oneshot_read(s_adc, ch, &raw) != ESP_OK) {
        ESP_LOGW(TAG, "ADC read failed on channel %d", (int)ch);
        return -1;
    }
    return raw;
}

static void init_joystick(void) {
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = JOY_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten    = ADC_ATTEN_DB_12,       /* full 0..3.3 V range */
        .bitwidth = ADC_BITWIDTH_12        /* 0..4095 */
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, JOY_X_CHANNEL, &ch_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, JOY_Y_CHANNEL, &ch_cfg));

    /* Calibrate centre: the stick must be untouched at power-up */
    ESP_LOGI(TAG, "Calibrating joystick centre - DON'T touch the stick...");
    long sum_x = 0, sum_y = 0;
    for (int i = 0; i < JOY_CAL_SAMPLES; i++) {
        sum_x += joy_read_raw(JOY_X_CHANNEL);
        sum_y += joy_read_raw(JOY_Y_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    s_joy_x_center = (int)(sum_x / JOY_CAL_SAMPLES);
    s_joy_y_center = (int)(sum_y / JOY_CAL_SAMPLES);
    ESP_LOGI(TAG, "Joystick centre: X=%d Y=%d (expect ~1800-2100)",
             s_joy_x_center, s_joy_y_center);

    if (s_joy_x_center < 500 || s_joy_x_center > 3600 ||
        s_joy_y_center < 500 || s_joy_y_center > 3600) {
        ESP_LOGW(TAG, "Centre looks wrong! Check joystick VCC=3.3V, GND, VRx=GPIO34, VRy=GPIO35");
    }
}

/* Converts a raw ADC reading to -100..100 % around the calibrated centre. */
static int joy_to_pct(int raw, int center, bool invert) {
    int pct;
    if (raw >= center) {
        pct = ((raw - center) * 100) / ((4095 - center) > 0 ? (4095 - center) : 1);
    } else {
        pct = -((center - raw) * 100) / (center > 0 ? center : 1);
    }
    if (pct > 100)  pct = 100;
    if (pct < -100) pct = -100;
    return invert ? -pct : pct;
}

/* Picks ONE command from whichever axis is pushed furthest past the deadzone. */
static drive_cmd_t joy_to_cmd(int x_pct, int y_pct) {
    int ax = (x_pct < 0) ? -x_pct : x_pct;
    int ay = (y_pct < 0) ? -y_pct : y_pct;

    if (ax < JOY_DEADZONE_PCT && ay < JOY_DEADZONE_PCT) {
        return DRIVE_STOP;
    }
    if (ay >= ax) {
        return (y_pct > 0) ? DRIVE_FORWARD : DRIVE_REVERSE;
    }
    return (x_pct > 0) ? DRIVE_RIGHT : DRIVE_LEFT;
}

static void init_buttons(void) {
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_UP)   |
                        (1ULL << PIN_BTN_DOWN) |
                        (1ULL << PIN_BTN_LEFT) |
                        (1ULL << PIN_BTN_RIGHT) |
                        (1ULL << PIN_JOY_SW) |
                        (1ULL << PIN_ESTOP_BTN) |
                        (1ULL << PIN_SPARE_1) |
                        (1ULL << PIN_SPARE_2) |
                        (1ULL << PIN_SPARE_3),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << PIN_ESTOP_LED),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    gpio_set_level(PIN_ESTOP_LED, 0);
}

/* Bitmap of every PCB input that is currently pressed, for the bring-up log */
static uint16_t read_all_inputs(void) {
    static const gpio_num_t pins[] = {
        PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, PIN_BTN_RIGHT,
        PIN_ESTOP_BTN, PIN_JOY_SW, PIN_SPARE_1, PIN_SPARE_2, PIN_SPARE_3
    };
    uint16_t bits = 0;
    for (int i = 0; i < (int)(sizeof(pins) / sizeof(pins[0])); i++) {
        if (gpio_get_level(pins[i]) == 0) bits |= (1u << i);
    }
    return bits;
}

static void log_input_changes(uint16_t now, uint16_t before) {
    static const char *names[] = {
        "UP (GPIO13)", "DOWN (GPIO14)", "LEFT (GPIO27)", "RIGHT (GPIO26)",
        "E-STOP btn (GPIO25)", "JOY press (GPIO32)",
        "SPARE SW5 (GPIO33)", "SPARE SW7 (GPIO18)", "SPARE SW8 (GPIO19)"
    };
    uint16_t changed = now ^ before;
    for (int i = 0; i < (int)(sizeof(names) / sizeof(names[0])); i++) {
        if (changed & (1u << i)) {
            ESP_LOGI(TAG, "PCB input %-20s %s", names[i], (now & (1u << i)) ? "PRESSED" : "released");
        }
    }
}

static void vTaskControllerTx(void *pvParameters) {
    (void)pvParameters;
    const TickType_t xPeriod = pdMS_TO_TICKS(50); /* 20 Hz (50 ms) */

    CraneMsg_t  msg      = {0};
    uint32_t    seq      = 0;
    drive_cmd_t last_cmd = DRIVE_STOP;

    /* E-STOP button debounce state (released = level 1) */
    int     sw_stable = 1;
    int     sw_count  = 0;
    bool    led_blink = false;
    uint16_t inputs_prev = 0;

    ESP_LOGI(TAG, "E-STOP: press the PCB E-STOP button (GPIO %d) to stop everything, press again to resume",
             PIN_ESTOP_BTN);
    ESP_LOGI(TAG, "TX running @ 20 Hz | trim applied on %s (L:%d%% R:%d%%)",
             DRIVE_TRIM_ON_CONTROLLER ? "CONTROLLER" : "CRANE",
             DRIVE_TRIM_LEFT_PCT, DRIVE_TRIM_RIGHT_PCT);

    for (;;) {
        /* PCB bring-up: log every button press / release */
        uint16_t inputs_now = read_all_inputs();
        if (inputs_now != inputs_prev) {
            log_input_changes(inputs_now, inputs_prev);
            inputs_prev = inputs_now;
        }

        /* 0. E-STOP toggle: debounced press of the PCB E-STOP button */
        int sw_now = gpio_get_level(PIN_ESTOP_BTN);
        if (sw_now != sw_stable) {
            if (++sw_count >= ESTOP_DEBOUNCE_SAMPLES) {
                sw_stable = sw_now;
                sw_count  = 0;
                if (sw_stable == 0) {               /* new press (not release) */
                    s_estop = !s_estop;
                    gpio_set_level(PIN_ESTOP_LED, s_estop ? 1 : 0);   /* red LED on PCB */
                    if (s_estop) {
                        ESP_LOGW(TAG, "!!!!! E-STOP ACTIVATED - all motors & servos stopped (press again to resume) !!!!!");
                    } else {
                        ESP_LOGW(TAG, "===== E-STOP RELEASED - control resumed =====");
                        link_set_led(false);
                    }
                }
            }
        } else {
            sw_count = 0;
        }

        /* 1. Servo buttons */
        uint8_t mask = 0;
        if (gpio_get_level(PIN_BTN_UP)    == 0) mask |= BTN_UP_MASK;
        if (gpio_get_level(PIN_BTN_DOWN)  == 0) mask |= BTN_DOWN_MASK;
        if (gpio_get_level(PIN_BTN_LEFT)  == 0) mask |= BTN_LEFT_MASK;
        if (gpio_get_level(PIN_BTN_RIGHT) == 0) mask |= BTN_RIGHT_MASK;

        /* 2. Joystick -> drive command (a failed ADC read is treated as centred) */
        int raw_x = joy_read_raw(JOY_X_CHANNEL);
        int raw_y = joy_read_raw(JOY_Y_CHANNEL);
        if (raw_x < 0) raw_x = s_joy_x_center;
        if (raw_y < 0) raw_y = s_joy_y_center;

        int x_pct = joy_to_pct(raw_x, s_joy_x_center, JOY_X_INVERT);
        int y_pct = joy_to_pct(raw_y, s_joy_y_center, JOY_Y_INVERT);
        drive_cmd_t cmd = joy_to_cmd(x_pct, y_pct);

        /* E-STOP overrides every input */
        if (s_estop) {
            cmd  = DRIVE_STOP;
            mask = 0;
            led_blink = !led_blink;
            link_set_led(led_blink);                /* fast blink = E-STOP */
        }

        /* 3. Command -> motor speeds (+ trim if this board owns it) */
        int left, right;
        drive_cmd_to_speeds(cmd, &left, &right);
        msg.flags = 0;
#if DRIVE_TRIM_ON_CONTROLLER
        drive_apply_trim(&left, &right);
        msg.flags |= MSG_FLAG_TRIMMED;
#endif
        if (s_estop) {
            msg.flags |= MSG_FLAG_ESTOP;
        }

        msg.seq_num     = ++seq;
        msg.button_mask = mask;
        msg.drive_cmd   = (uint8_t)cmd;
        msg.drive_left  = (int8_t)left;
        msg.drive_right = (int8_t)right;

        esp_err_t err = esp_now_send(s_peer_mac, (const uint8_t *)&msg, sizeof(msg));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_now_send failed: %s", esp_err_to_name(err));
        }

        /* Debug: print immediately when the drive command changes */
        if (cmd != last_cmd) {
            ESP_LOGI(TAG, "DRIVE %-7s -> %-7s | Joy X:%+4d%% Y:%+4d%% | Motors L:%+4d R:%+4d",
                     drive_cmd_name(last_cmd), drive_cmd_name(cmd),
                     x_pct, y_pct, left, right);
            last_cmd = cmd;
        }

        /* Debug: 1 Hz status with raw joystick values and link stats */
        if (seq % 20 == 0) {
            ESP_LOGI(TAG, "Seq:%lu | %s | Joy raw X:%4d Y:%4d (%+4d%%, %+4d%%) | Cmd:%-7s L:%+4d R:%+4d | Btn:0x%02X | TX ok:%lu fail:%lu",
                     (unsigned long)seq, s_estop ? "E-STOP" : "RUN   ", raw_x, raw_y, x_pct, y_pct,
                     drive_cmd_name(cmd), left, right, mask,
                     (unsigned long)s_tx_ok, (unsigned long)s_tx_fail);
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
#define SERVO_360_UP_US         1350    /* Spin Up   (swapped: this servo/spool lifts with < 1500 us) */
#define SERVO_360_DOWN_US       1650    /* Spin Down (swap with UP_US if inverted) */

/* Drive motors: stop if no packet arrives for this long (controller off / out of range) */
#define DRIVE_FAILSAFE_MS       300
/* Max speed change per 20 ms tick, so the motors don't jump to full power
 * instantly and brown out the ESP32 (0 -> 60% takes ~120 ms) */
#define DRIVE_SLEW_PCT_PER_TICK 10

static QueueHandle_t     s_rx_queue    = NULL;
static SemaphoreHandle_t s_cmd_mutex   = NULL;   /* Protects everything below */
static uint8_t           s_active_mask = 0;
static uint8_t           s_drive_cmd   = DRIVE_STOP;
static int               s_drive_left  = 0;      /* Target %, trim already applied */
static int               s_drive_right = 0;
static TickType_t        s_last_rx     = 0;      /* Tick of last valid packet */
static bool              s_rx_ever     = false;
static bool              s_estop       = false;  /* E-STOP flag from controller */

/* Debug counters written by the ESP-NOW callback */
static volatile uint32_t s_rx_bad_len  = 0;
static volatile int      s_rx_last_bad = 0;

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
        /* Usually means the controller is running older firmware: reflash both */
        s_rx_bad_len++;
        s_rx_last_bad = len;
        return;
    }

    CraneMsg_t rx_pkt;
    memcpy(&rx_pkt, data, sizeof(CraneMsg_t));

    xQueueOverwrite(s_rx_queue, &rx_pkt);
}

/* Task 1 (Core 0): Receives packets and updates shared state under mutex */
static void vTaskReceiver(void *pvParameters) {
    (void)pvParameters;
    CraneMsg_t incoming;
    uint8_t    last_cmd   = 0xFF;
    uint32_t   last_seq   = 0;
    uint32_t   lost       = 0;
    uint32_t   last_bad   = 0;
    bool       last_estop = false;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &incoming, portMAX_DELAY) == pdTRUE) {
            link_set_led(true);

            /* Apply trim here unless the controller already did */
            int left  = incoming.drive_left;
            int right = incoming.drive_right;
            bool pre_trimmed = (incoming.flags & MSG_FLAG_TRIMMED) != 0;
            bool estop       = (incoming.flags & MSG_FLAG_ESTOP)   != 0;
            uint8_t mask     = incoming.button_mask;

            /* E-STOP: enforce on the crane too, don't trust the payload */
            if (estop) {
                left  = 0;
                right = 0;
                mask  = 0;
            }
            if (estop != last_estop) {
                if (estop) {
                    ESP_LOGW(TAG, "!!!!! E-STOP received - motors & servos STOPPED !!!!!");
                } else {
                    ESP_LOGW(TAG, "===== E-STOP cleared - resuming control =====");
                }
                last_estop = estop;
            }
            if (!pre_trimmed) {
                drive_apply_trim(&left, &right);
            }

            if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                s_active_mask = mask;
                s_estop       = estop;
                s_drive_cmd   = incoming.drive_cmd;
                s_drive_left  = left;
                s_drive_right = right;
                s_last_rx     = xTaskGetTickCount();
                s_rx_ever     = true;
                xSemaphoreGive(s_cmd_mutex);
            }

            /* Debug: count dropped packets from sequence gaps */
            if (last_seq != 0 && incoming.seq_num > last_seq + 1) {
                lost += incoming.seq_num - last_seq - 1;
            }
            last_seq = incoming.seq_num;

            /* Debug: print immediately when the drive command changes */
            if (incoming.drive_cmd != last_cmd) {
                ESP_LOGI(TAG, "RX seq:%lu DRIVE %-7s | sent L:%+4d R:%+4d -> motors L:%+4d R:%+4d (trim by %s) | lost:%lu",
                         (unsigned long)incoming.seq_num, drive_cmd_name(incoming.drive_cmd),
                         incoming.drive_left, incoming.drive_right, left, right,
                         pre_trimmed ? "controller" : "crane", (unsigned long)lost);
                last_cmd = incoming.drive_cmd;
            }

            /* Debug: warn about wrong-size packets (old firmware on the other board) */
            if (s_rx_bad_len != last_bad) {
                last_bad = s_rx_bad_len;
                ESP_LOGW(TAG, "Ignored %lu packet(s) with wrong size %d (expected %u) - reflash BOTH boards",
                         (unsigned long)last_bad, s_rx_last_bad, (unsigned)sizeof(CraneMsg_t));
            }
        }
    }
}

static int slew_toward(int current, int target) {
    if (target > current + DRIVE_SLEW_PCT_PER_TICK) return current + DRIVE_SLEW_PCT_PER_TICK;
    if (target < current - DRIVE_SLEW_PCT_PER_TICK) return current - DRIVE_SLEW_PCT_PER_TICK;
    return target;
}

/* Task 3 (Core 1): Drives the L298N motors at 50 Hz with link-loss failsafe */
static void vTaskDriveControl(void *pvParameters) {
    (void)pvParameters;
    const TickType_t xPeriod = pdMS_TO_TICKS(20); /* 50 Hz (20 ms) */

    int      out_left  = 0, out_right = 0;
    bool     failsafe  = true;
    uint32_t log_div   = 0;

    ESP_LOGI(TAG, "Drive task running | failsafe %d ms | trim L:%d%% R:%d%% (applied on %s)",
             DRIVE_FAILSAFE_MS, DRIVE_TRIM_LEFT_PCT, DRIVE_TRIM_RIGHT_PCT,
             DRIVE_TRIM_ON_CONTROLLER ? "controller" : "crane");

    for (;;) {
        uint8_t    cmd = DRIVE_STOP;
        int        tgt_left = 0, tgt_right = 0;
        TickType_t last_rx = 0;
        bool       rx_ever = false;
        bool       estop   = false;

        if (xSemaphoreTake(s_cmd_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            cmd       = s_drive_cmd;
            tgt_left  = s_drive_left;
            tgt_right = s_drive_right;
            last_rx   = s_last_rx;
            rx_ever   = s_rx_ever;
            estop     = s_estop;
            xSemaphoreGive(s_cmd_mutex);
        }

        TickType_t age_ms = (xTaskGetTickCount() - last_rx) * portTICK_PERIOD_MS;
        bool link_lost = !rx_ever || age_ms > DRIVE_FAILSAFE_MS;

        if (estop) {
            failsafe  = false;
            out_left  = 0;          /* E-STOP: cut motors immediately, no ramp */
            out_right = 0;
        } else if (link_lost) {
            if (!failsafe) {
                ESP_LOGW(TAG, "FAILSAFE: no packet for %lu ms -> motors STOPPED", (unsigned long)age_ms);
                link_set_led(false);
            }
            failsafe  = true;
            out_left  = 0;          /* Stop immediately, no ramp */
            out_right = 0;
        } else {
            if (failsafe) {
                ESP_LOGI(TAG, "Link OK -> drive enabled");
            }
            failsafe  = false;
            out_left  = slew_toward(out_left,  tgt_left);
            out_right = slew_toward(out_right, tgt_right);
        }

        motor_drive(out_left, out_right);

        /* Debug: 1 Hz status */
        if (++log_div % 50 == 0) {
            ESP_LOGI(TAG, "Drive %s | Cmd:%-7s | Motors L:%+4d R:%+4d | last pkt %lu ms ago",
                     estop ? "E-STOP  " : (failsafe ? "FAILSAFE" : "ACTIVE  "), drive_cmd_name(cmd),
                     out_left, out_right, rx_ever ? (unsigned long)age_ms : 0UL);
        }

        vTaskDelay(xPeriod);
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
 * DRIVE TEST: STANDALONE L298N MOTOR CHECK (motors only, nothing else wired)
 * Cycles: forward -> reverse -> spin left -> spin right -> brake, forever.
 * Speed is ramped to avoid current spikes that can brown-out the ESP32.
 * ============================================================================ */
#ifdef BUILD_DRIVE_TEST

static const char *TAG = "DRIVE_TEST";

#define DRIVE_TEST_SPEED_PCT    60      /* Cruise speed for each step */
#define DRIVE_RAMP_STEP_PCT     5       /* % change per ramp tick */
#define DRIVE_RAMP_TICK_MS      40      /* 5% / 40 ms -> 0..60% in ~0.48 s */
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
    ESP_LOGI(TAG, "Node A (controller) starting | packet %u bytes", (unsigned)sizeof(CraneMsg_t));
    init_buttons();
    init_joystick();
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

    ESP_LOGI(TAG, "Node B (crane) starting | packet %u bytes", (unsigned)sizeof(CraneMsg_t));

    /* Limit switches (GPIO 25/26/32/33) - used by the servo task */
    limits_init();

    init_servos_pwm();
    motor_init();                         /* Motors boot stopped */
    link_init_espnow(NULL, on_data_recv);

    xTaskCreatePinnedToCore(vTaskReceiver,     "RxTask",    3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(vTaskServoControl, "ServoTask", 3072, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(vTaskDriveControl, "DriveTask", 3072, NULL, 2, NULL, 1);
#endif /* BUILD_NODE_B */

#ifdef BUILD_DRIVE_TEST
    motor_init();
    xTaskCreatePinnedToCore(vTaskDriveTest, "DriveTest", 3072, NULL, 2, NULL, 1);
#endif
}
