
#include "limit_switches.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"

/* GPIO assignments - Node B */
#define PIN_LIMIT_LEFT  GPIO_NUM_32
#define PIN_LIMIT_RIGHT GPIO_NUM_33
#define PIN_LIMIT_UP    GPIO_NUM_25
#define PIN_LIMIT_DOWN  GPIO_NUM_26

static const char *TAG = "LIMITS";

static TaskHandle_t s_limit_task = NULL;

static portMUX_TYPE s_limit_lock =
    portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_limit_mask = 0;

/* Read current states of all limit switches */
static uint8_t read_pins(void)
{
    uint8_t mask = 0;

    if (!gpio_get_level(PIN_LIMIT_LEFT))
        mask |= LIMIT_LEFT;

    if (!gpio_get_level(PIN_LIMIT_RIGHT))
        mask |= LIMIT_RIGHT;

    if (!gpio_get_level(PIN_LIMIT_UP))
        mask |= LIMIT_UP;

    if (!gpio_get_level(PIN_LIMIT_DOWN))
        mask |= LIMIT_DOWN;

    return mask;
}

/* Safely update shared limit state */
static void store_mask(uint8_t mask)
{
    taskENTER_CRITICAL(&s_limit_lock);

    s_limit_mask = mask;

    taskEXIT_CRITICAL(&s_limit_lock);
}

/* Safely retrieve shared limit state */
uint8_t limits_get_mask(void)
{
    taskENTER_CRITICAL(&s_limit_lock);

    uint8_t mask = s_limit_mask;

    taskEXIT_CRITICAL(&s_limit_lock);

    return mask;
}

/* GPIO interrupt callback */
static void IRAM_ATTR limit_gpio_isr(void *arg)
{
    (void)arg;

    BaseType_t higher_priority_woken = pdFALSE;

    vTaskNotifyGiveFromISR(
        s_limit_task,
        &higher_priority_woken
    );

    if (higher_priority_woken)
        portYIELD_FROM_ISR();
}

/* FreeRTOS limit switch monitoring task */
static void limit_monitor_task(void *arg)
{
    (void)arg;

    for (;;)
    {
        /* Wait for a switch interrupt */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* Debounce mechanical switches */
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t new_mask = read_pins();
        uint8_t old_mask = limits_get_mask();

        if (new_mask != old_mask)
        {
            store_mask(new_mask);

            ESP_LOGI(
                TAG,
                "Limit state 0x%02X (L:%u R:%u U:%u D:%u)",
                new_mask,
                !!(new_mask & LIMIT_LEFT),
                !!(new_mask & LIMIT_RIGHT),
                !!(new_mask & LIMIT_UP),
                !!(new_mask & LIMIT_DOWN)
            );
        }
    }
}

/* Initialize GPIO inputs and interrupts */
void limits_init(void)
{
    const gpio_config_t config = {
        .pin_bit_mask =
            (1ULL << PIN_LIMIT_LEFT) |
            (1ULL << PIN_LIMIT_RIGHT) |
            (1ULL << PIN_LIMIT_UP) |
            (1ULL << PIN_LIMIT_DOWN),

        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };

    ESP_ERROR_CHECK(gpio_config(&config));

    /* Capture initial switch states */
    store_mask(read_pins());

    /* Create FreeRTOS monitoring task */
    BaseType_t ok = xTaskCreatePinnedToCore(
        limit_monitor_task,
        "LimitTask",
        3072,
        NULL,
        4,
        &s_limit_task,
        0
    );

    configASSERT(ok == pdPASS);

    /* Install GPIO interrupt service */
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    /* Register interrupts */
    ESP_ERROR_CHECK(gpio_isr_handler_add(
        PIN_LIMIT_LEFT, limit_gpio_isr, NULL));

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        PIN_LIMIT_RIGHT, limit_gpio_isr, NULL));

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        PIN_LIMIT_UP, limit_gpio_isr, NULL));

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        PIN_LIMIT_DOWN, limit_gpio_isr, NULL));

    /* Check changes during initialization */
    xTaskNotifyGive(s_limit_task);

    ESP_LOGI(TAG, "Limit switch monitoring initialized");
}
