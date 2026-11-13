#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"

#include "msg.h"
#include "espnow_link.h"


/* Optional fallback: uncomment one below if not using platformio.ini build_flags */

#ifndef BUILD_NODE_A
#define BUILD_NODE_A
#endif

// #ifndef BUILD_NODE_B
// #define BUILD_NODE_B
// #endif

#if !defined(BUILD_NODE_A) && !defined(BUILD_NODE_B)
    #error "You must define either BUILD_NODE_A or BUILD_NODE_B!"
#endif

/* ============================================================================
 * NODE A: TRANSMITTER CODE (Compiled only when BUILD_NODE_A is defined)
 * ============================================================================ */
#ifdef BUILD_NODE_A

static const char *TAG = "NODE_A_TX";
static const uint8_t s_peer_mac[6] = NODE_B_MAC_ADDR;

static void on_data_sent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        ESP_LOGI(TAG, "Delivery Status: ACK RECEIVED");
    } else {
        ESP_LOGW(TAG, "Delivery Status: NO ACK");
    }
}

static void vTaskTransmitter(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000);

    SimpleMsg_t msg = {0};
    uint32_t counter = 0;

    for (;;) {
        msg.seq_num = ++counter;
        snprintf(msg.text, sizeof(msg.text), "Hello Crane #%lu", (unsigned long)counter);

        link_set_led(true);
        ESP_LOGI(TAG, "Sending Packet #%lu...", (unsigned long)msg.seq_num);
        esp_now_send(s_peer_mac, (const uint8_t *)&msg, sizeof(msg));

        vTaskDelay(pdMS_TO_TICKS(50));
        link_set_led(false);

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

#endif /* BUILD_NODE_A */

/* ============================================================================
 * NODE B: RECEIVER CODE (Compiled only when BUILD_NODE_B is defined)
 * ============================================================================ */
#ifdef BUILD_NODE_B

static const char *TAG = "NODE_B_RX";
static QueueHandle_t s_rx_queue = NULL;

static void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    (void)recv_info;
    if (len != sizeof(SimpleMsg_t)) {
        return;
    }

    SimpleMsg_t rx_pkt;
    memcpy(&rx_pkt, data, sizeof(SimpleMsg_t));

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(s_rx_queue, &rx_pkt, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void vTaskReceiver(void *pvParameters) {
    (void)pvParameters;
    SimpleMsg_t incoming;
    bool led_state = false;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &incoming, portMAX_DELAY) == pdTRUE) {
            led_state = !led_state;
            link_set_led(led_state);

            ESP_LOGI(TAG, "Received Packet #%lu | Message: \"%s\"",
                     (unsigned long)incoming.seq_num, incoming.text);
        }
    }
}

#endif /* BUILD_NODE_B */

/* ============================================================================
 * MAIN ENTRY POINT
 * ============================================================================ */
void app_main(void) {
    link_init_led();

#ifdef BUILD_NODE_A
    link_init_espnow(on_data_sent, NULL);
    link_add_peer(s_peer_mac);
    xTaskCreate(vTaskTransmitter, "TxTask", 3072, NULL, 2, NULL);
#endif

#ifdef BUILD_NODE_B
    s_rx_queue = xQueueCreate(5, sizeof(SimpleMsg_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create RX queue!");
        vTaskSuspend(NULL);
    }
    link_init_espnow(NULL, on_data_recv);
    xTaskCreate(vTaskReceiver, "RxTask", 3072, NULL, 2, NULL);
#endif
}