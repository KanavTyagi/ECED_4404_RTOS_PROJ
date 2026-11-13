#include <string.h>
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_mac.h"

#include "espnow_link.h"

static const char *TAG = "ESPNOW_LINK";

void link_init_led(void) {
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << PIN_STATUS_LED),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    gpio_set_level(PIN_STATUS_LED, 0);
}

void link_set_led(bool on) {
    gpio_set_level(PIN_STATUS_LED, on ? 1 : 0);
}

void link_init_espnow(esp_now_send_cb_t send_cb, esp_now_recv_cb_t recv_cb) {
    /* 1. Initialize NVS, network interface, and default event loop */
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* 2. Start Wi-Fi in Station (STA) mode */
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 3. Print this ESP32's Station MAC Address */
    uint8_t my_mac[6];
    esp_read_mac(my_mac, ESP_MAC_WIFI_STA);
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "BOARD STATION MAC: %02X:%02X:%02X:%02X:%02X:%02X",
             my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5]);
    ESP_LOGI(TAG, "==================================================");

    /* 4. Initialize ESP-NOW and attach optional TX / RX callbacks */
    ESP_ERROR_CHECK(esp_now_init());
    if (send_cb != NULL) {
        ESP_ERROR_CHECK(esp_now_register_send_cb(send_cb));
    }
    if (recv_cb != NULL) {
        ESP_ERROR_CHECK(esp_now_register_recv_cb(recv_cb));
    }
}

void link_add_peer(const uint8_t peer_mac[6]) {
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, peer_mac, ESP_NOW_ETH_ALEN);
    peer.channel = 0;      /* Use current Wi-Fi channel */
    peer.encrypt = false;  /* Unencrypted for fast, simple link */
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
}