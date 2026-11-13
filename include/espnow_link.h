#ifndef ESPNOW_LINK_H
#define ESPNOW_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_now.h"

#define PIN_STATUS_LED  GPIO_NUM_2

/* Initializes onboard LED GPIO */
void link_init_led(void);

/* Sets onboard LED state (true = ON, false = OFF) */
void link_set_led(bool on);

/* Initializes NVS, Wi-Fi STA mode, ESP-NOW, and prints this board's MAC */
void link_init_espnow(esp_now_send_cb_t send_cb, esp_now_recv_cb_t recv_cb);

/* Registers a remote peer MAC address (used by Node A before sending) */
void link_add_peer(const uint8_t peer_mac[6]);

#endif /* ESPNOW_LINK_H */