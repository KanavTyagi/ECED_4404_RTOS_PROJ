#ifndef MSG_H
#define MSG_H

#include <stdint.h>

/* Replace with Node B's printed Station MAC Address */
#define NODE_B_MAC_ADDR  {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

/* Button Bitmasks (allows holding Up/Down and Left/Right simultaneously) */
#define BTN_UP_MASK     (1U << 0)   /* GPIO 13 -> 360-deg MG90S Up    */
#define BTN_DOWN_MASK   (1U << 1)   /* GPIO 14 -> 360-deg MG90S Down  */
#define BTN_LEFT_MASK   (1U << 2)   /* GPIO 27 -> 180-deg MG90S Left  */
#define BTN_RIGHT_MASK  (1U << 3)   /* GPIO 26 -> 180-deg MG90S Right */

/* Packed 5-byte wireless packet */
typedef struct __attribute__((packed)) {
    uint32_t seq_num;       /* Incrementing packet counter */
    uint8_t  button_mask;   /* Bitwise OR of active BTN_*_MASK flags */
} CraneMsg_t;

#endif /* MSG_H */