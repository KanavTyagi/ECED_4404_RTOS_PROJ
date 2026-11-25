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

/* Packet flags */
#define MSG_FLAG_TRIMMED (1U << 0)  /* drive_left/right already include motor trim */
#define MSG_FLAG_ESTOP   (1U << 1)  /* Emergency stop active: crane stops everything */

/* Packed 9-byte wireless packet (both boards must be flashed with this version) */
typedef struct __attribute__((packed)) {
    uint32_t seq_num;       /* Incrementing packet counter */
    uint8_t  button_mask;   /* Bitwise OR of active BTN_*_MASK flags (servos) */
    uint8_t  drive_cmd;     /* drive_cmd_t from the joystick (for logging) */
    int8_t   drive_left;    /* Left  motor speed, -100..100 % */
    int8_t   drive_right;   /* Right motor speed, -100..100 % */
    uint8_t  flags;         /* MSG_FLAG_* bits */
} CraneMsg_t;

#endif /* MSG_H */
