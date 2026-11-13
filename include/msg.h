#ifndef MSG_H
#define MSG_H

#include <stdint.h>

/* Replace with Node B's printed Station MAC Address */
#define NODE_B_MAC_ADDR  {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

/* Discrete Command Codes */
typedef enum {
    CMD_STOP        = 0,
    CMD_SERVO_LEFT  = 1,   /* Button on GPIO 27 -> Move toward 0 deg   */
    CMD_SERVO_RIGHT = 2    /* Button on GPIO 26 -> Move toward 180 deg */
} CraneCmd_t;

/* Packed 5-byte wireless packet */
typedef struct __attribute__((packed)) {
    uint32_t seq_num;      /* Incrementing packet counter */
    uint8_t  cmd;          /* Holds a CraneCmd_t value */
} CraneMsg_t;

#endif /* MSG_H */