#ifndef MSG_H
#define MSG_H

#include <stdint.h>

/* Replace with Node B's printed Station MAC Address after first boot */
#define NODE_B_MAC_ADDR  {0xE0, 0x8C, 0xFE, 0xF9, 0x7F, 0xE4}

/* Minimal packed struct shared by both Node A and Node B */
typedef struct __attribute__((packed)) {
    uint32_t seq_num;       /* Incrementing message counter */
    char     text[32];      /* Short test message */
} SimpleMsg_t;

#endif /* SIMPLE_MSG_H */