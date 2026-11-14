
#ifndef LIMIT_SWITCHES_H
#define LIMIT_SWITCHES_H

#include <stdint.h>

/* Limit switch bitmasks */
#define LIMIT_LEFT  (1U << 0)
#define LIMIT_RIGHT (1U << 1)
#define LIMIT_UP    (1U << 2)
#define LIMIT_DOWN  (1U << 3)

/* Initialize limit switches and FreeRTOS monitoring task */
void limits_init(void);

/* Returns limit states: 1 = switch pressed */
uint8_t limits_get_mask(void);

#endif /* LIMIT_SWITCHES_H */
