#ifndef DRIVE_CONFIG_H
#define DRIVE_CONFIG_H

#include <stdint.h>

/* ============================================================================
 * Shared drive settings (used by BOTH the controller and the crane)
 * ============================================================================ */

/* Discrete joystick drive commands */
typedef enum {
    DRIVE_STOP = 0,
    DRIVE_FORWARD,
    DRIVE_REVERSE,
    DRIVE_LEFT,
    DRIVE_RIGHT
} drive_cmd_t;

/* Fixed speeds (percent of full PWM) for each command */
#define DRIVE_SPEED_PCT         70      /* Forward / reverse */
#define DRIVE_TURN_SPEED_PCT    60      /* Spin left / right in place */

/* ----------------------------------------------------------------------------
 * MOTOR OFFSET / TRIM (no encoders, so one motor may run faster than the other)
 *
 * Each motor's speed is scaled by its trim %. If the car drifts RIGHT when
 * going forward, the left motor is faster -> lower DRIVE_TRIM_LEFT_PCT
 * (e.g. 92). Drifts LEFT -> lower DRIVE_TRIM_RIGHT_PCT.
 *
 * DRIVE_TRIM_ON_CONTROLLER picks WHERE the trim is applied:
 *   1 = controller (Node A) applies it before sending
 *   0 = crane      (Node B) applies it after receiving
 * Every packet carries a "trimmed" flag, so the crane never applies it twice
 * even if the two boards were flashed with different settings.
 * ------------------------------------------------------------------------- */
#define DRIVE_TRIM_ON_CONTROLLER    0
#define DRIVE_TRIM_LEFT_PCT         100
#define DRIVE_TRIM_RIGHT_PCT        100

static inline const char *drive_cmd_name(uint8_t cmd) {
    switch (cmd) {
        case DRIVE_FORWARD: return "FORWARD";
        case DRIVE_REVERSE: return "REVERSE";
        case DRIVE_LEFT:    return "LEFT";
        case DRIVE_RIGHT:   return "RIGHT";
        case DRIVE_STOP:    return "STOP";
        default:            return "UNKNOWN";
    }
}

/* Converts a command into left/right motor speeds (-100..100). */
static inline void drive_cmd_to_speeds(uint8_t cmd, int *left, int *right) {
    switch (cmd) {
        case DRIVE_FORWARD: *left = +DRIVE_SPEED_PCT;      *right = +DRIVE_SPEED_PCT;      break;
        case DRIVE_REVERSE: *left = -DRIVE_SPEED_PCT;      *right = -DRIVE_SPEED_PCT;      break;
        case DRIVE_LEFT:    *left = -DRIVE_TURN_SPEED_PCT; *right = +DRIVE_TURN_SPEED_PCT; break;
        case DRIVE_RIGHT:   *left = +DRIVE_TURN_SPEED_PCT; *right = -DRIVE_TURN_SPEED_PCT; break;
        default:            *left = 0;                     *right = 0;                     break;
    }
}

/* Applies the per-motor trim. */
static inline void drive_apply_trim(int *left, int *right) {
    *left  = (*left  * DRIVE_TRIM_LEFT_PCT)  / 100;
    *right = (*right * DRIVE_TRIM_RIGHT_PCT) / 100;
}

#endif /* DRIVE_CONFIG_H */
