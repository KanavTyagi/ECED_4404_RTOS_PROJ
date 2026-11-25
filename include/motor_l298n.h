#ifndef MOTOR_L298N_H
#define MOTOR_L298N_H

#include <stdint.h>

/* ----------------------------------------------------------------------------
 * L298N Dual H-Bridge -> two DC drive motors (Left = Motor A, Right = Motor B)
 *
 * Wiring (remove the ENA / ENB jumpers on the L298N so PWM controls speed):
 *
 *   L298N pin   ESP32 GPIO     Function
 *   ---------   ----------     ---------------------------------
 *   ENA         GPIO 21        Left motor speed (PWM)
 *   IN1         GPIO 22        Left motor direction
 *   IN2         GPIO 23        Left motor direction
 *   ENB         GPIO 4         Right motor speed (PWM)
 *   IN3         GPIO 16 (RX2)  Right motor direction
 *   IN4         GPIO 17 (TX2)  Right motor direction
 *   GND         GND            MUST be shared with the ESP32 GND
 *
 *   OUT1/OUT2 -> Left motor,  OUT3/OUT4 -> Right motor
 *   +12V      -> Motor battery (+).  Do NOT power motors from the ESP32.
 *
 * Pins avoid strapping pins (0, 2, 5, 12, 15), the status LED (2), the
 * servo pins (18, 19) and the crane limit switches (25, 26, 32, 33).
 * All six pins are on the same header side as the servos (18, 19).
 * GPIO 16/17 are free on ESP32-WROOM modules (NOT usable on WROVER: PSRAM).
 * ------------------------------------------------------------------------- */
#define PIN_MOTOR_L_EN      GPIO_NUM_21
#define PIN_MOTOR_L_IN1     GPIO_NUM_22
#define PIN_MOTOR_L_IN2     GPIO_NUM_23
#define PIN_MOTOR_R_EN      GPIO_NUM_4
#define PIN_MOTOR_R_IN3     GPIO_NUM_16
#define PIN_MOTOR_R_IN4     GPIO_NUM_17

/* Flip to 1 if a motor spins backwards when commanded forward
 * (easier than swapping wires). */
#define MOTOR_L_INVERT      1   /* left motor is wired reversed */
#define MOTOR_R_INVERT      0

/* Speeds below this % don't overcome motor stiction; they are treated as 0. */
#define MOTOR_MIN_SPEED_PCT 25

typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT,
    MOTOR_COUNT
} motor_id_t;

/* Configures direction GPIOs + LEDC PWM (timer 1, channels 2/3). Motors start stopped. */
void motor_init(void);

/* Sets one motor: speed_pct in [-100, 100]. +ve = forward, -ve = reverse, 0 = coast. */
void motor_set(motor_id_t motor, int speed_pct);

/* Sets both motors at once (tank / differential drive). */
void motor_drive(int left_pct, int right_pct);

/* Free-wheel stop (EN low). */
void motor_coast_all(void);

/* Active brake (IN1 = IN2 = HIGH, EN high) — stops quickly. */
void motor_brake_all(void);

#endif /* MOTOR_L298N_H */
