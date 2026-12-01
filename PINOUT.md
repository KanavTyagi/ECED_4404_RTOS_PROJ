# System Pinout — Wirelessly Controlled Mobile Marine Cargo Crane

Wiring reference for both ESP32 DevKit boards. Pin numbers match the firmware:
`include/motor_l298n.h` (drive motors), `include/espnow_link.h` (status LED) and
`src/main.c` (servos, joystick, buttons).

> **Build select:** at the top of `src/main.c`, uncomment exactly one of
> `BUILD_NODE_A` (controller), `BUILD_NODE_B` (crane) or `BUILD_DRIVE_TEST`
> (motors only), then upload to that board.

---

## System Overview

```text
   NODE A — HANDHELD CONTROLLER                    NODE B — CRANE
  ┌──────────────────────────────┐   ESP-NOW     ┌──────────────────────────────┐
  │ Joystick (X/Y + press)       │  ~~~~~~~~~~►  │ L298N  ──► Left & Right      │
  │ 4 x push buttons             │   20 Hz       │            DC drive motors   │
  │ Status LED                   │   9-byte pkt  │ MG90S 180° swing servo       │
  └──────────────────────────────┘               │ MG90S 360° lift servo        │
                                                 │ Status LED                   │
                                                 └──────────────────────────────┘
```

---

## Node A — Handheld Controller (ESP32)

### Joystick module

| Joystick pin | ESP32 pin | Function |
|---|---|---|
| **VCC / +5V** | **3V3** | Power — use **3.3 V, not 5 V** (ADC max is ~3.3 V) |
| **GND** | **GND** | Ground |
| **VRx** | **GPIO 34** (ADC1_CH6) | Left / right → `LEFT` / `RIGHT` |
| **VRy** | **GPIO 35** (ADC1_CH7) | Up / down → `FORWARD` / `REVERSE` |
| **SW** | **GPIO 32** | Press is read and logged only (internal pull-up, active-low) |

- The joystick must be on **ADC1** pins (GPIO 32–39). ADC2 cannot be read while
  Wi-Fi / ESP-NOW is running.
- The centre is calibrated at power-up — **don't touch the stick while booting**.
- Axis direction: `JOY_Y_INVERT = 1`, `JOY_X_INVERT = 0` (in `src/main.c`).

### Push buttons (lift / swing servos)

Each button goes between the GPIO and **GND** (internal pull-ups, active-low — no resistors needed).

| Button | ESP32 pin | Controls |
|---|---|---|
| **UP** | **GPIO 13** | 360° lift servo — raise |
| **DOWN** | **GPIO 14** | 360° lift servo — lower |
| **LEFT** | **GPIO 27** | 180° swing servo — rotate left |
| **RIGHT** | **GPIO 26** | 180° swing servo — rotate right |

### Controller PCB extras

| ESP32 pin | Function |
|---|---|
| **GPIO 25** | Dedicated **E-STOP button** (active-low, press to toggle E-STOP) |
| **GPIO 23** | Red **E-STOP LED** (D1 via 330 Ω) — on while E-STOP is active |
| **GPIO 33 / 18 / 19** | Spare buttons SW5 / SW7 / SW8 (read and logged, not used yet) |

> PCB rev 1: bridge **C3** with a wire. It sits in series with the E-STOP button,
> so with a capacitor fitted the button only works once.

### Other

| ESP32 pin | Function |
|---|---|
| **GPIO 2** | Onboard status LED — on = packet sent OK, **fast blink = E-STOP active** |
| **USB** | Power + programming / serial monitor (115200 baud) |

---

## Node B — Crane (ESP32)

### ESP32 → L298N (signal wires)

| L298N pin | ESP32 pin | Function |
|---|---|---|
| **ENA** | **GPIO 21** | Left motor speed (1 kHz PWM) |
| **IN1** | **GPIO 22** | Left motor direction |
| **IN2** | **GPIO 23** | Left motor direction |
| **ENB** | **GPIO 4** | Right motor speed (1 kHz PWM) |
| **IN3** | **GPIO 16** (RX2) | Right motor direction |
| **IN4** | **GPIO 17** (TX2) | Right motor direction |
| **GND** | **GND** | **Common ground — required** |

- **Remove the ENA and ENB jumper caps.** Connect the ESP32 wire to the **back pin**
  of each pair (the one further from the screw terminals); the other pin is 5 V.
- The left motor is reversed in software (`MOTOR_L_INVERT = 1`).
- All six L298N signal pins are on the **same header side** of the DevKit.
  GPIO 16/17 are often labelled **RX2 / TX2**.
- **Module check:** GPIO 16/17 only work on **ESP32-WROOM-32** modules (name on the
  metal shield). On an **ESP32-WROVER** they are used by PSRAM — move IN3/IN4 to
  GPIO 15 / GPIO 5 instead (safe because ENB is low during boot).

### L298N power & motor terminals

| L298N terminal | Connects to |
|---|---|
| **12V** | Motor supply **+** (bench supply red), ~6–8 V for small TT motors, max 12 V |
| **GND** | Motor supply **−** (bench supply black) **and** ESP32 GND |
| **5V** | **Leave unconnected** |
| **5V-EN jumper** | Leave **on** |
| **OUT1 / OUT2** | **Left** drive motor |
| **OUT3 / OUT4** | **Right** drive motor |

- Bench supply: use the **+** and **−** outputs only. The green earth (⏚) terminal
  is not used.
- Start with a **~1 A current limit**, raise to 1.5–2 A if the supply hits CC mode
  when the motors start.

### Servos

| Servo | Wire | Connects to |
|---|---|---|
| MG90S **180° swing** (left/right) | Signal (orange) | **GPIO 18** (50 Hz PWM) |
| MG90S **360° lift** (up/down) | Signal (orange) | **GPIO 19** (50 Hz PWM) |
| Both | V+ (red) | 5 V supply* |
| Both | GND (brown) | GND (common with ESP32) |

\* MG90S servos are rated 4.8–6 V. Power them from a 5 V source that can supply
their current — not the ESP32's 3.3 V pin — and keep the ground common with the ESP32.

### Limit switches

Each switch goes between the GPIO and **GND** (internal pull-ups, active-low,
interrupt-driven with 10 ms debounce — see `src/limit_switches.c`).

| ESP32 pin | Switch | Effect |
|---|---|---|
| **GPIO 25** | Lift **TOP** | Blocks 360° lift servo UP |
| **GPIO 26** | Lift **BOTTOM** | Blocks 360° lift servo DOWN |
| **GPIO 32** | Swing **LEFT** | Blocks swing LEFT, backs off 2° to the right |
| **GPIO 33** | Swing **RIGHT** | Blocks swing RIGHT, backs off 2° to the left |

### Other

| ESP32 pin | Function |
|---|---|
| **GPIO 2** | Onboard status LED — on while packets arrive, off on link-loss failsafe |
| **USB** | Power + programming / serial monitor (115200 baud) |

### Crane wiring diagram

```text
 MOTOR SUPPLY            L298N                          CRANE ESP32 (USB)
 + (red)   ─────────►  12V
 − (black) ─────────►  GND ◄──────────────────────────► GND
                       5V   (unconnected)
                       ENA ◄─────────────────────────── GPIO 21
                       IN1 ◄─────────────────────────── GPIO 22
                       IN2 ◄─────────────────────────── GPIO 23
                       ENB ◄─────────────────────────── GPIO 4
                       IN3 ◄─────────────────────────── GPIO 16 (RX2)
                       IN4 ◄─────────────────────────── GPIO 17 (TX2)
 LEFT motor  ◄──────── OUT1 / OUT2
 RIGHT motor ◄──────── OUT3 / OUT4                      GPIO 18 ──► 180° swing servo
                                                        GPIO 19 ──► 360° lift servo
```

---

## Pin Usage Summary

| GPIO | Node A (Controller) | Node B (Crane) |
|---|---|---|
| 2 | Status LED | Status LED |
| 4 | — | L298N ENB |
| 13 | UP button | — |
| 14 | DOWN button | — |
| 16 | — | L298N IN3 |
| 17 | — | L298N IN4 |
| 18 | Spare SW7 | 180° swing servo |
| 19 | Spare SW8 | 360° lift servo |
| 21 | — | L298N ENA |
| 22 | — | L298N IN1 |
| 23 | E-STOP LED | L298N IN2 |
| 25 | E-STOP button | Limit switch — lift TOP |
| 26 | RIGHT button | Limit switch — lift BOTTOM |
| 27 | LEFT button | — |
| 32 | Joystick SW | Limit switch — swing LEFT |
| 33 | Spare SW5 | Limit switch — swing RIGHT |
| 34 | Joystick VRx | — |
| 35 | Joystick VRy | — |

Pins deliberately avoided: strapping pins **0, 5, 12, 15** (can stop the board
booting) and **6–11** (internal flash). **1 / 3** are the USB serial (TX0 / RX0).

**Still free on the crane:** GPIO **13, 14, 27** (outputs/inputs) and **34, 35, 36, 39**
(input-only, no internal pull-ups — good for extra sensors).

---

## Safety Behaviour

| Event | Result on the crane |
|---|---|
| Joystick pressed (E-STOP on) | Drive motors cut to 0 instantly, lift servo stops, swing servo holds |
| Joystick pressed again | Control resumes, motors ramp up from 0 |
| No packet for 300 ms | Drive motors stop (`FAILSAFE` in the log) |
| Power-up | Motors stopped, swing servo at 90°, lift servo stopped |
| Lift at TOP / BOTTOM limit | Lift servo refuses to move further in that direction |
| Swing at LEFT / RIGHT limit | Swing servo backs off 2° and locks that direction until released |

> Note: the link-loss failsafe currently stops the **drive motors only** — the
> lift servo keeps its last command if the controller disconnects mid-press.
