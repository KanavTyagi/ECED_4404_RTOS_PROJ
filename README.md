# Wirelessly Controlled Mobile Marine Cargo Crane — Firmware (V1)

**Course:** ECED 4402 — Real-Time Systems (Dalhousie University)  
**Framework:** ESP-IDF (Native C) via PlatformIO on VS Code  
**Release:** V1 — Dual-ESP32 ESP-NOW & FreeRTOS Wireless Baseline  

---

## Overview

This repository contains the embedded firmware for a wirelessly teleoperated **Mobile Marine Cargo Crane** powered by two **ESP32 DevKit** microcontrollers running native **FreeRTOS** in C:

- **Node A (Handheld Wireless Controller):** Transmits structured control packets over ESP-NOW.
- **Node B (Onboard Crane Main Controller):** Receives wireless packets via interrupt-driven callbacks and dispatches them into FreeRTOS tasks without busy-wait loops.

**Version 1 (V1)** establishes and verifies the core modular project structure, dual-target PlatformIO build configuration, MAC-paired ESP-NOW communication link, and event-driven FreeRTOS queue handoff between the two microcontrollers.

---

## Repository Structure

```text
├── platformio.ini          # Dual-environment build config ([env:node_a] & [env:node_b])
├── CMakeLists.txt          # Root ESP-IDF project CMake configuration
├── include/
│   ├── simple_msg.h        # Shared packed C packet struct & target receiver MAC definition
│   └── espnow_link.h       # Shared Wi-Fi STA, ESP-NOW, peer setup, and status LED interface
└── src/
    ├── CMakeLists.txt      # Component registration for main.c and espnow_link.c
    ├── espnow_link.c       # Reusable hardware & ESP-NOW initialization module
    └── main.c              # Conditional compilation (#ifdef BUILD_NODE_A / BUILD_NODE_B) & RTOS tasks
---

## Wiring

See **[PINOUT.md](PINOUT.md)** for the full pinout of both boards (controller joystick/buttons, crane L298N drive motors, servos and power).
