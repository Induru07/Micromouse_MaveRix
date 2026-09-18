# Project Overview

## Purpose

This project controls a small micromouse robot that navigates a grid maze one cell at a time. At each cell, the robot reads the surrounding walls, chooses a direction, rotates, and drives to the next cell center.

The current maze policy is a left-hand rule:

1. Turn left if the left side is open.
2. Drive straight if the front is open.
3. Turn right if the right side is open.
4. Perform a 180-degree turn when all three directions are blocked.

The solver is intended for testing and development. It does not yet include a complete goal-cell strategy or a bounded autonomous run policy.

## Current capabilities

- ESP32-S3 Arduino firmware built with PlatformIO.
- Four multiplexed IR measurements:
  - Left 90-degree wall sensor.
  - Left-front sensor.
  - Right-front sensor.
  - Right 90-degree wall sensor.
- Ambient subtraction for IR readings.
- Independent emitter activation to reduce IR cross-talk.
- MPU6050 Z-axis gyro reading and bias calibration.
- Integrated gyro heading angle.
- Left and right wheel encoder interrupts.
- Average encoder distance for cell completion.
- PID-based wheel velocity control.
- Gyro heading correction while driving straight.
- IR side-wall centering when both walls are visible.
- One-wall IR correction after a turn.
- Emergency front IR barrier.
- Forward arc turns designed for the wide three-wheel chassis.
- BLE commands and telemetry.
- Wi-Fi OTA firmware updates.
- Motor stop behavior when motion is stopped or BLE disconnects.

## Main source files

| File | Responsibility |
| --- | --- |
| `src/main.cpp` | Firmware entry point, BLE, OTA, gyro integration, encoder interrupts, PID loop, telemetry, and maze solver |
| `lib/Hardware/Mouse.cpp` | IR acquisition, wall classification, straight-cell movement, side correction, emergency stopping, and turns |
| `lib/Hardware/Mouse.h` | Public motion and sensor interface |
| `lib/Motion/Motors.h` | Active signed motor-speed interface and motor pin mapping |
| `lib/Motion/Encoders.h` | Active encoder pin mapping and interrupt setup |
| `platformio.ini` | PlatformIO build, USB upload, and OTA environments |

There is also a duplicate motor implementation under `lib/Hardware/`. The active motion code includes `lib/Motion/Motors.h`; the duplicate implementation should eventually be consolidated or removed intentionally.

## Development status

Straight driving and cell-distance measurement are substantially improved. Side-wall correction works in corridors, and the robot can make forward arc turns without depending on reverse wheel motion.

The main unresolved behavior is turn consistency, especially for consecutive left/right turns. The current tuning must be tested on hardware after every turn-control change.
