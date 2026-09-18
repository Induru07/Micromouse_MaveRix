# MaveRix MicroMouse

MaveRix MicroMouse is an ESP32-S3 micromouse robot firmware project. The robot uses infrared wall sensors, an MPU6050 gyroscope, wheel encoders, two motor controllers, BLE telemetry, Wi-Fi OTA support, and a left-hand-rule maze solver.

The current firmware is focused on reliable cell-by-cell movement and forward arc turns for a wide, three-wheel-style chassis.

## Documentation

- [Project overview](docs/PROJECT_OVERVIEW.md)
- [Hardware and software architecture](docs/ARCHITECTURE.md)
- [Motion-control process](docs/CONTROL_AND_MOTION.md)
- [Calibration and testing history](docs/TESTING_AND_CALIBRATION.md)
- [Next steps and tuning plan](docs/NEXT_STEPS.md)

## Build

The project uses PlatformIO:

```bash
~/.platformio/penv/bin/pio run -e esp32s3
```

The firmware has most recently built successfully for the `esp32s3` environment.

## Important safety note

Network and OTA credentials must not be committed to a public repository. Rotate any credentials previously used during development and move them to a local, ignored configuration mechanism before publishing more changes.
