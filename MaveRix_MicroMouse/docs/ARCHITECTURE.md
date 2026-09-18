# Hardware and Software Architecture

## Hardware

| Component | Current configuration |
| --- | --- |
| Controller | ESP32-S3 DevKitC-1 |
| IMU | MPU6050 at I2C address `0x68` |
| I2C | SDA GPIO 8, SCL GPIO 9 |
| Gyro axis | Z axis, register `0x47` |
| Gyro scale | Approximately `raw / 131.0` for the configured range |
| Left encoder | Signal pins GPIO 48 and GPIO 47 |
| Right encoder | Signal pins GPIO 18 and GPIO 21 |
| Left motor | GPIO 11 and GPIO 10 |
| Right motor | GPIO 12 and GPIO 13 |
| Right 90 IR | ADC GPIO 4, emitter GPIO 14 |
| Right-front IR | ADC GPIO 5, emitter GPIO 15 |
| Left-front IR | ADC GPIO 6, emitter GPIO 16 |
| Left 90 IR | ADC GPIO 7, emitter GPIO 17 |

The chassis is wide and behaves more like a three-wheel platform than a conventional differential-drive micromouse. This is why the firmware uses forward arc turns rather than relying on opposite-direction wheel rotation.

## Firmware flow

```text
setup()
  -> initialize serial, I2C, MPU6050, motors, encoders, BLE, Wi-Fi/OTA

loop()
  -> service OTA and BLE
  -> process commands
  -> run maze solver when maze mode is active

solveMaze()
  -> update IR sensors
  -> classify left/front/right walls
  -> choose left, straight, right, or U-turn
  -> turn when required
  -> drive one cell

driveOneCell()
  -> capture encoder and gyro starting values
  -> update gyro and encoder control
  -> update IR sensors
  -> stop for front wall, emergency barrier, cell distance, or stop command

turn()
  -> capture starting gyro angle
  -> command a forward arc
  -> slow near the target angle
  -> apply PID braking
  -> reset motion-controller state
```

## Control layers

### Sensor layer

`Mouse::updateIR()` reads ambient values with all emitters off and active values with one emitter enabled at a time. The ambient values are subtracted from the active values and negative results are clamped to zero.

### Wall classification

Wall thresholds are currently independent for each sensor:

```cpp
THRESH_L90 = 150
THRESH_R90 = 1200
THRESH_LF  = 900
THRESH_RF  = 1500
```

These thresholds are hardware-specific and must be rechecked after mechanical or sensor changes.

### Velocity controller

`runCoreKinematics()` runs approximately every 20 ms. It:

1. Integrates gyro rate into `currentAngleZ`.
2. Calculates wheel velocities from encoder deltas.
3. Calculates PID errors from target and measured wheel velocity.
4. Produces signed motor commands.

The motion routines update `targetVelocityLeft` and `targetVelocityRight`; the central kinematics function turns those targets into motor PWM.

## Communication

BLE exposes commands for starting and stopping the maze, running a single test cell, and clearing encoder counts. Telemetry includes IR readings, wall decisions, gyro angle/rate/raw value, encoder counts, and side correction.

Wi-Fi OTA is configured as a separate PlatformIO environment. Credentials are intentionally not documented here and should be moved out of tracked source.
