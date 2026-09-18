# Testing and Calibration

## Verified development work

The project has been developed through repeated hardware tests and BLE telemetry review.

### Gyro and sensor work

- Confirmed signed 16-bit MPU6050 readings are safe on the ESP32-S3.
- Added explicit Z-axis gyro register handling.
- Added gyro bias calibration using multiple samples.
- Added ambient subtraction for IR readings.
- Changed IR emitter scanning to one emitter at a time.

### Straight driving

- Added a single-cell gyro test command.
- Fixed heading capture so it occurs once at the start of a cell.
- Added left and right encoder telemetry.
- Changed cell completion from one encoder to the average of both encoders.
- Added gyro and IR side correction.

### Turn development

- Replaced unreliable reverse-wheel in-place turns.
- Added forward arc turns for the three-wheel chassis.
- Added a slow final turn phase.
- Added PID braking and motion-controller reset.
- Added one-wall correction after turns.
- Added an emergency front IR barrier.

## Calibration values currently in use

| Parameter | Value | Meaning |
| --- | ---: | --- |
| `TICKS_PER_MM` | `1.863` | Encoder distance conversion |
| `CELL_DISTANCE_MM` | `195.0` | Desired center-to-center travel |
| `LEFT_CENTER_TARGET` | `480` | Centered left side IR reading |
| `RIGHT_CENTER_TARGET` | `2600` | Centered right side IR reading |
| `GYRO_KP` | `1.0` | Straight heading correction gain |
| `SIDE_KP` | `12.0` | Side-wall correction gain |

## Interpreting telemetry

Example fields:

```text
IR | L90:... LF:... RF:... R90:...
WALL L:... F:... R:...
GYRO_ANGLE:... RATE:... RAW:...
ENC L:... R:... SIDE_CORR:...
```

- `L90` and `R90` indicate side-wall distance response, not direct millimeters.
- A higher side IR value generally means the wall is closer.
- `GYRO_ANGLE` is integrated orientation since the last calibration/reset.
- `ENC L/R` should increase during forward motion.
- `SIDE_CORR` shows how strongly IR centering is steering the wheel targets.

## Recommended turn test

Test in this order:

1. Isolated right turn.
2. Isolated left turn.
3. Left then right.
4. Right then left.
5. The full corridor sequence that previously caused a collision.

For each turn record:

- Gyro angle immediately before the turn.
- Gyro angle when the turn loop finishes.
- Actual signed angle difference.
- Encoder counts before and after the turn.
- IR values at the first two telemetry samples after the turn.
- Whether the guard touches a wall.

Do not change gyro gain, side gain, turn velocity, and cell distance in the same test. Change one parameter group at a time.

## Known limitations

- The current log stream is sampled periodically, so it does not show the exact instant that the turn loop exits.
- The gyro angle can drift over a long run.
- IR readings depend on wall material, sensor angle, chassis position, and ambient light.
- The emergency barrier is not yet physically validated for every wall material and speed.
- A front sensor can only stop the robot after the wall enters its detection range; it cannot replace mechanical clearance.
