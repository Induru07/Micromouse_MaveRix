# Motion-Control Process

## Driving one cell

`Mouse::driveOneCell()` captures:

- The left encoder count.
- The right encoder count.
- The current gyro heading.

The robot drives until the average absolute encoder distance reaches the configured cell distance.

Current calibration:

```cpp
TICKS_PER_MM = 1.863
CELL_DISTANCE_MM = 195.0
TICKS_PER_CELL approximately 363
```

The 195 mm value restored the previous cell-center behavior after a 190 mm experiment stopped too early.

## Gyro heading correction

The heading at the beginning of the cell is the target heading. During motion:

```cpp
headingError = currentAngleZ - startHeading
gyroCorrection = headingError * GYRO_KP
```

The correction is limited to plus or minus 30. The current gain is:

```cpp
GYRO_KP = 1.0
```

The correction is applied with opposite wheel-speed changes:

```cpp
targetVelocityLeft = 150 + totalCorrection;
targetVelocityRight = 150 - totalCorrection;
```

## IR side correction

When both side walls are visible, the robot uses separately calibrated left and right target values:

```cpp
LEFT_CENTER_TARGET = 480
RIGHT_CENTER_TARGET = 2600
SIDE_KP = 12
```

The normalized error is:

```text
leftError  = (leftReading  - leftTarget)  / leftTarget
rightError = (rightReading - rightTarget) / rightTarget
sideError  = rightError - leftError
```

When only one side wall is visible, the corresponding sensor is used for a one-wall correction. This is important immediately after a turn, when the opposite wall may be temporarily outside the sensor view.

The combined correction is limited by the wheel targets and reported as `SIDE_CORR` in BLE telemetry.

## Front-wall protection

Normal front-wall stopping uses the left-front or right-front wall thresholds. A separate emergency barrier is also checked during `driveOneCell()`:

```cpp
EMERGENCY_LF = 3400
EMERGENCY_RF = 3500
```

If either sensor reaches its emergency value, the movement loop exits and the motors are commanded to stop. These values must be tuned from real sensor readings before relying on them for collision protection.

## Forward arc turns

The robot does not reliably perform traditional in-place turns because of its chassis and wheel behavior. Instead:

- Right turn: left/outer wheel moves faster, right/inner wheel moves slowly forward.
- Left turn: right/outer wheel moves faster, left/inner wheel moves slowly forward.

Current values:

```cpp
TURN_OUTER_VELOCITY = 200
TURN_INNER_VELOCITY = 5
TURN_SLOW_OUTER_VELOCITY = 80
TURN_SLOW_INNER_VELOCITY = 0
TURN_BRAKE_ANGLE = 6
TURN_STOP_TOLERANCE = 2
TURN_ANGLE_COMPENSATION = 0
```

The turn slows only during the final 6 degrees, then applies zero target velocity through the PID controller for a short braking period. The motion controller is reset before and after movement transitions to avoid stale integral and derivative state.

## Why consecutive turns need special testing

A single turn can appear correct while a left-right or right-left sequence fails because:

- The robot enters the second turn with lateral offset.
- The wheel PID may retain velocity state.
- Side sensors may see different walls after the first turn.
- Arc-turn geometry can differ between left and right turns.
- Gyro drift and turn momentum accumulate.

Every turn test should therefore include both isolated and consecutive turns.
