# Next Steps

## Priority 1: Make turns repeatable

1. Upload the current firmware with:
   - Full 90-degree command.
   - 6-degree slow phase.
   - Outer-wheel slow speed of 80.
2. Measure isolated left and right turns.
3. Measure left-right and right-left sequences.
4. Compare signed gyro angle changes, not only absolute final angle.
5. If one direction is consistently different, introduce separate left-turn and right-turn constants instead of changing the shared values.

The target is a repeatable physical turn close to 90 degrees with no wall contact.

## Priority 2: Validate the cell-center stop

Confirm that a full cell drive reaches the center of the next cell with:

```cpp
CELL_DISTANCE_MM = 195.0
```

Compare average encoder travel and physical position. If the robot stops early or late, calibrate `TICKS_PER_MM` and `CELL_DISTANCE_MM` separately rather than changing both at once.

## Priority 3: Tune the emergency barrier

Use a safe test fixture and slowly approach a wall while logging `LF` and `RF`. Determine:

- The reading at the desired stopping distance.
- The reading at the first physical-contact distance.
- The reading variation across different wall surfaces.

Set emergency thresholds below the contact region with enough margin. Test at the actual driving speed.

## Priority 4: Improve post-turn alignment

Once turn angle is stable:

1. Observe whether one-wall correction centers the robot without oscillation.
2. Tune `SIDE_KP` only if correction is too slow or too aggressive.
3. Consider a short post-turn alignment phase only if normal cell driving cannot recover the lateral offset.
4. Do not use side correction when no reliable wall is visible.

## Priority 5: Improve safety and reliability

- Add a timeout to `driveOneCell()` so an encoder or motor failure cannot run indefinitely.
- Stop the robot if gyro or encoder data becomes invalid.
- Reset PID state in every stop and disconnect path.
- Add explicit telemetry for turn start angle, target angle, turn end angle, and stop reason.
- Confirm that BLE disconnect always sets both target velocities to zero.

## Priority 6: Clean up the codebase

- Consolidate the duplicate motor abstractions under `lib/Motion/` and `lib/Hardware/`.
- Move Wi-Fi and OTA credentials to ignored local configuration or build-time environment variables.
- Rotate credentials that were previously exposed during development.
- Replace blocking movement loops with a non-blocking motion state machine after the current hardware behavior is stable.
- Add automated tests for wall-decision logic and turn-target calculations where practical.

## Suggested tuning order

Use this order to avoid confusing one problem with another:

1. Turn direction and sign.
2. Turn angle and braking.
3. Cell distance.
4. Front emergency barrier.
5. Gyro straight correction.
6. IR side correction.
7. Full maze behavior.

Only proceed to the next stage after the previous stage is repeatable in at least three consecutive tests.
