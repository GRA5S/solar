# Motion Options & Controllers

Defined in `solar/auto/motion.hpp`, `solar/auto/pid.hpp`, and
`solar/auto/exitconditions.hpp`, in namespace `solar`.

## Enums

```cpp
enum DriveSide { LEFT, RIGHT };
enum AngularDirection { AUTO, CW, CCW };
```

- `DriveSide` selects which side of a differential drive is locked during a swing.
- `AngularDirection` selects turn direction: `AUTO` (shortest path), `CW`, or `CCW`.

## TurnParams

Passed to `turn`, `turnToHeading`, `turnToPoint`, `swingToHeading`, and `swingToPoint`.
Any field left unset uses the chassis/default value.

| Field | Type | Default | Description |
| --- | --- | --- | --- |
| `maxSpeed` | `std::optional<double>` | `127` | Cap on turn power (`0 < x <= 127`). |
| `minSpeed` | `std::optional<double>` | none | Minimum power floor (`0 < x <= 127`, must be `< maxSpeed`). |
| `earlyExitRange` | `std::optional<double>` | none | Finish immediately once `\|heading error\| <= range` (`> 0`). |
| `motionChaining` | `bool` | `false` | Exit as soon as the heading error changes sign, so the next motion can start without stopping. |
| `controller` | `std::optional<ControllerSettings>` | chassis angular controller | Override the angular PID and exit conditions for this motion. |
| `direction` | `AngularDirection` | `AUTO` | Requested turn direction. |
| `lockedSide` | `std::optional<DriveSide>` | none | Hold one side stationary (set automatically by the swing methods). |
| `leftMultiplier` | `double` | `1` | Scale the left-side output. |
| `rightMultiplier` | `double` | `1` | Scale the right-side output. |

## MoveParams

Passed to `moveTo`, `moveToPoint`, and `moveToPose`. Any field left unset uses the
chassis/default value.

| Field | Type | Default | Description |
| --- | --- | --- | --- |
| `maxSpeed` | `std::optional<double>` | `127` | Cap on linear and steering power (`0 < x <= 127`). |
| `minSpeed` | `std::optional<double>` | none | Minimum linear power floor (`0 < x <= 127`, must be `< maxSpeed`). |
| `earlyExitRange` | `std::optional<double>` | none | Finish immediately once distance to goal `<= range` (`> 0`). |
| `motionChaining` | `bool` | `false` | Exit once the robot passes the goal plane, for flowing into the next motion. |
| `linearController` | `std::optional<ControllerSettings>` | chassis linear controller | Override the forward PID and exit conditions. |
| `angularController` | `std::optional<ControllerSettings>` | chassis angular controller | Override the heading PID and exit conditions (used when `lateralController` is unset). |
| `forwards` | `bool` | `true` | Drive forward to the goal; `false` reverses in. |
| `lead` | `double` | `0.6` | Reserved for future use (not implemented yet). |
| `goal_offset` | `double` | `0.0` | Stop this distance short of the target along the approach direction. |
| `lateralController` | `std::optional<ControllerSettings>` | none | Use cross-track-error steering with this controller instead of heading PID. Cannot be used with a `Pose` target. |

Invalid combinations of `minSpeed`, `maxSpeed`, and `earlyExitRange` are checked with
`assert` when the motion is queued.

## ControllerSettings

Used by `Chassis` (linear and angular), `PID`, and `LiftSettings`. `PID` uses `kp`,
`ki`, `kd`, `integral_range`, `integral_max`, and `reset_integral_on_sign_flip`.
Motion routines additionally use the exit-condition and `slew` fields, constructing
an `ExitCondition` from each of `small_error` and `large_error` with their timeouts.

| Field | Type | Default | Description |
| --- | --- | --- | --- |
| `kp` | `std::optional<double>` | none | Proportional gain. |
| `ki` | `std::optional<double>` | none | Integral gain. |
| `kd` | `std::optional<double>` | none | Derivative gain (on change in error since the last update). |
| `integral_range` | `std::optional<double>` | none | Integral accumulates only while `\|error\| <= range`. |
| `integral_max` | `std::optional<double>` | none | Magnitude cap on the accumulated sum of error. |
| `reset_integral_on_sign_flip` | `bool` | `false` | Clear the accumulated error when the error changes sign. |
| `small_error` | `std::optional<double>` | none | Fine exit range. |
| `small_error_timeout` | `std::optional<double>` | none | Time in ms the error must stay within `small_error`. |
| `large_error` | `std::optional<double>` | none | Coarse exit range. |
| `large_error_timeout` | `std::optional<double>` | none | Time in ms the error must stay within `large_error`. |
| `slew` | `std::optional<double>` | none | Maximum change in output per 10 ms loop iteration. |

`small_error` / `large_error` and their timeouts form two independent exit conditions:
a motion ends as soon as **either** one is satisfied (or `earlyExitRange` / the
motion timeout is reached). A missing timeout is treated as `0` ms.

## ExitCondition

Defined in `solar/auto/exitconditions.hpp`. Tracks whether the error has stayed
within `range` for `timeout` milliseconds. Exported so you can build custom motions.

```cpp
ExitCondition(std::optional<double> range, std::optional<double> timeout);
bool update(double error); // feed the current error each loop; returns true once exited
bool getExit();            // whether the condition has been met
void reset();
```

If `range` is `std::nullopt`, `update()` never exits. Any sample where
`|error| >= range` resets the timer.
