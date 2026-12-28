# Solar

Solar is a C++ motion control library for **differential drive robots**. It provides
odometry, PID controllers, and autonomous motion routines (turns, swings, and point
moves), plus a few optional hardware helpers.

> **Work in progress:** the API is still changing, and some features are unfinished.
> See the [notes on unfinished features](#work-in-progress) below.

## Documentation

- [Getting Started](getting-started.md) — add the archive to a project, configure the
  hardware, and run your first autonomous routine
- [Chassis](api/chassis.md) — poses, the motion queue, turns, swings, and moves
- [Motion Options & Controllers](api/options.md) — `TurnParams`, `MoveParams`,
  `ControllerSettings`, `ExitCondition`, and enums
- [Hardware Helpers](api/hardware.md) — drivetrain, sensors, tracking wheels, lift
- [Utilities](api/utilities.md) — `PID` and the math helpers in `solar/util.hpp`
- [Tuning](tuning.md) — a short guide to tuning controllers and exit conditions

## Hardware backend

The control and odometry math in `solar/` is hardware agnostic. Certain types —
motor groups, the inertial sensor, rotation and distance sensors, brake modes, and
task/delay calls — currently come from the bundled hardware API. Those are the only
pieces tied to a specific platform, and they are intended to be swappable for your own
hardware API later. This documentation refers to them by generic names
(`MotorGroup`, `Imu`, `Rotation`, `Distance`), so you can alias or replace them.

## Conventions

| Item | Convention |
| --- | --- |
| Distances (`x`, `y`, wheel diameters, offsets) | Any single linear unit of your choice (e.g. inches or cm). Be consistent across the drivetrain and tracking wheels. |
| Angles (`theta`, heading, error) | Degrees. Heading `0` points along `+y` and increases clockwise. Errors are normalized to `[-180, 180)` by default. |
| Drive outputs (`move_raw`, `arcade`, speed limits) | Roughly `-127` to `127`. |
| Times and timeouts | Milliseconds. |
| Voltages (lift) | Millivolts, capped at `12000`. |

## Work in progress

- `moveToPose` (and the `Pose` overload of `moveTo`) does not yet drive to the target
  heading; use `moveToPoint` followed by a turn for now.
- Only independant dead wheels for tracking are supported at the moment. substituting them with embedded motor endcoders is planned but not yet implemented.
- Some speed/slew constants inside the motion routines are still hardcoded.
