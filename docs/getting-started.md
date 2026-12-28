# Getting Started

## Adding the archive to a project

1. Copy `Solar.a` into your project's prebuilt library directory (the same place other
   `.a` archives live, e.g. `firmware/Solar.a`) so the project links it automatically.
   It must be built for the same target as your project.
2. Copy the `include/solar/` folder into your project's `include/` folder, keeping the
   `auto/` and `hardware/` subfolders intact.
3. Include the headers for the parts you use:

| Header | Provides |
| --- | --- |
| `solar/chassis.hpp` | `Chassis`, `Point`, `Pose`; also pulls in `Drivetrain`, `Sensors`, `TrackingWheel`, `ControllerSettings`, `PID`, `TurnParams`, `MoveParams`, and the enums |
| `solar/hardware/lift.hpp` | `Lift` and `LiftSettings` |
| `solar/util.hpp` | Math helpers (`degToRad`, `normalizeAngle`, `slew`, `distance`, `angleto`, ...) |
| `solar/auto/exitconditions.hpp` | `ExitCondition`, for custom motions |

```cpp
#include "solar/chassis.hpp"
#include "solar/hardware/lift.hpp" // only if you use Lift
```

Solar currently expects hardware types from the bundled backend; see the
[hardware backend note](README.md#hardware-backend) for how to alias or replace them.

## The pieces

A working setup has four objects:

1. A `Drivetrain` — your left and right motor groups and wheel diameter.
2. `TrackingWheel`s and an `Imu`, wrapped in `Sensors` — this is what odometry reads.
3. `ControllerSettings` — PID gains and exit conditions for linear and angular motion.
4. A `Chassis` — ties everything together and runs motions.

Optionally, a `Lift` can be added for a PID-controlled mechanism.

All of these should be created **outside of any function** (near the top of your main
file) so they live for the whole program. `Chassis` holds references to `Sensors` and
the two `ControllerSettings`, so those three must outlive the chassis.

## Configuration

The hardware type names below (`MotorGroup`, `Imu`, `Rotation`) stand in for the
motor-group and sensor types provided by your hardware backend. Replace them with
whatever your backend uses.

```cpp
#include "solar/chassis.hpp"
#include "solar/hardware/lift.hpp"

// Motor groups: left and right sides of the differential drive.
// Reverse the sign of individual ports so that a positive output drives forward.
MotorGroup leftMotors({-1, 2, -3});
MotorGroup rightMotors({4, -5, 6});

// Heading sensor and tracking wheel encoders.
Imu imu(10);
Rotation verticalEncoder(11);   // tracks fore-aft (y) motion
Rotation horizontalEncoder(12); // tracks lateral (x) motion (optional)

// The current bundled backend takes a pointer to the encoder object.
solar::TrackingWheel verticalWheel(&verticalEncoder, 2.75, 0.0);
solar::TrackingWheel horizontalWheel(&horizontalEncoder, 2.0, 0.0);

solar::Drivetrain drivetrain(
    &leftMotors,
    &rightMotors,
    2.75 // wheel diameter (same unit as tracking wheel diameters)
);

solar::Sensors sensors(
    imu,
    verticalWheel,
    horizontalWheel // omit this argument to run with a single tracking wheel
);

solar::ControllerSettings linearSettings{
    .kp = 8,
    .kd = 58,
    .small_error = 0.5,
    .small_error_timeout = 100,
    .large_error = 2,
    .large_error_timeout = 500
};

solar::ControllerSettings angularSettings{
    .kp = 2,
    .kd = 13.875,
    .small_error = 1,
    .small_error_timeout = 100,
    .large_error = 5,
    .large_error_timeout = 500
};

solar::Chassis chassis(drivetrain, sensors, linearSettings, angularSettings);
```

### Coordinate system

- `x` and `y` are in the same linear unit as your wheel and tracking wheel diameters.
- Heading `0` points along `+y`, and positive heading turns clockwise (towards `+x`).
- `offset` on a `TrackingWheel` is the signed distance from the tracking wheel to the
  center of rotation, measured perpendicular to the wheel's direction of travel.

Keep the robot still while `init()` runs: it calibrates the IMU and resets the
tracking wheels.

## Initialization

Call `chassis.init()` once at startup. It calibrates the sensors, sets the starting
pose to `(0, 0, 0)`, and starts the background odometry and motion tasks.

```cpp
void initialize() {
    chassis.init();
}
```

Before switching to driver control, clear any motions that are still queued:

```cpp
void opcontrol() {
    chassis.cancelAllMotions();
    while (true) {
        // read driver inputs and call drivetrain.arcade(...)
    }
}
```

## Your first autonomous routine

Motions are **queued** — each call adds a motion that runs on a background task, one
at a time. Use `waitUntilDone()` when the next step must wait for the previous motion
to finish.

```cpp
void autonomous() {
    chassis.set_pose(0, 0, 0); // starting pose on the field

    chassis.moveToPoint(24, 0, 2000);      // drive to (24, 0), max 2 s
    chassis.waitUntilDone();

    chassis.turnToHeading(90, 1000);       // turn to face +x (90 degrees)
    chassis.waitUntilDone();

    chassis.moveToPoint(0, 0, 2000, {.forwards = false}); // reverse back to the start
    chassis.waitUntilDone();
}
```

To flow through a corner without stopping, enable `motionChaining` on the first
motion and skip the `waitUntilDone()` between them:

```cpp
chassis.moveToPoint(24, 0, 2000, {.motionChaining = true, .earlyExitRange = 2});
chassis.turnToPoint(24, 24, 1000, {.motionChaining = true, .earlyExitRange = 5});
chassis.moveToPoint(24, 24, 2000);
chassis.waitUntilDone();
```

See [Chassis](api/chassis.md) for every callable motion and
[Motion Options & Controllers](api/options.md) for all tuning parameters.
