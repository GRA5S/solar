# Chassis

Defined in `solar/chassis.hpp`, in namespace `solar`.

## Data types

```cpp
struct Point {
    double x = 0.0;
    double y = 0.0;
};

struct Pose {
    Pose(double x, double y, double theta);
    Pose();
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0; // degrees
};
```

## Constructor and setup

```cpp
Chassis(
    Drivetrain drivetrain,
    Sensors& sensors,
    ControllerSettings& linear_controller,
    ControllerSettings& angular_controller
);
```

`drivetrain` is copied; `sensors` and the two controller settings are stored by
reference and must outlive the chassis. The linear controller is used by move motions
and the angular controller by turns (unless overridden per motion).

```cpp
void init();
```

Calibrates `sensors`, sets the pose to `(0, 0, 0)`, and starts the background
odometry task (~10 ms update rate) and motion queue task (~10 ms loop). Call once at
startup, with the robot stationary.

## Pose

```cpp
Pose get_pose() const;
void set_pose(Pose pose);
void set_pose(double x, double y, double theta);
void set_pose(double x, double y); // keeps the current heading
```

`get_pose()` returns the current estimated pose. `set_pose()` overwrites the
estimated pose without changing the sensor heading — useful for setting your
starting position on the field.

## Motion queue control

Every motion method below adds a motion to a FIFO queue. A background task runs them
one at a time, stopping the drivetrain after each one. Calling a motion while another
is running will queue it behind the current motion.

| Method | Description |
| --- | --- |
| `void waitUntilDone()` | Blocks until the current motion and all queued motions are finished. |
| `void waitUntil(double dist)` | Blocks while the current motion's reported progress is `<= dist`. For turns, progress is the absolute heading change in degrees; for moves, the accumulated distance travelled. |
| `void cancelMotion()` | Stops the currently running motion (the rest of the queue remains). |
| `void cancelAllMotions()` | Clears the queue and stops the currently running motion. |
| `bool isInMotion() const` | Returns `true` if a motion is running or any are queued. |

## Turn motions

All turn motions take a `timeout` in milliseconds (`<= 0` disables it) and an
optional [`TurnParams`](options.md#turnparams).

```cpp
void turn(std::variant<double, Point> target, int timeout, TurnParams params = {});
void turnToHeading(double theta, int timeout, TurnParams params = {});
void turnToPoint(double x, double y, int timeout, TurnParams params = {});
void swingToHeading(double theta, DriveSide lockedside, int timeout, TurnParams params = {});
void swingToPoint(double x, double y, DriveSide lockedside, int timeout, TurnParams params = {});
```

| Method | Description |
| --- | --- |
| `turn` | Turn in place to an absolute heading (degrees) or to face a `Point`. |
| `turnToHeading` | Shorthand for `turn` with a heading. |
| `turnToPoint` | Shorthand for `turn` with a point — turns to face `(x, y)` from the current pose. |
| `swingToHeading` | Turn to a heading with one side of the drivetrain held stationary (`LEFT` or `RIGHT`). |
| `swingToPoint` | Turn to face a point with one side held stationary. |

`params.direction` (`AUTO`, `CW`, or `CCW`) selects the turn direction; `AUTO`
takes the shortest path and the controller switches to shortest-angle error after the
first overshoot. `params.lockedSide` can also be set directly when calling `turn`.

```cpp
chassis.turnToHeading(90, 1000, {.maxSpeed = 100, .direction = AngularDirection::CW});
chassis.swingToPoint(24, 24, DriveSide::LEFT, 1000);
```

## Move motions

All move motions take a `timeout` in milliseconds (`<= 0` disables it) and an
optional [`MoveParams`](options.md#moveparams).

```cpp
void moveTo(std::variant<Point, Pose> target, int timeout, MoveParams params = {});
void moveToPoint(double x, double y, int timeout, MoveParams params = {});
void moveToPoint(Point point, int timeout, MoveParams params = {});
void moveToPose(double x, double y, double theta, int timeout, MoveParams params = {});
void moveToPose(Pose pose, int timeout, MoveParams params = {});
```

| Method | Description |
| --- | --- |
| `moveTo` | Move to a `Point` (or a `Pose`; see WIP note below). |
| `moveToPoint` | Move to `(x, y)` or a `Point`. By default the robot drives forward; set `params.forwards = false` to reverse in. |
| `moveToPose` | Intended to move to `(x, y, theta)` and finish at heading `theta`. **Not functional yet** — use `moveToPoint` plus a turn. |

`params.goal_offset` stops the robot short of the target along its approach direction
(useful when a mechanism extends in front of the drivetrain). Setting
`params.lateralController` switches steering to cross-track-error control instead of
heading PID; it cannot be combined with a `Pose` target.

```cpp
chassis.moveToPoint(24, 0, 2000, {.maxSpeed = 110, .minSpeed = 20, .goal_offset = 5});
chassis.moveToPoint(0, 0, 2000, {.forwards = false, .motionChaining = true});
```
