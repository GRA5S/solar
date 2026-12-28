# Hardware Helpers

Hardware-facing classes live in `solar/hardware/`, in namespace `solar`. Motor groups,
the IMU, rotation encoders, and distance sensors come from the currently bundled
hardware backend; see the [hardware backend note](../README.md#hardware-backend).

## Drivetrain

Defined in `solar/hardware/drivetrain.hpp`.

```cpp
struct DrivetrainSettings {
    std::optional<double> maxSpeed = std::nullopt;
    std::optional<double> minSpeed = std::nullopt;
    std::optional<double> slew = std::nullopt;
};

Drivetrain(
    MotorGroup* left_ports,
    MotorGroup* right_ports,
    double wheel_diameter,
    DrivetrainSettings settings = {},
    std::optional<DriveCurve> throttle_curve = std::nullopt,
    std::optional<DriveCurve> steer_curve = std::nullopt
);
```

Pointers to the motor groups must remain valid for the life of the drivetrain.
`wheel_diameter` is stored for now; odometry uses the diameters configured on the
tracking wheels. `DrivetrainSettings` (`maxSpeed`, `minSpeed`, `slew`) applies to
`arcade()`; autonomous motions use `TurnParams`, `MoveParams`, and `ControllerSettings`
instead.

| Method | Description |
| --- | --- |
| `void move_raw(int left, int right) const` | Send outputs directly to the left and right motor groups (roughly `-127` to `127`). Used by the motion routines. |
| `void stop(std::optional<DriveSide> side = std::nullopt) const` | Brake both sides, or only `LEFT` / `RIGHT` when a side is given. |
| `void arcade(std::int32_t throttle, std::int32_t turn) const` | Driver-control helper: apply optional throttle and steer curves, then `maxSpeed`, `slew`, and `minSpeed` before calling `move_raw`. |
| `void set_brake_mode(brake_mode_t mode) const` | Set the brake mode on all motors in both groups. |
| `void setMaxSpeed(std::optional<double> maxSpeed)` | Update the `arcade` speed cap (`std::nullopt` disables it). |
| `void setMinSpeed(std::optional<double> minSpeed)` | Update the `arcade` minimum output floor. |
| `void setSlew(std::optional<double> slew)` | Update the `arcade` slew limit. |

### DriveCurve

Shapes a driver-control input before it reaches `arcade`.

```cpp
struct DriveCurve {
    double deadband = 0;
    double minOutput = 0;
    double curveGain = 1;

    double curve(double input) const;
};
```

Inputs within `±deadband` return `0`. Outside the deadband, `minOutput` sets the
smallest output magnitude, `curveGain` shapes the response curve, and the sign of the
input is preserved. Typical inputs are `-127` to `127`. Pass a `DriveCurve` as the
`throttle_curve` and/or `steer_curve` argument to `Drivetrain`.

## TrackingWheel

Defined in `solar/hardware/trackingwheel.hpp`.

```cpp
TrackingWheel(Rotation* encoder, double diameter, double offset);
```

`diameter` is the wheel diameter in your chosen distance unit and `offset` is the
signed distance from the wheel to the robot's center of rotation, perpendicular to
the wheel's rolling direction. The encoder pointer must stay valid.

| Method | Description |
| --- | --- |
| `void reset()` | Reset the encoder position and the cached last distance. |
| `double getOffset() const` | Return the configured offset. |
| `double getDistance() const` | Return accumulated linear travel from the encoder position, using `diameter`. |
| `double readDeltaDistance()` | Return travel since the previous call and update the cached value. Odometry calls this once per update, so avoid calling it from another task. |

## Sensors

Defined in `solar/hardware/sensors.hpp`.

```cpp
Sensors(
    Imu imu,
    TrackingWheel v_tracking_wheel,
    std::optional<TrackingWheel> h_tracking_wheel = std::nullopt,
    std::optional<Distance> distance_front = std::nullopt,
    std::optional<Distance> distance_left = std::nullopt,
    std::optional<Distance> distance_right = std::nullopt,
    std::optional<Distance> distance_back = std::nullopt
);
```

`v_tracking_wheel` is the vertical (fore-aft) wheel and is required;
`h_tracking_wheel` is optional but needed for accurate lateral tracking while
turning. The four distance sensors are optional and stored for use by your own
routines.

Public members: `imu`, `v_tracking_wheel`, `h_tracking_wheel`, `distance_front`,
`distance_left`, `distance_right`, `distance_back`.

```cpp
void calibrate();
```

Calibrates the IMU (retrying up to 5 times if it fails to get a finite heading) and
resets the tracking wheels. Called by `Chassis::init()`. Keep the robot stationary
while this runs.

## Lift

Defined in `solar/hardware/lift.hpp`. An optional PID-controlled mechanism driven by
a motor group and an encoder.

```cpp
struct LiftSettings {
    ControllerSettings controller;
    double tolerance = 2.0;
    int settle_time = 200;
    double min_output = 1500.0;
    int max_voltage = 12000;
    double min_position = -200.0;
    double max_position = 200.0;
};

Lift(MotorGroup* motors, LiftSettings settings, Rotation* encoder);
```

`controller` is the PID used to hold and move to the target; `tolerance` and
`settle_time` decide when the target is considered reached; `min_output` is the
smallest voltage magnitude applied while moving; `max_voltage` is the default cap;
and `min_position` / `max_position` clamp targets.

| Method | Description |
| --- | --- |
| `void init()` | Set the brake mode to hold, reverse the encoder, and start the background control task. |
| `void setTarget(double target, int max_voltage = -1)` | Move to `target` (clamped to `[min_position, max_position]`), resetting the PID. `max_voltage < 0` uses `LiftSettings::max_voltage`; otherwise it caps this move at the given voltage (max `12000` mV). |
| `void stop()` | Clear the target, reset the PID, and brake the motors. |
| `double getPosition() const` | Raw position from the encoder. |
| `std::optional<double> getTarget() const` | Current target, or `std::nullopt` if idle. |
| `bool atTarget() const` | `true` if no target is set or the position is within `tolerance`. |
| `bool waitUntilDone(int timeout = 0)` | Block until `atTarget()` is true; returns `false` if the timeout (ms) expires. `timeout <= 0` waits indefinitely. |

`setTarget` negates the supplied target internally and the background task brakes
once the position has stayed within `tolerance` for `settle_time` ms.
