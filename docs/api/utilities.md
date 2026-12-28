# Utilities

## PID

Defined in `solar/auto/pid.hpp`, in namespace `solar`. Holds an internal reference to
a [`ControllerSettings`](options.md#controllersettings) object, which must outlive the
PID.

```cpp
PID(const ControllerSettings& settings);
double update(double error); // calculate and return the output
double getOutput();          // last computed output
double getI();               // last computed integral term (ki * accumulated error)
void clearSumError();        // zero the accumulated error only
void reset();                // zero the accumulated error and previous error
```

`update()` accumulates error (clamped by `integral_max` if set), clears it when
`integral_range` is exceeded or `reset_integral_on_sign_flip` triggers, and returns
`kp*error + ki*sum + kd*(error - previous_error)`. Unset gains contribute `0`.

## Math helpers

Free inline functions in `solar/util.hpp`, in namespace `solar`.

| Function | Description |
| --- | --- |
| `double average(const std::vector<double>& values)` | Mean of `values`, or `0.0` if empty. |
| `double degToRad(double deg)` | Degrees to radians. |
| `double radToDeg(double rad)` | Radians to degrees. |
| `int sign(double input)` / `int sign(int input)` | `-1`, `0`, or `1`. |
| `double normalizeAngle(double angle)` | Wrap an angle in degrees into `[-180, 180)`. |
| `double angleError(double target, double current, AngularDirection direction = AngularDirection::AUTO)` | Signed angular error. `AUTO` uses the shortest path; `CW` and `CCW` force a direction (0–360°). |
| `double slew(double target, double prev, double max_change)` | Limit the change from `prev` toward `target` to `max_change`. |
| `double floorMagnitude(double speed, double min)` | Clamp small nonzero speeds to at least `min` in magnitude, preserving sign. |
| `double getRadius(double x, double y, double x1, double y1, double angle)` | Radius of the turn arc through `(x1, y1)` starting from `(x, y)` at `angle` (degrees); returns `999` when the arc is straight. |
| `template <typename A, typename B> double distance(const A& p1, const B& p2)` | Euclidean distance between two objects with `.x` and `.y` (e.g. `Point`, `Pose`). |
| `template <typename A, typename B> double angleto(const A& p1, const B& p2)` | Heading in degrees from `p1` to `p2`, using the library's coordinate convention (`0` along `+y`, increasing clockwise). |
