# Tuning

Keep [`ControllerSettings`](api/options.md#controllersettings) objects separate for
linear and angular motion — they operate in different units (distance vs. degrees), so
their gains are not interchangeable.

## 1. Start with P

Set only `kp` on both controllers and leave other fields unset. Increase `kp` until
the robot reaches the target briskly without oscillating badly. Overshoot at this
stage is normal.

## 2. Add D

Add `kd` to damp the oscillation. The derivative term acts on the change in error
between 10 ms loop iterations, so it reacts to how quickly the error is shrinking
rather than to the error itself. Increase `kd` until the robot settles without
bouncing around the target. `ki` is usually unnecessary for these motions; if you
use it, set `integral_range` and `integral_max` and consider
`reset_integral_on_sign_flip`.

## 3. Set exit conditions

`small_error` + `small_error_timeout` and `large_error` + `large_error_timeout` are
two independent "stay this close for this long" checks. A motion finishes as soon as
either is met:

- `small_error` is a tight range (e.g. `0.5` units or `1°`) with a short timeout
  (~100 ms) for accurate stops.
- `large_error` is a looser range (e.g. `2` units or `5°`) with a longer timeout
  (~500 ms) so the robot gives up if it cannot quite settle.
- `earlyExitRange` on a per-motion `TurnParams` / `MoveParams` exits immediately on
  entering the range, which is useful before the next motion in a chain.

## 4. Shape the motion

- `maxSpeed` and `minSpeed` on `TurnParams` / `MoveParams` cap and floor the output
  for a single motion. `slew` in `ControllerSettings` limits how fast the output can
  change per loop.
- `forwards = false` on `moveToPoint` approaches a target in reverse, which is often
  more accurate than turning around.
- `goal_offset` stops short of a target along the approach line.
- `motionChaining = true` lets a motion exit early as the robot passes through the
  goal (moves) or starts overshooting (turns), so the next queued motion begins
  smoothly. Pair it with `earlyExitRange` and a sensible timeout.

## 5. Sanity checks

- Distances in `Point`, `Pose`, `goal_offset`, wheel diameters, and tracking wheel
  offsets must all use the same unit. A mismatch here looks like a tuning problem.
- Keep the robot still while `Chassis::init()` calibrates the sensors.
- If turns drift or the robot curves while driving, check motor reversal signs and
  tracking wheel offsets before changing gains.
