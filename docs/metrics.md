# Metrics

Every result in this project (mock simulator, Isaac Lab, PX4 SITL, real flights) is scored
by one function, `eval.metrics.compute_metrics`, so a number means the same thing wherever
it came from. This page repeats the definitions in the code's docstrings. If the two ever
disagree, the code is what produced the numbers; fix whichever is wrong in its own PR.

## Inputs

- **True position** `p(t)`, ENU, metres. Simulator state, SITL ground truth
  (`vehicle_local_position_groundtruth`), motion capture, or outdoors an RTK GPS receiver's
  fixed solutions, logged and not fused (`docs/rtk-truth.md`). Never the flight controller's
  estimate: with a corrupted estimate, scoring against it hides the error we measure. The
  ulog reader refuses to fall back to the estimate unless asked (`--allow-estimate`).
- **Hold setpoint** `p_sp(t)`, ENU. A fixed hold point, or PX4's position setpoint held
  between samples. For a Gazebo hold it is the setpoint at the start of the scored hold, in
  the truth's frame ("Gazebo holds" below).
- **Wall**: a point on the plane and its unit normal `n`, pointing from the drone toward the
  surface (the structure-frame x axis in `docs/conventions.md`).
- **Gusts**: `(start, end)` times in seconds. A step or impulse has `start == end`.
- **Commands** (optional): body-rate command (rad/s, FLU) and normalised collective thrust,
  on their own time base.
- **Window** (optional): `(t0, t1)` to skip take-off and settling.

## Definitions

Position error `e(t) = |p(t) - p_sp(t)|` (3-D, metres).

| Key | Unit | Definition |
| --- | --- | --- |
| `rms_m` | m | Root mean square of `e` over the window |
| `p95_m` | m | 95th percentile of `e` over the window. **Headline: Gate 2 needs 30% lower than tuned PX4 at 8 m/s wind, 1 m from the wall, corrupted estimate** |
| `max_m` | m | Largest `e` in the window |
| `worst_toward_surface_m` | m | `max((p - p_sp) . n)`, floored at 0. How far the drone was pushed toward the wall past its setpoint. Moving away never counts. **Headline** |
| `min_clearance_m` | m | Smallest distance from the vehicle centre to the wall plane |
| `contacts` | count | Separate episodes of touching the wall: centre within `contact_radius_m` (default 0.25 m) of the plane, or the simulator's contact flag set. Each unbroken run of contact samples counts once |
| `recovery_s` | s, per gust | Time from the gust's **end** until `e` is within 10 cm and stays there for 1 s. 0 if already inside when the gust ends. `inf` if it never settles before the next gust starts or the window ends |
| `recovery_max_s`, `recovery_mean_s` | s | Max and mean of `recovery_s` (`inf` propagates on purpose) |
| `rate_roughness_rad_s2` | rad/s² | `sqrt(mean(|dω_cmd/dt|²))` over the body-rate command vector, time-weighted |
| `thrust_roughness_1_s` | 1/s | The same for the collective thrust command |
| `duration_s` | s | Length of the scored window |

Keys that need an input which was not given (no wall, no gusts, no commands) are NaN.

## Sampling

Position metrics are computed on a uniform 100 Hz grid: position linearly interpolated,
setpoint and contact flag zero-order held. Results therefore do not depend on log rate or
gaps (tested: a 30 Hz irregular log and a 250 Hz log agree within 3%). Roughness uses the
native command samples, because interpolation would smooth the steps it measures.

## Defaults

`GRID_DT_S = 0.01`, `RECOVERY_TOL_M = 0.10`, `RECOVERY_HOLD_S = 1.0`,
`CONTACT_RADIUS_M = 0.25` in `eval/metrics.py`. Changing a default changes every result, so
it needs a row in `docs/decisions.md`. Set `contact_radius_m` to the test airframe's
centre-to-prop-tip distance once the airframe is chosen.

## Usage

```python
from eval.metrics import Surface, Trace, compute_metrics
m = compute_metrics(Trace(t, pos, hold), Surface([1, 0, 0], [1, 0, 0]), gusts=[(5.0, 6.5)])
```

```
pip install -e .[ulog]
python -m eval.metrics flight.ulg --wall-point 0,1,0 --wall-normal 0,1,0 --gust 4,6 --window 5 60
```

The ulog reader (`eval/ulog.py`) is the PX4 boundary for logs: it converts NED to ENU and
FRD body rates to FLU, and takes upward thrust as `-thrust_body[2]`.

Gazebo holds (Decided 2026-11-10, `docs/decisions.md`; `eval.ulog.gazebo_reference`, used by
both runners of `eval.baselines.run_baseline`): the score is how far the drone was from where
it was asked to stay, so the setpoint is prepared in two steps before `compute_metrics` sees
it.

1. The height EKF2 read on the ground before lift-off, minus Gazebo's true height (the mean
   from 3 s to 0.5 s before the truth lifts 0.2 m), comes out of the setpoint. On barometer
   height that offset is 0.01 to 0.45 m; it is where the estimator's frame starts, there with
   the motors off, and not hold error. Whatever the estimate does after lift-off stays in.
2. The setpoint is the one in force at the start of the scored window, one fixed point.
   Stock PX4 moves its setpoint when EKF2 resets, and a drone that then sits on the moved
   setpoint has still left the place it was holding. Structure Hold's hold point is fixed
   already. A surface pass keeps its moving reference and only loses the offset.

The scored window of a stock flight runs from 2 s after the true height comes within 0.3 m of the hover height
until it leaves it to land (`ulog_checks.hover_window`). Since 2026-12-31 a landing that goes wrong and
bounces back up through that height no longer stretches it, and a drone that sinks or climbs away
before it is told to land no longer shortens it: beside a wall with water running down it
(`docs/camera-scenes.md`) stock PX4 sank 2 m in the minute and was scored on its first seconds only.

Each flight's metrics also carry `p95_logged_setpoint_m` (the p95 against the setpoint
exactly as logged, the number in every Gazebo table before 2026-11-10), `ground_offset_m`
and `setpoint_moved_m`. `python -m eval.baselines.run_baseline --rescore <batch.json>` scores
a flown batch again from its logs; `python -m eval.height_split <batch.json>` prints what
each step did. `min_clearance_m` and `contacts` use the truth alone and do not change.

Real flights: with no SITL ground truth the reader scores against `vehicle_mocap_odometry`
(mocap over MAVLink `ODOMETRY`, estimator type MOCAP, logged with `SDLOG_PROFILE` bit 7 at up
to ~33 Hz; never fused). Mocap is in its own frame, so give either `--hold` (the hold point
in the mocap frame) or `--align T0 T1`: the EKF estimate is fitted to mocap over that stretch
by a yaw and an offset (needs 0.5 m of horizontal motion, so use take-off and the move to the
hold point), which carries the setpoint into the mocap frame. The wall is then given in the
mocap frame too. The fit's yaw, offset and residual are printed with the metrics.

Outdoors the truth is RTK (`eval/rtk_truth.py`, through `eval/partner_session.py` with
`truth: rtk`; `docs/rtk-truth.md`). RTK comes and goes, so `compute_metrics` takes
`max_gap_s`: a moment between two truth samples further apart than that is left out of every
number instead of being drawn through (it counts neither as error nor as a contact, and never
as recovered), `scored_s` is the time that was scored, and a window with no truth at all is
refused. With no `max_gap_s` (simulator, SITL, mocap) nothing changes.

## Gazebo flights a busy machine spoiled

PX4 and Gazebo run against the clock, not in lockstep. With too many flights at once some IMU
samples never reach PX4, EKF2 misses real motion, and the hold looks loose for a reason no drone
has: on one hold the height estimate stepped 0.6 m in a second, and v24's mean p95 went from 0.18
to 0.29 m (2026-12-25, eight containers on four cores). The mean real-time factor of
those flights was 0.86 to 1.05, so it does not show this.

`run_baseline` therefore measures the share of the IMU's time PX4 never got (`imu_lost`,
`eval.ulog.imu_lost`, the first 30 s left out) and names every flight that lost more than 2 %.
Such a flight is void, for both controllers and whatever its result, and is flown again. Good
flights lose 0.1 to 1 %. For accuracy numbers keep well under 1 %: about three flights at once on
the four-core cloud container, and nothing beside them. A firmware build with one job at the lowest
priority the system has (`chrt -i 0`), beside four flights that lost 0.3 to 1 % without it, cost
them 2 to 9 % (2026-12-26).
