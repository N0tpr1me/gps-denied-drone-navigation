# Surface passes: the hold point moves 5 m along the wall

The product's Decided row (`docs/decisions.md`, 2026-10-21) is "hold **and 5 m passes** 1 to
3 m from a structure". Until November 2026 the env only held a fixed point. This page is the
pass: the hold point slides along the wall (a girder, a deck underside, a rack face) at the
same standoff, so the camera sweeps a strip of the surface while the drone keeps its distance.
`docs/market-research.md` row 12 is the buyer case.

Status (2026-11-10): in the mock, with the PD yardstick and a Gate 1 style scorer; **in the
PX4 module** (`SH_PASS_LEN`, off by default; "In the module" below); and **in Gazebo against
tuned PX4 flying the same pass** ("In Gazebo" below). v22 as it is flies all of it and stays
the released policy. The server trained a pass policy, `pass_s0`: it passed its mock gate and
flew the same Gazebo passes a little tighter than v22 ("The pass-trained candidate" below);
it is a candidate, not released.

## What a pass is

Per episode, with probability `surface_pass.prob` (`envs/structure_hold/config.py`
`SurfacePass`, off by default), the hold point:

1. stays at the engage point for `start_s` (the settle after engage, 2 to 4 s by default);
2. moves `length_m` (5 m) along the wall, either way, or up it with `vertical_prob` (a pier
   or a column), on a trapezoidal speed profile: `accel_mps2` up to `speed_mps`, cruise,
   `accel_mps2` down to a stop;
3. for a raster (`legs` above 1), pauses `pause_s`, steps `row_step_m` across the pass (up
   for a horizontal pass, sideways for a vertical one), pauses, and flies the next leg back;
4. holds where it stopped for the rest of the episode.

Every segment lies in a plane parallel to the wall, so the standoff never changes. The path is
`envs/structure_hold/passes.py`; its own random generator means switching passes on changes
nothing else an episode draws (same engage point, wind, estimate, airframe).

A 5 m pass at 0.5 m/s takes 11 s after the settle, at 1 m/s 7 s
(`passes.pass_duration_s`). Inspection drones close to a structure fly slower than they could;
0.2 to 1 m/s spans what the training sees.

## What the policy reads, and why no new input

The position error input is to the moving hold point, and the velocity input is the
estimate's velocity **minus the hold point's** (`env.hold_vel`). On a plain hold that
difference is the velocity itself, so:

- every released policy reads exactly what it read before, and v22 flies passes as it is
  (scored below);
- a pass-trained policy starts from v22's weights (`init_actor_onnx`) with the same 21
  inputs, and its header drops into the module unchanged;
- the module needs a path generator and one subtraction, not a new input.

A separate "pass velocity" input was the alternative. It would tell the policy it is on a pass,
but it is a new input for every policy and for the module, and a relative velocity already
gives the controller the feedforward it needs (for the PD it is exactly velocity
feedforward, as PX4's position controller uses). If a pass-trained policy cannot keep up at the
start and stop of a pass, that is the evidence to add it.

Reward and termination follow the same point: the position terms are to the moving hold point,
and the speed penalty (and the toward-the-wall speed term) is on the speed relative to it, so
keeping up costs nothing. The critic's true velocity is relative too (`training/ppo_env.py`).
The heading term still faces the wall. Mid-episode re-engages (`reengage_rate_hz`) are for
plain holds only; a pass is flown from one engage.

## How a pass is scored

`eval/gate1.py` scores against the hold point at every step (it used to keep the engage point;
a pass makes the difference). Beside the 3-D p95 it reports:

- `standoff_p95_m`: the p95 of the error along the wall normal alone, the camera's distance
  to the surface, which is what an inspection cares about most;
- `pass_done_rate`: the share of pass episodes that lived past the end of their path.

`eval/configs/gate1_x500_ekf_pass.yaml` is the Gate 1 set for passes: the held-out seeds 9001
to 9003, the x500 through the EKF2-like fusion on barometer height, the standard estimate
corruption, both gusts inside the episode, the PD yardstick on the same episodes, Gate 1's
rules (headline cell 30 % under the PD, every cell significantly tighter, no significantly more
crashes, pooled crashes under 5 %). Seven cells, 256 episodes each per seed:

| Cell | Pass | Wind | Standoff |
| --- | --- | --- | --- |
| `p05_w0_d1` | 5 m along, 0.5 m/s | 0 m/s | 1 m |
| `p05_w4_d1` | 5 m along, 0.5 m/s | 4 m/s | 1 m |
| `p05_w8_d1` (headline) | 5 m along, 0.5 m/s | 8 m/s | 1 m |
| `p05_w8_d2` | 5 m along, 0.5 m/s | 8 m/s | 2 m |
| `p10_w4_d1` | 5 m along, 1 m/s | 4 m/s | 1 m |
| `up05_w4_d1` | 5 m up the wall, 0.5 m/s | 4 m/s | 1 m |
| `raster2_w4_d1` | 2 legs, 1 m row step, 0.5 m/s | 4 m/s | 1 m |

It judges v22 by default; with a candidate in `params.policies` (`{name: onnx}`), it judges
the candidate and reports v22 beside it.

## First result: v22 as it is, against the PD

Run `20261104-171727` (commit `720d0e9`, 21 min on the 4 cloud CPU cores, `experiments/LOG.md`):
v22, which never trained on a moving hold point, against the cascaded PD yardstick (mock, not
tuned PX4) on the same 768 held-out episodes per cell. **PASS, 7 of 7 cells.**

| Cell | v22 p95 (m) | PD p95 (m) | v22 vs PD | v22 standoff p95 (m) | PD standoff p95 (m) | Crash v22 / PD |
| --- | --- | --- | --- | --- | --- | --- |
| 0.5 m/s, calm, 1 m | 0.173 | 0.333 | -48 % | 0.114 | 0.184 | 0 / 4.7 % |
| 0.5 m/s, 4 m/s, 1 m | 0.174 | 0.348 | -50 % | 0.115 | 0.204 | 0 / 3.9 % |
| 0.5 m/s, 8 m/s, 1 m (headline) | 0.186 | 0.380 | -51 % | 0.122 | 0.241 | 0 / 3.5 % |
| 0.5 m/s, 8 m/s, 2 m | 0.207 | 0.458 | -55 % | 0.136 | 0.311 | 0 / 0 % |
| 1 m/s, 4 m/s, 1 m | 0.173 | 0.404 | -57 % | 0.115 | 0.204 | 0 / 3.9 % |
| 0.5 m/s up the wall, 4 m/s, 1 m | 0.164 | 0.311 | -47 % | 0.114 | 0.206 | 0 / 3.6 % |
| 2-leg raster, 4 m/s, 1 m | 0.174 | 0.393 | -56 % | 0.113 | 0.235 | 0 / 6.2 % |

Every interval is tight (the full table with 95 % intervals is the run's `report.md`).
Pooled: v22 0.18 m and no crash, the PD 0.38 m and 3.7 % crashes, every PD crash a wall
contact in a 1 m cell. v22 finished every pass, the PD 98 %.

What it says: the pass costs v22 almost nothing. On the plain-hold set with the same fusion
(`gate1_x500_ekf_baro_v22.yaml`, run `20261103-023211`) v22 held 0.19 m pooled against the PD's
0.34 m and 1.5 % crashes; on passes v22 is the same and the PD is looser and touches the wall
more than twice as often. The relative velocity input is enough for a hold policy to follow a
slow pass. These are different episode sets (25 s passes, 20 s holds), so read "the same", not
"better". The pass training on the server has to beat these v22 numbers, not just the PD.

## Training on the server

`training/configs/structure_hold_ppo_pass.yaml`: v22 continued (its ONNX, fresh critic warmed
up 200 iterations) on v22's recipe with 70 % of episodes passes (3 to 6 m, 0.2 to 1 m/s, a
quarter up the wall, up to three legs) and 30 % plain holds, so the hold is still trained on.
GPU-sized (4096 drones, 1200 iterations a part); its selection and end-of-run eval fly 0.5 m/s
passes against the PD. The smoke run passes on the cloud CPU (`--smoke`), and so does a resumed
part 2.

In `training/queues/surface_passes.yaml` (2 GPUs, every run under 1 h, nothing needs Zain's
yes):

| Job | What | Go/no-go |
| --- | --- | --- |
| `hold_pass`, `hold_pass_s1` | the config on seeds 0 and 1, one GPU each, chained twice (part 2 resumes part 1's `policy.pt`), about 45 min a part | the end-of-run eval beats the PD on passes |
| `hold_pass_gate` | `gate1_x500_ekf_pass.yaml` with both added as `pass_s0` (judged) and `pass_s1` | PASS against the PD, and a lower p95 than v22 in every cell (v22: 0.16 to 0.21 m) |

## In the module

`sim2real/px4/structure_hold/PassPath.hpp` is the path, plain C++ with no heap, stepped once
per control tick. Four parameters, clamped in `ParamLimits.hpp` and read at each engage:

| Parameter | Default | Range | What it does |
| --- | --- | --- | --- |
| `SH_PASS_LEN` | 0 m (no pass) | -10 to 10 m | How far the hold point moves. Positive to the right of the nose, negative to the left; up and down with `SH_PASS_DIR` 1 |
| `SH_PASS_DIR` | 0 | 0 or 1 | 0 along the wall, 1 up or down it |
| `SH_PASS_SPD` | 0.5 m/s | 0.1 to 1 m/s | Cruise speed; it speeds up and slows down at 0.5 m/s^2 |
| `SH_PASS_T0` | 3 s | 0 to 60 s | The still hold after the engage before the point moves |

With a length set, each engage flies one pass: still for `SH_PASS_T0`, the line at right
angles to the heading at engage (the engage heading is the wall normal, so that line is
parallel to the face), then a hold at the end. The policy reads its velocity relative to the
moving point (`PolicyController.hpp`, `hold_vel_ned`), the one subtraction the mock promised;
the watchdog's position error, the fallback rule and the status topic follow the moving
point too (`structure_hold_status.pass_state`, `pass_offset_ned`).

What the module does that the mock's path does not:

- **It waits for a lost estimate, not for a short dropout.** Once the position fix has been
  stale for 2 s the point brakes at 0.5 m/s^2 and waits, and goes on when the fix is fresh:
  a real drone should not chase a point that ran ahead while it could not see. Under 2 s the
  pass goes on, on EKF2's dead reckoning, as the mock's path does (it runs on a clock). With
  the brake-and-hover fallback on (`SH_FB_EN` 1) it waits from `SH_FB_T` instead, because
  the vehicle brakes then. The first version waited from 0.5 s always; "In Gazebo" below is
  why it does not.
- **The guards act on the moving point.** The wall guard moves it back off a face that steps
  toward the drone and the pass goes on at the new standoff. The keep-out looks ahead along
  the line: an obstacle within the keep-out of where the point would come to rest (the
  braking distance plus 0.1 m) ends the pass.
- **A pass that ends early brakes to a stop** and stays there for the rest of the hold: on
  that obstacle, when the wall guard has used up `SH_SHIFT_MAX`, or when a pass down comes
  within 1 m of the ground. The first version stopped the point dead; in SIH the drone then
  overshot 0.3 m into a 1 m keep-out, which is why it brakes and looks ahead now.
- **One line per engage.** No raster, no route. The pilot (or a companion computer setting
  the parameter and the mode) starts the next one. Structure Land and Structure Hover do not
  fly passes; a handback during a pass starts from where the point was.

The pilot sees `Structure Hold: pass 5.0 m at 0.5 m/s`, then `pass done`, or `pass stopped
after 2.4 m: keep-out` (`docs/pilot-status.md`, safety manual section 4). The interface is
in `docs/integration-guide.md` ("Surface pass"), the hazards are F48 to F53 of
`docs/safety-manual.md` (version 1.10, not signed). The Auterion app (`docs/auterion-app.md`)
flies the same headers but does not start a pass yet.

Tests:

- `sim2real/px4/tests/test_pass_path.cpp` (CI): the profile against the closed form, 5 m in
  11 s at 0.5 m/s, both signs, up and down, the wait on a stale fix, the braking stop
  (before the start, on the move, while waiting, close to the end), the parameter limits.
  `test_keep_out.cpp` has the look-ahead.
- PX4 SIH, `sitl_test.sh` with `SITL_EXTRA_ARGS` (2026-11-09, `experiments/LOG.md`):

| Flight | Options | Result |
| --- | --- | --- |
| 5 m along | `--pass-len 5` | started 3.1 s after the engage, done 11.0 s later, ended 4.97 m along, never more than 0.18 m behind the point |
| 3 m up | `--pass-len 3 --pass-up` | done, same checks |
| A 0.5 m step in the face half way | `--wall --pass-len 5 --pass-wall-step-m 0.5` | the wall guard moved the point back; settled 0.79 m from the stepped face, closest 0.57 m, the pass finished |
| A pole on the line at 3.5 m | `--keep-out --pass-len 5 --pass-pole-m 3.5` | stopped after 2.4 m, closest 0.92 m to the pole with a 1 m keep-out |

The usual sequence (`--wall --keep-out`, 37 checks) still passes with the pass code in and
off. Flash: with the pass alone `px4_fmu-v6x_structurehold` was at 99.44 % (1,955,032 B; it
was 99.27 %), and with the pre-arm VIO check that reached main beside it 99.55 %
(1,957,176 B of 1920 KB, about 9 KB spare). It fits, and the next feature or two of this
size will not without making room. After merging main the plain 5 m pass (28 checks) and
`--prearm` (29 checks) were flown again in SIH and pass.

## In Gazebo: against tuned PX4 flying the same pass

The yardstick is stock PX4 with the tuned set (`eval/baselines/px4_tuned_v2.params`) flying
the same moving point the way an integrator would without the module: **Offboard mode with
trajectory setpoints** (`sim2real/px4/pass_flight.py`: position, velocity and acceleration
of the same trapezoid at 50 Hz, the feedforward PX4's position controller is built to use).
That is a fair, strong baseline: it knows the path exactly and ahead of time.

Three scenarios (`sim2real/gazebo/scenarios/wall1m_pass_*.yaml`: calm, 4 m/s and 8 m/s with
two gusts, 1 m from the wall): 3 s still, the 5 m pass at 0.5 m/s (11 s), 16 s still at the
end, 30 s in all. To keep the two like for like:

- both controllers start their hold when PX4's clock reads 60 s (`pass.engage_at_s`), so
  both meet the same gusts at the same point of the pass (each seed puts its two gusts 6 to
  18 s into the hold: in the cruise or in the hold at the end);
- the same estimate profile (`vio_at_engage`: the scripted VIO jumps and dropouts start at
  the engage, which for stock PX4 is the switch to Offboard);
- both scored by `eval/metrics.py` on Gazebo's **true** position against the moving point
  (`eval/pass_score.py`), over the same 28 s (the 30 s less the first 2 s after the engage,
  as the hold benchmark trims); crash and wall contact judged on it;
- one flight at a time in a cloud container, real-time factor recorded per flight.

(Scoring note, 2026-11-10: these flights were scored before Gazebo scoring took the height
offset EKF2 has on the ground out of the reference, `docs/metrics.md`. A pass flown from
now on keeps its moving reference and loses that offset, so its 3-D p95 comes out lower
for both controllers; the standoff and along-pass columns are not affected.)

Beside the 3-D p95 the table has the error along the wall normal (the standoff, the camera's
distance to the surface) and along the pass (how far behind or ahead of the point).

### Result: v22 against tuned PX4, 8 seeds a pass

Flown 2026-11-09 and 10 in a cloud container, 48 flights, one at a time
(`experiments/LOG.md`). v22 is the released policy as it is, never trained on a moving point.

| Pass | Controller | 3-D p95 m, mean / worst | Standoff p95 m, mean / median / worst | Along the pass p95 m, mean / worst | Height p95 m, mean | Crashes |
| --- | --- | --- | --- | --- | --- | --- |
| 8 m/s | tuned PX4 | 0.35 / 0.81 | 0.18 / 0.08 / 0.77 | 0.14 / 0.20 | 0.23 | 0/8 |
| 8 m/s | v22 | 0.29 / 0.40 | 0.08 / 0.06 / 0.19 | 0.12 / 0.17 | 0.26 | 0/8 |
| 4 m/s | tuned PX4 | 0.32 / 0.79 | 0.16 / 0.07 / 0.76 | 0.14 / 0.21 | 0.21 | 0/8 |
| 4 m/s | v22 | 0.24 / 0.29 | 0.09 / 0.07 / 0.28 | 0.12 / 0.17 | 0.18 | 0/8 |
| Calm | tuned PX4 | 0.33 / 0.80 | 0.16 / 0.06 / 0.77 | 0.14 / 0.21 | 0.21 | 0/8 |
| Calm | v22 | 0.25 / 0.32 | 0.10 / 0.07 / 0.30 | 0.12 / 0.16 | 0.20 | 0/8 |

What it says, plainly:

- **Both fly the pass.** Every flight covered its 5 m; no crash, no wall contact, no
  failsafe during a pass. Neither came more than 0.14 m (tuned PX4) or 0.08 m (v22) closer to
  the wall than the point it was following.
- **With a healthy estimate the two are level.** Leaving seed 6 out, the standoff p95 is 0.08
  to 0.09 m for tuned PX4 and 0.09 to 0.10 m for v22, and along the pass 0.14 against
  0.12 m. Tuned PX4 is given the exact path with its velocity and acceleration ahead of time;
  v22 only sees a point that moves. The wind hardly matters to either at this speed.
- **v22's margin is the estimate fault, as on the hold.** Seed 6 has a 1.3 m VIO jump toward
  the wall 20 s in, during the hold at the end of the pass. Tuned PX4 followed it 1.07 to
  1.15 m away from the wall in all three passes (standoff p95 0.76 to 0.77 m); v22 moved 0.06
  to 0.15 m. That one seed is most of the difference in the means: 0.16 to 0.18 m against
  0.08 to 0.10 m standoff, and 16 to 25 % on the 3-D p95.
- **Dropouts are v22's weaker seed.** Seed 7 has two 1.5 s VIO dropouts in the cruise and a
  3 s one in the end hold. v22's standoff p95 there was 0.19 to 0.30 m (away from the wall),
  tuned PX4's 0.11 to 0.14 m.
- **The 3-D number is mostly height, and the height is the barometer's.** Both fly on
  barometer height (`eval/baselines/px4_tuned_v2.params`), whose offset from the true height
  is different in every flight (0.04 to 0.39 m p95 here, the same seed giving 0.10 m in one
  flight and 0.37 m in the next) and is there before the engage. Neither controller can see
  it, which is why the standoff and along-pass columns are the ones to read
  (`docs/baro-successor.md` is the work on it).

Per seed, standoff p95 (m):

| Pass, controller | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 8 m/s, tuned PX4 | 0.07 | 0.13 | 0.07 | 0.07 | 0.07 | 0.77 | 0.14 | 0.08 |
| 8 m/s, v22 | 0.07 | 0.12 | 0.07 | 0.04 | 0.06 | 0.05 | 0.19 | 0.06 |
| 4 m/s, tuned PX4 | 0.04 | 0.14 | 0.05 | 0.05 | 0.06 | 0.76 | 0.11 | 0.07 |
| 4 m/s, v22 | 0.08 | 0.12 | 0.04 | 0.04 | 0.06 | 0.10 | 0.28 | 0.04 |
| Calm, tuned PX4 | 0.04 | 0.15 | 0.05 | 0.05 | 0.06 | 0.77 | 0.11 | 0.07 |
| Calm, v22 | 0.08 | 0.12 | 0.05 | 0.05 | 0.07 | 0.08 | 0.30 | 0.04 |

Against the mock: there v22 held 0.17 to 0.19 m 3-D and 0.11 to 0.12 m standoff on these
passes and the PD 0.33 to 0.38 m. Gazebo's v22 standoff (0.08 to 0.10 m) is no worse than the
mock's; the 3-D number is larger by the barometer offset, which the pass set's fusion has at
a quarter of this size. The mock's 50 % margin was against the PD, which touched the wall;
tuned PX4 with the trajectory fed forward is a much better pilot than that PD on a pass.

Run quality: the real-time factor is sampled every 3 s in each flight, and the bridge log
prints the simulation time every 10 s of wall time. Every 10 s stretch of all 48 flights ran
at 0.99 or above. A few flights show a single lower sample (0.66 to 0.86), a stall of well
under a second, as in the earlier cloud batches (`docs/bridge-holds.md` "Run quality"). The
scored window is the 30 s less its first 2 s for tuned PX4 and a second longer for the
module, whose script takes that long to hand back.

### v24 on the same passes, and the wall itself (2026-12-24)

v24, the release for a drone with a forward rangefinder, flew the three passes on the same 8
seeds with the rangefinder on (`--rangefinder`), so this is also the first time the wall guard
was live on a Gazebo pass. 24 flights, no crash, no wall contact, closest 0.89 m.

**The line is not always parallel to the wall.** The module and `pass_flight.py` both draw the
pass square to the drone's heading at the engage, and take that heading for the wall's normal. In
these flights the heading was up to about 6 degrees off, so over 5 m the line left the wall by up
to 0.55 m (0.29 m on average over the 24 flights). A controller that follows the line changes its
distance to the wall by as much, and the standoff column, which is measured against the line,
calls that perfect. v24 reads the wall on its rangefinder and keeps its distance instead, and the
same column calls that an error. So `eval/pass_score.py` now also reports `wall_p95_m`: the true
distance to the wall against the one the pass started at.

| Pass | Controller | Distance to the wall, p95 m, mean / worst | Standoff against the line, p95 m, mean / worst | Along the pass p95 m, mean / worst | Closest to the wall m | Crashes |
| --- | --- | --- | --- | --- | --- | --- |
| Calm | v24 | 0.098 / 0.180 | 0.420 / 0.590 | 0.121 / 0.184 | 0.92 | 0 of 8 |
| 4 m/s | tuned PX4 | 0.532 / 1.170 | 0.161 / 0.755 | 0.136 / 0.202 | 0.95 | 0 of 8 |
| 4 m/s | v24 | **0.080** / 0.156 | 0.316 / 0.522 | 0.120 / 0.186 | 0.91 | 0 of 8 |
| 8 m/s | tuned PX4 | 0.351 / 0.897 | 0.171 / 0.762 | 0.141 / 0.196 | 0.67 | 0 of 8 |
| 8 m/s | v24 | **0.071** / 0.127 | 0.194 / 0.369 | 0.122 / 0.179 | 0.89 | 0 of 8 |

- **v24 keeps its distance to the wall about five times better than tuned PX4** (0.07 to 0.08 m
  against 0.35 to 0.53 m, -80 to -85 %), and it is slightly closer to its place along the wall.
  Tuned PX4 is stock Offboard on trajectory setpoints, on the same estimate and the same camera
  faults (`vio_at_engage` for both).
- **Most of tuned PX4's number is the tilted line, not poor flying.** Against the line itself it is
  the closer of the two (0.16 against 0.32 m at 4 m/s, 0.17 against 0.19 m at 8 m/s). Stock PX4 has
  no way to know that the wall is not parallel to its line; v24 measures it.
- Which way the line tilts is luck. Most of these tilted away from the wall. On the two 8 m/s seeds
  where it tilted toward it tuned PX4 came to 0.67 and 0.78 m, and a longer pass would go on
  closing. v24 was never closer than 0.89 m.
- Seed 6 is tuned PX4's worst flight in both winds (1.17 and 0.90 m, away from the wall): the camera
  jump during the pass. Without it its means are 0.44 and 0.27 m, so the finding does not rest on it.

- The wall guard stepped in on 3 of the 24 flights, by 0.01 m at most. It has nothing to do on
  a pass that starts at 1 m and holds.
- What a pilot should do: face the wall squarely before engaging a pass. What the module could do
  later: turn the line as the rangefinder shows the wall coming closer or going away. Not built.

### What the first batch changed in the module

The first module build braked the pass whenever the fix was older than 0.5 s. v22's first 8
seeds at 8 m/s were otherwise as above (3-D 0.28 m, standoff 0.08 m), but on seed 7 the two
1.5 s dropouts braked and restarted the point twice, about 2.5 s apart, and v22 surged: up to
0.6 m ahead of the point, 0.4 m past the end of the pass before it came back (along-pass p95
0.51 m; tuned PX4 0.16 m on the same seed). EKF2 dead-reckons a 1.5 s dropout well; it was
the stop and start that upset the policy. The same flight with the wait out of the way
(`SH_FB_T` 5) stayed within 0.08 m of the point through both dropouts (along p95 0.17 m).

So the pass now waits only once the fix has been stale 2 s (`PASS_BLIND_S`), or from
`SH_FB_T` when the brake-and-hover fallback is on, and the 8 m/s batch was flown again with
that build: seed 7 along the pass 0.17 m, the batch's worst. That is one design change found
on one seed and confirmed on the same eight, so treat 2 s as a first value. A pass through a
dropout longer than 2 s is not in these scenarios while the point moves.

### The pass-trained candidate (pass_s0) on the same passes

The server queue trained two pass policies from v22 (2026-11-09, `experiments/LOG.md`).
`pass_s0` passed its mock gate, 7 of 7 cells against the PD and tighter than v22 in every
cell (pooled p95 0.13 m; `training/policies/README.md`), so it flew the same three Gazebo
passes, same seeds, same module build with only the compiled-in policy swapped
(`structure_hold_pass_s0`, fallback off as v22), 24 flights on 2026-11-10. The roughness
column is `eval/metrics.py`'s rate command roughness over the scored hold:

| Pass | Controller | 3-D p95 m, mean / worst | Standoff p95 m, mean / median / worst | Along the pass p95 m, mean / worst | Height p95 m, mean | Rate command roughness rad/s^2, mean | Crashes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 8 m/s | v22 | 0.29 / 0.40 | 0.083 / 0.06 / 0.19 | 0.12 / 0.17 | 0.26 | 2.8 | 0/8 |
| 8 m/s | pass_s0 | 0.25 / 0.32 | 0.075 / 0.06 / 0.19 | 0.10 / 0.13 | 0.23 | 2.1 | 0/8 |
| 4 m/s | v22 | 0.24 / 0.29 | 0.094 / 0.07 / 0.28 | 0.12 / 0.17 | 0.18 | 3.0 | 0/8 |
| 4 m/s | pass_s0 | 0.25 / 0.37 | 0.066 / 0.05 / 0.19 | 0.10 / 0.13 | 0.23 | 2.3 | 0/8 |
| Calm | v22 | 0.25 / 0.32 | 0.099 / 0.07 / 0.30 | 0.12 / 0.16 | 0.20 | 3.0 | 0/8 |
| Calm | pass_s0 | 0.30 / 0.47 | 0.066 / 0.05 / 0.21 | 0.10 / 0.13 | 0.28 | 2.3 | 0/8 |

Per seed, standoff p95 (m):

| Pass, controller | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 8 m/s, pass_s0 | 0.06 | 0.09 | 0.05 | 0.04 | 0.04 | 0.07 | 0.19 | 0.06 |
| 4 m/s, pass_s0 | 0.05 | 0.09 | 0.03 | 0.03 | 0.04 | 0.05 | 0.19 | 0.05 |
| Calm, pass_s0 | 0.06 | 0.09 | 0.02 | 0.03 | 0.03 | 0.05 | 0.21 | 0.04 |

- **It is a little tighter where a controller can be.** Standoff p95 0.066 to 0.075 m against
  v22's 0.083 to 0.099 m (10 % tighter at 8 m/s, 30 and 33 % at 4 m/s and calm) and 0.10 against
  0.12 m along the pass; tighter than v22 on the standoff in 20 of the 24 paired flights and
  along the pass in 19. Against tuned PX4 that is 0.07 against 0.16 to 0.18 m standoff.
- **The dropout seed improved, not gone.** Seed 7: 0.19 to 0.21 m against v22's 0.19 to
  0.30 m (tuned PX4 0.11 to 0.14 m). The VIO jump (seed 6) it holds as v22 does, 0.05 to
  0.07 m.
- **The mock's watch item did not show.** The gate measured twice v22's rate command
  roughness (4 against 2 rad/s^2). In Gazebo pass_s0's commands were the smoother of the two
  in every batch (2.1 to 2.3 against 2.8 to 3.0 rad/s^2).
- **The 3-D number does not separate them**: it is the barometer offset of each flight
  (pass_s0's calm seed 3 drew 0.47 m of it), as above.
- No crash, no wall contact, never more than 0.08 m closer to the wall than the point; every
  10 s stretch of the 24 flights at 0.99 real time or above. Seed 6 has the same 1 s PX4
  failsafe in the landing after the hold as v22's flights.

What this does and does not decide: the gain is real but small (0.02 to 0.03 m of standoff
on 8 seeds), and in Gazebo pass_s0 has only flown passes. **v22 stays the compiled-in,
released policy.** On the release check (`eval/configs/gazebo_check_v28.yaml` with
`params.candidates.pass_s0`, run `20261110-035256`, `docs/gazebo_check.md` "The pass-trained
candidate") pass_s0 holds 22 % tighter than v22 in the mock (pooled p95 0.137 against
0.176 m) and passes 17 of the 18 rules, but fails `ring_not_higher`: its 1.2 to 2.2 Hz roll
ring is 14 % above v22's where the rule allows 5 % (0.0038 against 0.0034, both far under the
0.1 wobble threshold). As the rule is written that is "does not beat v22", so it does not go
on to the 60 s hold benchmark in Gazebo as a release candidate; whether a ring that small
should count is Zain's call (`docs/decisions.md` "Ideas parked"). The second seed (`pass_s1`,
nearly as tight in the mock at half the roughness) has not flown. Zain chose to fly pass_s0 on
the hold benchmark anyway (2026-11-10, a decision card): next section.

### The pass-trained candidate on the 60 s hold benchmark (2026-11-10)

The plain 60 s hold of `docs/baseline.md` (`wall1m_calm_0ms`, `wall1m_wind_4ms`,
`wall1m_wind_8ms`, seeds 1 to 8, `vio_at_engage`, no rangefinder, `px4_tuned_v2.params`),
flown in the cloud one flight at a time, every 10 s stretch at 0.98 real time or above.
pass_s0 flew on the image of the pass flights above (`structure-hold/px4-sitl:pass_s0`) and
v22 was flown again the same day on the same module build (`structure-hold/px4-sitl:v1.17.0`,
only the compiled-in policy differs), so the two are paired seed by seed. Scored like for
like (the Decided row of 2026-11-10: height offset out, fixed hold point; `run_baseline
--rescore`), tuned PX4 from `docs/baseline.md` "Scored like for like":

| Scenario | tuned PX4 | v22 (re-flown) | pass_s0 | pass_s0 vs v22 | tighter, paired | worst toward wall m, v22 → pass_s0 | roughness rad/s^2, v22 → pass_s0 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Calm | 0.327 | 0.198 | **0.180** | -9 % | 6 of 8 | 0.068 (0.225) → 0.064 (0.142) | 2.21 → 1.78 |
| 4 m/s | 0.325 | 0.196 | **0.182** | -7 % | 7 of 8 | 0.074 (0.234) → 0.065 (0.127) | 2.27 → 1.75 |
| 8 m/s | 0.329 | 0.208 | **0.177** | -15 % | 7 of 8 | 0.102 (0.253) → 0.081 (0.122) | 2.28 → 1.61 |

Mean p95 over 8 seeds in m (mean and, in brackets, worst for toward the wall). No crash and
no wall contact in 48 flights; closest to the wall 0.86 m for pass_s0, 0.75 m for v22. The
re-flown v22 matches its 2026-11-09 batch (0.198 / 0.195 / 0.195 m).

| p95 m, like for like | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Calm, v22 | 0.198 | 0.175 | 0.273 | 0.173 | 0.159 | 0.268 | 0.207 | 0.132 |
| Calm, pass_s0 | 0.100 | 0.136 | 0.219 | 0.136 | 0.163 | 0.384 | 0.198 | 0.104 |
| 4 m/s, v22 | 0.184 | 0.175 | 0.299 | 0.171 | 0.164 | 0.241 | 0.207 | 0.123 |
| 4 m/s, pass_s0 | 0.097 | 0.130 | 0.230 | 0.140 | 0.162 | 0.383 | 0.197 | 0.113 |
| 8 m/s, v22 | 0.160 | 0.173 | 0.286 | 0.167 | 0.170 | 0.360 | 0.213 | 0.134 |
| 8 m/s, pass_s0 | 0.099 | 0.133 | 0.224 | 0.142 | 0.158 | 0.364 | 0.193 | 0.104 |

- **Tighter on 20 of 24 paired flights, by 7 to 15 % on the mean.** Horizontally it is
  tighter on 23 of 24 (0.13 against 0.18 m), and its rate commands are smoother on every
  scenario, as on the passes.
- **The seed it loses is the VIO jump (seed 6), and it loses it in height.** When the jump
  arrives EKF2's height drops 0.2 to 0.25 m below the truth. pass_s0 stays on its estimate
  (its estimated height stays within 0.01 m of the hold point), so the drone sits that far
  above the true hold point for the rest of the hold; v22 on the same flights stays near the
  true height and drifts off its own estimate instead. Horizontally pass_s0 is the tighter on
  that seed too (0.15 against 0.24 to 0.26 m). Without seed 6 the margin is 19 to 20 %.
- Seed 3 is awkward for both after the hold, as on 2026-11-09 (the landing next to the wall):
  pass_s0 timed out waiting for the disarm on 2 of 3 flights, v22 had a PX4 failsafe in the
  landing on 2 of 3 and left the hold 1.7 s early at 8 m/s. The scored hold is not affected.
- As logged (the old scorer, height offset in), both read about 0.3 m (pass_s0 0.303 / 0.311 /
  0.277, v22 0.348 / 0.315 / 0.284): the offset of each flight swamps the difference.

What it decides: a 7 to 15 % margin on one training seed is inside seed luck (CLAUDE.md,
"Releasing a policy"; `docs/gazebo_check.md` "Seed repeatability"), and pass_s0 still fails
the release check's ring rule. So the recipe is being trained on two more seeds before any
release question. Done on 2026-11-26 (`docs/gazebo_check.md` "The same recipe on two more
seeds"): seeds 1 and 2 hold 23 and 21 % tighter than v22 in the release check, as seed 0 did,
and all three fail only the ring rule (6 to 21 % above v22's ring). The mock gain and the ring
are both the recipe's; whether the ring counts is Zain's call. Seeds 1 and 2 have not flown
in Gazebo. **v22 stays the compiled-in
policy** (and v24, decided 2026-11-10, for drones with a forward rangefinder); a release of a
pass-trained policy is Zain's call. Flights: `runs/20261110-093928`, `-122418` (pass_s0) and
`-131622`, `-125042` (v22), pooled and re-scored copies kept in
`/mnt/project-files/surface-passes/hold/`.

## Not done yet

- **Releasing a pass-trained policy.** pass_s0 flew the passes and the 60 s hold a little
  tighter than v22 (above, 7 to 15 % on the hold) but fails the release check's ring rule by
  a small margin. Its other two seeds fail the same rule, so the ring comes with the recipe.
  A release needs the check passed (or the rule changed by Zain) and Zain's yes. The same
  recipe on v24, the release for drones with a rangefinder, is ready to run on the server:
  `training/queues/surface_passes_v24.yaml` (three seeds, each checked against v24 by
  `eval/configs/gazebo_check_pass_v24.yaml`), not started.
- **Guards in Gazebo.** The 2026-11 pass flights had no rangefinder; v24's (2026-12-24) did,
  and its guard had nothing to stop. A pass that runs toward the wall, and the keep-out on a
  pass, are SIH only.
- **Faster, longer, up the wall.** Gazebo flew 5 m along at 0.5 m/s. 1 m/s, a pass up a pier
  and the raster are mock only.
- **A raster or a route in the module.** One line per engage; chaining lines is the
  integrator's for now.
- **Curved and stepped surfaces.** The wall is a flat plane; the module's wall guard follows
  a step (SIH), but a pass along a curved pier face is not modelled anywhere.
