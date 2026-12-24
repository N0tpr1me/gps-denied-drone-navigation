# Height from a downward rangefinder on floors that climb

December 2026, mock and PX4's own EKF2 code; not Gazebo. The question: a downward
rangefinder took the barometer's pressure steps (doors, ventilation, trains) out of the
height over a level floor (`docs/environment-factors.md`, PR #185), but on routes whose
floor climbs it crashed 39 % of Route Follow episodes. Can one set-up hold height on both?

## The short answer

Yes, and it needs no new policy and no new module code: it is how EKF2 is set up.

- **The 39 % was the mock, not the rangefinder.** The mock's range model (PR #185) glued the
  height to the floor below. PX4's EKF2 does not: it rejects a range that disagrees with the
  vertical velocity, keeps a separate estimate of the floor's height (the terrain state) and
  resets that, not the height, when the floor moves. With EKF2's own logic in the mock,
  climbing routes on range height fly as well as on the barometer (table below).
- **The doors were mostly the mock too, for the benchmark's set-up.** The benchmark fuses the
  vision height as well (`EKF2_EV_CTRL` 7). In EKF2 that height aids through its own bias
  estimator and holds the height through a pressure step; the mock's fitted barometer model
  left it out, so every door went into the height. With it, doors cost little (table below).
- **The set-up to recommend with a downward rangefinder**: `EKF2_HGT_REF` 2 (range the
  height), `EKF2_RNG_CTRL` 2 (always) or 1 (conditional), and keep the vision height
  (`EKF2_EV_CTRL` 7). It holds level, climbing, doors, boxes and slopes at the nominal hold.
- **PX4's default is the one to warn about.** `EKF2_RNG_CTRL` defaults to 1 (conditional)
  with the barometer the reference: once a downward rangefinder is wired in, EKF2 makes it the
  height whenever the drone is slow and low, which a hold always is. The height then follows
  the floor: over a 10 deg slope it is out by the slope's whole rise (1.4 m in PX4's own
  EKF2), and a box under the drone lifts it. Set `EKF2_RNG_CTRL` explicitly.

## The set-ups

`envs/estimate/ekf.py` now carries PX4 v1.17's own height path (`fusion.range_ctrl`, module
docstring "The range with a terrain state"); the older models stay as they were for the
configs that use them. Codes used in the configs and tables:

| Code | `EKF2_HGT_REF` | `EKF2_RNG_CTRL` | Vision height (`EKF2_EV_CTRL`) | Mock config |
| --- | --- | --- | --- | --- |
| B | 0 barometer | none | not modelled | `height_source: baro` (the fitted model every policy trains on) |
| E0 | 0 barometer | 0 off | aids (7, the benchmark) | `range_ctrl: 0, ev_height: true` |
| B0 | 0 barometer | 0 off | no (5) | `range_ctrl: 0` |
| P1 | 0 barometer | 1 conditional (PX4's default) | aids (7) | `range_ctrl: 1, ev_height: true` |
| C1 | 2 range | 1 conditional | aids (7) | `height_source: range, range_ctrl: 1, ev_height: true` |
| R2 | 2 range | 2 always | aids (7) | `height_source: range, range_ctrl: 2, ev_height: true` |
| R2n | 2 range | 2 always | no (5) | `height_source: range, range_ctrl: 2` |
| L | 2 range | (older model) | not modelled | `height_source: range` (PR #185) |

What the new path models: the height, vertical velocity and floor height updated together
(Joseph form, as EKF2); the range fused into the height or into the floor by EKF2's flags;
conditional mode at or below `EKF2_RNG_A_VMAX` (1 m/s) and `EKF2_RNG_A_HMAX` (5 m) with a
stable innovation; the kinematic consistency check; the floor reset to the range after a
rejected start or 5 s of rejections; as the reference, the height reset to the range at the
start; the barometer's and the vision height's bias estimators with their gate, variance cap
and offset detector; the vision's vertical velocity. Floors: `envs/estimate/floor.py`
(`floor:` in a Structure Hold or Route Follow env config) tilts the ground under a hold by
`slope_deg` and puts things under the drone (`box_rate_hz`, `box_height_m`, `box_dwell_s`);
Route Follow's floors climb with the route already (`route.climb_deg`).

## Checked against PX4's EKF2

`sim2real/px4/ekf2_height/` flies PX4 v1.17.0's own EKF2, through its unit-test harness
(sensor simulator, no physics), and the mock's fusion on the same five scenarios under eight
set-ups: a 1 m pressure step (door), a 0.5 m box under the drone for 3 s, a 10 deg ramp at
0.9 and 0.3 m/s, and the faster ramp with the door; the drone at 2 m, the vision fix exact,
5 cm of white noise on the barometer and 5 mm on the range (the full table, worst / p95 /
end, is written to `runs/ekf2_height/table.md`); p95 of the height error in m, PX4's EKF2 / the mock:

| Set-up | door | box | ramp 0.9 m/s | ramp 0.3 m/s | ramp 0.9 m/s + door |
| --- | --- | --- | --- | --- | --- |
| B0 | 0.57 / 0.49 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | 0.57 / 0.49 |
| P1 without vision height | 0.10 / 0.08 | 0.24 / 0.25 | 1.41 / 1.51 | 1.33 / 1.39 | 1.34 / 1.45 |
| barometer, range into the terrain (RNG_CTRL 2, EV_CTRL 5) | 0.52 / 0.49 | 0.03 / 0.00 | 0.02 / 0.00 | 0.03 / 0.00 | 0.52 / 0.49 |
| C1 without vision height | 0.12 / 0.11 | 0.01 / 0.01 | 0.02 / 0.02 | 0.06 / 0.07 | 0.52 / 0.47 |
| R2n | 0.13 / 0.12 | 0.01 / 0.01 | 0.03 / 0.02 | 0.08 / 0.08 | 0.10 / 0.10 |
| E0 | 0.02 / 0.02 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | 0.02 / 0.02 |
| C1 | 0.00 / 0.00 | 0.01 / 0.01 | 0.02 / 0.02 | 0.09 / 0.07 | 0.02 / 0.02 |
| R2 | 0.00 / 0.00 | 0.01 / 0.01 | 0.04 / 0.02 | 0.11 / 0.06 | 0.04 / 0.02 |

Every pair agrees within about 0.1 m, most within 0.03 m, and every set-up's verdict is the same on both. Two things found on the way, both now in the mock: with
exact sensors EKF2's barometer bias estimator sees an innovation that never changes sign,
reads it as an offset and swallows a door at once (so the comparison is made with noise on);
and exactly at `EKF2_RNG_A_VMAX` the two filters split on rounding (so the fast ramp is
flown at 0.9 m/s).

    git -C <PX4_DIR> apply sim2real/px4/ekf2_height/fuzztest_off.patch   # where antlr.org is blocked
    PYTHON=<python with .[torch]> sim2real/px4/ekf2_height/run.sh <PX4_DIR> [build_dir]

## Structure Hold

`eval/configs/height_from_range.yaml`: the x500 as Gazebo flies it, 20 s holds 1 to 2 m from
the wall in gusts, the forward rangefinder on, the standard estimate corruption, 512 holds a
cell (two seeds); the passes are 25 s. Mean per-hold p95 error in m, v22 / v24 / the cascaded
PD yardstick on the same holds (mock, not Gazebo, not tuned PX4). Doors: a 0.2 to 1 m pressure
step about once per 20 s; box: a 0.3 to 1 m thing under the drone for 1 to 4 s, about once
per 10 s; slope: the ground under a 5 m pass along the wall tilted 5 to 15 deg.

| Set-up | level | doors | box under the drone | 5 m pass, level | 5 m pass over a 5-15 deg slope | the slope pass with doors |
| --- | --- | --- | --- | --- | --- | --- |
| B | 0.18 / 0.16 / 0.32 | 0.55 / 0.54 / 0.68 (0.8% v24 crashes) | - | 0.17 / 0.15 / 0.37 | - | 0.61 / 0.61 / 0.76 (1.4% v24 crashes) |
| E0 | 0.18 / 0.16 / 0.33 | 0.18 / 0.16 / 0.33 | - | 0.17 / 0.15 / 0.38 | - | 0.18 / 0.15 / 0.38 |
| B0 | 0.18 / 0.16 / 0.32 | 0.20 / 0.19 / 0.36 | - | - | - | - |
| L | - | 0.18 / 0.17 / 0.32 | 0.78 / 0.82 / 1.07 (5.7% v24 crashes) | - | 0.66 / 0.65 / 0.78 | 0.66 / 0.65 / 0.78 |
| P1 | 0.18 / 0.16 / 0.32 | 0.18 / 0.16 / 0.32 | 0.20 / 0.18 / 0.35 | - | 0.31 / 0.29 / 0.49 | 0.31 / 0.29 / 0.49 |
| C1 | 0.18 / 0.16 / 0.33 | 0.18 / 0.16 / 0.33 | 0.18 / 0.16 / 0.33 | - | 0.18 / 0.16 / 0.38 | 0.18 / 0.16 / 0.38 |
| R2 | 0.18 / 0.16 / 0.33 | 0.18 / 0.16 / 0.33 | 0.18 / 0.16 / 0.33 | - | 0.18 / 0.16 / 0.38 | 0.18 / 0.16 / 0.38 |
| R2n | 0.18 / 0.16 / 0.32 | 0.19 / 0.17 / 0.33 | 0.18 / 0.16 / 0.32 | - | 0.18 / 0.16 / 0.37 | 0.20 / 0.18 / 0.39 |

- **Every set-up with EKF2's own logic and the vision height holds at the nominal number**
  (0.18 / 0.16 / 0.32 m) everywhere, except PX4's default (P1) over a slope.
- **P1, PX4's default with a downward rangefinder, follows the floor.** Over a sloping pass
  v24 goes from 0.16 to 0.29 m (+86 %), a box costs 13 %. Nothing crashes here because the
  floor moves the height by at most a metre and the hold is 1 to 2 m off the ground, but the
  drone is no longer where the pilot thinks.
- **Without the vision height** a door costs 12 to 17 % on the barometer (B0) and 7 to 13 % on
  the range (R2n, the leak before the barometer's bias catches up). The fitted model every
  policy trains on (B) puts the whole door into the height: 0.54 m, +243 %. That model is
  right without doors (it was fitted to Gazebo hovers) and wrong about doors.
- **The older range model (L)** is what made range height look dangerous: 0.65 m over a
  slope, 5.7 % crashes with boxes.

Run folders `20261210-152703`, `-152705`, `-152708` (cut off by a machine restart; their
complete cells used) and `20261210-185112`, `-185114` (the rest).

### The doors in Gazebo (2026-12-24)

The same doors on PX4's own barometer path and its real EKF2: `sim2real/estimate_bridge/doors.py`
steps the height PX4 reads from the barometer by 0.2 to 1 m, up or down, 10 s into the hold and
every 20 s after it, over about a second. It moves `SENS_BARO_QNH`, the sea level pressure PX4
turns every reading into a height with, because Gazebo's barometer cannot be told to change.
`wall1m_wind_4ms`, benchmark settings (barometer height, vision height aiding), 8 seeds, cloud,
two flights at a time, scored like the benchmark:

| Controller | With doors, mean p95 (worst) | Without doors | Closest to the wall | Crashes |
| --- | --- | --- | --- | --- |
| Tuned PX4 | 0.328 m (0.739) | 0.33 m | 0.53 m | 0 of 8 |
| v24 | 0.179 m (0.352) | 0.18 m | 0.90 m | 0 of 8 |

During the holds the barometer's error moved by 0.6 to 2.3 m; EKF2's height error moved by
0.05 to 0.12 m on 6 of 8 seeds and 0.31 to 0.34 m on seeds 3 and 6, the same for both
controllers. **The doors do not reach the hold** as long as EKF2 fuses the vision height
(`EKF2_EV_CTRL` 7), as the mock's EKF2 path said. Not flown in Gazebo: doors without the vision
height, where the mock says they cost 12 to 17 %.

## Route Follow

`eval/configs/route_follow_height_from_range.yaml`: 128 routes a set, 30 s, rangefinders on
70 % of the beams; climbing routes rise and fall -10 to 10 deg a segment (the default).
Cross-track p95 in m and crash rate, v2 / the PD on the estimate (mock, against the PD
yardsticks; v2 is not released). With 128 routes a crash rate moves by about 3 points from
seed to seed.

| Set-up | level | level, doors | climbing | climbing, doors |
| --- | --- | --- | --- | --- |
| B | 0.20, 0 % / 0.32, 6 % | 0.46, 15 % / 0.58, 31 % | 0.20, 0 % / 0.34, 9 % | 0.48, 11 % / 0.56, 26 % |
| E0 | 0.23, 1 % / 0.33, 9 % | 0.21, 1 % / 0.35, 8 % | 0.22, 0 % / 0.35, 5 % | 0.23, 1 % / 0.36, 5 % |
| L | - | - | 0.66, 33 % / 0.84, 53 % | 0.66, 50 % / 0.81, 67 % |
| P1 | - | - | 0.26, 0 % / 0.41, 6 % | 0.26, 2 % / 0.42, 3 % |
| C1 | - | - | 0.22, 2 % / 0.33, 4 % | 0.19, 1 % / 0.30, 2 % |
| R2 | - | 0.20, 2 % / 0.33, 3 % | 0.23, 0 % / 0.33, 5 % | 0.21, 0 % / 0.35, 7 % |
| R2n | - | 0.21, 0 % / 0.31, 9 % | 0.22, 1 % / 0.36, 4 % | 0.25, 0 % / 0.35, 6 % |

The older model's 33 % on climbing routes (39 % in PR #185) is gone with EKF2's own logic:
range height (R2, C1) flies climbing routes like the barometer, with doors or without, and
the doors that took v2 to 11 to 15 % crashes on the fitted barometer model (B) cost almost
nothing once the vision height aids (E0). E0 is a little looser than B without doors (0.22
to 0.23 against 0.20 m): flying a route, the vision height's walk reaches the height, which
the fitted model leaves out. P1 is a little looser on climbing routes (0.26 m) for the same
reason as in the hold: slow segments let the range take the height. Route Follow flies
above 1 m/s much of the time, where conditional mode drops the range, which is why P1 and C1
do better here than in the hold.

Run folders `20261210-152709`, `20261210-154601` (cut off by the restart; finished sets
used) and `20261210-185116`, `-185118`.

## What to set

For a drone maker (written into `docs/partner-pack.md` step 2 and
`docs/integration-guide.md`; a Proposed row in `docs/decisions.md` for the safety manual):

| Drone | `EKF2_HGT_REF` | `EKF2_RNG_CTRL` | `EKF2_EV_CTRL` |
| --- | --- | --- | --- |
| No downward rangefinder | 0 (barometer) | 0 | 7 (position, height, velocity) |
| Downward rangefinder, pressure moves (tunnel, plant room, doors, ventilation) or the floor is uneven | 2 (range) | 2 (always) | 7 |
| Downward rangefinder, open air over level ground | 0 or 2 | 0 or 2, set on purpose | 7 |
| **Avoid**, with a downward rangefinder | 0 | 1 (PX4's default) | |

`EKF2_RNG_CTRL` 1 (conditional) with the range as the reference (C1) is as good as 2 in every
test here; 2 is simpler to reason about (the range is always the height while it has a
return; the barometer carries it when the range is lost). Keep `EKF2_RNG_A_HMAX` and
`EKF2_RNG_A_VMAX` at PX4's defaults. Nothing in the module changes: it reads EKF2's height
whatever EKF2 fuses.

## Not done

- Gazebo: none of this is flown. The x500 in our worlds has no downward rangefinder; the
  next step is `x500_lidar_down` on a sloped and a stepped floor, scored like the rest.
- The vision height in the mock is the fix with the standard corruption (noise, walk, jumps,
  dropouts). A VIO whose height drifts faster than that hands its drift to E0; the range
  set-ups do not care.
- Water, glass and grating under the beam (the range reads long or nothing) are not
  modelled downward; the safety manual keeps them outside the envelope.
- No policy was trained on any of it: every set-up that works holds at the nominal number
  with v22 and v24 as they are.

## Running it

    # the EKF2 check (above), then the scoring, mock, CPU:
    python -m training.launch --config eval/configs/height_from_range.yaml --smoke --device cpu
    python -m training.launch --config eval/configs/height_from_range.yaml --device cpu \
        --set "params.only=[quiet_E0,quiet_B0,quiet_P1,quiet_C1,quiet_R2,quiet_R2n,doors_B,doors_E0,doors_B0,doors_L,doors_P1]"
    python -m training.launch --config eval/configs/height_from_range.yaml --device cpu \
        --set "params.only=[doors_C1,doors_R2,doors_R2n,box_L,box_P1,box_C1,box_R2,box_R2n,pass_B,pass_E0,slope_L]"
    python -m training.launch --config eval/configs/height_from_range.yaml --device cpu \
        --set "params.only=[slope_P1,slope_C1,slope_R2,slope_R2n,slopedoors_B,slopedoors_E0,slopedoors_L,slopedoors_P1,slopedoors_C1,slopedoors_R2,slopedoors_R2n]"
    python -m eval.environment_factors collect runs/<a> runs/<b> runs/<c> --out runs/height.md
    python -m training.launch --config eval/configs/route_follow_height_from_range.yaml --device cpu \
        --set "params.only=[level_B,level_E0,leveldoors_B,leveldoors_E0,leveldoors_R2,leveldoors_R2n,climb_B,climb_E0,climb_L,climb_P1]"
    python -m training.launch --config eval/configs/route_follow_height_from_range.yaml --device cpu \
        --set "params.only=[climb_C1,climb_R2,climb_R2n,climbdoors_B,climbdoors_E0,climbdoors_L,climbdoors_P1,climbdoors_C1,climbdoors_R2,climbdoors_R2n]"

Each part is 35 to 50 minutes on one core; they run side by side.
