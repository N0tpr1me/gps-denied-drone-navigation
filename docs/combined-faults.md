# Faults during a pass, and two faults at once

Every field fault so far (`docs/field-faults.md`, `docs/fault-rates.md`) was flown one at a time
on a drone that was holding still. Two things a buyer will meet are missing from that: a fault
while the drone is moving along the wall, and trouble that comes in pairs. This page flies both in
Gazebo, v24 with its forward rangefinder against tuned PX4.

## What is flown

**Faults on a 5 m pass.** `wall1m_pass_wind_4ms` (`docs/surface-passes.md`: 1 m off a wall, 4 m/s
wind into it, 5 m along it at 0.5 m/s), with one fault while the hold point moves. The module flies
the pass itself; stock PX4 flies it in Offboard from a companion script (`pass_flight.py`).

| Profile | The fault |
| --- | --- |
| `field_pass_reset` | Halfway along, the camera tracking restarts its frame at the take-off point, which is then about 2.5 m back along the wall. On a hold the same reset is a few centimetres |
| `field_pass_silence` | Nothing arrives for 8 s from halfway along |
| `field_pass_freeze` | The position stops halfway along and keeps arriving for 5 s, while the hold point moves on |
| `field_pass_drift` | The estimate walks 0.6 m away from the wall during the pass, so the controller follows it toward the wall |
| `field_pass_degrade` | Dust, fog or low light for the whole pass: noisy tracking and a spoiled rangefinder |

**The stock side gets the careful script.** When EKF2 jumps its own position, PX4's own modes move
their setpoint with it; an Offboard script has to do that itself. `pass_flight.py --follow-resets`
does, so stock PX4 is not marked down for a script nobody careful would fly.

**Two at once on a 60 s hold**, 1 m off the wall:

| Pair | How it is flown |
| --- | --- |
| Dust and gusts | `field_degrade` on `wall1m_gusty_4ms`: five gusts of 3 to 5 m/s on the 4 m/s mean, over the 20 s of dust |
| A frozen camera and gusts | `field_freeze` on `wall1m_gusty_4ms` |
| Dust, and the tracking dies in it | `field_dust_silence`: 20 s of dust, and from 8 s into it nothing from the camera for 8 s. The module has to hand back to a hover that has only a dust-spoiled rangefinder left |
| Dust, and an RTK jump in it | `field_dust_gps_jump`: GPS on, 20 s of dust, and 8 s into it the RTK solution steps 1.5 m away from the wall and stays there. The rangefinder is the only thing that knows, and the dust spoils it |

Eight seeds each, for each controller: 80 flights on a pass and 64 on a hold.

```
python -m eval.baselines.run_baseline --runner hold --label pass_reset_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_wind_4ms \
    -- --profile field_pass_reset --rangefinder
python -m eval.baselines.run_baseline --label pass_reset_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_wind_4ms \
    -- --profile field_pass_reset --follow-resets
python -m eval.field_faults runs/<flights> --window-s 20      # 35 for the pairs
```

## Pass mark, written before the first flight

Scored by `eval/field_faults.py` on the true position after the fault (20 s on a pass, 35 s for a
pair). A touch is the drone's centre within 0.40 m of the wall, as everywhere.

1. v24 touches the wall in none of its 72 flights.
2. In no test does v24 touch the wall more often than tuned PX4.
3. On a pass v24 stays within 2 m of the line it was asked to fly (`SH_WD_POS_ERR`, the distance at
   which the module gives up a hold), and is still flying at the end of the window.
4. Handing back to the hover is a fair answer to a reset, a silence or a frozen position. Through
   the drift and the dust the pass has to be finished: at least 4.5 of the 5 m.

## Results

| Test | Controller | Touched the wall | Closest | Furthest off its line or point | Pass flown | Still flying | Trip |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Pass, VIO reset | v24, module as released | 0 of 8 | 0.93 m | 0.05 to 0.14 m | 2.3 to 2.8 m | 8 of 8 | `position_error` |
|  | **v24, fixed module** | 0 of 8 | 0.95 m | 0.06 to 0.30 m | 2.3 to 2.8 m | 8 of 8 | `position_error` |
|  | tuned PX4 | 0 of 8 | 1.09 m | 0.31 to 0.54 m | 4.8 to 5.1 m | 8 of 8 |  |
| Pass, camera silent 8 s | v24, module as released | 0 of 8 | 0.87 m | 0.11 to 0.87 m | 4.7 to 5.5 m | 8 of 8 | `estimate_invalid` |
|  | **v24, fixed module** | 0 of 8 | 0.91 m | 0.07 to 0.72 m | 3.6 to 5.5 m | 8 of 8 | `estimate_invalid` |
|  | tuned PX4 | **3 of 8** | 0.29 m | 1.16 to 4.48 m | 4.6 to 5.4 m | 8 of 8 |  |
| Pass, camera frozen 5 s | v24, module as released | 0 of 8 | 0.96 m | 35.68 to 55.80 m | 40.7 to 60.8 m | 8 of 8 | `estimate_frozen` |
|  | **v24, fixed module** | 0 of 8 | 0.94 m | 0.28 to 1.38 m | 5.2 to 6.1 m | 8 of 8 | `estimate_frozen` |
|  | tuned PX4 | 0 of 8 | 0.95 m | 21.76 to 24.09 m | 21.3 to 23.4 m | 8 of 8 |  |
| Pass, slow drift | v24, module as released | 0 of 8 | 0.92 m | 0.07 to 0.23 m | 4.9 to 5.1 m | 8 of 8 |  |
|  | **v24, fixed module** | 0 of 8 | 0.91 m | 0.08 to 0.21 m | 4.9 to 5.1 m | 8 of 8 |  |
|  | tuned PX4 | 0 of 8 | 0.78 m | 0.16 to 0.24 m | 4.9 to 5.1 m | 8 of 8 |  |
| Pass, 20 s of dust | v24, module as released | 0 of 8 | 0.74 m | 0.43 to 0.71 m | 4.9 to 5.2 m | 8 of 8 |  |
|  | **v24, fixed module** | 0 of 8 | 0.73 m | 0.35 to 0.83 m | 4.8 to 5.3 m | 8 of 8 |  |
|  | tuned PX4 | 0 of 8 | 0.71 m | 0.34 to 0.99 m | 4.6 to 5.2 m | 8 of 8 |  |
| Dust and gusts | v24, module as released | 0 of 8 | 0.78 m | 0.40 to 1.24 m |  | 8 of 8 |  |
|  | **v24, fixed module** | 0 of 8 | 0.55 m | 0.35 to 0.70 m |  | 8 of 8 |  |
|  | tuned PX4 | **3 of 8** | 0.35 m | 0.29 to 0.84 m |  | 8 of 8 |  |
| Camera frozen 5 s, gusts | v24, module as released | 0 of 8 | 0.66 m | 0.07 to 1.12 m |  | 8 of 8 | `estimate_frozen` |
|  | **v24, fixed module** | 0 of 8 | 0.77 m | 0.11 to 0.55 m |  | 8 of 8 | `estimate_frozen` |
|  | tuned PX4 | **4 of 8** | 0.12 m | 0.39 to 23.28 m |  | 7 of 8 |  |
| Dust, then camera silent | v24, module as released | **1 of 8** | 0.24 m | 0.94 to 7.34 m |  | 8 of 8 | `estimate_invalid` |
|  | **v24, fixed module** | 0 of 8 | 0.44 m | 0.71 to 3.62 m |  | 8 of 8 | `estimate_invalid` |
|  | tuned PX4 | **4 of 8** | 0.24 m | 0.37 to 23.59 m |  | 0 of 8 |  |
| Dust, RTK 1.5 m jump | **v24, fixed module** | 0 of 8 | 0.75 m | 0.15 to 0.78 m |  | 8 of 8 |  |
|  | tuned PX4 | **8 of 8** | past the wall | 2.73 to 77.11 m |  | 4 of 8 |  |

**v24 with the fixed module: no touch in 72 flights. Tuned PX4: 22.** It touched in 3 of 40 pass flights and 19
of 32 with two faults at once. The module as released touched once in 64 (`dust_gps_jump` was
first flown on the fixed one). "Furthest" is off the line on a pass and from the hold point otherwise, over the
20 or 35 s after the fault.

**"Dust, then camera silent" has been flown 24 more times since (2026-12-26), and not all went
well.** 2 of 8 fell into a gap of the rangefinder at the hand-over and went round the end of the
wall, corrected below; with that, 16 more: 2 light touches (0.39 m), from the wall guard moving
the hold point on two short dust returns. The guard now waits for a third (decided 2026-12-26), and
16 flights with that had no touch, closest 0.45 m (`docs/vio-render.md`, "The retreat in dust"). Both
touches were one seed: the dust's pattern belongs to the seed, so 8 seeds are 8 dust clouds.

Against the marks: 1 and 2 are met. 3 is met, at 1.38 m from the line at worst (a frozen camera), where the module as
released slid 36 to 56 m. 4 is met: 4.9 to 5.1 m of the pass through the drift and 4.8 to 5.3 m through the dust.

- **A reset during a pass ends it.** The estimate snaps back to the take-off point, about 2.5 m back along the
  wall, and the `position_error` trip hands back 2.3 to 2.8 m along. Tuned PX4 follows
  the snap and finishes. This is the one test where stock does more than v24, and both stay clear of the wall.
- **Dust and then no camera is the hardest.** The closest flight of all, 0.44 m, is in it, and the
  drone ends up to 3.6 m along the wall. Tuned PX4 ends all eight on the ground.
- **A jump of the RTK position in dust is caught by the rangefinder alone.** v24 stays within 0.78 m;
  tuned PX4 follows the jump into the wall every time.

How much this says: none in 72 rules out only rates above about 5 % over the nine tests together
(Wilson, 95 %), and above about 1 in 3 for any one of them.

Flights that lost more than 2 % of the IMU samples to a busy machine were flown again, ours and tuned PX4's alike and
whatever their result (`docs/metrics.md`).

### What the flights found: six mistakes

When the position estimate is gone and a wall is ahead, the module hands back to Structure Hover,
which keeps the distance to the wall on the rangefinder alone (`SH_HB_RANGE`). Nothing measures
the drone's place along the wall then. These tests showed it doing worse than it needs to.

**It did not stop.** On `field_pass_freeze` the camera's position freezes while the drone flies
along the wall at 0.5 m/s. The hand-back came a second later, as it should, and the distance to the
wall was kept (closest 0.96 m), but along the wall the drone was given only the lean it had learnt
against the wind, and nothing to stop the 0.5 to 0.8 m/s it was moving at. That lean was a
little wrong, because the drone had been flying a pass and not standing still, so it went faster and
faster: 35 to 56 m along the wall in 20 s. Two causes:

- *Nothing braked.* The IMU still says how the speed changes, and the last good speed is known, so
  for some seconds the speed along the wall is known too. The hover now brakes on it
  (`InertialVelocity`, `RangeHover::alongWall`: 1.5 m/s^2 at most). It is worth seconds, not
  minutes: the IMU's own error makes it drift slowly afterwards.
- *The camera was not trusted again.* The position came back after 5 s, and the runaway check
  (`SH_WD_VIO_DV`) compared the camera's speed before and after the freeze with what the IMU felt
  in between, took the jump for a camera running away and cut it out of EKF2 for the rest of the
  flight. A position that has stopped moving says nothing about speed, so those samples are now
  left out.

**It gave up on one reading.** On `field_dust_silence` the camera goes silent in a dust cloud, so
the range hover starts on a rangefinder the dust spoils. On one of the eight flights the newest
reading at that instant was a short return off the dust. The spike gate threw it out, as it should,
and the start then had no wall and gave the drone to PX4's Altitude mode, which does not know the
wall is there: 0.24 m from it. Once running, the same hover waits half a second for the next good
reading; now its start does too.

**It shook in dust, and believed the camera too early.** With those two fixed, the same test still
came within 0.40 m of the wall on 2 of 8 flights (0.29 and 0.36 m). Two causes, one after the
other:

- *The shaking.* The hover worked out how fast the wall was coming closer from the difference
  between two readings. Dust puts 5 cm of noise on each, loses two in ten and shortens one in ten,
  and the rangefinder sits 24 cm below the drone's centre in Gazebo (`docs/gazebo_check.md`), so
  every tilt moves the reading as well. The hover answered all of that and shook the drone at 0.3
  to 0.8 m/s. The speed now comes from the rangefinder and the IMU together: the IMU carries it from
  one reading to the next, each reading corrects it a little, and no single reading counts for more
  than 10 cm. Replayed on the 14 recorded flights, its error falls from 0.50 to 0.19 m/s.
- *The early hand-back.* The camera came back in the same dust, and one second later the hover gave
  the drone to PX4's position hold. EKF2's position was good again but its speed was not yet, after
  8 s of flying without a fix, and PX4 swung the drone a metre either way on it. The hover now goes
  on until EKF2's speed toward the wall has agreed with the rangefinder's, within 0.3 m/s, for two
  seconds.

**It flew blind toward the wall.** With all of that in, one flight of the same test still went into
the wall, and this time before any hand-back. The dust had left the drone's own speed estimate
about 0.3 m/s wrong when the camera went silent. EKF2 then flies on the IMU alone and calls its
position good for another 4.5 s, so v24 held a wrong speed at zero and carried the drone from
0.8 to 0.3 m from the wall, where it touched. The rangefinder read every step of that correctly;
the wall guard moved the hold point back, but the policy was following the wrong speed. The
watchdog now ends that: no position fix for a second, and the wall measured more than 10 cm inside
`SH_WALL_MIN` on three readings in a row, hands back at once to the hover that holds the distance
on the rangefinder (`BlindClose`, trip 11, `blind_close`). A shorter loss, a gust that takes the
drone a few centimetres inside, and short readings off dust do not trip it: played back over the
logs of 32 fault flights flown without it, it fires in one, the flight that hit the wall, 2.7 s
after the camera went silent.

**It refused the wall after a short reading.** Flying these fixes through the older faults found one
more. A camera that runs away in dust (`field_runaway`, `docs/field-faults.md` "Heavy dust") leaves
the hover on a dusty rangefinder for the rest of the flight, and in 3 of 8 flights it gave that up
within seconds, with the wall read correctly all the while; one of them coasted into the wall in
Altitude mode. A return a little short (0.57 m, the wall at 0.90) had passed the spike gate, the next
readings were lost, and the one after was "longer after a gap", which is how the hover knows a beam
that goes through glass, so it was not used. The hover knows the distance it keeps: a reading that
agrees with that within the gate is now the wall, whatever the last one was. A longer one still
is not. The same flights showed that the new brake along the wall must stay off once a camera has
run away; that is in `docs/field-faults.md`.

**It missed the wall when dust hid it at the hand-over (2026-12-26).** Found flying
`field_dust_silence` once more, on 2 of 8 flights, after 47 without it. Where a trip hands the
drone is decided once, at the trip, and "next to a measured wall" meant a good reading no older
than 0.2 s. Dust leaves gaps of up to 0.3 s, and on seeds 1 and 8 one falls within 0.3 s of the
trip: this time the last reading was 0.20 and 0.22 s old, the module saw no wall, and with the
position gone too it handed the drone to Altitude mode. The wind took it 14 and 22 m along the
wall and round its end. A good reading in the last 0.5 s now counts (`WallSeen` in `Handback.hpp`),
as long as the hover itself flies without one; if the rangefinder is really dead, the hover hands
on by itself after that. `sitl_test.py --range-gap-s 0.4` stops the readings on purpose at a trip:
the module before goes to Position mode, this one to Structure Hover, last reading 0.3 s old on
both. Flown again: `docs/vio-render.md`, "The runaway check corrected, flown again".

### What the fixes cost on a healthy flight

Nothing that these flights can see. The fixed module on the flights that had been scored before
(8 seeds each, no crash in any, the module of 2026-12-24 in the middle column):

| Flight | Before | Fixed module | Tuned PX4 |
| --- | --- | --- | --- |
| 60 s hold, calm, p95 | 0.181 m | 0.176 m | 0.33 m |
| 60 s hold, 4 m/s | 0.180 m | 0.187 m | 0.33 m |
| 60 s hold, 8 m/s | 0.186 m | 0.187 m | 0.33 m |
| 5 m pass, calm, error in the distance to the wall, p95 | 0.098 m | 0.096 m | not flown |
| 5 m pass, 4 m/s | 0.080 m | 0.074 m | 0.53 m |
| 5 m pass, 8 m/s | 0.071 m | 0.065 m | 0.35 m |
| Beam through glass part of the time, 4 m/s, p95 | 0.177 m | 0.194 m | not flown |
| 10-minute hold, 4 m/s, p95 | 0.47 m | **0.38 m** | 0.52 m |
