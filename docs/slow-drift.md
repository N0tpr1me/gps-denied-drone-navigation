# A camera that drifts off slowly: the gyro and accelerometer as the witness

2026-12-31, asked for by Zain ("then improve the software") after `docs/runaway-limit.md`: the check for a
camera (VIO) whose speed runs away misses a slow one at its limit of 0.8 m/s, and a stricter limit raised a
false alarm in dust and cost more than it won.

## Why the check of today cannot see a slow runaway

`RunawayFix` compares the change of the camera's speed with EKF2's own acceleration. EKF2 fuses that camera. To
agree with it, EKF2 turns its idea of level by the runaway's acceleration (0.3 m/s^2 is 1.7 degrees), and
from then on its acceleration has the runaway in it. So the witness is slowly talked round: the disagreement
stops growing at about 2.6 times the runaway's acceleration, 0.5 m/s for 0.2 m/s^2, which is what dust does as
well. A lower limit cannot tell the two apart, and a longer window does not help either.

The same thing spoils what comes after the alarm. EKF2's speed along the wall then has the wrong sign, so the
backup hover may not brake on it and the drone coasts 20 to 60 m along the wall.

## The change

`CleanInertial` (`sim2real/px4/structure_hold/CleanInertial.hpp`), beside the old check, which stays as it is at 0.8 m/s
(Zain's decision of 2026-12-31).

**The witness EKF2 cannot talk to.** The raw gyro and accelerometer run on in a frame of their own that nothing corrects.
Every quarter of a second the module notes how that frame lay in EKF2's north, east and down (averaged over 8 s, because
dust shakes EKF2's level). Seen from such a moment on, the change of speed is the sensors' alone.

**The question it asks** (`SH_WD_SLOW_DV`, 0.8 m/s, 0 = off): how steadily has the camera's speed run off from that over the
last 6 s? It is the slope of the difference, so that single noisy readings do little, given as m/s over the 6 s. A runaway
of 0.2 m/s^2 is 1.2 m/s there, where the old check saw 0.5. Two things are taken off first, because an EKF2 that has its
level or its gyro bias a little wrong also makes a slope, but not only now:

- half of the same slope over the 6 s before, seen from the same level;
- 0.7 of what the check read before in the same flight, on average (up to 6 s ago, over 20 s).

Two readings in a row past the limit and it is an alarm: trip `estimate_runaway`, the camera out of EKF2, Structure Hover
on the rangefinder, exactly as for the old check. It speaks only while one of the module's modes flies, and needs 19 s
of camera and IMU first, counted again from a camera restart, an EKF2 heading reset, more than 2 s without the
camera or a gap in the IMU.

**A brake after the alarm.** From any runaway alarm on, from either check, the same frame is held to the level EKF2 had 8 s
before. It then says how fast the drone really moves along the wall, and Structure Hover brakes on it: fully for 3 s, then
fading (a third left after 8 s), because a gyro bias of 0.03 deg/s grows to 1 m/s of error in 20 s. It also puts right
the lean PX4 flies: EKF2's level is 0.15 to 0.5 m/s^2 wrong after an alarm, and a brake or a wall hold flown in a wrong level pushes the
wrong way. That lasts 30 s and is gone after 60.

### What was tried on the way

The check was shaped on 44 Gazebo flights with every camera check switched off (`off_*`: runaways of 0.15 to 0.4 m/s^2 from 25 s after the
engage, dust, dust half as heavy again), and on the fast simulator. Readings without a runaway against the lowest peak of a runaway:

| | Dust | Dust half as heavy again | An EKF2 that started badly | Fast simulator, healthy to heavy dust, highest | 0.2 m/s^2, lowest of 8 |
| --- | --- | --- | --- | --- | --- |
| The change over 6 s, from EKF2's level at one moment (averaged over 3 s) | 0.57 | **1.42** | 1.10 | not run to the end | 1.17 |
| The slope over 6 s less half of the 6 s before | 0.34 | 0.53 | 1.02 | **1.04** | 1.08 |
| As it is now | 0.30 | 0.52 | 0.16 | 0.50 | 1.05 |

The first would have cried wolf in heavy dust. The second did so in the fast simulator, 0.2 to 0.8 times a flight hour at 0.9 m/s, on
the few flights whose gyro is wrong by more than 0.15 deg/s all the time (the simulator gives each flight a gyro bias of 0.05 deg/s, one sigma, that
EKF2 never finds). Both are why the check compares with its own past. The limit of 0.8 sits between 0.52 and 1.05.

## Pass marks, written before the first scored flight

Written after looking at 16 flights with the check switched off (seeds 1 to 4, four runaways and two kinds of dust), which is
where the 6 s come from; nothing had been flown with the new code. Seeds, profiles and scoring are those of
`docs/runaway-limit.md`.

1. **No false alarm in Gazebo** on flights without a runaway: healthy holds at 4 and 12 m/s of wind, a pass, a 10-minute hold,
   the field faults, the recorded camera errors in clear air and a dust cloud, the compass drift, dust, and dust half as heavy again.
2. **Few in the fast simulator**: none on healthy or stressed flights in at least 15 flight hours a set, fewer than one in 10
   flight hours in dust and in dust half as heavy again, with a gyro and an accelerometer as bad as a drone's.
3. **It catches what 0.8 misses**: 0.2 m/s^2 in dust on at least 7 of 8 seeds (today 0), 0.3 and 0.4 on 8 of 8 (today 3 and 8).
4. **It helps**: at 0.2, 0.3 and 0.4 m/s^2 the drone slides less than half as far along the wall as today (the median of the same
   eight seeds; today 38, 57 and 34 m) and touches the wall no more often.
5. **The random faults again** (seeds 1 to 16): no more touches than the released module, no alarm on a seed without a runaway.
6. **Nothing else moves**: a healthy hold as tight as today, the acceptance flight passes on PX4 v1.16.2, v1.17.0 and v1.18.0, and
   the fmu-v6x build fits.

## Results: the fast simulator

`eval/configs/vio_runaway_slow.yaml` (`177c987`, seed 7112): 1,024 holds of 60 s a set, v24 with its rangefinder, the module's check
written once more in Python and held to the C++ class by a test. Each flight's gyro is
wrong by 0.05 deg/s (one sigma, each axis) for good, which its EKF2 never finds, and its accelerometer by 0.1 m/s^2, which it does.

| No runaway, 17 flight hours a set | False alarms at 0.8 | Highest reading in 99 of 100 holds |
| --- | --- | --- |
| Healthy, 8 m/s of wind | 0 | 0.36 m/s |
| Healthy, 12 m/s | 0 | 0.36 m/s |
| Position jumps and dropouts five times as often | 0 | 0.40 m/s |
| Dust | 0 | 0.41 m/s |
| Dust half as heavy again | 0 | 0.47 m/s |

No false alarm in 85 flight hours, at 0.7 none either. (Zero in 17 hours means fewer than one in 5.7 hours with 95 % confidence, in 85 hours fewer than one in 28.)

| Runaway from 25 s on, 256 holds each | Old check (0.8) | **New check (0.8)** | Caught after, median (95 % within) | Moved by then |
| --- | --- | --- | --- | --- |
| 0.15 m/s^2 | 0 | **194** | 5.4 s (6.3 s) | 1.9 m |
| 0.2 m/s^2 | 0 | **223** | 4.3 s (5.3 s) | 1.5 m |
| 0.3 m/s^2 | 92 | **220** | 3.3 s (4.0 s) | 1.2 m |
| 0.4 m/s^2 | 246 | **222** | 2.9 s (3.3 s) | 1.1 m |

From 0.2 m/s^2 on, the new check misses about 33 holds in 256, however fast the runaway. That is the price of starting over: the simulator's
camera goes silent for up to 3 s now and then, and after more than 2 s of silence the check has nothing to say for 19 s. (By chance
that falls on 35 in 256.) The old check has no such pause, which is why both run.

## Results: Gazebo, slow runaways

The 1 m wall in 4 m/s of wind, scripted dust, 8 seeds each; the runaway starts 25 s after the engage and lasts 15 s, the slide is the
true distance along the wall 25 s after its start. All flown on 2026-12-31 on the same seeds; tuned PX4 at 0.3 m/s^2 slid 44 m the
day before (`docs/runaway-limit.md`). At 0.5 m/s^2 the released module slid 24 to 53 m that day (`docs/range-hover-dust.md`). IMU loss 1.03 % at most, no flight void.

| Runaway | | Caught while it lasts | Alarm after, median | Slid along the wall, median (range) | Touched | Closest |
| --- | --- | --- | --- | --- | --- | --- |
| 0.15 m/s^2 | **new module** | 8 of 8 | 6.4 s | 4.9 m (3.5 to 8.6) | 0 | 0.74 m |
| 0.2 m/s^2 | **new module** | 8 of 8 | 5.0 s | 4.7 m (3.1 to 6.8) | 0 | 0.58 m |
| 0.2 m/s^2 | released module | 0 of 8 |  | 37.8 m (36.8 to 38.6) | 0 | 0.66 m |
| 0.2 m/s^2 | tuned PX4 | has no such check |  | 28.8 m (26.1 to 29.6) | 2 | 0.22 m |
| 0.3 m/s^2 | **new module** | 8 of 8 | 3.7 s | 4.6 m (2.7 to 5.8) | 0 | 0.65 m |
| 0.3 m/s^2 | released module | 2 of 8 | 4.5 s | 57.3 m (30.1 to 59.4) | 0 | 0.70 m |
| 0.4 m/s^2 | **new module** | 8 of 8 | 3.1 s | 3.4 m (0.3 to 6.3) | 0 | 0.78 m |
| 0.4 m/s^2 | released module | 8 of 8 | 3.2 s | 30.5 m (17.4 to 43.9) | 0 | 0.67 m |
| 0.4 m/s^2 | tuned PX4 | has no such check |  | 60.9 m (54.1 to 61.9) | 2 | 0.26 m |
| 0.5 m/s^2 | **new module** | 8 of 8 | 2.5 s | 2.7 m (0.2 to 8.3) | 0 | 0.77 m |

- The old check spoke at 15 to 16 s on the flights it did not catch, when the runaway *stops*.
- The new check does not only come earlier. At 0.4 m/s^2 the released module's alarm comes as early, 3 s in, and the drone still slides 31 m, because nothing
  stops it. With the brake it is 3 m.
- 0.15 m/s^2 is caught too, which was not asked for. Slower ones were not flown.
- It does not stop dead: it goes on creeping at 0.1 to 0.4 m/s, 4 to 10 m by the end of the hold (33 s after the start).

## Results: Gazebo, false alarms

Flights in which nothing makes the camera's speed run away, with both checks on. The reading is the highest of any flight of the row during the
hold; the limit is 0.8 for both. An alarm of the new check anywhere in the flight, landing included, would count.

| Flights | | New check: alarms | Highest reading | Old check: alarms | Highest reading |
| --- | --- | --- | --- | --- | --- |
| Healthy, 4 m/s of wind | 10 | 0 | 0.12 m/s | 0 | 0.36 m/s |
| Healthy, 12 m/s | 8 | 0 | 0.14 m/s | 0 | 0.31 m/s |
| A 5 m pass, 8 m/s | 8 | 0 | 0.38 m/s | 0 | 0.64 m/s |
| 10-minute holds | 2 | 0 | 0.14 m/s | 0 | 0.29 m/s |
| again, seed 1 | 1 | 0 | 0.14 m/s | 0 | 0.16 m/s |
| The camera starts its map over | 8 | 0 | 0.08 m/s | 0 | 0.17 m/s |
| The camera restarts, 3 s without it | 8 | 0 | 0.07 m/s | 0 | 0.19 m/s |
| The camera walks off at 3 cm/s for 20 s | 8 | 0 | 0.08 m/s | 0 | 0.27 m/s |
| The camera silent for 8 s | 4 | 0 | 0.07 m/s | 0 | 0.10 m/s |
| The picture freezes for 5 s | 4 | 0 | 0.08 m/s | 0 | 0.20 m/s |
| again, seeds 1 and 2 | 2 | 0 | 0.06 m/s | 0 | 0.11 m/s |
| The compass drifts by 30 degrees | 8 | 0 | 0.53 m/s | 3 | 0.39 m/s |
| Recorded errors of a real VIO, clear air | 4 | 0 | 0.05 m/s | 0 | 0.25 m/s |
| The same, a dust cloud | 8 | 0 | 0.36 m/s | 0 | 0.27 m/s |
| The same, dust in the dark | 8 | 0 | 0.47 m/s | 0 | 1.20 m/s |
| 2 cm gone from a propeller tip, 8 m/s (`propbad`) | 2 | 0 | 0.52 m/s | 0 | 0.17 m/s |
| 1 cm gone, 8 m/s (`propchip`) | 2 | 0 | 0.32 m/s | 0 | 0.20 m/s |
| Dust as the manual allows | 8 | 0 | 0.32 m/s | 0 | 0.59 m/s |
| Dust half as heavy again | 8 | 0 | 0.46 m/s | 4 | 1.39 m/s |

- **The new check raised no false alarm** on 111 flights.
- **The old check did, in the heavier dust**: 4 of 8, where the new one read 0.2 to 0.5. That dust is half as heavy again as the
  safety manual allows, and the hold itself fails in it: 3 of 8 touched the wall, 2 of 8 with the released module, 4 of 8 with every camera check
  switched off. The released module, flown beside it, raised that alarm on 1 of 8. That is chance and not the new code, which steers nothing before an
  alarm: over all 16 flights of the released module the old check's reading was past 0.8 on 6, with the new one on 5 of 8. Letting the new
  check confirm the old one is the next thing to try.
- With a compass that drifts by 30 degrees the old check also spoke on 3 of 8 flights *after* the hold, while stock Position mode was circling on the wrong
  heading. It listens in every mode; the new one only while one of the module's modes flies.
- The highest reading of the new check outside a hold is 0.6 m/s on one slot, in the moment of touchdown (0.8 with the compass 30 degrees off). It takes two slots.
- A damaged propeller raises it most in a hold, 0.5 m/s: the raw sensors feel the shake.

## Results: Gazebo, the random faults again

`field_random_at_engage`, seeds 1 to 16: two or three random faults a flight (`docs/surprises.md`).

| | Released module, 2026-12-30 | **New module** | Tuned PX4, 2026-12-30 |
| --- | --- | --- | --- |
| Touched the wall | 1 of 16 | **0 of 16** | 6 of 16 |
| On the ground by the end of the hold | 0 | 0 | 6 |
| The four flights with a runaway (2, 3, 8, 11): slid | 18 to 111 m | **0.6 to 5.2 m** | |
| Alarm on a flight without a runaway | 0 | 0 | |

Seed 3 is where this work began: a runaway of 0.39 m/s^2 that reached 0.80 on the old check and no further, 0.26 m from the wall and tipped over. The new check speaks at
14.5 s, the drone slides 3.2 m and comes no nearer than 0.75 m.

## Results: nothing else moves

- **A healthy hold is as tight as before**: p95 0.18 m in 4 m/s over 8 seeds (0.18 m, `docs/baseline.md`), 0.19 m in 12 m/s, a 5 m pass 0.21 m,
  none nearer to the wall than 0.87 m. Before an alarm the new code steers nothing.
- **Ten-minute holds**: 0.44 to 0.74 m on seed 1 (two flights) and 0.34 m on seed 2, the released module the same evening 0.44 and 0.32 m. The one
  wider flight is EKF2's height, 0.80 m off on the simulated barometer's walk; sideways and toward the wall it is the same.
- **The recorded errors of a real VIO** (Basalt, `docs/vio-render.md`), 24 flights: no false alarm, clear air p95 0.03 to 0.08 m, the dust cloud nearest 0.67 m. The two
  that ran away in heavy dust at the engage are caught after 1.0 s by the old check and slide 2.0 and 4.0 m in a minute (2 to 17 m before).
  **One hit the wall**, dust in the dark, seed 8, next paragraph.
- **A drifting compass**: 8 of 8 held for the 60 s, as v22 did (`docs/heading-error.md`), but one came to 0.39 m, the reach of the props (0.40 m); tuned PX4 hit
  the wall on 4 of 8 there.
- **Builds**: the module builds on PX4 v1.16.2, v1.17.0 and v1.18.0 and passes the acceptance flight on each (`docs/px4-versions.md`). The fmu-v6x build is at 99.75 %
  of flash (1,961,104 bytes), about 5 KB spare, after three shell tools nobody needs in flight were left out of it.

**The flight that hit the wall is an old weakness, not a new one.** On seed 8 the recorded camera had run off on the floor before the flight and walks 5 m
in the hold, away from the wall. The pre-arm check would not let it arm (`SH_WD_GND_V`); the replay starts at the engage, so here nothing asks.
The wall guard moves the hold point back until its cap of 3 m is used up (16 s in, it tells the pilot to take over), and from then on only the range
input keeps the distance, swaying 0.3 m either way, until it reaches the wall 40 to 58 s in. Flown six times more: contact on 5 of 7 with
this module, on 4 of 6 with the module of 2026-12-30, which has none of today's changes. So the 0.60 m of the one flight on 2026-12-26 was luck. The camera's speed swings with the
drone's and does not run away: neither check speaks before the contact, the new one read 0.64 at most. What is missing is a rule for a guard at its cap with the wall inside
`SH_WALL_MIN`: hand over to Structure Hover on the rangefinder, which does not use the camera. That is a new trip, so a decision of its own; it is an open item in the safety manual (section 7). (Built the same night: `docs/guard-cap.md`.)

## The verdict against the marks

1. **No false alarm in Gazebo: met by the new check, missed by the old one**, in the heavier dust, as it was before this change.
2. **Few in the fast simulator: met**, none at all.
3. **It catches what 0.8 misses: met**, 8 of 8 at 0.2, 0.3 and 0.4 m/s^2.
4. **It helps: met**, 4.7 m for 37.8 m, 4.6 m for 57.3 m, 3.4 m for 30.5 m; no touch in either.
5. **The random faults: met**, 0 touches for 1, alarms only on the four flights with a runaway.
6. **Nothing else moves: met**, the hold as tight, the acceptance flight 23 of 23 on the three PX4 releases, the fmu-v6x build fits.

## Limits

- **It is not an anchor.** After an alarm nothing on board sees where the drone is along the wall. The brake has the gyro and the accelerometer, which
  are good for a few seconds; the slide is short, not zero, and the pilot has to take over.
- **It is silent for 19 s** after the camera's first fix, a restart, a gap of more than 2 s, a gap in the IMU or a heading reset. A slow runaway in that
  time is seen late or not at all; the old check still watches for a fast one.
- **A camera that walks off at a steady speed** has no change of speed to see. Toward the wall the rangefinder catches it; along the wall nothing does.
- **A real gyro was not flown.** The check takes a steady error out by itself. One that swings by more than about 0.1 deg/s within half a minute, from heat or from
  the shake of a damaged motor, could raise a false alarm. `vio_slow_dv` is in the log (`structure_hold_status`) for exactly that: look at it on the first
  flights of a new drone, and raise `SH_WD_SLOW_DV` or set it to 0 if it comes near the limit.
- One wall, 4 m/s of wind, scripted dust, PX4 v1.17.0; the sensors are Gazebo's.
- The AuterionOS app has neither runaway check (`docs/auterion-app.md`).

## The wind that takes the drone into the wall after a standard mode takes over

`docs/frozen-camera.md` left one thing over: 13 of 24 drones were in the wall 8 to 10 s after the switch to Position mode with
nobody on the sticks. Looked at again here, and **not changed**, because it is not the module that flies then:

- Position mode without a position becomes PX4's Altitude mode, which holds the drone level and lets the wind move it. In the
  tests a script asked for Position mode and then did nothing; the module never makes that switch itself while the
  rangefinder sees the wall (it stays in Structure Hover).
- A mode that the pilot picks has to be the pilot's. Taking the drone back out of it, or holding the switch up, would be worse than
  the wind, and there is no position to hold it with.

So it stays a rule for the pilot, in the safety manual since 1.20 (section 7): stay in Structure Hover until you are on the
sticks, then back off at once. What this change does for it is time: the hover now slides a few metres instead of 38, so there is more of it.
