# A stricter limit for a camera that runs away (`SH_WD_VIO_DV`)

2026-12-30, asked for by Zain. The question came out of the random flights (`docs/surprises.md`): the one
time v24 touched the wall, the camera's (VIO's) speed ran away along the wall at 0.39 m/s^2. The check
for that trips at 0.8 m/s of disagreement between the camera and the IMU over 3 s, and the disagreement
stopped at 0.80. Would a stricter limit catch it, and how many false alarms would it cost?

This is a test only. The default stays 0.8 m/s and the signed safety manual (1.18) is not touched. A new
default is Zain's decision, and a new version of the manual to sign.

**Decided 2026-12-31 (Zain, on a card): 0.8 stays, and the fault this test found in the backup hover is fixed**
(`docs/range-hover-dust.md`). What this page says about the hover is about the module before that fix.

## What counts, written before the first run

A **false alarm** is a trip on a flight where nothing makes the camera's speed run away. In simulation the
truth is known, so next to each one stands how much the camera's real speed error changed in the same
3 s: an alarm on a camera that really was that wrong is early, not false.

One flight is judged at every limit at once: the check only listens until it trips, so a log flown at
0.8 says what 0.6 would have done up to its first trip (`python -m eval.vio_runaway replay <ulog> 0.8 0.6`).
What happens after a trip has to be flown, with the limit set as a parameter.

A limit is worth offering to Zain if it meets all of these:

1. **No false alarm in Gazebo**: none on healthy holds (4 and 12 m/s of wind), on the field faults without a
   runaway, on the recorded camera errors in clear air and in a dust cloud, with GPS on, on a pass and
   on a 10-minute hold.
2. **Few in the fast simulator**: none on healthy or stressed flights in at least 15 flight hours a set, and
   fewer than one in 10 flight hours in dust.
3. **It catches what 0.8 misses**: a runaway of 0.3 m/s^2 in dust on at least 7 of 8 Gazebo seeds, and 0.4 on
   8 of 8.
4. **It helps**: flown at the limit, slow runaways touch the wall no more often than at 0.8, and slide less far along
   it (the median of the same eight seeds).
5. **The random faults again** (`field_random_*`, seeds 1 to 16): no more than the one touch v24 had, and no alarm on a
   seed that has no runaway.

Told beside them, because partners set the limit by it: the safety manual asks for a limit at least twice
the largest disagreement on healthy logs. The largest known so far is 0.36 m/s, so by that rule nothing under
0.72 is allowed on these flights either.

If no limit meets them, the answer is to leave 0.8 alone and say what would be needed instead.

## Fast simulator

`eval/configs/vio_runaway_limits.yaml` (`c34d00d`, seed 7111): 1,024 holds of 60 s a set, v24 with its
rangefinder, the same flights judged at every limit.

False alarms on flights without a runaway, in 17.1 flight hours a set:

| Flights | 0.8 (now) | 0.7 | 0.6 | 0.5 | 0.4 | 0.3 |
| --- | --- | --- | --- | --- | --- | --- |
| Healthy, 8 m/s of wind | 0 | 0 | 0 | 0 | 0 | 0 |
| Healthy, 12 m/s | 0 | 0 | 0 | 0 | 0 | 0 |
| Jumps and dropouts five times as often | 0 | 0 | 0 | 0 | 0 | 0 |
| Dust | 0 | 0 | 0 | 0 | 2 | 56 |

Two more seeds of dust, and dust half as heavy again (7.5 cm and 0.3 m/s of noise), 34 flight hours each (`6073a64`,
seeds 7112 and 7113, `--set params.sets=…`, in the run's config):

| Flights | 0.8 (now) | 0.7 | 0.6 | 0.5 | 0.4 | 0.3 |
| --- | --- | --- | --- | --- | --- | --- |
| Dust | 0 | 0 | 0 | 0 | 3 | 130 |
| Dust, half as heavy again | 0 | 0 | 0 | 19 | 372 | 2,009 |

So at 0.6 the fast simulator sees no false alarm in 85 hours of dust (under one in 28 hours, 95 %). Gazebo does see one, in the heavier
kind (below, random seed 1): there the camera also loses track for moments, and the drone was being thrown about at 2 m/s.

Runaways along the wall in dust, caught before the drone was 3 m off, and how long after the start (median):

| Runaway | 0.8 (now) | 0.7 | 0.6 | 0.5 | 0.4 | 0.3 |
| --- | --- | --- | --- | --- | --- | --- |
| 0.2 m/s^2 | 0 % | 0 % | 14 %, 3.5 s | 74 %, 3.3 s | 96 %, 2.7 s | 96 %, 1.9 s |
| 0.3 m/s^2 | 33 %, 3.5 s | 88 %, 3.3 s | 96 %, 2.7 s | 97 %, 2.3 s | 97 %, 1.9 s | 96 %, 1.4 s |
| 0.4 m/s^2 | 96 %, 2.8 s | 96 %, 2.5 s | 97 %, 2.2 s | 97 %, 1.7 s | 97 %, 1.4 s | 96 %, 1.1 s |
| 0.5 m/s^2 | 96 %, 2.2 s | 97 %, 1.9 s | 97 %, 1.7 s | 97 %, 1.4 s | 97 %, 1.3 s | 96 %, 1.1 s |

## Gazebo

x500 on PX4 v1.17.0, v24 with the forward rangefinder, 1 m from a wall, 4 m/s of wind, seeds 1 to 8 a row
(`c34d00d`, 224 flights; none lost more than 0.5 % of its IMU samples and the slowest ran at 0.95 of real time,
so none is void). The runaway starts 25 s after the engage and lasts 15 s, in the scripted dust of
`field_degrade`.

**How a flight flown at 0.8 is judged at the other limits.** PX4's log keeps about half of the camera's 50
messages a second, and in dust that moves the disagreement by up to 0.1 m/s. So the check was replayed on every
message the bridge sent (its own trace, put on PX4's clock by the messages the log did keep). In 46 of the 50
flights where the module itself tripped, the replay trips within 0.35 s of it, at the limit it flew with; in the
other four it stays 0.01 to 0.12 m/s under.

**False alarms on flights without a runaway** (the hold only; the last column is the highest limit that would
have tripped):

| Flights | 0.8 | 0.7 | 0.6 | 0.5 | 0.4 | 0.3 | Highest limit that trips |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Healthy, 4 and 12 m/s of wind (16) | 0 | 0 | 0 | 0 | 0 | 0 | 0.21 |
| 5 m pass, 8 m/s (8) | 0 | 0 | 0 | 0 | 0 | 0 | 0.22 |
| 10-minute holds (4) | 0 | 0 | 0 | 0 | 1 | 2 | 0.41 |
| VIO reset, restart, silence, freeze, drift (40) | 0 | 0 | 0 | 0 | 0 | 0 | 0.18 |
| GPS on; a 1.5 m GPS jump (16) | 0 | 0 | 0 | 0 | 0 | 0 | 0.28 |
| Recorded Basalt errors, clear air and dust cloud (16) | 0 | 0 | 0 | 0 | 0 | 0 | 0.26 |
| Dust (`field_degrade`) (8) | 0 | 0 | 0 | 0 | 2 | 6 | 0.42 |
| Compass drifting to 30 degrees (8) | 0 | 0 | 0 | 0 | 1 | 4 | 0.42 |
| Recorded Basalt errors, dust in the dark (8) | 0 | 0 | 1 | 1 | 1 | 1 | see below |

- *Dust in the dark* was known to be on the edge (0.78 m/s on one replay in `field-faults.md`), so it is not
  part of mark 1. The one flight is seed 8, where the camera's speed really was 0.76 m/s off, and whose camera
  already moved while the drone stood on the ground: the check before take-off (`SH_WD_GND_V`) keeps such a
  drone from arming. Flown at 0.6, seed 8 tripped only after the hold.
- *After the hold* a drone with a 30 degree compass error circles in PX4's own Position mode, and there the
  check trips at 0.8 already on 4 of 8; at 0.7 and 0.6 on the same four.
- *Touchdown* gives a single slot of up to 0.73 m/s, never two in a row over 0.5, so no landing trips at 0.6.

**Runaways caught while they last**, of 8 flights a row flown at 0.8:

| Runaway | 0.8 | 0.7 | 0.6 | 0.5 | 0.4 | 0.3 |
| --- | --- | --- | --- | --- | --- | --- |
| 0.2 m/s^2 | 0 | 1 | 2 | 5 | 7 | 8 |
| 0.3 m/s^2 | 3 | 5 | 8 | 8 | 8 | 8 |
| 0.4 m/s^2 | 8 | 8 | 8 | 8 | 8 | 8 |

A disagreement grows to about 2.6 times the runaway's acceleration and no further, because EKF2 goes along with
the camera (`field-faults.md`, "Its limits, plainly"). That is why 0.8 misses most of 0.3 m/s^2. A runaway of
0.2 stays hidden from 0.6 as well.

**Flown with each limit set**, scored on the true position over the 25 s from the runaway's start
(`eval/field_faults.py`):

| Runaway | Limit | Caught while it lasts | Slid along the wall, median (range) | Touched the wall | Closest |
| --- | --- | --- | --- | --- | --- |
| 0.2 m/s^2 | 0.8 | 0 of 8 | 37.9 m (37 to 41) | 0 | 0.55 m |
| | 0.6 | 3 of 8 | 37.5 m (15 to 40) | 0 | 0.65 m |
| 0.3 m/s^2 | 0.8 | 3 of 8 | 57.0 m (24 to 59) | 0 | 0.66 m |
| | 0.6 | 7 of 8 | 23.4 m (10 to 56) | 0 | 0.58 m |
| | 0.5 | 8 of 8 | 18.2 m (9 to 25) | **1** (seed 7) | 0.22 m |
| | tuned PX4 | has no such check | 44.3 m (44 to 46) | 0 | 0.48 m |
| 0.4 m/s^2 | 0.8 | 8 of 8 | 33.5 m (19 to 43) | 0 | 0.59 m |
| | 0.6 | 8 of 8 | 21.4 m (4 to 37) | **1** (seed 7) | 0.24 m |
| 0.5 m/s^2 | 0.6 | 8 of 8 | 19.8 m (9 to 42) | **1** (seed 7) | 0.22 m |

**The random faults again** (`field_random_at_engage`, `docs/surprises.md`, seeds 1 to 16), flown at 0.6 and set
beside the flights at 0.8 of 2026-12-30:

| | Touched the wall | Slid more than 5 m | On the ground |
| --- | --- | --- | --- |
| 0.8 | 1 of 16 (seed 3) | 4 of 16 (2, 3, 8, 11) | 0 |
| 0.6 | 1 of 16 (seed 1) | 5 of 16 (1, 2, 3, 8, 11) | 0 |

- *Seed 3 is what the question was about*, and 0.6 fixes it: the runaway of 0.39 m/s^2 is caught, and the drone
  keeps 0.84 m from the wall. It still slides 30 m along it.
- *Seed 1 is a false alarm.* It has no runaway: two slow drifts and a dust cloud half as heavy again as the
  scripted one (0.3 m/s of noise on the camera's speed). The drone touched the wall in that cloud 2 s before the
  alarm, so the limit is not why. But the alarm then took the camera away for good, and a drone that had just
  gone over to Structure Hover slid 76 m along the wall. The disagreement was 0.74 m/s: **0.7 would have raised
  it too, 0.8 not**.
- Seed 5, three dust clouds at once and no runaway, came to 0.57.

## What an alarm costs

An alarm throws the camera's position away until the camera restarts or the drone is disarmed. That is right
when the camera runs away. When it does not, a hold good to 0.2 m becomes a drone that keeps its
distance to the wall on the rangefinder and drifts along it with nothing to stop it.

Flown on purpose: the scripted dust with the limit at 0.3 raised a false alarm on 5 of 8 seeds. None touched the
wall (closest 0.72 m), and they slid 3, 5, 10, 18 and 23 m along it in the 22 to 28 s to the end of the hold,
the last at 1.8 m/s and still gaining. The false alarm on random seed 1 slid 76 m. At 0.8 the same eight dust
clouds moved the drone 0.6 m at most.

**It can also swing into the wall.** All three touches in the table of limits above are seed 7, whose dust has a
burst of short returns at 27.1 s after the engage: four of six readings in a third of a second at 0.18 to 0.63
m, with the wall at 1 m. The alarm came at 27.0 and 27.2 s. Structure Hover on the rangefinder alone believed
the short distances, then took the true ones for a wall moving away fast, accelerated after it at 2 m/s^2 and
was 0.2 m from the wall a second later. The same seed was fine when the alarm came at 28.0 s or later, after the
burst. So a stricter limit did not cause this by being strict; it moved the alarm into the burst. Any alarm in
dust can meet one.

How often: the module's own range hover (`RangeHover.hpp`, spike gate and surface memory included) on the unit
test's point mass comes closer than 0.40 m on seed 7's readings as well. Over 377,000 alarm moments in random
dust of the scripted strength it does so **about once in 600 alarms**, and **about once in 60** in dust half as
heavy again. The drone in Gazebo came closer than the point mass did, so these are on the low side.

## Against the marks

| Mark | 0.7 | 0.6 | 0.5 | 0.4 |
| --- | --- | --- | --- | --- |
| 1. No false alarm in Gazebo | met | met | met | missed (dust 2 of 8, a 10-minute hold) |
| 2. Few in the fast simulator | met | met | met | on the line (5 in 51 h of dust) |
| 3. Catches 0.3 on 7 of 8 and 0.4 on 8 of 8 | missed (5 of 8) | met (7 and 8) | met (8 and 8) | met |
| 4. No more touches, less sliding | not flown | **missed**: slides 23 m for 57, but 1 touch in 24 flights at 0.2 to 0.4 m/s^2 where 0.8 had 0 | **missed**: 18 m for 57, 1 touch in 8 | not flown |
| 5. Random faults: at most one touch, no alarm without a runaway | missed: seed 1 reaches 0.74 | **missed**: one touch, but a false alarm on seed 1 | missed, seeds 1 and 5 | missed |

No limit meets all five, so by the rule written before the first run **0.8 stays**. The touch in mark 4 is one
burst of dust and bad luck; the false alarm in mark 5 is one flight in 16, in heavy dust.

The safety manual's own rule says the same: keep the limit at least twice the largest disagreement on healthy
logs. The largest during a hold here is 0.36 m/s, on a 10-minute hold, so nothing under 0.72 is allowed.

## What would be needed instead

1. **Make an alarm cheaper first.** Structure Hover on the rangefinder alone should not chase the wall after a
   burst of short returns. That is a fault in the released module at any limit, and a change of flight code, so
   it is Zain's call. *(Done the same day, on Zain's word: `docs/range-hover-dust.md`.)*
2. **A speed along the wall that does not come from the camera** (optical flow on the wall is the usual one). It
   would show a slow runaway at once and stop the slide after an alarm. That is a sensor on the customer's
   drone.
3. An idea, not tested: let the limit follow how noisy the camera's speed is, 0.6 while it is quiet and 0.8 in
   dust. It would not have helped here, where every runaway rides in dust.
4. **Done the same day: another witness instead of another limit** (`docs/slow-drift.md`, Zain: "then improve the
   software"). EKF2's own acceleration is what lets a slow runaway hide; the raw gyro and accelerometer do not.

## Limits of this test

- The dust and the runaways are scripted, along the wall, at one distance and mostly in 4 m/s of wind. The seed
  fixes the dust, so eight seeds are eight clouds, and all three touches are one of them.
- The random flights at 0.8 are those of 2026-12-30, not flown again beside the ones at 0.6. The module and the
  profiles are the same.
- A partner who replays a whole log will see up to 0.73 m/s in the moment of touchdown, on one 0.25 s slot (a
  trip takes two). For the manual's rule only the hold should count; the manual does not say so yet.
- A PX4 log at its normal rate keeps half of a 50 Hz camera's messages, which moves a replay by up to 0.1 m/s in
  dust.
