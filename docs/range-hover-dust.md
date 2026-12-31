# The backup hover in a burst of dust

After an alarm next to a wall the drone holds its distance on the rangefinder alone (Structure Hover without
a position, `RangeHover.hpp`). `docs/runaway-limit.md` found that a burst of short returns at that moment can
swing it into the wall, at any limit of the camera check. Zain chose to keep the limit at 0.8 m/s and fix this
(2026-12-31). This page is the cause, the marks, the fix and the results.

## The cause

The three flights that hit the wall were replayed through the module's own headers, reading by reading. The
replay gives the acceleration the module asked for to about 0.3 m/s^2, so what it believed is known. All three
are the same dust (seed 7: 0.63, 0.46, 0.84, 0.57, 0.90, 0.18, 0.80 m with the wall at 1.00 to 0.91 m), and
there are two different faults in it:

1. **The hover started from a false distance** (two flights). The spike gate lets the second of two short
   returns through when they lie within 0.25 m of each other. The alarm came on that one, 0.46 m, so the hover
   thought the wall was 0.46 m away. When the true readings came back it took them for a wall moving away at
   0.6 m/s and accelerated after it at 2 m/s^2.
2. **Two short returns became "another surface"** (one flight). The memory that keeps a hover steady near
   glass takes two agreeing readings at a new distance for a new surface and holds the old distance. 0.46 and
   0.57 made a surface 0.43 m nearer. The next readings, 0.80 and 0.92, each lay within the gate of the one
   before, so they counted as movement away from that false surface: the hover believed 1.35 m with the wall at
   0.90, and flew in.

Both come from trusting two readings that agree by chance, at a moment when the hover throws away what it knew a
tenth of a second earlier.

## Marks, written before the change

Fast check (the unit test's point mass flying the module's own headers):

1. On the readings of the three flights, with the alarm at any moment of the burst: never closer than 0.60 m.
2. In random dust of the scripted strength and half as heavy again: closer than 0.40 m at most a tenth as often
   as today (today one alarm in 600 and one in 60).
3. Every older check of the hover still passes with its limits unchanged: glass, wind that was not learned, an
   entry drifting in, an accelerometer that is off, a minute of dust. And a nearer surface that is real is kept
   at the wall guard's distance.

Gazebo, the old and the new build on the same seeds:

4. The three batches that hit the wall: no touch. And alarms timed into the worst burst of each seed's dust: no
   touch in 8.
5. The field faults that end in this hover (link loss, frozen camera, runaway, dust and then a dead link): no
   touch, and the median closest distance at most 0.05 m less than with the old build.
6. A healthy hold is unchanged: no alarm, and the hold error within the spread of the seeds.

And the module still fits the fmu-v6x build and builds on PX4 v1.16.2 and v1.18.0.

## The fix

`WallTrack` in `RangeHover.hpp` replaces the spike gate and the surface memory the hover used:

- **It runs before the alarm.** From the engage on, in every module mode, the distance to the wall and how fast
  it changes are followed with the rangefinder and the IMU together. The hover begins with what a second of
  readings said, not with whatever reading comes first.
- **A reading is judged against where the wall should be now,** not against the reading before it. Within 0.3 m
  it is the wall and moves the distance a little (10 cm of it count at most). Anything else is dust, until four
  readings agree on the same other distance, within 0.15 m, with no reading of the wall between them. Then the
  beam is on another surface.
- **Another surface never moves the distance that is held.** The wall, seen again, takes over at once. If the
  other surface stands nearer (a column, a door left open) the hover keeps `SH_WALL_MIN` from it.
- One second without a reading of the wall and the distance is forgotten and looked for again. Half a second
  without one still ends the hover (`range_lost`), as before.

No parameter, pilot message, trip or mode changed. The policy's own rangefinder input and the wall guard are as
they were.

## Results: the fast check

The unit test's point mass flying the headers of the old and the new build on the same draws, 4 to 6 s after
each alarm.

| | Released build | New build |
| --- | --- | --- |
| Seed 7's readings, alarm at each moment of the burst: closest | 0.25 m | **0.86 m** |
| Random dust as scripted: alarms that came under 0.40 m | 239 of 200,000 (1 in 837) | **0 of 200,000** |
| Dust half as heavy again | 1 in 55 | **43 of 200,000 (1 in 4,651)** |
| Dust as scripted, a 4 m/s wind it had not learned | 683 of 40,000 | **3 of 40,000** |
| Heavier dust, accelerometer 0.3 m/s^2 off | 2,703 of 40,000 | **109 of 40,000** |
| Heavier dust, a 10 Hz rangefinder | 437 of 40,000 | **29 of 40,000** |
| Dust as scripted: hovers that gave up on the rangefinder | 994 of 200,000 | **376 of 200,000** |

Marks 1 to 3 are met. All older checks pass with their limits as they were (a minute of dust 0.69 to 1.30 m, on
glass 1.00 m, a wind it had not learned 0.58 m, an entry drifting in 0.65 m), and a column 0.5 m
nearer that comes into the beam and stays is kept at 0.70 m.

## Results: Gazebo

All flights: the 1 m wall in 4 m/s of wind, v24 with its rangefinder, the released module and the new one side by
side on the same seeds, true distance from the drone's centre to the wall. The props touch at 0.40 m. No flight
was void (IMU loss 1.6 % at most, the limit is 2 %).

### An alarm in the middle of a burst

The scripted dust of `field_degrade`, plus a camera that freezes so that its alarm falls on the two moments of
each seed's own dust that were worst for the released build on paper (`field_burst_s*` profiles, made for this
test; seed 7's is kept as `field_dust_burst`). 16 flights a build, 25 to 34 s on the rangefinder alone in each.

| | Released build | New build |
| --- | --- | --- |
| Touched the wall | 0 of 16 | 0 of 16 |
| Closest on any flight | 0.42 m (seed 7) | **0.69 m** |
| Closest, median flight | 0.85 m | 0.85 m |
| Error of the distance it started from, worst | 0.27 m | **0.08 m** |
| The rangefinder given up on (`range_lost`) before the hold ended | 2 of 16 | 0 of 16 |

Seed 7's burst is the one that matters: the released build believed 0.70 m with the wall at 0.97, backed off, and
then swung in to 0.42 m. The new one started from 0.99 m with the wall at 1.04 and stayed between 0.90 and 1.11 m.
On the other seeds the two fly alike.

### The three batches that hit the wall

The same flights again, on the new build: runaways in dust with the limit set stricter than the released 0.8, so
that the alarm comes in the burst. The released build's column is `docs/runaway-limit.md`, flown the night before.

| Runaway, limit | Touched: released, new (of 8) | Seed 7, closest: released, new | Closest of the 8, new | Slid along the wall, median: released, new |
| --- | --- | --- | --- | --- |
| 0.3 m/s^2, 0.5 m/s | 1, **0** | 0.22 m, **0.88 m** | 0.59 m | 18 m, 17 m |
| 0.4 m/s^2, 0.6 m/s | 1, **0** | 0.24 m, **0.91 m** | 0.82 m | 21 m, 23 m |
| 0.5 m/s^2, 0.6 m/s | 1, **0** | 0.22 m, **0.92 m** | 0.72 m | 20 m, 23 m |

On seed 7 the alarm came 26.8 to 27.1 s after the engage, just before the burst or in it (27.0 to 27.2 s on the
flights that hit). The 0.59 m is seed 3, which was 0.62 m from the wall already when the alarm came. Mark 4 is met.

### The field faults that end in this hover

Every setting at its default (`SH_WD_VIO_DV` 0.8), 8 seeds a build, scored on the 25 s from the fault
(`eval/field_faults.py`).

| Fault | Touched: released, new | Closest: released, new | Closest, median: released, new |
| --- | --- | --- | --- |
| Runaway in dust, 0.5 m/s^2 (`field_runaway`) | **1**, 0 | 0.27 m, 0.61 m | 0.76 m, 0.79 m |
| Dust, then the camera's link dies (`field_dust_silence`) | 0, 0 | 0.56 m, 0.55 m | 0.75 m, 0.79 m |
| Link loss in clear air (`field_silence`) | 0, 0 | 0.88 m, 0.89 m | 0.94 m, 0.97 m |
| Frozen picture in clear air (`field_freeze`) | 0, 0 | 0.90 m, 0.90 m | 0.93 m, 0.92 m |

**The released build touched the wall here too**, at 0.27 m on the runaway of seed 7, with no setting changed. The
same fault flown in November and December had not shown it: the alarm has to fall within a tenth of a second or two
of the burst. It believed 0.70 m with the wall at 0.97, chased the wall and handed on (`range_lost`) two seconds
later. The new build came no closer than 0.83 m on that seed.

The hover keeps the distance it starts from, so how close a flight comes depends mostly on where the drone was when
the alarm came. Measured from there, the new build came closer by 0.22 m at most after a runaway or in a burst, the
released one by 0.70 m; in dust with a dead link the median went from 0.25 to 0.07 m. Mark 5 is met. After the link loss in clear air the
new build moved 0.6 m at the median and the released one 0.3 m, mostly along the wall; the code for that direction is
the same in both, so this is read as chance.

### A healthy hold

`vio_at_engage`, 60 s, 8 seeds a build: hold error (mean p95) 0.18 m with the new build and 0.19 m with the
released one, closest to the wall 0.89 m with both, no alarm in any. The new code only listens during a hold. Mark
6 is met.

### Stock PX4 in the same dust

Tuned PX4 on `field_dust_burst_at_hover` (dust, then the picture freezes for good), 8 seeds, the 25 s from the
start of the dust: it has no check for a frozen picture and follows it. It touched the wall on 2 of 8 (closest
0.21 m), was on the ground on 2 of 8 and was carried 74 m away (median, 30 to 129 m). In the same 25 s the
new build touched on none of its 16 burst flights, all in the air, moved 0.4 to 8.4 m.

### Builds

The module builds on PX4 v1.16.2, v1.17.0 and v1.18.0 with the same 39 parameters and passes the SIH acceptance
flight on each (`docs/px4-versions.md`). The fmu-v6x build is at 99.63 % of flash, 240 bytes more than before,
about 7.2 KB spare.

## What else the flights showed, not fixed here

**With a picture that freezes and never comes back, the height walks.** On the 32 burst flights, both builds, the
true height moved by 2.4 m down to 3.0 m up in the 25 to 34 s after the alarm, and one drone (new build, seed 8)
sank at 0.1 m/s until it stood on the ground, while EKF2 reported a steady 2.9 m. The reason is in that log: after
the frozen-fix trip EKF2 still fuses the camera, whose height never changes and whose speed is zero, and
together they outvote the barometer. After a runaway the module takes the camera out of EKF2 (`SH_WD_EV_CUT`);
after a frozen picture it does not. Doing the same there is the likely fix, a change of flight code of its own
with its own flights. `field_freeze`, which every earlier flight used, gives the camera back after 5 s, so it
never showed. *(Done the same day,
`docs/frozen-camera.md`: the height holds, and Position mode no longer crashes on a frozen picture.)*

## Limits

- The dust is scripted: each reading is spoiled on its own, a tenth of them short by a random amount. Real dust
  can put a steady false surface in front of the sensor. Four readings in a row (0.2 s at 20 Hz) that agree within
  15 cm are believed, and the drone then backs off to 0.7 m from them, as the wall guard does.
- The price of asking for four: a real surface that comes into the beam is believed 0.2 s after it is first seen,
  0.1 s later than before.
- It leans on the IMU between readings. An accelerometer 0.3 m/s^2 off is covered above; one that is 1 m/s^2 off
  was not tried in dust.
- Along the wall nothing changed. The drone still drifts after an alarm, by metres in half a minute, until the pilot
  takes over.
