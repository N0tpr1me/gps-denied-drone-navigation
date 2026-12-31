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
