# When the wall guard runs out of room: hand over to the backup hover

2026-12-31, the follow-up of `docs/slow-drift.md` ("The flight that hit the wall is an old weakness"). Proposed; it adds to the
Decided row of 2026-11-03 (`SH_SHIFT_MAX`), so it is merged only on Zain's yes.

## What goes wrong

The wall guard moves the hold point back whenever the rangefinder says it is closer to the wall than `SH_WALL_MIN` (0.7 m), and
at most `SH_SHIFT_MAX` (3 m) in one hold. The limit is there for a rangefinder that is stuck on a short reading, which would
otherwise walk the drone backwards for ever.

A camera (VIO) that walks off uses that limit up in the other way. On the recording "dust in the dark, seed 8" it moves 4 to 5 m
away from the wall in 30 s while the drone stands still, 1 m from the wall. The guard answers it exactly as it should for 15 s.
Then the 3 m are gone and the point stops, while the camera walks on and takes the point with it: 5 s later it is inside
the standoff, 10 s later in the wall face, then up to 0.7 m behind it. From then on the policy is pulled at a point in the wall and held
off only by its rangefinder input, and on 9 of 13 flights the drone touched the wall, 24 to 42 s after the guard stopped.

It is rare: of 528 Gazebo holds flown on 30 and 31 December (healthy, windy, dusty, with every field fault) only these 13 ever
reached the limit. So a rule that speaks only there leaves every other flight alone.

## What was tried on the way

**A guard that may go on** (`SH_SHIFT_MAX` 10, no new code): 4 of 4 flights of the same recording held 1.00 m from the wall in the
median, 0.65 m at the closest. That is the best flying of all, but the guard cannot tell this camera from a stuck rangefinder: in both, the
camera says the drone has moved 3 m back and the range has not changed. With the stuck rangefinder the drone really does move, 10 m
back, into whatever is there. Whether the range follows the drone's small movements would tell the two apart, but in the 10 s before the limit
the camera's own error hides them (a slope of 0.0 on all 13 flights, where 1 is a range that follows). So the limit stays.

## The change

**The hand-over.** `GuardSpent` in `Watchdog.hpp`, trip 12 `guard_cap`: the guard is at its limit **and** the hold point is more than 0.1 m inside
`SH_WALL_MIN` on three readings in a row. Then the module hands over in the order already decided for a trip next to a measured wall:
Structure Hover first, which holds the place where the drone is now, on PX4's own position control with the wall guard and its back-off speed. Only when that
hover can take over (a wall in range, the guard on). It ends the job on purpose: with 3 m between them, either the camera or the
rangefinder is not fit to work on. The module stays locked until disarm.

**The question it asks then** (`WallGuard::engage(true)`). The hover's guard has 3 m of its own, and a camera that goes on walking uses those up as well: the
first version, without this part, hit the wall on 8 of 8 flights, 15 s after the hand-over. So the hover first finds out which of the
two is wrong. It steps back 0.6 m from the wall, at 0.3 m/s, and looks at the rangefinder:

- **the range grows with it** (by 0.25 m, smoothed over half a second; a jump from one distance to another does not count): the rangefinder is alive, so the
  camera is the one that walks. The limit is off for this hover, and the hold point follows the wall for as long as the camera walks. The pilot reads
  "Structure Hover: position walks off, holding 1.3 m from the wall on the rangefinder: take over";
- **it does not**: the rangefinder is stuck. The limit stays, and the drone comes to rest after the hover's own 3 m.

No new parameter. The drone waits about 1.4 m from the wall, not at 0.7 m, which is also the better place to be taken over from.

## The older fault the test found

The second version met marks 1 and 2 and failed mark 3 on 4 of 4 flights: with the stuck rangefinder the drone did not come to rest, it flew away, 385 to 420 m by the end of
the hold. Today's module, flown on the same fault to compare, does it too: 220 to 240 m on 4 of 4. So the 3 m limit has never done in flight what it is
there for. Structure Hold does stop at it, and drifts on slowly until the hold-error trip; what flies away is Structure Hover, in two steps:

- **It chases itself.** The hover feeds the speed at which the guard moves the point back into PX4's position loop, so that the drone does not trail behind a wall that closes in.
  With a stuck rangefinder the point goes back exactly as fast as the drone does. The faster the drone, the faster the push: 4.5 m/s and 34 deg of tilt after 1.5 s.
  The unit tests had not shown it, because their simple drone had no such feed-forward; it has now, and shows it.
- **Then the camera is thrown out.** That swing sets off the camera runaway check (`SH_WD_VIO_DV`), a false alarm. The hover is left with the rangefinder alone, the stuck one,
  which says 0.40 m for ever, and it backs away for ever.

Both are closed:

- **The push has a limit**, 0.5 m/s (`WallGuard::pushSpeed`), in Structure Hover and Structure Land. It is no change for any flight without a stuck rangefinder: of 520 Gazebo holds of
  30 and 31 December the push went over it on 2, for 0.2 s.
- **A rangefinder in doubt never holds the drone alone** (`WallGuard::trusted`). After a `guard_cap` trip, until the range has followed the step back, the hover has no
  range-only half to fall back on: a camera that is lost or freezes then is a trip, to Altitude mode.

The third version, with both, is the one below.

## Pass marks

Marks 1, 3, 4 and 5 were written before the first flight with the hand-over. Mark 2 then read "from 20 s on" and "no touch in the 15 s after the switch": the first
version met it and hit the wall right after, so the mark was too soft. It was made harder before the second version flew: the walk begins at 5 s, and no touch at all.
Mark 3 has not been touched since the second version failed it.

1. **The recording that hit the wall** (`basalt_dark_dust`, seed 8, 8 flights): no touch, closest 0.5 m or more (today 9 of 13 touched).
2. **A camera that walks on and on** (`field_walk`: 0.2 m/s away from the wall from 5 s on, 11 m by the end of the hold; 8 seeds): the hand-over comes on all 8, and
   no touch until the end of the hold.
3. **A stuck rangefinder** (`field_range_stuck`: 0.40 m from 10 s on, 4 seeds): the drone comes to rest, no more than 6.5 m from where it was.
4. **No hand-over on any other flight**: healthy, 12 m/s, a pass, dust, the VIO restart and the drift (24 flights and the logs of the 515 above).
5. **Nothing else moves**: a healthy hold as tight as today; the module builds on PX4 v1.16.2, v1.17.0 and v1.18.0, passes the acceptance flight on each,
   and fits the fmu-v6x.

## Results

Gazebo, PX4 v1.17.0, `wall1m_wind_4ms`, 1 m from the wall, v24 with the rangefinder, 60 s. "In the wall" is the drone's centre within 0.40 m of it, where the
propellers are. "Today" is the module of `3232c97`. IMU loss under 0.7 % on every flight counted.

| Fault | New module | Today's module | Tuned PX4 |
| --- | --- | --- | --- |
| The recording, `basalt_dark_dust` seed 8 | **0 of 8** in the wall, closest 0.70 m; handed over at 16.3 to 16.6 s | 9 of 13, closest 0.25 m | 4 of 4 |
| A camera that walks on, `field_walk`, seeds 1 to 8 | **0 of 8**, closest 0.68 m; handed over at 22.1 to 22.7 s, then 1.4 m from the wall until the end | 8 of 8, closest 0.14 m, all at about 50 s, and then down the wall | 8 of 8, closest past the wall's end |
| A stuck rangefinder, `field_range_stuck`, seeds 1 to 4 | **at rest** 6.2 m back from where it was, 6.5 to 6.6 m at the farthest | flew away on 4 of 4, 220 to 240 m by the end | reads no rangefinder |

- **It finds the culprit quickly.** The walking camera is named 1.3 s after the hand-over, the recording's after 2 s. The stuck rangefinder was never taken for a live one.
- **On the recording the drone ends farther out**, 1.7 m from the wall in the median and up to 2.9 m: that camera comes back toward the wall at the end, and the guard never gives a
  point back in Structure Hover. The side to be wrong on.
- **The stuck rangefinder, and then the camera freezes** (2 flights, a scratch profile): the hover trips (`estimate_frozen`) and says so, and the drone is handed to the pilot, as meant. With nobody on
  the sticks it drifted 11 and 28 m in the next half minute, as any drone does without a position; before, it would have flown off on the stuck rangefinder.
- **The two earlier versions**, for the record: the hand-over alone kept the recording off the wall on 8 of 8 (closest 0.61 m) and hit it with the walking camera on 8 of 8. With the
  step back but without the push limit: 0 of 16 in the wall, but a kick of 2.8 m/s at the hand-over set off the camera runaway check on 3 of the 8 recording flights, which then slid
  24 to 31 m along the wall, and the stuck rangefinder flew away on 4 of 4. With the limit none of the eight slides, 1.2 m along the wall at most.

**Flights where nothing should happen**, new module, 26 flights: no hand-over on any, and the guard never used more than 0.6 m of its 3.

| | Flights | Hold p95, mean | Closest |
| --- | --- | --- | --- |
| Healthy, 4 m/s | 8 | 0.18 m (0.18 m before) | 0.89 m |
| Healthy, 12 m/s | 4 | 0.18 m (0.19 m before) | 0.88 m |
| 5 m pass, 8 m/s | 4 | 0.22 m (0.21 m before) | 0.68 m |
| Dust (`field_degrade`) | 4 | 0.45 m | 0.78 m |
| VIO restart, VIO reset, slow drift | 2 each | 0.06 to 0.13 m | 0.95 m |

And none of the 515 earlier flights of 30 and 31 December that are not this recording ever reached the limit, without which the hand-over cannot speak.

**Builds**: the module builds on PX4 v1.16.2, v1.17.0 and v1.18.0 and passes the acceptance flight on each, 23 of 23 (`docs/px4-versions.md`). The fmu-v6x build is at 99.79 % of flash
(1,962,008 bytes), about 4 KB spare.

## The verdict against the marks

1. **The recording: met**, 0 of 8 in the wall, closest 0.70 m.
2. **The camera that walks on: met**, 8 of 8 handed over, 0 in the wall.
3. **The stuck rangefinder: missed by 2 to 7 cm.** It comes to rest on 4 of 4, 6.2 m back, but swings out to 6.5 to 6.6 m on the way; the mark said 6.5 m. Left so: 3 m in the hold
   and 3 m in the hover are the recorded limit, the rest is PX4 braking from 1.5 m/s.
4. **No hand-over on any other flight: met**, 0 on 26 flights, and no chance of one on the 515 in the logs.
5. **Nothing else moves: met**, the hold as tight, the acceptance flight passes on the three PX4 releases, the fmu-v6x build fits.

## Limits

- **Along the wall and in height nothing holds the drone** after the hand-over but the camera that has just been proved wrong. It is a place to be taken over from.
- **Position mode follows the same camera**, and will walk into the wall with it. The pilot has to fly away from the wall, not just take the sticks.
- **The rangefinder stuck and the camera lost at once** is not covered: with no `guard_cap` trip before it, Structure Hover on the rangefinder alone still believes the
  rangefinder, and backs away for as long as it says 0.40 m. Two faults; the next thing to close.
- **A camera that walks faster** than about 1 m/s away from the wall outruns the hover's push. Such a camera trips the runaway check first (`SH_WD_VIO_DV`).
- A camera that walks **along** the wall is not seen by any of this; the rangefinder looks at the wall only.
- Flat wall, one wind, 1 m. A surface with steps does not count as an answer (jumps are left out), so a drone that steps back from a column may keep the limit.
