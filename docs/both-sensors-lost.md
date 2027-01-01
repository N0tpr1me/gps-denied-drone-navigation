# Camera lost and rangefinder stuck: no more flying away

2027-01-01, the follow-up of `docs/guard-cap.md` ("Limits", third point). Decided
(Zain, 2027-01-01); it amends the Decided row of 2026-11-02 (`SH_HB_RANGE`).

## What goes wrong

When the camera (VIO) is lost next to a wall, Structure Hover holds the distance on the rangefinder alone. If that sensor is stuck as well
(dirt on the lens, a cable in front of it), the hover believes it. Flown on the module of `a98d6df` in Gazebo, 4 m/s of wind into the wall, nobody on the sticks:
with the camera frozen and the rangefinder stuck on 0.40 m the drone backs away from a wall that never recedes, with about 1 m/s^2, and is 250 to 630 m away a minute later
(4 of 4). It never hands over, and tells the pilot every few seconds that it is 0.4 m from the wall. Every version so far does it.

A reading stuck on any other distance is as bad more quietly: the hover leans on an error that never goes, to one side or the other. On the unit tests' point mass
(wind, gusts, the reading frozen in mid-hover) 93 of 200 end in the wall.

And when the readings just stop, the hover trips after 0.5 s and asks for Altitude mode, where nothing holds the drone: with nobody on the sticks the wind has it in the wall 8 to
10 s later (`docs/frozen-camera.md`).

## What the drone can still know

The gyro and the accelerometer. `CleanInertial` (`docs/slow-drift.md`) keeps a level and a speed from before the alarm that nothing wrong can reach. On 268 range hovers in
Gazebo logs its speed toward the wall is off by 0.4 m/s at most 10 s after the alarm, 0.5 at 20 s and 0.8 at 30 s. That is enough for two things.

**To catch the rangefinder out.** When the vehicle moves and the reading does not, the reading is wrong. `WallTrack` runs the distance on by the accelerometer a second time, led by the readings only slowly (poles
at 0.5 rad/s), and calls the rangefinder stuck when the two are 0.6 m apart, or 0.15 m apart while the sensor says the very same thing (within 5 mm, ten readings in a row or more).
It is only asked while `CleanInertial` holds, so for a minute after the alarm.

**To hold still for a while.** The wind lean of before the alarm and a brake on that speed: no position, no distance, but no flying off either.

## The change

- **`WallTrack::stuck()`** ends the hover on the rangefinder. So does half a second without a reading, as before, and a rangefinder in doubt after a `guard_cap` trip.
- **A reading that has not moved for 2 s** is asked: no lean toward the wall, and a push of 0.5 m/s^2 back from it (`WallTrack::unmoved()`). A healthy rangefinder answers within a
  centimetre and the push is over. One that froze on just the distance the hover holds gives it nothing to lean on, so the vehicle only drifts and the comparison sees nothing: on
  the point mass 8 of 200 reached the wall that way without the push, 0 of 200 (1 of 2,000) with it.
- **The blind hold** comes next instead of the hand-over: Structure Hover holds still on the gyro and the accelerometer for 30 s, height held as before, and tells the pilot
  "no position and the rangefinder is stuck: TAKE OVER". Then it trips as before (`range_lost`) and hands over in the decided order. If readings come back (a sensor that was
  only silent) it takes the wall again; if the camera comes back for 2 s it holds on that.
- **`CleanInertial` holds on at every loss of the position**, not only after a runaway: the range hover brakes along the wall on it, and it lets go when the position is back (`release()`).
- **The lean of before a runaway stays that** (`WindFeedForward::lagged`): it was "the lean of 8 s ago", also for a hover that started 10 s after the alarm, which then leaned
  the way the runaway had pushed the vehicle. Found in the first flights below.

It changes a Decided row (2026-11-02, `SH_HB_RANGE`): the trip half a second after the last reading now comes after the blind hold.

## Pass marks

Written before the first flight of the new module. Gazebo, `wall1m_wind_4ms`, 1 m from the wall, v24 with the rangefinder, 8 seeds each, nobody on the sticks. "In the
wall" is the drone's centre within 0.40 m of it.

1. **It does not fly away**: with the rangefinder stuck on 0.40 m, at the same time as the camera or 5 s later, and the camera frozen, silent or running away, the drone
   is never more than 10 m from where it was while the module flies it (today 250 to 630 m).
2. **The pilot knows**: the message comes within 3 s of the rangefinder sticking, or of the alarm if that is later. For a reading frozen where it was, whenever the drone has moved
   0.5 m.
3. **The blind hold is worth it**: against the same module that hands over at once, no more flights in the wall at 10 s and at 20 s after the message, and fewer in all.
4. **No false word** on a healthy rangefinder: none on the frozen, silent and running-away camera and in dust, and the drone slides no farther along the wall than today.
5. **Nothing else moves**: a healthy hold as tight as today; the module builds on PX4 v1.16.2, v1.17.0 and v1.18.0, passes the acceptance flight on each,
   and fits the fmu-v6x.

## How long to hold, and whether to hold at all

The question was whether handing over to the pilot at once is the better answer. Gazebo, nobody on the sticks, all times from the moment the rangefinder failed with the camera already lost
(or both at once). "Hand over at once" is the same module with the blind hold cut to half a second.

| | Today (`a98d6df`) | Hand over at once | Hold still 20 s, then hand over | Hold still 60 s |
| --- | --- | --- | --- | --- |
| Rangefinder **silent** 5 s after the camera: in the wall | 2 of 2, 11 to 12 s later | 8 of 8, 9 to 13 s later | 8 of 8, 29 to 33 s later (8 to 12 s after the hand-over) | 0 of 2 |
| Rangefinder **stuck on 0.40 m** with the camera: in the wall | 0 of 2, flies 440 to 650 m away | 1 of 8, 49 s later: it was backing away when handed over, and is 9 to 11 m from the wall after 10 s | 8 of 8, 30 to 39 s later | 0 of 2 |
| Rangefinder **frozen where it was**: in the wall | 1 of 2, 42 s later | not flown | 8 of 8, 33 to 39 s later | 0 of 2 |

With nobody on the sticks a hand-over ends in the wall whenever it comes: Altitude mode is level, and level is carried by the wind. So the hold is not a rescue; it buys the pilot time, and it is the better place
to be while they reach for the sticks, because the drone drifts by a few metres instead of being carried off. Holding on for good is no answer either. It drifts, slowly and
without an end: on the eight flights with a 60 s hold the drone was 1.0 to 8.4 m from the wall after 30 s and 1.0 to 12.7 m after 40 s. **30 s** was the longest that kept every one within
the 10 m of mark 1 on those flights.

For a reading stuck short the two answers trade one thing for another. Handed over at once the drone is backing away, at about 1 m/s, and keeps going: 9 to 11 m from the wall after 10 s and 10 to 14 m after 20 s, in the
wall on 1 of 8 in the minute. Held still it is 2.4 to 3.8 m from it after 10 s and 3.7 to 6.8 m after 20 s, and with nobody on the sticks it is in the wall on 7 of 8, 10 to 19 s after the later hand-over. With a pilot who takes
over within the 30 s the hold is better, and beside a second wall, under a deck or in a tunnel it is the only one of the two that stays near where it was.

## Results

The final version (30 s, joined with `main` at `dbe1ad2`), PX4 v1.17.0, `wall1m_wind_4ms`, nobody on the sticks, 8 seeds (4 for the last two rows). Times are from the moment both were lost, the last column counts from the hand-over. IMU samples lost: 0.41 % at most.

| What is lost | Pilot told, after | Farthest from where it was in the 30 s (median) | Closest to the wall in the 30 s | In the wall after the hand-over, nobody on the sticks |
| --- | --- | --- | --- | --- |
| Camera frozen, rangefinder stuck on 0.40 m at once | 0.7 to 0.8 s | 4.3 to **10.5 m** (6.8) | 1.13 m | 7 of 8, 10 to 19 s later |
| Camera frozen, rangefinder stuck on 0.40 m 5 s later | 1.4 to 1.8 s | 0.9 to 3.5 m (2.6) | 0.98 m | 5 of 8, 6 to 14 s later |
| Camera frozen, rangefinder frozen where it was | 5.5 to 7.3 s, moved 0.1 to 0.5 m | 0.7 to 2.3 m (1.8) | 0.64 m | 7 of 8, 9 to 14 s later |
| Camera frozen, rangefinder silent 5 s later | 1.1 to 1.6 s | 1.0 to 3.2 m (2.0) | 0.97 m | 7 of 8, 5 to 15 s later |
| Camera silent, rangefinder stuck on 0.40 m | 0.9 s | 4.8 to 6.1 m (5.9) | 1.14 m | 4 of 4, 9 to 13 s later |
| Camera running away, rangefinder stuck on 0.40 m 10 s later | 1.5 to 1.6 s | 1.4 to 9.8 m (5.1) | **0.44 m** | 4 of 4, 2 to 7 s later |

None of the 40 was in the wall while the module flew, and every one held for the full 30 s. 34 of 40 were in it 4 to 20 s after the hand-over (2.4 s on the one that had drifted to
0.44 m), 34 to 50 s after the rangefinder failed: that is the time a pilot has. Eight healthy holds of the same build: 0.17 m (0.13 to 0.31), no crash, as before.

With a healthy rangefinder, the camera lost for the rest of the flight; slide along the wall until the end of the minute, median (worst):

| Camera | Today | New | False word about the rangefinder |
| --- | --- | --- | --- |
| silent at 10 s | 66.6 m (91.9), 8 flights | **4.2 m (9.6)**, 8 flights | 0 |
| frozen at 20 s | 4.4 m (13.1), 8 | 3.2 m (6.7), 8 | 0 |
| running away at 0.5 m/s^2 | 4.5 m (7.2), 4 | 4.8 m (7.4), 8 | 0 |
| running away at 0.3 m/s^2 | 3.6 m (6.9), 4 | 4.9 m (10.7), 8 | 0 |
| silent for 4 s in dust, then back | not flown | 0.4 m (0.7), 8 | 0, position back on 8 of 8 |

The first row was not looked for. A silent camera leaves EKF2 with nothing to hold its level by, and the hover leaned on that level; now it leans and brakes on the raw gyro and accelerometer, as it did
after a runaway only. The distance to the wall is as before (0.91 m at closest, 0.76 m before).

Played back over 271 healthy range hovers from older Gazebo logs (109 minutes) the check calls no rangefinder stuck, and all 14 that were.

**Tuned PX4** has no rangefinder to lose: with the camera frozen it is carried 59 m off in the median, 4 of 8 on the ground (`docs/frozen-camera.md`).

## Verdict against the marks

1. **Missed by half a metre on one flight.** Stuck on 0.40 m: 1 of 24 went 10.5 m, the next farthest 9.8 m (today 250 to 680 m). The mark stays as it was written; a shorter hold
   would have met it, at the cost of the pilot's time.
2. **Met.** Told 0.7 to 1.8 s after the rangefinder failed; a frozen reading after a move of 0.47 m at most.
3. **Met for the first 20 s, not "in all".** 10 and 20 s after the message no flight is in the wall, against 3 and 8 of 8 when a silent rangefinder is handed over at once. But over
   the whole minute nobody on the sticks still means the wall: silent 7 of 8 against 8 of 8, and stuck short 7 of 8 against 1 of 8, for the reason above.
4. **Met.** No word about the rangefinder on 40 flights with a healthy one, and the drone slides far less with a silent camera. With a frozen or a running-away one it is as far as
   today within the spread; the slowest runaway went from 3.6 to 4.9 m in the median, on 4 flights against 8, too few to tell apart.
5. **Met.** Healthy hold 0.17 m; builds on all three PX4 versions, 23 of 23 in the acceptance flight on each; 99.95 % of the fmu-v6x, 960 bytes spare, so the next feature needs room made first.

## Limits

- **After the hand-over nothing holds the drone.** The message is the product here; a pilot who does not take over ends in the wall.
- **It drifts toward the wall too.** One of 40 was at 0.44 m when the 30 s ended: the hold has no distance to see it by.
- **The hold is as good as the wind is steady.** It leans against the wind of before the alarm. Gazebo's 4 m/s has turbulence and two gusts, not a wind that turns; one that changes by 1 m/s carries the
  drone with up to that.
- **The rangefinder is only checked in the first minute** after the camera is lost, and only if the hold had lasted two seconds before: that is as long as the gyro is good. One that sticks later is believed, as before.
- **A rangefinder that sticks while the camera is good** is the wall guard's case (`docs/guard-cap.md`).
- **Whatever is behind the drone**: with the reading stuck short it backs away before it is caught out, and drifts on. 10.5 m in 30 s at the worst.
- While the hover holds on the rangefinder the slow runaway check (`SH_WD_SLOW_DV`) has no reading, and none for the first 19 s after the camera is back, as after a camera restart.
- One wall, one wind, 1 m, Gazebo's own gyro and accelerometer. PX4 SIH has no stuck rangefinder, so v1.16.2 and v1.18.0 have only built this and passed the acceptance flight.
