# Camera lost and rangefinder stuck: no more flying away

2027-01-01, the follow-up of `docs/guard-cap.md` ("Limits", third point). Proposed.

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
