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
