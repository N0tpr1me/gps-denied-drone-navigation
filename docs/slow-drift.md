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

`CleanInertial` (module header): from each quarter of a second on, only the gyro and the accelerometer run on, from the
attitude EKF2 had then. EKF2 cannot move that afterwards. The camera is compared with it over 6 s, so a runaway
of 0.2 m/s^2 shows as 1.2 m/s instead of 0.5. After an alarm the same integral, started from before the
runaway, says how fast the drone really moves, and the hover can brake on it.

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
