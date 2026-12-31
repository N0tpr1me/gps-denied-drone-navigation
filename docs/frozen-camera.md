# A camera picture that freezes for good

Started 2026-12-31. The Gazebo flights of `docs/range-hover-dust.md` showed it: when the camera's picture freezes and
never comes back, the drone's height walks while the height it reports stands still. This page has the cause, the marks
written before the fix, the fix, and the flights.

## The cause

A frozen picture is not a missing one. The VIO goes on sending the last position, on time, with a velocity of zero.
The module sees that after 1 s (`SH_WD_FRZ_T`, trip `estimate_frozen`) and stops using the fix, but EKF2 does not: it
goes on fusing a height that never changes and a vertical speed of zero, ten times a second or more, with a noise of
0.1 m and 0.1 m/s. The barometer, which sees the true height change, is fused with a noise of metres and loses. On
seed 8 of the burst flights the drone sank 2.4 m to the ground in 26 s; EKF2 said 2.92 m throughout, and its
barometer innovation grew to 2.8 m.

Two flights of each kind on the module as released (`e001af9`, 2026-12-31, `wall1m_wind_4ms`, 60 s) say how far it goes:

| The camera, from 20 s on | Height, truth | What came next |
| --- | --- | --- |
| Frozen for good, backup hover on the rangefinder | walked +1.3 m and -0.2 m in 39 s | the script's Position mode at 60 s: both crashed |
| Frozen for good, no rangefinder, so Position mode at once | 2.4 to 5.2 m; hit the ground, then climbed to 95 m | both crashed, one 260 m away |
| Silent for good, backup hover on the rangefinder | within 0.1 and 0.35 m | the barometer alone holds the height |

So the height is the smaller half. **Position mode on a frozen picture crashes the drone**: EKF2 says it stands still, so
PX4 leans further and further to correct an error that never shrinks, and on the ground EKF2 still says 2 m, so PX4
never sees the landing. That is stock PX4 on a frozen camera, and the module handed the drone to it.

The silent flights also showed what not to do. With no position at all in EKF2 the backup hover holds its distance and
its height, but slides along the wall faster and faster: 1.5 m after 15 s, 20 to 24 m after 35 s, against 4 to 5 m on
the frozen flights. EKF2's tilt goes wrong with nothing to hold it (true lean 10 deg, reported 4), and the brake along
the wall works on that tilt. A position that stands still is a false position but a good anchor for the tilt.

## The marks

Written before the change. "Released" is the module of `e001af9`; both fly in Gazebo, `wall1m_wind_4ms`, side by side.

1. Frozen for good beside the wall, 8 seeds, and frozen for good in dust, 16 flights: the true height stays within
   0.6 m of where it was at the alarm until 60 s after the engage, on every flight, and no drone reaches the ground.
2. No flight touches the wall, and the closest approach is no worse than the released module's by more than 0.1 m
   in the median.
3. The slide along the wall is no longer than the released module's in the median.
4. What comes next is safe: a landing commanded after the hold ends on the ground, upright, below 1.5 m/s; Position
   mode after the hold does not crash.
5. Frozen for good with no rangefinder, 4 seeds: no crash before the end of the hold, height within 1 m.
6. A picture that comes back after 5 s: position back on every one of 8 seeds, as with the released module.
7. A picture that freezes during Structure Land: on the ground upright below 1.5 m/s.
8. The healthy hold is unchanged: mean p95 within 10 %, no alarm.
9. The unit tests pass, the module builds on PX4 v1.16.2, v1.17.0 and v1.18.0 and fits the fmu-v6x.
