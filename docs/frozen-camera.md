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

## The fix

`VisionCut` (`sim2real/px4/structure_hold/VisionCut.hpp`), under the parameter that already takes a runaway VIO out
of EKF2 (`SH_WD_EV_CUT`, 1 by default). When the frozen-fix check has caught the picture while one of the module's
modes flies:

- **Its height and velocity leave EKF2 at once** (`EKF2_EV_CTRL` 7 to 1). The barometer holds the height again.
- **Its horizontal position stays while Structure Hover flies on the rangefinder.** Nothing is steered by it there,
  and it keeps EKF2's tilt right.
- **Half a second after anything else flies, the position goes too** (1 to 0): Position mode, a landing, Structure
  Land, or Structure Hover with `SH_HB_RANGE` 0. EKF2 then goes on with the IMU for 5 s and calls the position
  invalid, and PX4 drops to Altitude mode as it does for any lost position.
- **All of it comes back once the picture has been moving for a second**, or on disarm. A picture that flickers does
  not count, and the hover trusts the estimate only after that (then for 2 s with the wall's own speed, as before).

**Not on the ground** (added the same evening, `test_vision_cut.cpp`). A parked drone's picture stands still because the drone
does. Selecting Structure Hold before the take-off is refused, but the module is in charge for that one step, and as first
merged (`856427c`) it took such a camera out of EKF2 there and then: the drone took off without a position and PX4 put it
down again a second later ("blind land"). Every scripted camera error has some noise and hid it; the recorded ones
(`basalt_*`, exactly still until the take-off) showed it on 8 of 8 flights. What is taken out in the air stays out at the touchdown, until disarm.

Not while the module is on standby: a pilot who flies stock PX4 on a frozen camera has stock PX4's behaviour. No new
parameter, trip or mode. The two pilot messages of the runaway are used again, with "until it moves again".
`test_vision_cut.cpp` walks every case.

## Results

Everything below is Gazebo, `wall1m_wind_4ms`, v24 with its rangefinder unless a line says otherwise, true position,
2026-12-31. "Released" is the module of `e001af9`, "new" the same with `VisionCut`. The props touch the wall at 0.40 m.
No flight was void (IMU loss 0.3 % at most, the limit is 2 %).

### In the backup hover

The picture freezes for good; scored from the alarm to 60 s after the engage, 25 to 40 s.

| | Clear air, 8 seeds: released | new | Heavy dust, 16 flights: released | new |
| --- | --- | --- | --- | --- |
| Height moved, median | 1.05 m | **0.08 m** | 1.15 m | **0.31 m** |
| Height moved, worst | 2.44 m, onto the ground | **0.30 m** | 2.96 m, one other onto the ground | **0.78 m** |
| Touched the wall | 0 | 0 | 0 | 0 |
| Closest: worst, median | 0.93, 0.97 m | 0.94, 0.97 m | 0.69, 0.84 m | 0.65, 0.84 m |
| Slid along the wall: median, worst | 3.8, 12.5 m | 2.3, 15.6 m | 11.7, 26.2 m | 7.2, 29.3 m |

**Mark 1 is missed on 2 of the 24 flights**: 0.78 and 0.77 m in dust (seeds 1 and 5), for 0.6. On seed 1 the drone was
already climbing at 0.1 m/s when the picture froze, while EKF2, misled by the dust, had it standing still. The
barometer is all EKF2 has after the cut and it trusts it little, so it took 8 s to stop the climb and 15 s to be back where
it started. It is a swing that ends, not a walk that goes on. A downward rangefinder as the height reference
(`docs/height-from-range.md`) is what would make it smaller. Marks 2 and 3 are met.

### What comes next

| | Released | New |
| --- | --- | --- |
| Stock Land after the hover (2 and 4 flights) | down at 2.1 and 2.9 m/s | **0.7 to 0.8 m/s**, upright |
| Picture freezes during Structure Land, 4 seeds | down at 1.5 to 1.8 m/s | **0.9 m/s**, upright |
| Position mode after the hover, clear air, 8 seeds | **6 of 8 tumbled and hit the ground** | 0 of 8 tumbled |
| Position mode after the hover, heavy dust, 16 flights | 5 of 16 tumbled and hit the ground | 0 of 16 tumbled, 1 struck the ground and climbed away |
| The same 24 flights: touched the wall in those 20 s | 12 | **13** |

The landings meet marks 4 and 7. **The Position mode half of mark 4 is not met.** With the position out of EKF2, PX4
calls it invalid 4.6 s after the switch and drops to Altitude mode, which does not hold a place, and in the script nobody
is on the sticks. The drone starts 1 m from the wall with the wind behind it and drifts into it 8 to 10 s after the switch.
It leans 13 to 36 deg, bounces off and stays in the air, where the released module drove itself into the wall and
the ground at up to 16 m/s. A real drone may not survive the bounce. That is what Altitude mode does after any lost
position, and nothing the module can fly once the pilot has taken the drone. So the safety manual says it plainly: stay
in Structure Hover until you are on the sticks, then back off at once.

### Without a rangefinder

4 seeds a build; the trip hands straight to Position mode.

| | Released | New |
| --- | --- | --- |
| Crashed before 60 s | **3 of 4**, the other carried 46 m away and still going | **0 of 4** |
| Height moved, worst | 30.8 m up | 1.87 m down |
| Touched the wall | 3 of 4 | 4 of 4 |

**Mark 5 is half met**: nothing crashes to the ground, but the wind takes the drone into the wall 6 to 11 s after the
alarm (tilt 29 to 41 deg) and 3 of 4 lost more than 1 m of height in the bounce. The same Altitude mode with nobody on the
sticks. A drone without a forward rangefinder has no backup hover, so there the pilot has those 6 s.

### When the picture comes back

- After 5 s (`field_freeze`, 8 seeds): position back on 8 of 8, 7.5 s after the alarm for the released module's 6.5 s
  (the fix must move for a second first), slid 0.6 m at most, closest 0.87 m, height within 0.15 m. Mark 6 is met.
- Halfway along a 5 m pass (`field_pass_freeze`, 4 seeds): the same, 4 of 4, closest 0.90 m.
- Flickering, six freezes of 3 s with 0.7 s of picture between them (4 seeds a build): one cut, not six, position back
  after the last one, closest 0.93 m, height within 0.40 m (released 0.22 m).

### Nothing else moved

- A healthy hold (`vio_at_engage`, 60 s, 8 seeds): hold error (mean p95) 0.18 m, and 0.18 m for the module of the same morning
  on the same seeds, closest 0.89 m, no alarm. Mark 8 is met.
- A runaway in dust (`field_runaway`, 4 seeds) flies as before: closest 0.74 m, slid 32 to 96 m, where the module of the
  same morning slid 37 to 98 m on those seeds.

### Stock PX4

Tuned PX4 (`px4_tuned_v2.params`) holding on a picture that freezes for good, 8 seeds, the 38 s from the freeze on
(`eval/field_faults.py`): touched the wall on 2 of 8, on the ground on 4 of 8, carried 59 m away in the median (7 to 167 m).
The new module in its backup hover, about the same 38 s: none touched, all in the air, 2.3 m in the median (15.6 m at most).

### Builds

The module builds on PX4 v1.16.2, v1.17.0 and v1.18.0 and passes the SIH acceptance flight on each (`docs/px4-versions.md`).
The fmu-v6x build is at 99.66 % of flash, 472 bytes more than before, about 6.7 KB spare. Mark 9 is met. The flights above
are all on v1.17.0.

## Limits

- **A pilot has to take over.** The backup hover still slides along the wall (a few metres in clear air, up to 29 m in dust in
  half a minute), and what comes after it holds no position.
- The height is the barometer's: it follows doors and pressure steps (`docs/height-from-range.md`) and takes 10 to 15 s
  to correct a climb EKF2 did not see. A stall of the flight computer or the simulator that drops IMU samples does the same.
- **A picture that freezes while a stock mode flies is not touched**: the module acts only for a fault met while one of its
  modes flies. Two flights of the diagnosis had it freeze half a second after Position mode took over from the hold: both hit
  the ground at about 4 m/s, and the new module would not have changed that. The pilot sees no alarm there either, only a
  refused engage.
- With `SH_WD_FRZ_T` 0 or `SH_WD_EV_CUT` 0 none of this happens.
- The yaw stays in EKF2 (bit 3) for a drone that fuses the VIO's heading. A frozen heading was not flown.
- With GPS fused beside the VIO the cut leaves EKF2 on the GPS. Not flown.
- The module writes `EKF2_EV_CTRL`, and PX4 saves it. A power cut in flight leaves the cut value behind: at 0 PX4's own
  preflight check fails, at 1 nothing says so. Check the parameter after one (safety manual F64).
- A silent camera is another case and not changed: the height holds, but the hover slides along the wall faster and faster after
  about 15 s, because nothing keeps EKF2's tilt right (20 to 24 m after 35 s).
- One wall, one wind, a scripted freeze.
