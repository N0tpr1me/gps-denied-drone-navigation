# Water running down the wall: the camera climbs, the drone sinks

Written 2027-01-01. Found by item 13 of the simulation programme (`docs/camera-scenes.md`): of seven hard scenes for
the camera, one fools it, and that one took the drone to the ground.

## What happens

The streaks run down in front of the camera. Basalt takes them for the wall, and so itself for climbing, at a steady
0.02 to 0.05 m/s: 0.4 to 3.1 m in a minute (`sim2real/estimate_bridge/vio_tracks/basalt_scenes.npz`, eight flights).
EKF2 believes it, and PX4 flies the drone down by as much. Our policy keeps its distance to the wall, because that
comes from the rangefinder; nothing keeps its height.

None of the module's checks could see it. Both runaway checks look for a VIO whose *speed* runs off from what the
accelerometer says, by 0.8 m/s; here the speed is off by a steady twentieth of that, and no accelerometer
can tell a steady climb from standing still. The barometer can, and did: in the log EKF2's height
and the barometer's move 2.9 m apart in a minute.

**How hard the test is.** These flights play back what Basalt said on a drone that was *not* sinking. With the tracker in the
loop (`docs/camera-live.md`) a drone that believes it climbs goes down, the wall moves up through the picture, and the
tracker notices: 0.16 m wrong in the mock and 0.1 to 0.5 m in Gazebo instead of 1.95 m, and the check has nothing to do. So the recordings
are harder than life here. They still decide, because
one tracker in pictures we drew ourselves is no proof for a partner's. The same flights showed another danger of such a wall:
with the camera facing it on the ground, the tracker can start wrong before the take-off.

## Why not a setting of PX4's

EKF2 has the barometer as its height reference in our benchmark set (`EKF2_HGT_REF` 0), and still follows the
camera: a barometer that disagrees is, to EKF2, one with an offset. PX4 v1.17's own EKF2 code on a still drone (its
unit-test harness, `sim2real/px4/ekf2_height/creep.sh`), with a camera that climbs by 2.70 m in a minute, and with a door that
steps the barometer by 1 m:

| EKF2 set-up | Height error after a minute of water | Worst error from the door |
| --- | --- | --- |
| The benchmark: barometer reference, all of the camera (`EKF2_EV_CTRL` 7) | 2.62 m | 0.05 m |
| Without the camera's height (5: its velocity stays) | 1.23 m | 0.84 m |
| The camera's horizontal position alone (1) | 0.00 m | 1.28 m |
| The benchmark with a barometer trusted seven times as much (`EKF2_BARO_NOISE` 0.5) | 0.81 m | 0.93 m |
| A rangefinder looking down as the reference (`EKF2_HGT_REF` 2, `EKF2_RNG_CTRL` 2), all of the camera | 2.38 m | 0.00 m |

What holds against the water lets every door into the height, and the other way round. A setting has to choose
between the two; the difference between them is in *time*. A door steps, water walks.

## The change

`HeightWalk.hpp`, on by default, one parameter: `SH_WD_BARO_DZ` 0.45 m, 0 = off.

- **The check.** Once a second the module takes the mean of the barometer's height less EKF2's, and adds up how it
  changes over the last 40 s. Then it leaves out the largest moves of five seconds, one for every 20 s: a door is over
  within five seconds and then nothing moves until the next one, and water goes on. What is left is a walk,
  and a barometer that fell behind by more than 0.45 m trips it (`height_walk`, trip 13). Only that way round: what runs
  down a wall runs down, and a limit both ways would double the false alarms.
- **What follows.** As after a frozen picture, the camera's height and velocity go out of EKF2 (`SH_WD_EV_CUT`,
  `EKF2_EV_CTRL` 7 to 1), here until the camera restarts or the drone is disarmed. Its horizontal position stays:
  nothing says that it is wrong. Structure Hover takes over on the estimate and the wall guard, **at the height the drone really
  is at**: while EKF2's height slides back to the barometer's the hover's height slides with it for 40 s
  (`HeightSlide`), as PX4 does with a reset, and PX4 is told how fast it slides. So the drone stops sinking and stays
  there; it does not climb back.
- **When it speaks.** Only while one of the module's modes flies, and only if EKF2 takes the camera's height or
  velocity in the first place.

`python -m eval.height_walk <flight.ulg>` runs the same sum over any PX4 log, to check the limit on a drone maker's own
flights before flying with it.

### The first version, and the doors that broke it

The first version counted every second of the last 60 for 0.15 m at the most, tripped at 0.8 m either way, and
let the drone climb back to the height of the hold. On the wet wall it did what it should: never more than 1.12 m below
the hold in 8 flights, back within 0.61 m after 20 s. Then `doors_at_engage` set it off on **5 of 8 seeds**, and that was worse
than the fault: with the camera out, EKF2 took over all that the doors had moved the barometer, and the drone went
up to 2.4 m down or 2.2 m up in flights where nothing had been wrong. Two things were mistaken in it. The barometer
needs three to five seconds for a door, not one, so the 0.15 m a second let half of each door through, and doors
add up. And a climb back is only right if the alarm is: staying put is right either way.

The new rule was chosen on recorded flights, not on new ones: 184 normal holds (3.1 hours; the most it reads is 0.30 m),
the 16 recorded flights on the wet wall, and simulated doors laid over the normal holds, one every 20 s of 0.2 to 1 m, all adding up,
which is harsher than a building. On those it gives 1.4 false alarms per 100 minutes of such doors, and water
costs 1.1 m of height on average before it trips, 1.3 m at the worst (1.5 and 1.8 m when it starts in the middle of a hold,
because the window has to fill).

Its first eight flights on the wet wall showed one more thing. The alarm came as planned, at 0.4 to 1.2 m below, and then
the drone first rose by up to 0.53 m and sank back to up to 1.50 m below the hold. EKF2 comes down at 0.2 m/s, PX4's
velocity loop takes that for a fall and climbs against it; and EKF2 falls 0.3 m past the barometer first, which the
setpoint no longer followed after 20 s. Hence the 40 s and the speed. All results below are with that in.

## Pass marks, written before the first flight of the new module

Gazebo, v24 with its rangefinder, seeds 1 to 8 each, against the module before the change on the same seeds.

1. **On the wet wall** (`basalt_wet_at_engage`) the drone is never more than 1.3 m below the height it was told to
   hold in the scored minute, and touches neither the wall nor the ground, in 8 of 8.
2. **It stops there**: after the alarm the drone stays within 0.5 m of the height it was at when the alarm came. (Rewritten
   with the second version; the first asked for a climb back to within 0.5 m of the hold.)
3. **No false alarm of this check** where the camera's height is good: healthy holds in 4 and 12 m/s, doors slamming
   on the barometer (`doors_at_engage`), heavy dust (`field_degrade_at_engage`), a pass along the wall in 8 m/s, a
   camera that jumps (`field_reset_at_engage`), and the flicker and own-lamp scenes: 64 flights.
4. **The healthy hold is as tight as before**: 95 % hold error within 10 % of 0.18 m.

## Results

2027-01-01, Gazebo in the cloud, PX4 v1.17.0, v24 with its rangefinder, `wall1m_wind_4ms` for 60 s unless the row says
otherwise, all on the true position.

**The wet wall**, eight seeds. Height lost is the lowest point of the minute, below the hold.

| | The module before | With the check | Tuned PX4 |
| --- | --- | --- | --- |
| Height lost, mean and worst | 1.6 m, 2.5 m | **0.9 m, 1.3 m** | 1.6 m, 2.4 m |
| On the ground | 2 of 8 | **0 of 8** | 3 of 8 |
| Farthest from the height of the alarm in the 40 s after it | no alarm | 0.25 m | no alarm |
| Closest to the wall | 0.92 m | 0.92 m | 0.87 m |

Five of the eight set the alarm off, 28 to 36 s after the engage. On the other three the camera climbed too slowly for
it, and they lost 0.17, 0.53 and 0.74 m in the minute. **That is the limit of the method**: a camera that
climbs by less than about 1 cm/s never trips it, and in a long hold that is 0.7 m a minute for as long as it lasts.

**False alarms.** None:

| Flights | Alarms | The most the check read (trips at 0.45 m) | Hold error, 95 % |
| --- | --- | --- | --- |
| Healthy holds, 4 m/s (`vio_at_engage`) | 0 of 8 | 0.24 m | **0.18 m** |
| The same, 12 m/s | 0 of 8 | 0.22 m | 0.20 m |
| Doors slamming on the barometer (`doors_at_engage`) | 0 of 8 | 0.31 m | 0.18 m |
| Heavy dust (`field_degrade_at_engage`) | 0 of 8 | 0.27 m | 0.45 m |
| A camera that jumps (`field_reset_at_engage`) | 0 of 8 | 0.14 m | 0.11 m |
| A 5 m pass along the wall, 8 m/s (30 s each) | 0 of 8 | 0.15 m | 0.20 m |
| A flickering lamp (`basalt_flicker_at_engage`) | 0 of 8 | 0.27 m | 0.07 m |
| The drone's own lamp in a glossy wall (`basalt_own_lamp_at_engage`) | 0 of 8 | 0.12 m | 0.06 m |

The healthy holds were flown twice. The first eight came out at 0.24 m (0.13 to 0.38) because a full test run was going on
the same computer, which cost PX4 up to 1.6 % of its IMU samples; the eight in the table were flown with the computer to
themselves. Neither set raised an alarm. In the dust the drone came within 0.65 m of the wall, in the passes within 0.66 m;
everywhere else it stayed 0.82 m or more away. Nothing touched anything in all 80 flights.

**The marks:**

1. Met, and only just: 1.297 m lost at the worst for a limit of 1.3 m, nothing touched, 8 of 8.
2. Met: 0.25 m at the most for a limit of 0.5 m.
3. Met: no alarm in 64 flights, nor in the eight flown again. The most the check read is 0.31 m, with doors slamming; it trips at 0.45 m.
4. Met: 0.18 m, as before.

Eight flights of a kind say little about rare cases. With no alarm in 72 flights of a minute or less, the true rate can still be as high as one
flight in 24 (95 % bound), so a partner should run `python -m eval.height_walk` over their own logs before the first flight near a structure.
