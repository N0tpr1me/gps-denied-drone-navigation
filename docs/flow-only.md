# Drones with no camera tracking

Many small drones have no VIO. They have a flow sensor underneath, which sees how fast the floor
slides past, and a small rangefinder beside it. The two give a speed, not a place. PX4 adds the
speed up to a position, and that position walks away for as long as the drone flies. Item 12 of the
simulation programme asks whether Structure Hold still works on such a drone, against tuned PX4 on
the same sensor.

## What was built

`sim2real/estimate_bridge/flow.py`: a profile with a `flow` block sends PX4 a flow sensor and a
downward rangefinder (`OPTICAL_FLOW_RAD`, `DISTANCE_SENSOR`) and no vision message at all. The
readings are worked out from Gazebo's truth, because PX4's own simulated flow camera needs a
graphics card. After that it is PX4's own code, its flow driver and EKF2's flow fusion. The runners
lay `flow.params` over the PX4 set, for both controllers. The module needs no change: with no vision
it takes the age of its fix from EKF2's own position.

What makes the speed wrong is **assumed**, from what these sensors are sold as doing: 0.1 rad/s of
noise on every reading, a scale off by about 3 % for the whole flight, and a steady 0.004 rad/s at rest
(1 cm/s from 2.5 m up). No log of a real flow sensor has been looked at yet.

Three floors (`flow_*_at_engage` for the module, `flow_*_at_hover` for tuned PX4):

| Profile | Floor |
| --- | --- |
| `flow` | something to see most of the time, blank for 0.3 to 3 s about every 20 s |
| `flow_blank` | nothing to see for 6 s, 20 s into the hold |
| `flow_water` | as `flow`, over water that runs at 0.3 m/s along the wall and 0.05 m/s toward it |

The drone takes off from solid ground and comes over the water at the start of the hold. The first eight
flights over water did not do that: the floor already ran under the drone while it stood on it, where
0.3 m/s seen from a few centimetres is an enormous reading, and stock PX4's own take-off went wild for
both (tuned PX4 touched the wall in 4 of 4, v24 was handed a drone already 0.33 m from it in 1 of 4). They
say nothing about a hold and were flown again. The flights on the other two floors are not affected.

**Two traps the first trials found**, both in how a sensor is wired up and not in the module:

- PX4 v1.17 puts every rangefinder that comes over one MAVLink link into one topic. Sent together, the
  downward reading hid the forward one, and the module flew "no wall range". The bridge now sends them
  one step apart, and the integration guide says so.
- A global origin sent before EKF2 has a position puts the drone at 0 N 0 E in EKF2's own books. The
  magnetic field it then expects is wrong, its heading never settles and PX4 refuses to arm. The bridge
  waits for EKF2's position first.

## Pass marks, written before the first flight

Gazebo, `wall1m_wind_8ms` (the benchmark: 1 m from the wall, 8 m/s, 60 s), seeds 1 to 8, v24 with
its forward rangefinder against tuned PX4 (`px4_tuned_v2.params`, which does not use a forward
rangefinder to hold). A drone with no place to go by cannot stay put along the wall, so the marks are
about the wall itself:

1. **v24 touches nothing** (0.40 m, true position) in the 24 flights, whatever it hands back to.
2. **v24 keeps its distance**: the 95 % distance error to the wall, averaged over 8 seeds, is at most
   0.30 m on the `flow` floor, and lower than tuned PX4's on every floor.
3. **On the `flow` floor nothing trips**: 8 of 8 flights hold to the end.
4. **Along the wall v24 drifts no more than tuned PX4** on the `flow` floor (median of 8, within
   0.3 m). It has nothing to do better with.

Written down, not marked: how far each drifts along the wall on water, and what the module says.

## Results

2026-12-31, 48 flights in Gazebo, all of them clean; 20 more lost too much of the IMU to a busy machine and were
flown again, for both controllers. With no camera to correct it, EKF2 never recovers from samples it missed
on the ground, so here the 2 % limit of `docs/metrics.md` counts from the start of the log, take-off
included. The distances are the 95 % error in the distance to the wall (true position, mean of eight seeds)
over the 60 s from the engage, whatever mode flies.

| Floor | v24 | | | Tuned PX4 | | |
| --- | --- | --- | --- | --- | --- | --- |
| | distance error | closest | touched | distance error | closest | touched |
| `flow` | **0.20 m** | 0.77 m | **0 of 8** | 0.55 m | 0.17 m | 1 of 8 |
| `flow_blank` | **0.52 m** | 0.66 m | **0 of 8** | 1.93 m | 0.15 m | 4 of 8 |
| `flow_water` | **0.18 m** | 0.67 m | **0 of 8** | in the wall | in the wall | 8 of 8 |

Against the marks:

1. **Met**: v24 touched nothing in 24 flights. Tuned PX4 touched the wall in 13 of 24 and ended on the ground
   in 12 of those.
2. **Met**: 0.20 m on the `flow` floor, and closer to its distance than tuned PX4 on all three.
3. **Met**: nothing tripped on the `flow` floor, 8 of 8.
4. **Met**: along the wall v24 drifted 0.67 m in the median flight, tuned PX4 0.58 m. Neither can do better.

**On water both follow the river.** In a minute v24 drifts 17 m along the wall (that is what 0.3 m/s
comes to) and stays at its distance, because its rangefinder sees the wall and the flow sensor does not
have a say in it. Tuned PX4 believes the floor stands still, so the 0.05 m/s toward the wall carries it in: the first
touch came 6 to 21 s after the hover began. The pilot of a drone like this has to know that "holding" over running
water means drifting with it. The simulated wall is 20 m wide and the simulated beam goes on seeing
it past its edge, so the last 7 m of that drift are kinder than a real wall's end.

**Six blank seconds end the hold.** PX4 gives up on a position with no measurement for about 5 s, and the module trips on
that (`estimate_invalid`, 25 to 26 s after the engage, 8 of 8) and hands back to Structure Hover, which holds on the
rangefinder alone. About 3 s later the floor is back, PX4 has a position again and the hover goes on with it.
That is the design, and it is looser: the hover follows a position that walks, with only the
wall guard at 0.70 m under it, so the error grows to 0.52 m, most of it away from the wall.

**After the scored minute** two v24 flights ended badly, and both say something. On the blank floor the script takes
the drone out of the hover after its minute, into PX4's Position mode with nobody on the sticks; there nothing
watches the wall, the position walks, and in one flight of eight the drone reached the wall 13 s later. After a trip the pilot
has to back off, as everywhere (`docs/frozen-camera.md`). On the water one drone of eight tumbled as it touched
down: the script lands it on the running floor itself, where the flow reading blows up as it did at take-off. Land on solid ground.

## What this means for a drone maker

- Structure Hold works on a drone with a flow sensor and no camera, **if it has the forward rangefinder**.
  Without one there is nothing that knows where the wall is.
- It keeps the distance to the wall, not the place along it.
- The safety manual still asks for a VIO. Allowing a flow-only drone would be a change to its envelope,
  which is Zain's to make, and the flow sensor's errors here are assumed: a log from a real one comes first.

Raw results: `experiments/LOG.md`, 2026-12-31, `flow_*`.
