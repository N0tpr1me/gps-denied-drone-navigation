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
noise on every reading, a scale off by 3 % for the whole flight, and a steady 0.004 rad/s at rest
(1 cm/s from 2.5 m up). No log of a real flow sensor has been looked at yet.

Three floors (`flow_*_at_engage` for the module, `flow_*_at_hover` for tuned PX4):

| Profile | Floor |
| --- | --- |
| `flow` | something to see everywhere |
| `flow_blank` | nothing to see for 6 s, 20 s into the hold |
| `flow_water` | water running at 0.3 m/s along the wall and 0.05 m/s toward it, and blank for up to 3 s about every 20 s |

## Pass marks, written before the first flight

Gazebo, `wall1m_wind_8ms` (the benchmark: 1 m from the wall, 8 m/s, 60 s), seeds 1 to 8, v24 with
its forward rangefinder against tuned PX4 (`px4_tuned_v2.params`, which does not use a forward
rangefinder to hold). A drone with no place to go by cannot stay put along the wall, so the marks are
about the wall itself:

1. **v24 touches nothing** (0.40 m, true position) in the 24 flights, whatever it hands back to.
2. **v24 keeps its distance**: the 95 % distance error to the wall, averaged over 8 seeds, is at most
   0.30 m on the good floor, and lower than tuned PX4's on every floor.
3. **On the good floor nothing trips**: 8 of 8 flights hold to the end.
4. **Along the wall v24 drifts no more than tuned PX4** on the good floor (median of 8, within
   0.3 m). It has nothing to do better with.

Written down, not marked: how far each drifts along the wall on water, and what the module says.

## Results

To come.
