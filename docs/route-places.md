# Five real places for Route Follow: warehouse, bridge, water pipe, shaft, stairwell

Written 2026-12-31, items R3, R4, R5, R6 and R8 of the simulation plan. The pass marks below were
written before the first Gazebo flight.

## The places

| Route file | What it is | What makes it hard |
| --- | --- | --- |
| `warehouse_aisles` | up one aisle 1.7 m wide, across and down the next, 50 m, 2.7 m up | bays that are empty: a side beam looks through into the next aisle |
| `under_bridge` | between two girders under a deck, down, round a pier, out from under the edge | a roof and no floor in reach, then 8 m/s of wind from the side in one metre |
| `pipe_steep` | a 5.5 m water pipe, 45 m level, then 35 m up at 45 degrees | dark and wet: a quarter of the rangefinder readings lost to spray, a fifth short, and the camera loses 1.5 m of the way along in the level part |
| `shaft` | 3.5 m across, 35 m straight up and straight down again | 2 to 4 m/s of draught coming up; nothing ahead to steer along |
| `stairwell` | four flights 1.5 m wide at 32 degrees, two floors up | a turn of 180 degrees on every landing, 0.35 m to spare on either side |

The first, second and last are not tunnels, so they are built of solid boxes
(`sim2real/route_follow/scenes.py`, `kind: open` in the route file). Distances to the boxes are
exact, the rangefinders are traced against them, and as on the other routes a contact is judged on
the true position, 0.40 m from anything.

## What had to be built

**Straight up.** No route policy has trained on a slope over 10 degrees, and one that flies along a
plumb line has no "ahead" to look along. So a stretch steeper than 30 degrees is flown as a hover
whose hold point climbs or sinks: the route's frame stays level, facing the way the stretch goes (or
the way the one before it went, up a plumb shaft), the speed the policy sees is the one relative to
the moving point, and the target rests for at least a second at both ends. Nothing is retrained.
(`envs/route_follow/routes.py` "Shafts and steep pipes", `env.py` `_observe`.)

**The centre filter in a shaft.** The up and down beams look along a shaft, so they no longer say
where its middle is. The forward beam does: in a round or square shaft the wall in front belongs as
far away as the side walls. In a steep pipe the up and down beams still cross it, at a slant.

**Tight corners at rest.** The first stairwell flights in the mock all touched the outer wall of the
first landing (6 of 6), and not for want of a good estimate (it was within 0.1 m): v3 swings about
0.35 m wide on a 90 degree corner it flies through, and two such corners 1.7 m apart add up. It has
never trained on legs that short. A turn past 45 degrees beside a leg shorter than 2 m is now made at
rest, as turns past 100 degrees already were. None of the older routes has such a corner.

**The mock flies the same files.** `eval/route_places.py` puts the training env on a route file: the
file's walls or boxes, its wind and its fog, many drones at once
(`eval/configs/route_places.yaml`).

## Pass marks for Gazebo

v3 with its centre filter, guard and waiting target against tuned PX4 flying the same route as a
Mission, seeds 1 to 8 each, estimate profile `route_vio` (`route_pipe` in the pipe). A flight counts
only if the simulator kept up (docs/route-follow.md).

1. **Shaft, pipe, bridge:** v3 touches nothing in 24 flights.
2. **Warehouse and stairwell**, where there is 0.45 and 0.35 m to spare and the camera's position can
   jump by up to 2 m: v3 touches in at most 2 of 16, and in fewer than tuned PX4.
3. v3 reaches the end in at least 7 of 8 flights on every route.
4. v3's distance off the line (95th percentile, mean of the flights) is lower than tuned PX4's on
   every route.
5. **Pipe:** v3 keeps 1.0 m from the wall through the bend, with the camera 1.5 m short.

## Results

To come.
