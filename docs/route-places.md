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

### First round, 2026-12-31: 80 flights, one of them into the racking

v3 as it was on main, against tuned PX4 (`px4_tuned_v2.params`) flying the same route as a Mission.
Contacts are flights nearer than 0.40 m to anything; "off the line" is the 95th percentile, mean of eight.

| Route | v3: contacts, reached the end | off the line | closest | Tuned PX4: contacts, reached the end | off the line | closest |
| --- | --- | --- | --- | --- | --- | --- |
| `shaft` | 0, 8 of 8 | 0.19 m | 0.92 m | 0, 8 of 8 | 0.34 m | 1.04 m |
| `under_bridge` | 0, 8 of 8 | 0.29 m | 0.84 m | 0, 8 of 8 | 0.40 m | 0.60 m |
| `pipe_steep` | 0, 0 of 8 | 1.07 m | 1.35 m | 0, 0 of 8 | 1.15 m | 1.14 m |
| `stairwell` | 2, 6 of 8 | 0.26 m | 0.29 m | 7, 1 of 8 | 0.44 m | 0.00 m |
| `warehouse_aisles` | 1, 7 of 8 | 0.46 m | in the rack | 3, 5 of 8 | 0.40 m | in the rack |

Three contacts of v3 in warehouse and stairwell, one more than mark 2 allows. Each was followed back to
its cause, and two of the causes were faults of ours:

**The empty bay** (warehouse, seed 7: 1.7 m off the line, into the rack). Outside the aisles the floor is
open, so the centre filter had only the nearer rack to guess a width from: 4.4 m. The aisle is 1.7 m wide,
and the drone came in beside an empty bay. One beam looked through it, the other saw the rack 0.85 m away,
and both said the same thing to a filter that believed in 4.4 m: you are more than a metre off. It moved the
estimate 0.9 m in half a second. From there no width fits any more, so it never learned the true one. The
filter's rule, the smaller of two errors that point the same way, was made for side passages and had no
notion of an error too big to be true. Now it has: where the two walls disagree and even the smaller error
is more than 0.6 m, nothing is corrected (`envs/route_follow/centre.py`, and `observe.py` on the drone).

**Coasting** (stairwell, seed 1: 0.29 m from the wall at the end of a landing). The camera fell silent for
2.2 s as the drone came onto the landing at 0.6 m/s. The target stopped, as it should. The estimate was never
more than 0.17 m wrong, it showed the drone half a metre past the target and still moving, and v3 leaned back
by one degree. The policy sees two inputs that say the camera is silent and for how long, and in training
it learned to trust its position less while they are on. That was right for a bare dead-reckoned
estimate. Since 2026-12-29 the walls correct the estimate through a silence, and since the 30th the target waits, so
letting go is now the worse of the two. The two inputs are now held at zero (`wait.tell: false` in
`route_follow_v3.json`); the network is the same. In the mock, before and after, on the same seeds:

| Set | Crashes, told | not told | Off the line, told | not told |
| --- | --- | --- | --- | --- |
| stairwell, silent 1 to 3 s about every 10 s | 58.1 % | 20.8 % | 0.25 m | 0.24 m |
| random routes, the same silences | 0.0 % | 0.0 % | 0.17 m | 0.14 m |
| `warehouse_aisles` | 1.6 % | 1.6 % | 0.26 m | 0.27 m |
| `under_bridge` | 0.0 % | 0.0 % | 0.33 m | 0.33 m |
| `shaft` | 0.0 % | 0.0 % | 0.14 m | 0.13 m |
| `stairwell` | 14.1 % | 3.1 % | 0.23 m | 0.23 m |
| `none` | 0.4 % | 0.4 % | 0.20 m | 0.19 m |
| `silence` | 10.9 % | 9.8 % | 0.32 m | 0.31 m |
| `random_4` | 18.4 % | 18.0 % | 0.43 m | 0.43 m |
| `storm` | 25.9 % | 26.6 % | 0.53 m | 0.53 m |
| `half_turn` | 1.2 % | 1.2 % | 0.22 m | 0.21 m |
| `exit_8ms` | 0.0 % | 0.0 % | 0.18 m | 0.17 m |
| `corridor` | 0.0 % | 0.0 % | 0.14 m | 0.13 m |
| `tunnel_drift` | 0.0 % | 0.0 % | 0.21 m | 0.21 m |
| `dust` | 0.0 % | 0.0 % | 0.15 m | 0.14 m |

The third contact (stairwell, seed 7: 0.39 m from the stair's inner corner, a centimetre inside the mark) is not a
fault with a cure here. The camera was 0.3 m wrong sideways when the drone left the landing, where one side is
open and the walls cannot say so, and half of that was left at the corner.

**Flown again with both fixes**, the same 40 flights (1 January). The Mission's numbers are those of the first round:

| Route | Touched, v3 then / now / Mission | At the end, v3 then / now / Mission | Off the line, v3 then / now / Mission | Closest now |
| --- | --- | --- | --- | --- |
| `shaft` | 0 / 0 / 0 | 8 / 8 / 8 | 0.19 / **0.15** / 0.34 m | 1.42 m |
| `under_bridge` | 0 / 0 / 0 | 8 / 7 / 8 | 0.29 / **0.29** / 0.40 m | 0.78 m |
| `pipe_steep` | 0 / 0 / 0 | 0 / 0 / 0 | 1.07 / **1.07** / 1.15 m | 1.36 m |
| `stairwell` | 2 / 4 / 7 | 6 / 4 / 1 | 0.26 / **0.26** / 0.44 m | 0.33 m |
| `warehouse_aisles` | 1 / 0 / 3 | 7 / 8 / 5 | 0.46 / **0.25** / 0.40 m | 0.66 m |

| Mark | Verdict |
| --- | --- |
| 1. Nothing touched in the shaft, the pipe and under the bridge | met, 24 of 24 |
| 2. At most 2 of 16 touched in the warehouse and the stairwell, and fewer than the Mission | **missed**: 4 of 16; the Mission 10 of 16 |
| 3. At the end in 7 of 8 on every route | met in the shaft, under the bridge and in the warehouse; **missed in the stairwell** (4); not to be judged in the pipe |
| 4. Nearer the line than the Mission on every route | met |
| 5. 1.0 m from the pipe's wall through the bend | met, 1.36 m |

**The stairwell is a limit of the product as it is, not a fault left to find.** All four contacts are 2 to 7 cm inside our mark of
0.40 m, at the corners of the landings: 0.33 to 0.38 m from the middle of the drone to the wall. The x500's propellers
reach 0.30 m to the side and 0.37 m along its arms, so whether a blade really touched depends on which way the drone faced
in the turn. We count all four. There is 0.35 m to spare on
either side there, the landing is open on one side so the walls cannot say where the drone is, and the camera is 0.1 to
0.3 m wrong by then. The two rounds together are 6 of 16, and nothing in them says that the second was worse than the first but chance.
Stairs as narrow as 1.5 m stay out of what we claim; a beam to each side and one ahead are not enough there.

Under the bridge seed 7 ended 0.55 m from the last point (the mark is 0.50), in the open, with the camera 0.5 m off.

**The older routes**, flown again because the centre filter changed, seeds 1 to 4 each: nothing touched in 28 flights.

| Route | Off the line, 30 December | now |
| --- | --- | --- |
| `corridor_ramp` | 0.13 m | 0.11 m |
| `drift_arched` | 0.14 m | 0.13 m |
| `pipe_narrow` | 0.10 m | 0.09 m |
| `tunnel_bend` | 0.13 m | 0.13 m |
| `there_and_back` | 0.14 m | 0.15 m |
| `tunnel_long`, 300 m | 0.11 m | 0.11 m |
| `tunnel_exit`, the whole flight, most of its worst part in the open | 0.56 m | 0.67 m |

Two of the four windy exits stop 0.7 and 1.2 m from the last point, and three of the four long tunnels 0.6 to 1.4 m short of
it: the same seeds by the same distances (to 0.2 m) as on 30 December. Both are the camera's own error where no wall shows it: in the open,
and along a smooth tunnel.

Neither mark 3 nor mark 5 can be judged in the pipe on the end point: the camera loses about 1.6 m of the way in the
level part, nothing in a smooth pipe shows it, and both controllers end 0.6 to 1.6 m short. Mark 5 holds
(1.35 m through the bend). Coming out of the bend both are about 1.1 m off the line, for the same reason.
v3's centre filter then takes it out (0.18 m off in the climb, 95 %, mean), and the Mission climbs the whole
35 m a metre off the middle (1.03 m).
