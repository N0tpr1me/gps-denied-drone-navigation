# Route scenarios in Gazebo: the policy flies, and three new routes

Until now only the tuned PX4 Mission had flown routes in Gazebo (`docs/route-follow.md`, "The
8-seed baseline"); the route policy v2 had only flown in the mock. This page closes that gap with a
test link, flies v2 on the four benchmark routes, and adds three routes that ask something the four
do not. v2 is a mock-trained candidate and stays one: nothing here releases it.

**In short (2026-12-25, 80 flights).** v2 flies in Gazebo without a change. On the four benchmark
routes it touched a wall in 1 of 32 flights where the tuned PX4 Mission touched in 4, about as close to the line.
In 300 m of tunnel it touched in 3 of 8 against 7 of 8. It cannot do the other two: it swings into the wall
where a route doubles back (4 of 8 against 1 of 8), and it never got through a tunnel's exit into an 8 m/s side
wind (0 of 8 against 8 of 8). Both are things it never met in training.

## The link

`sim2real/route_follow/policy_flight.py` runs inside the SITL image and does what a PX4 module would:
83 times a second it reads PX4's own estimate, works out where the target is on the route, runs the
network and sends body rates and thrust to PX4's stock rate controller in Offboard. The route, the
wind, the estimate and the score are the Mission's.

```
python -m sim2real.route_follow.run_mission --label v2_mission_routes --seeds 1 2 3 4 5 6 7 8 \
    --policy training/policies/route_follow_v2.onnx --params eval/baselines/px4_tuned_v2.params
```

- **Its inputs are the training env's**, rebuilt in NumPy (`observe.py`); a test compares all 38 with
  the env's own on random routes.
- **Its five rangefinders are computed**, on the true position against the route's exact walls with
  the mock's noise and stray readings: the walls in Gazebo are drawn, not solid, so there is nothing
  for a simulated sensor to hit. PX4 Mission has no use for such sensors, so this is also a
  comparison of what the two can use, not of the control alone. `--no-ranges` flies v2 without them.
- **What it is not:** the product. A route policy that earns it would be compiled into the module, as
  Structure Hold's is. The MAVLink link costs a few milliseconds each way and, on a busy machine, a
  late tick now and then (`link` in each flight's summary counts them).

## The three routes

| Route | What it asks | Estimate |
| --- | --- | --- |
| `tunnel_long`: 300 m of round tunnel 3 m across, almost straight, at 1.5 m/s | Error grows with distance. The longest route before was 33 m | `route_long`: 0.4 % of the distance, what real VIO does at walking pace (`docs/vio-fit.md`) |
| `tunnel_exit`: 20 m of calm tunnel, then 30 m in the open with 8 m/s and gusts from the side | The wind arrives within a metre, with the tunnel's rim beside the drone; then GPS comes back 1.5 m off | `route_exit`: `route_vio` with an RTK receiver that sees the sky only outside |
| `there_and_back`: 25 m into a corridor, a turn on the spot, 25 m back, past a side tunnel on either hand | A half turn (v2 trained on corners up to 90 degrees), openings where a side rangefinder loses the wall, and an end that is the start | `route_vio` |

Eight seeds each, tuned PX4 Mission and v2: 48 flights, beside v2's 32 on the benchmark routes.

**Not modelled:** the walls are smooth and the same all along, a VIO that finds its way back to a place
it has seen (loop closure), and a tunnel's effect on the compass.

## Pass marks, written before the first scored flight

On the **benchmark routes**, against the Mission's 32 flights of November (0.32 to 0.39 m cross-track,
4 wall contacts, 27 of 32 completed):

1. v2 touches a wall in fewer flights than 4 of 32.
2. Its mean cross-track p95 is lower on each of the four routes.

On `tunnel_long`:

3. v2 touches the wall in none of 8 flights, and its mean cross-track p95 is lower than the Mission's.

On `tunnel_exit`:

4. v2 touches neither the rim nor the ground in any of 8 flights and flies on through the GPS's
   return to the end.
5. Within 5 m of the exit it strays less from the line than the Mission (`exit_cross_track_max_m`, mean
   of eight).

On `there_and_back`:

6. v2 touches no wall in 8 flights and its mean cross-track p95 is lower than the Mission's. How far from
   the start each one lands is reported, not marked: both only know what the estimate tells them.

## Results

Flown 2026-12-25 in the cloud. Up to eight flights ran at once at first and starved PX4 of IMU
samples (`docs/metrics.md`, "Gazebo flights a busy machine spoiled"); every flight over the 2 % limit was
flown again, ours and the Mission's alike, whatever its result. Cross-track p95 in metres is the
mean over the flights without a wall contact, as in the November baseline, then the worst flight.

### The four benchmark routes

| Route | Controller | Cross-track p95, mean / worst | Closest to a wall | Finished | Wall contacts |
| --- | --- | --- | --- | --- | --- |
| `tunnel_bend` | v2 | **0.33** / 0.76 m | 0.58 m | 7 of 8 | 0 |
| | tuned PX4 Mission | 0.39 / 0.72 m | 0.60 m | 8 of 8 | 0 |
| `corridor_ramp` | v2 | 0.32 / 0.52 m | 0.89 m | 8 of 8 | **0** |
| | tuned PX4 Mission | 0.32 / 0.51 m | 0.33 m | 7 of 8 | 1 |
| `pipe_narrow` | v2 | **0.22** / 0.44 m | 0.11 m | 7 of 8 | **1** |
| | tuned PX4 Mission | 0.32 / 0.45 m | 0.15 m | 6 of 8 | 2 |
| `drift_arched` | v2 | 0.36 / 1.05 m | 0.53 m | 6 of 8 | **0** |
| | tuned PX4 Mission | **0.32** / 0.55 m | -0.11 m | 6 of 8 | 1 |
| All four | v2 | | | **28 of 32** | **1** |
| | tuned PX4 Mission | | | 27 of 32 | 4 |

Mark 1 is met: 1 contact against 4. Mark 2 is not: v2 is closer to the line on two routes, level on
one and further off on `drift_arched`, where one flight ran 1.05 m wide in the widest part. The mock's
network flies in Gazebo without a change, which was the first question. What it gains is what the
rangefinders are for: it follows the same drifting estimate and keeps off the walls all the same.

### There and back

| Controller | Cross-track p95, mean / worst | Closest | Finished | Wall contacts |
| --- | --- | --- | --- | --- |
| v2 | 0.60 / 0.97 m | past the wall | 3 of 8 | **4 of 8** |
| tuned PX4 Mission | **0.33** / 0.74 m | 0.31 m | 6 of 8 | 1 of 8 |

Mark 6 is missed on both counts. All four of v2's contacts, and the closest moment of
all eight flights, are in the same place: the far end, in the seconds after the route doubles back.
The drone swings 1.0 to 1.7 m to one side there while the position estimate is right to within
0.3 m, so this is the policy and not the drift. It trained on corners of the mock's route generator
and never on a turn on the spot, where the direction of the route, which its inputs are measured
along, flips by 180 degrees in one step. The corridor leaves 1.1 m to each side. The Mission stops and comes back
down the middle; its one contact is drift (0.6 m at 44 s, seed 6). Until a policy has trained on
it, a route that doubles back needs a stop and a new route from there, not one route through the
turn.

### Out of the tunnel into the wind

Mean over eight flights, worst in brackets:

| Controller | Reached the end | Cross-track p95 inside | Furthest off within 5 m of the exit | Furthest along | Rim or ground |
| --- | --- | --- | --- | --- | --- |
| v2 | **0 of 8** | 0.19 (0.40) m | 1.31 (1.55) m | 28 to 33 m of 50 | 0 |
| tuned PX4 Mission | 8 of 8 | 0.17 (0.25) m | **0.41** (1.47) m | 50 m | 0 |

Marks 4 and 5 are missed. Inside the tunnel the two are alike. Outside, v2 is pushed 1 to 2.5 m downwind and stays
there: it has met wind only as a draught along the tunnel, up to 3 m/s with gusts to 5, it has no
memory of a steady push from the side, and nothing in its inputs says how hard the air is
pushing. Then the GPS comes back 1.5 m off and EKF2 moves toward it, so v2 is told it is further
off still. Every flight ended on the harness's own stop, 3 m from the target on the estimate, and landed there. The
Mission flies on to the end of the route on every seed. It ends 0.4 to 1.6 m from the true end,
which is the GPS's error and the drift, not the wind.

**A tunnel exit is outside what this route policy can do.** In a build that used it, stock PX4 would have to
take over before the exit.

### 300 m of tunnel

| Controller | Wall contacts | Cross-track p95, mean of all eight / worst | Within 0.5 m of the true end | Position estimate off by, at worst |
| --- | --- | --- | --- | --- |
| v2 | **3 of 8** | **0.75** / 1.65 m | 1 of 8 | 1.4 to 2.8 m |
| tuned PX4 Mission | 7 of 8 | 1.01 / 1.77 m | 0 of 8 | 1.4 to 2.8 m |

Mark 3 is half met: v2 is closer to the line than the Mission, but it touches in 3 of 8 flights and the mark was none.
One of the three ended 183 m in, on the harness's stop. The cause is the same for both controllers: over 300 m the camera's
position wanders 1.4 to 2.8 m, and a drone of this size has 1.1 m of room on each side. The Mission follows
the estimate into the wall. v2 feels the wall coming on its rangefinders and mostly stays off, but
its target is still in the wrong place: its three contacts came with the estimate 1.4 to 1.9 m off.

A tunnel this long needs the estimate corrected on the way (the tunnel's own walls would do for
the two directions across it), not a better follower.

### What this means for the next route policy

Training, before any new flight here: turns up to 180 degrees with a stop, wind from the side up to 8 m/s with
a tunnel's end to leave through, and something in the inputs that carries a steady push (v2 remembers
3 steps, 0.04 s). None of it is started. Whatever comes out has to pass these seven routes against the same
Mission flights.

*Done on 2026-12-28: `docs/route-turns-exits.md`. v3 makes the half turn at rest, reads how hard the air pushes, and
was flown on these seven routes. The long tunnel is since 2026-12-29: `docs/route-centre-filter.md`, no contact in 8.*
