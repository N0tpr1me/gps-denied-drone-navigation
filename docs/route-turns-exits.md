# Turns on the spot and tunnel exits into the wind

The route policy v2 flew in Gazebo on 2026-12-25 (`docs/route-scenarios.md`) and failed two things:
it hit the wall where a route doubles back (4 of 8 flights) and never got out of a tunnel into an
8 m/s side wind (0 of 8). This page says why, what was changed, and how the next policy flies.

**In short (2026-12-28, 56 Gazebo flights).** `route_follow_v3` makes the half turn (no wall contact in 8 flights) and
flies out into the side wind to the end of the route (8 of 8). On the four benchmark routes it touched nothing in 32
flights, where v2 touched once and the tuned PX4 Mission four times. In 300 m of tunnel it touched in 2 of 8 (v2 3, the
Mission 7). Two marks are missed: on `there_and_back` it is further off the line than the Mission, and in the
narrow pipe further than v2. It is tracked, not released.

## Why it failed

Both failures come back in the mock on the same two routes, so they were traced there.

**The half turn: the view flipped.** Everything the policy reads is written along the route. The
direction came from the target to a point 1 m further on, and half a metre before the turning point
of a route that doubles back that direction flips by 180 degrees from one step to the next. Error,
speed and heading all changed sign at once, in the middle of a flight. 58 of 64 mock flights hit the
wall, every one at the turn.

**The exit: nothing said how hard the air pushed.** To stand still in a side wind a drone has to lean
into it, and how far depends on the wind. v2 remembers 0.04 s and has no input for it, so the only
thing that made it lean was being off the line: it settled 1 to 2.5 m downwind. In the mock all 48
flights lost the target that way, 26 to 33 m along, as in Gazebo.

## What changed

**A sharp turn is made at rest** (`envs/route_follow/routes.py`). Past 100 degrees the target stops on
the joint, waits while the route's direction swings round at 45 degrees a second (4 s for a half
turn), and sets off again. The policy never sees past the stop, so a route that doubles back is an
end and a new start, both of which v2 already flew. Corners up to 100 degrees are flown through as
before. This is in the route and not in the network.

**The push of the air is an input** (`PushInput` in `envs/route_follow/config.py`). A quadrotor's
rotors push along one axis only, so what its accelerometer reads across that axis is the air pushing
on it. Smoothed over 0.4 s and turned to the route's direction, that is two more inputs (40 in all).
It comes from the IMU every drone has and owes nothing to the position estimate, so a drifting camera
does not disturb it, as it would a term that adds up the position error.

**Training meets both** (`RouteGen`): sharp turns and half turns on some routes, and routes that leave
the tunnel at a joint into wind from any side (`open_air`, 0 to 10 m/s and gusts), the way the Gazebo
world does it. All off by default: earlier configs fly the same routes.

## Pass marks, written before the first scored flight

Eight seeds a route in Gazebo, against the tuned PX4 Mission's flights already on record
(`docs/route-scenarios.md`): the same routes, wind, estimates and scorer, and the same rule for
flights a busy machine spoiled.

1. `there_and_back`: no wall contact in 8 flights, mean cross-track p95 under the Mission's 0.33 m.
2. `tunnel_exit`: 8 of 8 reach the end, none touches the rim or the ground, and the furthest off the
   line within 5 m of the exit is under the Mission's 0.41 m (mean of eight).
3. The four benchmark routes: no more than v2's 1 contact in 32, and on no route a mean cross-track
   p95 more than 10 % over v2's.
4. `tunnel_long`: no more contacts than v2's 3 of 8. Its trouble is the estimate, which nothing here
   touches.

Which of the three training seeds flies is settled in the mock first
(`eval/configs/route_follow_turns_exits.yaml`): the fewest crashes over its ten sets.

## The first candidate steered the wrong way

The seed with the fewest crashes in the mock was the third. In Gazebo it made its first four half turns and
its first four exits without a contact, and then left the narrow pipe on the first of four flights:
the position estimate jumped 1.2 m to the left, and the drone, 0.2 m left of the middle by then, went
further left, through the wall. The flights were stopped there to find out why.

Asked directly, with a position error swept from side to side in still air, the network answers every error to the
right by steering back. To the left it steers back only up to about a metre; further out it steers away. So does the first seed,
the second barely answers there, and neither does v2, which all three started from. Nothing in the task tells
left from right, so this is an accident of training that no input or route asked for.

**The fix** (`training/mirror_policy.py`): the policy is made symmetric after training. Its command is the mean of
what the network says and what it says about the same scene in a mirror, mirrored back. That is
still one plain network, twice as wide, in the same ONNX graph, and a test holds it to the mirror exactly. The
same sweep now steers back everywhere. `route_follow_v3` is the third seed, made symmetric.

## In the mock

256 routes a set, true position, with the PD that follows the estimate as the yardstick. Cross-track p95, then the
share of flights that crashed (a wall, or more than 3 m from the target).

| Set | v2 | seed 3 as trained | v3 (seed 3, symmetric) | PD |
| --- | --- | --- | --- | --- |
| Half turns | 0.31 m, 2.3 % | 0.26 m, 2.3 % | 0.26 m, 1.2 % | 0.33 m, 5.5 % |
| Turns of 90 to 150 degrees | 0.32 m, 4.7 % | 0.23 m, 1.6 % | 0.24 m, 1.2 % | 0.35 m, 6.6 % |
| Out of the tunnel, up to 4 m/s | 0.40 m, 0.8 % | 0.20 m, 0.8 % | 0.21 m, 0.4 % | 0.28 m, 2.0 % |
| Out of the tunnel, 8 m/s | 0.95 m, 33.6 % | 0.25 m, 0.8 % | 0.24 m, 0.0 % | 0.37 m, 2.0 % |
| Out of the tunnel, 10 m/s, no rangefinders | 1.12 m, 44.7 % | 0.28 m, 0.4 % | 0.26 m, 0.0 % | 0.42 m, 2.0 % |
| Corridors, no rangefinders | 0.23 m, 2.0 % | 0.26 m, 0.8 % | 0.22 m, 1.2 % | 0.31 m, 4.3 % |
| Corridors | 0.21 m, 0.0 % | 0.21 m, 1.6 % | 0.22 m, 0.8 % | 0.32 m, 2.7 % |
| Tunnels, no rangefinders | 0.22 m, 0.8 % | 0.24 m, 2.3 % | 0.23 m, 0.8 % | 0.32 m, 3.1 % |
| Tunnels | 0.19 m, 0.4 % | 0.20 m, 0.8 % | 0.21 m, 0.4 % | 0.31 m, 5.1 % |
| Narrow pipes (0.8 to 1.1 m radius) | 0.17 m, 3.9 % | 0.17 m, 7.0 % | 0.17 m, 5.5 % | 0.26 m, 22.8 % |
| **All ten** | 0.41 m, 9.3 % | 0.23 m, 1.8 % | **0.23 m, 1.1 %** | 0.33 m, 5.6 % |

- The turn made at rest already rescues v2: on `there_and_back` it hit the wall at the turn in 58 of 64 mock
  flights before the change and in none of 48 after it, without any retraining. The exits needed the new
  input and the training.
- Symmetry lowered the crashes of all three seeds (2.5, 4.1 and 1.8 % over the ten sets to 1.6, 2.0 and
  1.1 %) and left the cross-track error where it was.
- In narrow pipes v3 touched a wall in 14 of 256 flights and v2 in 10, which chance can do. On the other sets v2 was
  good at, it is level or up to 0.02 m further off the line.
- A second training part did not help: 500 more iterations with more narrow pipes (radius 0.8 to
  1.6 m) followed the line at most 5 % closer and crashed more on every seed.

## In Gazebo

Flown 2026-12-28 in the cloud, seeds 1 to 8 on each route, two flights at a time. The most IMU samples a scored flight
lost is 1.3 % and the slowest ran at 0.93 of real time, so none is void; one flight that never took off (a lost
MAVLink packet, now asked for again) was flown once more. v2 and the Mission are the flights of 2026-12-25 and 2026-11-10
(`docs/route-scenarios.md`). Cross-track p95 is the mean over flights without a contact, then the worst flight.

| Route | Controller | Cross-track p95, mean / worst | Closest to a wall | Finished | Wall contacts |
| --- | --- | --- | --- | --- | --- |
| `there_and_back` | v3 | 0.40 / 0.74 m | 0.46 m | 7 of 8 | **0** |
| | v2 | 0.60 / 0.97 m | past the wall | 3 of 8 | 4 |
| | tuned PX4 Mission | **0.33** / 0.74 m | 0.31 m | 6 of 8 | 1 |
| `tunnel_bend` | v3 | **0.30** / 0.40 m | 0.95 m | 8 of 8 | 0 |
| | v2 | 0.33 / 0.76 m | 0.58 m | 7 of 8 | 0 |
| | tuned PX4 Mission | 0.39 / 0.72 m | 0.60 m | 8 of 8 | 0 |
| `corridor_ramp` | v3 | **0.29** / 0.49 m | 0.98 m | 8 of 8 | 0 |
| | v2 | 0.32 / 0.52 m | 0.89 m | 8 of 8 | 0 |
| | tuned PX4 Mission | 0.32 / 0.51 m | 0.33 m | 7 of 8 | 1 |
| `pipe_narrow` | v3 | 0.29 / 0.38 m | 0.45 m | 8 of 8 | **0** |
| | v2 | **0.22** / 0.44 m | 0.11 m | 7 of 8 | 1 |
| | tuned PX4 Mission | 0.32 / 0.45 m | 0.15 m | 6 of 8 | 2 |
| `drift_arched` | v3 | **0.25** / 0.42 m | 0.60 m | 8 of 8 | 0 |
| | v2 | 0.36 / 1.05 m | 0.53 m | 6 of 8 | 0 |
| | tuned PX4 Mission | 0.32 / 0.55 m | -0.11 m | 6 of 8 | 1 |

"Finished" also asks for an end within 0.5 m of the last waypoint, on the true position.

| Out into 8 m/s | Reached the end | Cross-track p95 inside | Furthest off within 5 m of the exit | Rim or ground |
| --- | --- | --- | --- | --- |
| v3 | **8 of 8** | 0.16 (0.29) m | 0.40 (1.36) m | 0 |
| v2 | 0 of 8 | 0.19 (0.40) m | 1.31 (1.55) m | 0 |
| tuned PX4 Mission | 8 of 8 | 0.17 (0.25) m | 0.41 (1.47) m | 0 |

Mean of eight, worst in brackets. Outside, both v3 and the Mission end 0.2 to 1.8 m from the true end, because the GPS comes
back up to 1.5 m off and EKF2 moves to it. That is the receiver's error, not the wind.

| 300 m of tunnel | Wall contacts | Cross-track p95, mean of all eight / worst |
| --- | --- | --- |
| v3 | **2 of 8** | 0.77 / 1.27 m |
| v2 | 3 of 8 | 0.75 / 1.65 m |
| tuned PX4 Mission | 7 of 8 | 1.01 / 1.77 m |

### Against the marks

1. `there_and_back`: **half met.** No contact in 8, but 0.40 m against the Mission's 0.33 m. Eight
   Mission flights flown the same evening came out as the recorded ones (0.33 m, one contact). Over all eight seeds, the
   contact flight included, it is 0.40 against 0.38 m, and measured on the estimate each one was following 0.29 against 0.28 m: the two
   follow alike, and the rest is the estimate. The gap is mostly seed 3 (0.74 against 0.28 m), where the
   estimate jumps 0.8 m along the route just as v3 holds at the end.
2. `tunnel_exit`: **met**, the last part of it only just: 0.40 against 0.41 m is level, not better.
3. The benchmark routes: **met but for the narrow pipe.** No contact in 32 and closer to the line than v2 on three routes,
   but 0.29 against 0.22 m in `pipe_narrow`.
4. `tunnel_long`: **met**, 2 contacts against 3. The position estimate was 2.2 and 1.4 m off on those two (p95 of the flight).

**Why it is looser in the narrow pipe.** v2 was flown there again beside it, on the same eight seeds, and came out as before:
0.21 m, and into the pipe's end wall on seed 6. So the difference is the policy and not chance. When the
estimate is wrong by 0.3 m, v2 settles 0.2 m off the middle, because it lets its rangefinders
overrule a third of the error; v3 settles nearly the whole 0.3 m off. The likely reason is its training: it met side
branches and uneven drifts, where the walls do not say where the middle is, and v2 never did. The other side of it is
seed 6, where the estimate jumps 1.2 m to the left: v2 surged 0.7 m past the end of the pipe, 0.10 m from the wall, and v3
stayed 0.45 m clear.

### What is next

- Lean on the rangefinders again in narrow pipes without losing the side branches: more pipes in training with the estimate
  further off, judged on `pipe_narrow` against v2's 0.22 m.
- 300 m of tunnel stays a problem of the estimate, not of the follower.

*Both done on 2026-12-29 without training: a small filter in front of v3 keeps the estimate to the middle of the
passage with the rangefinders. No contact in 56 flights, 0.12 m in the narrow pipe and 0.11 m in the 300 m
tunnel (`docs/route-centre-filter.md`).*
