# Turns on the spot and tunnel exits into the wind

The route policy v2 flew in Gazebo on 2026-12-25 (`docs/route-scenarios.md`) and failed two things:
it hit the wall where a route doubles back (4 of 8 flights) and never got out of a tunnel into an
8 m/s side wind (0 of 8). This page says why, what was changed, and how the next policy flies.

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

## In the mock

256 routes a set, true position, the PD that follows the estimate as the yardstick. Cross-track p95,
then the share of flights that crashed (a wall, or more than 3 m behind the target). v3 is the seed
that flies; the two others are in `experiments/LOG.md`.

| Set | v2 | v3 | PD |
| --- | --- | --- | --- |
| Half turns | 0.31 m, 2 % | 0.26 m, 2 % | 0.33 m, 5 % |
| Turns of 90 to 150 degrees | 0.32 m, 5 % | 0.23 m, 2 % | 0.35 m, 7 % |
| Out of the tunnel, up to 4 m/s | 0.40 m, 1 % | 0.20 m, 1 % | 0.28 m, 2 % |
| Out of the tunnel, 8 m/s | 0.95 m, 34 % | 0.25 m, 1 % | 0.37 m, 2 % |
| Out of the tunnel, 10 m/s, no rangefinders | 1.12 m, 45 % | 0.28 m, 0 % | 0.42 m, 2 % |
| Corridors, no rangefinders | 0.23 m, 2 % | 0.26 m, 1 % | 0.31 m, 4 % |
| Corridors | 0.21 m, 0 % | 0.21 m, 2 % | 0.32 m, 3 % |
| Tunnels, no rangefinders | 0.22 m, 1 % | 0.24 m, 2 % | 0.32 m, 3 % |
| Tunnels | 0.19 m, 0 % | 0.20 m, 1 % | 0.31 m, 5 % |
| Narrow pipes (0.8 to 1.1 m radius) | 0.17 m, 4 % | 0.17 m, 7 % | 0.26 m, 23 % |

The turn alone already rescues v2: on `there_and_back` in the mock it hit the wall at the turn in 58 of
64 flights before the change and in none of 48 after it, without any retraining. The exits needed
the new input and the training.

**What it costs.** In narrow pipes v3 touched a wall in 18 of 256 flights and v2 in 10. Chance alone
could do that, but the other two seeds touched in 23 and 31, so it is probably real. Why is not
known. On the plain corridors and tunnels v3 is level with v2 or up to 11 % further off the line.

**A second part did not help.** All three seeds trained for 500 more iterations with more narrow
pipes (radius 0.8 to 1.6 m). They follow the line at most 5 % closer and crash more often (4.3 %
of flights over the ten sets against 2.8 %), in the pipes no less than before. So the first part flies.
