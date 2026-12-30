# Keeping to the middle of a long tunnel

The route policy v3 flew in Gazebo on 2026-12-28 (`docs/route-turns-exits.md`) and left two weak
spots: it touched the wall in 2 of 8 flights through the 300 m tunnel, and in the narrow pipe it
strayed further off the line than v2 did, 0.29 m against 0.22 m. This page says why, what was
changed, and how it flies now.

**In short (2026-12-29, 56 Gazebo flights).** The rangefinders now keep the position estimate to the
middle of the tunnel before v3 sees it. In the 300 m tunnel no flight of 8 touches a wall (before 2,
the tuned PX4 Mission 7) and the drone stays within 0.11 m of the line instead of 0.77 m. In the
narrow pipe it is 0.12 m instead of 0.29 m, tighter than v2's 0.22 m. Every pass mark is met, and the
other five routes are tighter too. v3's network is unchanged, and still tracked, not released.

*On 2026-12-30 the filter got new rules for a silent camera, beams that hang or read too far, and doors on
the barometer: `docs/surprises.md`. The numbers on this page are from before them.*

## Why

Both are the same thing. v3 flies where its position estimate says the line is, and the estimate is
wrong.

From the 2026-12-28 flights' logs, 95th percentiles, mean of 8 flights:

| Route | Off the line | Estimate off, across the line | Off the line on its own estimate |
| --- | --- | --- | --- |
| `tunnel_long` | 0.77 m | 1.03 m | 0.36 m |
| `pipe_narrow` | 0.28 m | 0.54 m | |

In the long tunnel both contacts (seeds 5 and 7) are the drone following an estimate that had drifted
1.8 and 1.3 m sideways, in a tunnel with 1.1 m of room beside the drone. v3 does have five
rangefinders, and they see the wall coming. But it only leans on them a little: held off the line by
a wrong estimate it settles at about 95 % of the error, where v2 settled at 67 %. v3 trained with
side passages and v2 did not, and where a side passage opens, a rangefinder is no guide to the
middle.

## What changed

**A filter in front of the policy keeps the estimate on the middle of the tunnel**
(`envs/route_follow/centre.py`; the same thing for the flight script in
`sim2real/route_follow/observe.py`). The network is v3's, unchanged. Quick motion still comes from
the position estimate; only the slow part of its error, the drift, is taken out, using the walls.

- *Across and up.* The left and right beams, and the up and down ones, say where the two walls are.
  If the estimate has drifted, both walls seem to have moved the same way, and that much is taken
  out within about half a second. If only one wall moved, it is a side passage, a corner or
  something standing there, and nothing is taken out. In one rule: correct by the middle one of
  (left wall's error, right wall's error, 0).
- *Along.* Side walls cannot say how far along a tunnel the drone is. Two things can, because the
  route does not go through walls: a wall ahead that is nearer than the next turn or the end
  allows, and a wall still beside the drone where the route should already have opened. Both move
  the estimate along the route, never on more room than expected, because a crossing looks the same.
- *Not fooled by* one stray reading (the middle one of three is used), the walls within a corner
  (nothing is read there), or a stretch that is wider or narrower (believed after 4 m and 1 m of
  flight).
- *Out in the open* (no roof for a second) it lets its correction go over 10 s, since GPS takes over
  there. The ground stays no nearer than the tunnel's floor was, less 0.2 m: up is the safe way out
  with no roof to hit.

What it assumes: the route runs down the middle of the passage, as the range inputs and the
centring yardstick always assumed. A route drawn along one side must fly without it. It is not a map:
it keeps one offset and the width of the passage here, and forgets the walls behind it.

Two trial flights on seed 11, not scored, came before the scored ones. They showed that EKF2's height
is already 0.3 m off when the route starts, in every flight, and that the first version of the filter
took 4 m of flight to believe it. It now accepts up to 0.6 m at the first reading (`start_max_m`);
more is taken for a side passage.

The ground rule came later, after the first scored flight of `tunnel_exit`. There EKF2 stepped its
height 0.97 m up when the GPS fix came back, the drone followed it down to 0.57 m above the ground,
and a gust took it to 0.31 m, which counts as a contact. In v3's own eight exits the same step was
-0.73 to +0.07 m, so that one is EKF2's and would have come without the filter too; but the filter has
the floor in its beam and can keep the drone off it. The rule only acts with no roof overhead, so
the flights of the other routes stand, and `tunnel_exit` was flown again from the first seed.

Without rangefinders it does nothing, and v3 flies as before.

## Pass marks, written before the first scored flight

Eight seeds a route in Gazebo, against v3's, v2's and the tuned PX4 Mission's flights already on
record: the same routes, wind, estimates and scorer, and the same rule for flights a busy machine
spoiled (more than 2 % of IMU samples lost, or slower than 0.8 of real time: flown again whatever the
result). The Mission uses no rangefinders, so it says what a customer has today, not what the best
hand-written controller could do with the same sensors; that one (the PD with the same filter) is
scored in the mock.

1. `tunnel_long`: no wall contact in 8 flights, and a mean cross-track p95 under 0.39 m, half of
   v3's 0.77 m.
2. `pipe_narrow`: no wall contact in 8 flights, and a mean cross-track p95 no worse than v2's 0.22 m.
3. The other five routes: no contact (v3 had none), `tunnel_exit` to the end 8 of 8, and on no route
   a number more than 10 % over v3's (cross-track p95 0.30 m on `tunnel_bend`, 0.29 m on
   `corridor_ramp`, 0.25 m on `drift_arched`, 0.40 m on `there_and_back`; furthest off the line at
   `tunnel_exit` 0.40 m).

## In Gazebo

Flown 2026-12-29 in the cloud, seeds 1 to 8 on each route, two flights at a time. No flight is void: the
most IMU samples one lost is 0.5 %, and the slowest ran at 0.95 of real time. v3 without the filter is
the flights of the day before, v2 and the Mission those of 2026-12-25 and 2026-11-10
(`docs/route-turns-exits.md`). Cross-track p95 is the mean over flights without a contact, then the
worst flight; in the 300 m tunnel the mean is over all eight.

| Route | Controller | Cross-track p95, mean / worst | Closest to a wall | Finished | Wall contacts |
| --- | --- | --- | --- | --- | --- |
| `tunnel_long`, 300 m | v3 with the filter | **0.11** / 0.23 m | 1.13 m | 6 of 8 | **0** |
| | v3 | 0.77 / 1.27 m | past the wall | | 2 |
| | v2 | 0.75 / 1.65 m | past the wall | | 3 |
| | tuned PX4 Mission | 1.01 / 1.77 m | past the wall | | 7 |
| `pipe_narrow` | v3 with the filter | **0.12** / 0.20 m | 0.62 m | 8 of 8 | **0** |
| | v3 | 0.29 / 0.38 m | 0.45 m | 8 of 8 | 0 |
| | v2 | 0.22 / 0.44 m | 0.11 m | 7 of 8 | 1 |
| | tuned PX4 Mission | 0.32 / 0.45 m | 0.15 m | 6 of 8 | 2 |
| `there_and_back` | v3 with the filter | **0.15** / 0.26 m | 0.81 m | 8 of 8 | **0** |
| | v3 | 0.40 / 0.74 m | 0.46 m | 7 of 8 | 0 |
| | tuned PX4 Mission | 0.33 / 0.74 m | 0.31 m | 6 of 8 | 1 |
| `tunnel_bend` | v3 with the filter | **0.16** / 0.30 m | 1.11 m | 8 of 8 | 0 |
| | v3 | 0.30 / 0.40 m | 0.95 m | 8 of 8 | 0 |
| | tuned PX4 Mission | 0.39 / 0.72 m | 0.60 m | 8 of 8 | 0 |
| `corridor_ramp` | v3 with the filter | **0.13** / 0.16 m | 1.15 m | 8 of 8 | 0 |
| | v3 | 0.29 / 0.49 m | 0.98 m | 8 of 8 | 0 |
| | tuned PX4 Mission | 0.32 / 0.51 m | 0.33 m | 7 of 8 | 1 |
| `drift_arched` | v3 with the filter | **0.15** / 0.30 m | 0.92 m | 8 of 8 | 0 |
| | v3 | 0.25 / 0.42 m | 0.60 m | 8 of 8 | 0 |
| | tuned PX4 Mission | 0.32 / 0.55 m | -0.11 m | 6 of 8 | 1 |

"Finished" also asks for an end within 0.5 m of the last waypoint, on the true position.

| Out into 8 m/s | Reached the end | Furthest off within 5 m of the exit | Rim or ground |
| --- | --- | --- | --- |
| v3 with the filter and its ground rule | 8 of 8 | 0.33 (1.50) m | 0 |
| v3 with the filter, before the ground rule | 4 of 4 | 0.21 (0.34) m | 1 (the ground, 0.31 m) |
| v3 | 8 of 8 | 0.40 (1.36) m | 0 |
| tuned PX4 Mission | 8 of 8 | 0.41 (1.47) m | 0 |

The estimate was as bad as the day before (`tunnel_long`: 1.00 m off across the line against 1.03 m; `pipe_narrow`
0.51 against 0.54 m), so this is the filter and not a kinder set of flights. The two seeds
that touched in the long tunnel, 5 and 7, had estimates 1.8 and 1.3 m off again and now pass 1.13 and
1.27 m from the wall.

**Against the marks.** 1: met, 0 contacts and 0.11 m (under 0.39). 2: met, 0 contacts and 0.12 m (no
worse than 0.22). 3: met on the flights above, but only with the ground rule: the first
exit flight came down to 0.31 m from the ground without it. The height step that caused it (0.97 m) did
not come again that big in the eight exits flown since (at most 0.32 m), so the rule is
tested at that size in the unit tests only.

## In the mock

`eval/configs/route_follow_centre.yaml`, 2026-12-29: 256 routes a set, true position, the same routes
with and without the filter. Cross-track p95, then the share of flights that crashed (a wall, or more
than 3 m from the target). The PD is the yardstick that follows the estimate. "Fast drift" is an
estimate as far off after 30 s as the long tunnel's is at its end.

| Set | v3 | **v3 with the filter** | v2 with it | PD | PD with it |
| --- | --- | --- | --- | --- | --- |
| Half turns | 0.26 m, 1.2 % | 0.20 m, 1.2 % | 0.28 m, 1.6 % | 0.33 m, 5.5 % | 0.29 m, 0.4 % |
| Turns of 90 to 150 degrees | 0.24 m, 1.2 % | 0.22 m, 0.0 % | 0.30 m, 3.5 % | 0.35 m, 6.6 % | 0.31 m, 3.5 % |
| Out of the tunnel, up to 4 m/s | 0.21 m, 0.4 % | 0.18 m, 0.0 % | 0.37 m, 0.4 % | 0.28 m, 2.0 % | 0.28 m, 0.0 % |
| Out of the tunnel, 8 m/s | 0.24 m, 0.0 % | 0.21 m, 0.0 % | 0.90 m, 35.5 % | 0.37 m, 2.0 % | 0.34 m, 0.0 % |
| Corridors | 0.22 m, 0.4 % | 0.16 m, 0.0 % | 0.16 m, 0.0 % | 0.30 m, 5.9 % | 0.26 m, 0.8 % |
| Tunnels | 0.22 m, 0.4 % | 0.16 m, 0.0 % | 0.15 m, 0.0 % | 0.33 m, 2.3 % | 0.25 m, 0.4 % |
| Narrow pipes (0.8 to 1.1 m radius) | 0.18 m, 6.2 % | 0.14 m, 2.0 % | 0.14 m, 3.5 % | 0.25 m, 25.1 % | 0.23 m, 6.6 % |
| Tunnels, fast drift | 0.60 m, 12.5 % | 0.18 m, 0.0 % | 0.19 m, 0.0 % | 0.71 m, 32.3 % | 0.21 m, 0.0 % |
| Corridors, fast drift | 0.61 m, 16.0 % | 0.29 m, 0.8 % | 0.30 m, 0.8 % | 0.76 m, 37.3 % | 0.38 m, 2.0 % |
| Side passages | 0.22 m, 0.8 % | 0.19 m, 0.4 % | 0.29 m, 4.3 % | 0.32 m, 3.9 % | 0.28 m, 2.3 % |
| Side passages, fast drift | 0.63 m, 15.9 % | 0.40 m, 4.7 % | 0.46 m, 5.9 % | 0.74 m, 41.7 % | 0.48 m, 9.0 % |
| Arches, narrowed stretches, ramps | 0.21 m, 2.3 % | 0.21 m, 1.2 % | 0.24 m, 2.3 % | 0.30 m, 8.9 % | 0.27 m, 3.5 % |
| Dust | 0.21 m, 1.2 % | 0.18 m, 0.0 % | 0.22 m, 0.0 % | 0.34 m, 4.3 % | 0.27 m, 1.6 % |
| 300 m of tunnel (64 routes) | 0.53 m, 9.4 % | 0.09 m, 0.0 % | 0.11 m, 0.0 % | 0.62 m, 58.6 % | 0.10 m, 0.0 % |
| **Mean of the first thirteen** | 0.31 m, 4.5 % | 0.21 m, 0.8 % | 0.31 m, 4.4 % | 0.41 m, 13.7 % | 0.30 m, 2.3 % |

- On no set is v3 worse with the filter. Its crashes over the first thirteen sets fall from 4.5 to
  0.8 %.
- **Most of the safety comes from the filter, not from the network.** The hand-written PD gains as
  much: 13.7 to 2.3 %. In the plain 300 m tunnel the two are level once both have it. v3 stays
  tighter on the other sets (0.21 against 0.30 m on average) and crashes less. What stock PX4 would
  do with the corrected position has not been flown.
- The PD that steers for the middle by itself (`pd_centring`) is not a way round it: it crashes in
  21 % of the flights, mostly at turns and side passages, and in 18 % with the filter.
- What is left: side passages with a fast drift (4.7 %), and pipes 0.8 to 1.1 m in radius (2.0 %), where a
  corner is turned up to a metre early because the estimate is ahead of the drone.

## What it does not do

- **It flies the middle of the passage, not the drawn line.** Where the two differ it takes the
  difference for drift. The benchmark's tunnels are drawn around their routes, so there the two are
  the same; a real tunnel is rougher and its middle is not surveyed to the centimetre.
- **The readings are modelled.** In Gazebo too the five beams are computed from the drone's true
  position and the route's walls, with the mock's noise and stray readings, 20 a second. No real
  rangefinder has fed it yet.
- **How far along the drone is stays loose in a straight tunnel.** In 300 m two flights of eight
  stopped 0.75 and 0.90 m from the end point. The walls only say so at a turn or an end.
- **No walls in reach (8 m), no help.** In a wide hall the drone follows the estimate as before.
- **Without rangefinders nothing changes.** v3 then has v3's numbers of 2026-12-28.
