# Keeping to the middle of a long tunnel

The route policy v3 flew in Gazebo on 2026-12-28 (`docs/route-turns-exits.md`) and left two weak
spots: it touched the wall in 2 of 8 flights through the 300 m tunnel, and in the narrow pipe it
strayed further off the line than v2 did, 0.29 m against 0.22 m. This page says why, what was
changed, and how it flies now.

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
