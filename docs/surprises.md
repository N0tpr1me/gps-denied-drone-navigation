# Flights where anything can go wrong (2026-12-30)

Zain asked for harsher and unpredictable tests. Every stress set before this one made one known
thing worse from take-off to landing, and every fix since was built against such a set. Here
nobody knows beforehand what goes wrong: a flight draws its surprises, how many, which, when, how
hard and from which side. Route Follow v3 with its centre filter (`route-centre-filter.md`) is what
is being tested, and after it Structure Hold with v24.

RESULTS_SHORT

## What can happen

Fourteen kinds, drawn per flight (`envs/route_follow/surprise.py`, which has the sizes):

- **The camera** jumps to another place (`jump`), slides away with something that moves (`slide`),
  goes silent (`silence`) or freezes: the same picture, still on time (`freeze`).
- **The other senses:** a compass swung by steel (`turn`), a door or a train that steps the air
  pressure the height comes from (`door`).
- **The air and the drone:** a blast of 4 to 10 m/s from any side (`blast`), a knock (`knock`), a
  weak motor or battery (`weak`).
- **The rangefinders:** one dies (`beam_dead`), hangs on its last reading (`beam_stuck`), has
  something in front of it (`beam_block`) or reads too far off a wet wall (`beam_long`); dust or
  steam spoils all of them (`fog`).

On top, the passage can lie up to half a metre beside where the plan has it. The routes are random
too: tunnels, corridors, arched drifts, side passages, narrow stretches, climbs, half turns.

The sizes are guesses at a bad day, not measurements.

- In the mock: 256 flights of each kind alone, and of `random_2` (one or two surprises a flight),
  `random_4` (three or four) and `storm` (the same on an estimate that drifts fast, in dust and a
  strong draught). `eval/configs/route_follow_surprise.yaml`.
- In Gazebo: `python -m sim2real.route_follow.run_mission --routes random --seeds ...` draws a
  whole flight from its seed, route and all, with four or five surprises in 45 s, and flies it on
  the real PX4 with the policy or with the tuned PX4 Mission. `turn` and `weak` are mock only.

## What broke, and what was changed

All of it is ordinary code in front of the policy, or around it. The network is v3's, unchanged.

| What happened | Why | Now |
| --- | --- | --- |
| A frozen picture crashed 83 % of flights | EKF2 takes the drone to be standing still, and the policy pushes to catch up with a target it is already ahead of | `envs/estimate/guard.py`: a camera position that has not changed at all for 0.12 s is frozen, and the drone carries on with the accelerometer until EKF2 agrees with it again |
| A jump of the camera moved the drone by as much | EKF2 resets to the new place in one step | The guard takes out a step no drone can have flown |
| Silence of up to 8 s: 38 % crashed | EKF2 dead reckons on the accelerometer, whose small error becomes a wrong speed. The centre filter put the place right and not the speed, and the policy flew on into the next corner | The walls now correct the speed as well, a wall ahead serves as a fixed mark, and **the target waits** (`wait`): after 0.5 s without a camera the route's clock stops, and the drone hovers until the camera is back |
| A door or a train on the barometer | The filter's height correction was switched off near every horizontal turn, and slow | Floor and roof are used unless the route climbs there, and twice as fast |
| A forward beam that hangs, or with something in front of it, moved the drone 1 to 3 m along the tunnel | It was believed to be the wall ahead | A wall ahead counts once it has stood still for 1 m of flight toward it |
| Any beam that hangs | It looks like a narrower passage, and the drone went to the middle of that (found in Gazebo: 0.5 m off) | A reading that has not changed at all for 0.3 s is not used (`ranges.hung_s`): a live one always has noise on it |
| Braking in a silence moved the estimate metres along | With the nose up the forward beam ends on the roof, and that place was used as the fixed mark (found in Gazebo) | Only a beam that runs down the passage makes a mark |
| One beam reading 2 m too far for several seconds pulled the drone 1 m toward it | The passage was taken to be wider, and its middle to have moved | A new width is believed only if the line is still near its middle |
| The same beam right again at the end of the route: 1 m short of it | The passage had come to rest on "wider" with the drone, and was believed at the first readings that said the opposite (found in Gazebo) | A new width is believed only while the readings say so |
| A camera jump that undid itself behind a frozen picture: 0.9 m off, and into the end wall | The guard had taken the jump out, and kept it out when it was no longer there (found in Gazebo) | After a freeze EKF2 is taken as it is or less its jumps, whichever agrees with the accelerometer |
| A camera sliding sideways at 0.24 m/s: the drone flew 0.9 m off the middle, along the wall | A sliding camera reports a wrong speed as well. The filter put only the place right, and the policy settled where the wrong place and the wrong speed cancel (found in Gazebo) | The two side walls correct the speed as well, camera or not |

The guard, the wait and the hanging beam check are switched on in `route_follow_v3.json` and work
the same in the mock and in the Gazebo flight script (`--no-guard` flies without guard and wait).

## Pass marks

Written before the scoring flights (mock: seed 7900, never looked at before; Gazebo: seeds 1 to 16).
"Before" is v3 with the centre filter as merged on 2026-12-29.

| Where | Mark |
| --- | --- |
| Mock, no surprise | at most 1 % of flights crash, and p95 no more than 5 % looser than before |
| Mock, 3 to 4 random surprises a flight | at most half the crashes of before |
| Mock, any one kind alone | at most 2 points more crashes than before |
| Gazebo, random flights | at most half the wall contacts of tuned PX4's Mission mode, and more flights that reach the end |
| Gazebo, the fixed routes | no wall contact, and p95 no more than 10 % looser than on 2026-12-29 |
| Gazebo, random faults on the wall hold (seeds 1 to 16) | v24 touches the wall in at most 1 flight, and in at most half as many as tuned PX4 |

## In the mock

Seed 7900, 256 flights a set, every controller on the same flights with the same surprises. A crash
is a wall contact, or ending up 3 m from the target.

| Set | Crashed, before | Crashed, now | Reached the end, before | now | Off the line p95, before | now |
| --- | --- | --- | --- | --- | --- | --- |
| no surprise | 0.4 % | 0.4 % | 94 % | 99 % | 0.21 m | 0.20 m |
| camera jumps | 12.5 % | 1.2 % | 60 % | 95 % | 0.44 m | 0.21 m |
| camera slides away | 27.3 % | 23.8 % | 50 % | 53 % | 0.57 m | 0.57 m |
| camera silent | 39.5 % | 10.5 % | 55 % | 89 % | 0.44 m | 0.32 m |
| picture frozen | 78.5 % | 6.2 % | 19 % | 93 % | 0.40 m | 0.29 m |
| compass swung | 3.5 % | 1.2 % | 88 % | 98 % | 0.27 m | 0.24 m |
| door on the barometer | 23.4 % | 11.3 % | 74 % | 87 % | 0.51 m | 0.40 m |
| blast of air | 2.3 % | 0.8 % | 95 % | 98 % | 0.26 m | 0.23 m |
| knock | 2.3 % | 1.2 % | 94 % | 98 % | 0.24 m | 0.23 m |
| less thrust | 3.1 % | 1.6 % | 89 % | 98 % | 0.23 m | 0.22 m |
| a beam dies | 2.0 % | 0.8 % | 95 % | 98 % | 0.22 m | 0.19 m |
| a beam hangs | 2.0 % | 0.8 % | 91 % | 99 % | 0.25 m | 0.21 m |
| a beam blocked | 3.9 % | 0.8 % | 86 % | 93 % | 0.30 m | 0.30 m |
| a beam reads too far | 2.3 % | 2.3 % | 89 % | 94 % | 0.28 m | 0.24 m |
| fog on all beams | 0.8 % | 0.4 % | 95 % | 100 % | 0.22 m | 0.19 m |
| passage beside the plan | 1.6 % | 1.6 % | 88 % | 92 % | 0.34 m | 0.34 m |
| **`random_2`: one or two of any kind** | 24.2 % | 7.0 % | 66 % | 91 % | 0.33 m | 0.27 m |
| **`random_4`: three or four** | 47.7 % | 19.1 % | 39 % | 74 % | 0.54 m | 0.43 m |
| **`storm`: the same on a bad day** | 49.2 % | 27.7 % | 27 % | 44 % | 0.57 m | 0.51 m |

**Against the marks.** All met. With no surprise 0.4 % crash, as before, and p95 is 0.20 m against 0.21 m.
With three or four surprises 19.1 % crash against 47.7 %, under the half that was asked for. No kind got
worse.

The hand-written PD controller gains as much, so nearly all of this is the code around the policy
and not the policy. On `random_2` and `random_4` the PD with all of it crashes as rarely as v3; v3 flies
closer to the line and holds up better in the storm:

| Set | PD, estimate only | PD with everything new | v3 before | v3 now |
| --- | --- | --- | --- | --- |
| no surprise | 5.5 % | 0.8 % | 0.4 % | 0.4 % |
| `random_2` | 35.2 % | 7.0 % | 24.2 % | 7.0 % |
| `random_4` | 66.4 % | 19.1 % | 47.7 % | 19.1 % |
| `storm` | 77.0 % | 35.9 % | 49.2 % | 27.7 % |

## What still goes wrong

One flight in five with three or four surprises still crashes in the mock. Every crash of 256 more
such flights (seeds 7701 to 7704) was looked at:

- **The camera slides away slowly**, 0.1 to 0.4 m/s for several seconds (27 % before, 24 % now, the one
  kind that hardly moved). Across the tunnel the walls catch it. Along a straight tunnel nothing on
  board says it is happening: the camera and the drone's idea of itself agree. It then turns a corner
  a metre early or late. A second source along the tunnel (optical flow, marks on the wall, a
  forward beam with a longer reach) would see it.
- **The camera is silent for more than about 5 s.** The drone waits, but it hovers on an
  accelerometer, and with no wall ahead within 8 m it drifts 1 to 3 m along the tunnel. An
  accelerometer error of 0.1 m/s^2 is assumed; a better one drifts less.
- **Two at once that hide each other:** a dead beam and a sliding camera, a beam that hangs while the
  camera is silent.
- **Two weak motors' worth of thrust gone** (a third or more): the drone sinks.
- **A door in the same second as a corner.** The mock's height jumps with the pressure; the real EKF2 is
  held by the camera's height and hardly moves (`height-from-range.md`), so this one is likely the
  mock's own.
