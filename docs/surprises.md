# Flights where anything can go wrong (2026-12-30)

Zain asked for harsher and unpredictable tests. Every stress set before this one made one known
thing worse from take-off to landing, and every fix since was built against such a set. Here
nobody knows beforehand what goes wrong: a flight draws its surprises, how many, which, when, how
hard and from which side. Route Follow v3 with its centre filter (`route-centre-filter.md`) is what
is being tested, and after it Structure Hold with v24.

In short, with v3's network unchanged and ordinary code added around it:

- **Routes, in Gazebo:** 16 random routes never flown before, four or five surprises on each. v3 touched a wall
  on 2 and reached the end on 10; tuned PX4 touched one on 12 and reached the end on 2. The seven fixed routes
  fly as before, without a touch.
- **Routes, in the mock:** with three or four surprises a flight 19 % crash, 48 % before. With none 0.4 %, as before.
- **The wall hold, in Gazebo:** two or three random faults a flight, 16 flights. v24 touched the wall on 1, tuned PX4
  on 6, and those six ended on the ground.
- **What is left:** a camera that slides away slowly, or whose speed does. Nothing else on board sees it.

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
| A turn at the end of a narrow stretch: 0.4 m late, in all 4 flights of the mine drift | The far wall of a turn "too far away" moved the estimate back. Behind a narrow stretch it simply stands as far out as the passage was wide before (found in Gazebo, on a fixed route: this rule was new here) | It counts only by what it is too far for the widest the passage has been |
| After 3.5 s of silence the drone stayed 5 m off for good, and in the wall | PX4's tilt was 4 degrees off, so its dead reckoning ran away. The camera came back right, and the guard took the 4.8 m correction for a jump (found in Gazebo) | After 3 s without a camera the camera is believed whatever it says |

The guard, the wait and the hanging beam check are switched on in `route_follow_v3.json` and work
the same in the mock and in the Gazebo flight script (`--no-guard` flies without guard and wait).

## Pass marks

Written before the first scoring flight, and not moved since. The mock is scored on seed 7900 and tuned on
others; it was scored again each time the code changed, and the last score, with the code as merged,
stands below. The Gazebo score was to be seeds 1 to 16, but they showed three mistakes, and seeds 17 to
32 two more, so both became practice and seeds 33 to 48, never flown before, are the score.
"Before" is v3 with the centre filter as merged on 2026-12-29.

| Where | Mark |
| --- | --- |
| Mock, no surprise | at most 1 % of flights crash, and p95 no more than 5 % looser than before |
| Mock, 3 to 4 random surprises a flight | at most half the crashes of before |
| Mock, any one kind alone | at most 2 points more crashes than before |
| Gazebo, random flights | at most half the wall contacts of tuned PX4's Mission mode, and more flights that reach the end |
| Gazebo, the fixed routes | no wall contact, and p95 no more than 10 % looser than on 2026-12-29 |
| Gazebo, random faults on the wall hold, seeds 1 to 16 | v24 touches the wall in at most 1 flight, and in at most half as many as tuned PX4 |

## In the mock

Seed 7900, 256 flights a set, every controller on the same flights with the same surprises. A crash
is a wall contact, or ending up 3 m from the target.

| Set | Crashed, before | Crashed, now | Reached the end, before | now | Off the line p95, before | now |
| --- | --- | --- | --- | --- | --- | --- |
| no surprise | 0.4 % | 0.4 % | 94 % | 99 % | 0.21 m | 0.20 m |
| camera jumps | 12.5 % | 1.2 % | 60 % | 96 % | 0.44 m | 0.21 m |
| camera slides away | 27.3 % | 21.5 % | 50 % | 55 % | 0.57 m | 0.49 m |
| camera silent | 39.5 % | 10.9 % | 55 % | 88 % | 0.44 m | 0.32 m |
| picture frozen | 78.5 % | 5.5 % | 19 % | 94 % | 0.40 m | 0.29 m |
| compass swung | 3.5 % | 2.0 % | 88 % | 97 % | 0.27 m | 0.23 m |
| door on the barometer | 23.4 % | 10.9 % | 74 % | 88 % | 0.51 m | 0.40 m |
| blast of air | 2.3 % | 0.8 % | 95 % | 99 % | 0.26 m | 0.23 m |
| knock | 2.3 % | 1.2 % | 94 % | 98 % | 0.24 m | 0.22 m |
| less thrust | 3.1 % | 1.6 % | 89 % | 98 % | 0.23 m | 0.22 m |
| a beam dies | 2.0 % | 0.8 % | 95 % | 98 % | 0.22 m | 0.19 m |
| a beam hangs | 2.0 % | 0.8 % | 91 % | 99 % | 0.25 m | 0.20 m |
| a beam blocked | 3.9 % | 0.4 % | 86 % | 94 % | 0.30 m | 0.30 m |
| a beam reads too far | 2.3 % | 2.7 % | 89 % | 93 % | 0.28 m | 0.24 m |
| fog on all beams | 0.8 % | 0.4 % | 95 % | 100 % | 0.22 m | 0.19 m |
| passage beside the plan | 1.6 % | 2.0 % | 88 % | 90 % | 0.34 m | 0.37 m |
| **`random_2`: one or two of any kind** | 24.2 % | 5.9 % | 66 % | 92 % | 0.33 m | 0.27 m |
| **`random_4`: three or four** | 47.7 % | 19.1 % | 39 % | 74 % | 0.54 m | 0.42 m |
| **`storm`: the same on a bad day** | 49.2 % | 30.2 % | 27 % | 46 % | 0.57 m | 0.51 m |

**Against the marks.** All met. With no surprise 0.4 % crash, as before, and p95 is 0.20 m against 0.21 m.
With three or four surprises 19.1 % crash against 47.7 %, under the half that was asked for. The
largest step back of one kind is 0.4 points, one flight in 256.

The hand-written PD controller gains as much, so nearly all of this is the code around the policy
and not the policy. With all of it the PD crashes about as rarely as v3 (the differences are within what
256 flights can tell apart); v3 flies closer to the line, 0.42 against 0.53 m on `random_4`:

| Set | PD, estimate only | PD with everything new | v3 before | v3 now |
| --- | --- | --- | --- | --- |
| no surprise | 5.5 % | 0.8 % | 0.4 % | 0.4 % |
| `random_2` | 35.2 % | 7.4 % | 24.2 % | 5.9 % |
| `random_4` | 66.4 % | 20.3 % | 47.7 % | 19.1 % |
| `storm` | 77.0 % | 33.2 % | 49.2 % | 30.2 % |

## In Gazebo, on random routes

Every seed is a route nobody has flown, 45 s long, with four or five surprises on it, on the real PX4 with
its own EKF2. Both controllers fly the same seeds. The policy flies in Offboard with its
rangefinders, and the tuned PX4 in Mission mode, which has none. A flight that lost more than 2 % of
its IMU samples to a busy computer is void for either controller and was flown again
(`docs/metrics.md`).

**Practice, seeds 1 to 16** (`254e5d7`): the policy touched a wall on 3 (seeds 1, 10 and 16) and reached
the end on 9; tuned PX4 touched a wall on 12 and reached the end on 1. Each contact was followed to
its cause. Two were mistakes and are fixed. Seed 16 is a limit: the camera slid away along the tunnel,
went silent for 7.4 s and came back in another place, and the drone turned the corner 4 m early.

**Practice, seeds 17 to 32** (`6f03f6e`): the policy touched a wall on 2 of 14 (seeds 20 and 26; two more
never started, because two containers had been given the same name) and reached the end on 9; tuned
PX4 touched a wall on 10 of 16 and reached the end on 1. On seed 20 PX4 lost 40 ms of IMU samples to the
busy computer in the middle of a fast pitch, which put its tilt 4 degrees off, and the silence that came
next did the rest: a computer's fault, but a real sensor can be as wrong, so the guard was changed.
Seed 26 is the limit again: 2 m of slide along the tunnel, and a corner taken early.

Eleven of those 30 flights lost more than 2 % of their IMU samples, and so did both flights that were
flown alone to see whether that helps: the cloud host itself takes the processor away for 50 ms now
and then. So in the score void flights of either controller are flown again until they are clean.

**The score, seeds 33 to 48** (`3bfe9c1`, the code as merged), every flight clean:

| | Touched a wall | Reached the end | Off the line p95, mean | median |
| --- | --- | --- | --- | --- |
| v3 with everything new | **2 of 16** (47, 48) | **10** | **0.58 m** | **0.40 m** |
| tuned PX4 Mission | 12 of 16 | 2 | 2.72 m | 1.80 m |

**Against the marks.** Both met: 2 contacts, where at most 6 were allowed, and 10 flights at the end
against 2. "Reached the end" is within 0.5 m of the last point; the four that neither touched nor
got there stopped 0.50 to 0.81 m from it. No seed that tuned PX4 flew without touching is one v3
touched on.

The two contacts are the limit named below. On both the camera slid away slowly:

- Seed 47: 1.3 m along the tunnel, unseen, just before a turn, then a jump of 1.6 m. The drone cut the
  corner, came to 0.17 m from the wall (0.4 m is the propellers), got back to the middle on its
  rangefinders and ended 0.29 m from the last point.
- Seed 48: 3 m sideways and along in 8 s, while the right-hand rangefinder hung, so only the left wall
  was left to say so. The filter moves the estimate only when both walls agree, because one wall that
  moves away is also what a side passage looks like. It flew through the right-hand wall.

It took 38 flights of the policy and 25 of tuned PX4 to get these 32: the rest lost more than 2 % of
their IMU samples. They count for neither side, but for the record: of the policy's 22 void flights one touched a
wall on a seed whose clean flight did not (33, 14 % of the samples lost) and two touched on seed 48, as its
clean one did; all 9 of tuned PX4's void flights touched, on seeds whose clean flight did too.

## In Gazebo, on the fixed routes

The seven routes of `route-centre-filter.md`, to see that the new code costs nothing on an ordinary
day. Seeds 1 to 4 on each, 28 flights, no wall contact:

| Route | p95 now, seeds 1 to 4 | 2026-12-29, the same seeds | 2026-12-29, all 8 seeds |
| --- | --- | --- | --- |
| `tunnel_long`, 300 m | 0.11 m | 0.09 m | 0.11 m |
| `pipe_narrow` | 0.10 m | 0.10 m | 0.12 m |
| `there_and_back` | 0.14 m | 0.17 m | 0.15 m |
| `tunnel_bend` | 0.13 m | 0.13 m | 0.16 m |
| `corridor_ramp` | 0.13 m | 0.11 m | 0.13 m |
| `drift_arched` | 0.14 m | 0.13 m | 0.15 m |
| `tunnel_exit`, furthest off within 5 m of the exit | 0.13 m | not kept | 0.33 m |

**Against the marks.** No contact: met. The 10 % depends on how it is read, and the mark did not say. No route
is looser than its eight-flight mean. Against the same four seeds alone `tunnel_long` and `corridor_ramp` are
2 cm looser, which is more than 10 %, `there_and_back` is 3 cm tighter, and the six together are 4 %
looser (0.126 against 0.121 m); four flights a route cannot tell that from chance. All four exits flew
their route to the end in the wind, but two of the four stopped 0.6 and 1.1 m from its last point (corrected
2027-01-01; this page said that all four reached it, and our mark is 0.5 m): the last 30 m are in the open, where
no wall corrects the estimate, and EKF2 was off by that much. Ten of the 28 were flown at `6f03f6e`, one change before the last. Their recorded inputs were run through the final filter,
which gives the same answer to within 1 cm, and none has a silence long enough for the other change.

In the 300 m tunnel the drone stops 0.2 to 1.4 m from the end (0.2 to 0.9 m on the same seeds before).
Mostly that is the camera's own drift along the tunnel. On seed 2 the guard added to it: it took out a
1.4 m leap that then undid itself over 12 s, and gave only half of it back.

## On the wall

The same idea for Structure Hold with v24 and its forward rangefinder: 1 m from a wall in 4 m/s of
wind and five gusts, 60 s, with **two or three of the field faults of `field-faults.md` drawn from the
seed** (`sim2real/estimate_bridge/random_faults.py`, profiles `field_random_*`): which, when, how hard
and which way. They may overlap. The severities are those of the scripted faults and up to half as
much again. Seeds 1 to 16, both controllers on the same faults and wind, void flights flown again
(`eval/field_faults.py`; a touch is the propellers' 0.40 m).

| | Touched the wall | Came down to the ground | Slid more than 5 m along the wall |
| --- | --- | --- | --- |
| Structure Hold, v24 | **1 of 16** (seed 3) | **0** | 4 of 16 |
| tuned PX4 | 6 of 16 (3, 5, 11, 12, 14, 16) | 6 of 16, the same six | 7 of 16 |

**Against the mark.** Met: one touch, where at most one was allowed, and a sixth of tuned PX4's. It is one flight in 16 and
says no more than that.

What the flights say:

- **The one touch is a camera whose speed runs away slowly.** On seed 3 the VIO's speed grew by 0.39 m/s^2
  along the wall. The check for that (`SH_WD_VIO_DV`) trips at 0.8 m/s of disagreement; it got to
  0.80 and no further, because EKF2 goes along with the camera. That a runaway slower than about
  0.4 m/s^2 hides is a known limit (`field-faults.md`, "Its limits, plainly"; the check catches 0.5 and
  misses 0.25). The drone went along at 2.3 m/s, came to 0.26 m from the wall, tipped past 45 degrees and
  handed back. Lowering the limit is a change to the signed safety manual, so it is left to Zain.
  Tested on 2026-12-31 (`docs/runaway-limit.md`): 0.6 catches this one, and raises a false alarm on seed 1.
  The slow check built the same day catches it without one (`docs/slow-drift.md`).
- **A runaway that is caught still costs distance along the wall.** All four seeds with one (2, 3, 8, 11)
  slid, 18 to 111 m by the end of the hold. With no position there is nothing to stop it but the pilot
  (`field-faults.md`, "What is left is a coast").
- **Everything else is held.** Jumps, resets, restarts, freezes, silence, drift and dust, alone or on
  top of each other, moved v24 1.4 m along the wall or away from it at most, and it stayed in the air. Three clouds of dust
  at once (seed 5) made it climb 2.2 m; tuned PX4 sank to the ground on the same seed.

**The scorer was wrong for flights that run away.** It took the wall to go on for ever, and the one in
Gazebo is 20 m long: a drone 30 m along it was scored as 1.7 m inside it. `wall_clearance` now ends
where the wall does. In the scores kept from earlier campaigns no touch of Structure Hold's comes
from this; three of tuned PX4's in `fault-rates.md` slid more than 10 m and could.

## What still goes wrong

One flight in five with three or four surprises still crashes in the mock. Every crash of 256 more
such flights (seeds 7701 to 7704) was looked at:

- **The camera slides away slowly**, 0.1 to 0.4 m/s for several seconds: 21.5 % of flights with nothing else
  wrong still crash, 27.3 % before. Across the tunnel the walls catch it. Along a straight tunnel nothing on board says it is happening: the camera and the
  drone's idea of itself agree. It then turns a corner a metre early or late, or stops 2 m short of
  the end. A second source along the tunnel (optical flow, marks on the wall, a forward beam with a
  longer reach) would see it.
- **The camera is silent for more than about 5 s.** The drone waits, but it hovers on an
  accelerometer, and with no wall ahead within 8 m it drifts 1 to 3 m along the tunnel. An
  accelerometer error of 0.1 m/s^2 is assumed; a better one drifts less.
- **Two at once that hide each other:** a dead beam and a sliding camera, a beam that hangs while the
  camera is silent.
- **Thrust lost twice in one flight**, a third of it or more in all: the drone sinks.
- **A door in the same second as a corner.** The mock's height jumps with the pressure; the real EKF2 is
  held by the camera's height and hardly moves (`height-from-range.md`), so this one is likely the
  mock's own.
