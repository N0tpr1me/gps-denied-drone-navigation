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
