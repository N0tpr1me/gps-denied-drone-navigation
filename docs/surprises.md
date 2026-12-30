# Flights where anything can go wrong (2026-12-30)

Zain asked for harsher and unpredictable tests. Every stress set before this one made one known
thing worse from take-off to landing, and every fix since was built against such a set. Here
nobody knows beforehand what goes wrong: a flight draws its surprises, how many, which, when, how
hard and from which side. Route Follow v3 with its centre filter (`route-centre-filter.md`) is what
is being tested.

## Pass marks

Written before the scoring flights (mock: seed 7900, never looked at before; Gazebo: random seeds
1 to 16). "Before" is v3 with the centre filter as merged on 2026-12-29.

| Where | Mark |
| --- | --- |
| Mock, no surprise | at most 1 % of flights crash, and p95 no more than 5 % looser than before |
| Mock, 3 to 4 random surprises a flight | at most half the crashes of before |
| Mock, any one kind alone | at most 2 points more crashes than before |
| Gazebo, random flights | at most half the wall contacts of tuned PX4's Mission mode, and more flights that reach the end |
| Gazebo, the fixed routes | no wall contact, and p95 no more than 10 % looser than on 2026-12-29 |
| Gazebo, random faults on the wall hold (seeds 1 to 16) | v24 touches the wall in at most 1 flight, and in at most half as many as tuned PX4 |
