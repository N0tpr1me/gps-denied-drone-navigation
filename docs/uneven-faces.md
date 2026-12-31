# Walls that are not flat

Every wall flown so far was flat, or a warehouse rack. Real structures curve, step and have ribs:
round piers, tanks, columns, sheet piles. This page flies Structure Hold's 5 m pass along four of them in
Gazebo (Zain's yes to the third group of simulations, 2026-12-31).

## The four faces

One line seen from above describes each (`sim2real/gazebo/faces.py`). The Gazebo world is drawn from it, the
forward rangefinder reads it, and the score is the true distance to it.

| Scenario | The structure | What the straight pass meets |
| --- | --- | --- |
| `pier_round_pass` | A round pier or tank from outside, 10 m across | 1.5 m away at both ends, 1.0 m in the middle, and slanted by up to 30 degrees |
| `tank_inside_pass` | The inside of a tank, 12 m across | Engaged square to the wall 1 m off it. The wall curves into the path: after the 3 m of the pass it is 0.17 m away |
| `wall_column_pass` | A column 1.2 m wide, half a metre out of a flat wall | 1.0 m to the wall, 0.5 m to the column |
| `wall_ribs_pass` | Ribs 12 cm wide and 25 cm deep, one a metre | 1.0 m to the plate, 0.75 m to a rib |

The first, third and fourth fly in the 8 m/s of `wall1m_pass_wind_8ms`, which blows into the wall. Inside the
tank there is only a draught of 2 m/s along the wall.

**Not modelled:** the wind's shelter and edge flow see the flat plane the face stands on, not the curve; the
rangefinder's beam is a line without noise; the camera tracking is the standard one.

## What is flown

v24 with its forward rangefinder in the module as released (PR #209) against tuned PX4 flying the same pass
in Offboard, eight seeds each, 64 flights. Tuned PX4 has no rangefinder, so inside the tank it does what it is told and the
question is only what the module does with the same command.

```
python -m eval.baselines.run_baseline --runner hold --label faces_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios pier_round_pass tank_inside_pass \
    wall_column_pass wall_ribs_pass -- --profile vio_at_engage --rangefinder
python -m eval.baselines.run_baseline --label faces_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios pier_round_pass tank_inside_pass \
    wall_column_pass wall_ribs_pass -- --profile vio_at_engage
```

## Pass marks, written before the first flight

"Closest" is the true distance from the drone's centre to the nearest point of the structure; the props touch
at 0.40 m.

1. v24 touches nothing in its 32 flights.
2. Inside the tank, where the path leads into the wall, the wall guard keeps v24 at least 0.50 m away in
   every flight.
3. On the round pier, the column and the ribs v24 strays less from its distance to the face than tuned PX4
   (`wall_p95_m`, mean of eight seeds).
4. It finishes the pass: the hold point travels at least 4.5 of the 5 m, 2.7 of the 3 m in the tank.
