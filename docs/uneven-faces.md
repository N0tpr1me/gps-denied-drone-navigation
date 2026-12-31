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

## Results

**All four pass marks are met.** 64 flights on 2026-12-31 (seven more were spoiled by the machine and flown
again). "Distance error" is the 95 % error of the true distance to the face, mean of eight seeds with the median
in brackets.

| Face | v24: distance error, closest, touched | Tuned PX4: distance error, closest, inside 0.40 m |
| --- | --- | --- |
| Round pier | **0.25 m** (0.24), 1.25 m, 0 of 8 | 0.47 m (0.42), 0.86 m, 0 of 8 |
| Inside of a tank | **0.26 m** (0.25), 0.58 m, 0 of 8 | 12.9 m (1.75), hits and tumbles, 7 of 8 |
| Column | **0.41 m** (0.42), 0.46 m, 0 of 8 | 1.28 m (0.51), 0.18 m, 3 of 8 |
| Ribs | **0.12 m** (0.13), 0.62 m, 0 of 8 | 0.33 m (0.25), 0.37 m, 1 of 8 |

- v24 flew every pass to its end: 5.0 m on three faces, 3.0 m in the tank.
- **Inside the tank** the path runs into the wall. The wall guard moved the hold point back and v24 stopped
  coming closer at 0.58 m. Tuned PX4 did as it was told and hit the wall. That is what the command asks for, so
  it says nothing bad about PX4; it says a straight pass inside a tank needs a rangefinder in the loop.
- **Round the pier** v24 follows the curve at its own distance, where tuned PX4 flies the straight line.
- **The column is the tightest one.** v24 came to 0.46 m from it, 6 cm from a touch. The path itself passes
  0.5 m from the column's face, inside the 0.7 m the wall guard keeps, so the guard has to back away as the beam
  first meets the column, and the drone is already beside its corner. A path should be planned from the part that stands out furthest.

### In the fast simulator

The same faces in the mock (`envs/faces.py`, `eval/configs/uneven_faces.yaml`), 768 held-out episodes a cell with
the standard camera errors, jumps and dropouts, v24 with its rangefinder against the PD. **The mock has no wall
guard**: what keeps v24 off here is its rangefinder input alone.

| Face | v24: distance error, touched | PD: distance error, touched |
| --- | --- | --- |
| Flat wall | 0.07 m, 0.0 % | 0.23 m, 6.9 % |
| Round pier | 0.37 m, 0.0 % | 0.55 m, 2.7 % |
| Column | 0.49 m, 0.4 % | 0.52 m, 18.5 % |
| Ribs | 0.15 m, 1.3 % | 0.23 m, 10.8 % |
| Inside of a tank | 0.36 m, 3.4 % | 0.51 m, 100 % |

(Flat wall: the error along the wall's normal.) The run's own verdict reads FAIL, on the round pier and in the
tank. Its rule scores the distance to the *drawn* path, and there v24 leaves the drawn path on purpose to stay
off the structure. Nothing was changed because of it.

The two simulators agree on the order of things. Without the guard v24 does touch now and then on the ribs and
in the tank, so the guard has to stay on (`SH_WALL_MIN`, on by default) for a job on such a surface.

## What to tell a customer

- Round piers and tanks from outside, ribs and stiffeners: fly them as a flat wall.
- A step like a column: plan the distance from the part that stands out furthest, and keep 0.7 m to it.
- Inside a tank a straight pass runs into the wall. The module stops coming closer, but it does not turn with
  the wall. Short passes with a turn between them are the obvious way round that; they were not flown here.
