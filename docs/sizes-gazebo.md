# A 300 g and a 3 kg drone in Gazebo

`docs/airframe-sizes.md` scored other drone sizes in the mock only, against the PD. Item 10 of the
simulation programme flies two of them in Gazebo on PX4, each against a stock PX4 tuned for that
drone. The 16 kg one can wait: nothing holds it with the rotors it is assumed to have.

## What was built

A scenario with `airframe: small_300g` or `mid_3kg` flies that drone. `sim2real/gazebo/airframe.py`
takes the numbers from `envs/structure_hold/airframes.py` (`SIZES`, `rotor_model`), the same ones
the mock is built from, and:

- the image's `resize_model.py` writes them into the x500's model before PX4 spawns it: masses,
  inertias, arm, legs, propellers, motor lag, thrust and torque;
- PX4 is told the rotor positions, the ESC range and the hover throttle, for both controllers;
- the wind's drag is scaled by frontal area, so the 300 g drone is pushed 1.6 times as hard per
  kilogram as the x500, the 3 kg one 1.2 times.

What is published and what is assumed about each drone is in `docs/airframe-sizes.md`. The
propellers' own drag is new here and assumed: the x500's share of the weight.

## A tuned PX4 of its own

A stock PX4 on the x500's gains would be an unfair yardstick. Each size gets
`eval/baselines/px4_tuned_<size>.params`: PX4's own autotune in still air, starting from the
x500's tuned gains at the same loop gain (`python -m sim2real.gazebo.airframe <size>`), then the
horizontal position gains checked against a softer and a stiffer set on seeds 101 and 102, which are
not scored. Structure Hold flies on the same file, because it sends its body rates to the same rate
loop.

The hold error in `wall1m_wind_8ms_<size>`, 95th percentile in m, seeds 101 and 102 (seed 101 has the
camera's position jump in it, which is most of its number):

| `MPC_XY_P` / `VEL_P_ACC` / `VEL_I_ACC` / `VEL_D_ACC` | 300 g | 3 kg |
| --- | --- | --- |
| 1.0 / 2 / 1.2 / 0.2 | 0.68, 0.17 | 0.69, 0.17 |
| 1.5 / 3 / 2 / 0.3 (the x500's) | 0.64, 0.20 | **0.61, 0.17** |
| 1.9 / 4 / 3 / 0.4 | 0.62, 0.16 | 0.75, 0.19 |
| 2.0 / 5 / 3.5 / 0.5 (`VEL_P_ACC` at PX4's limit) | **0.60, 0.18** | not flown |

The bold ones are in the files. The differences are small: neither drone is held back by these gains.

## Pass marks, written before the first flight

Gazebo, 1 m from the wall in 8 m/s wind for 60 s (`wall1m_wind_8ms_<size>`), seeds 1 to 8, v24 with
its forward rangefinder against that size's own tuned PX4. Contact is the drone's own reach
(`reach`): 0.20 m for the 300 g drone, 0.55 m for the 3 kg one, 0.40 m for the x500.

1. **v24 touches nothing** in the 16 flights and no flight ends on the ground.
2. **v24 holds tighter than the size's own tuned PX4** on both sizes (mean p95 of 8 seeds, true
   position, scored as the benchmark is).
3. **v24 holds within 0.30 m** (mean p95) on both. On the x500 it is 0.18 m.
4. **Nothing trips** in the hold: 16 of 16 fly to the end.

## Results

2026-12-31, 32 flights, none spoiled by the machine. The hold error is the 95th percentile over the 60 s hold
on the true position, mean of eight seeds:

| Drone | v24 | its own tuned PX4 | | closest to the wall, v24 | tuned PX4 |
| --- | --- | --- | --- | --- | --- |
| 300 g | **0.18 m** | 0.34 m | -46 % | 0.90 m | 0.59 m |
| 3 kg | **0.21 m** | 0.34 m | -39 % | 0.81 m | 0.54 m |
| the x500, for comparison (`docs/baseline.md`) | 0.18 m | 0.33 m | -44 % | | |

All four marks are met: v24 touched nothing in 16 flights and landed every time, held tighter than each drone's own
tuned PX4, held within 0.30 m on both, and nothing tripped. The same policy, with no
retraining, flies the three sizes about equally well, as the mock had said (`docs/airframe-sizes.md`).

Much of the gap comes from the seeds in which the camera's position jumps (1, 3 and 6): stock PX4 follows the
jump. In the median flight it is 0.17 against 0.24 m (300 g) and 0.19 against 0.23 m (3 kg).

One flight showed a slip in the scoring. The 3 kg drone on tuned PX4, seed 3, held well, then met a camera jump while
landing, bounced and tumbled, back up through the hover's height, and the scorer counted all of that as
hold (3.2 m). A stock hold is now scored up to its landing (`docs/metrics.md`); that flight reads 0.35 m. Of
391 stock flights on disk four more had a window that long. Their pages score them by other
means (a fixed 60 s of true position), so no published number changes.

**Not covered:** the 16 kg drone, a real drone of either size, and any fault beyond the benchmark's.
