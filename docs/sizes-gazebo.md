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

To come.
