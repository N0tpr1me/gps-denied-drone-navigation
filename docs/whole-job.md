# A whole inspection job in one flight

Every result so far is one thing at a time: a hold, a pass, a fault. A visit to a wall is all of
them joined up, and the joins had never been flown: engage, fly a row, keep still for the photos,
let go, engage again. This page flies a small but complete job in Gazebo, v24 with its forward
rangefinder against tuned PX4. It was flown with the module as
released, and then again with a fix it turned out to need.

## The job

`sim2real/gazebo/scenarios/wall1m_job_wind_4ms.yaml`: 1 m off a wall, 4 m/s wind blowing into it
with a gust about every 20 s, and the camera errors of the 60 s benchmark (`vio_at_engage`: noise,
drift, jumps, short dropouts), which go on for the whole job.

| Step | What happens | Seconds |
| --- | --- | --- |
| Take off | to 1.5 m, PX4's own take-off | |
| Row 1 | engage, 3 s still, 5 m to the right at 0.5 m/s, 8 s still for photos | 22 |
| Step up | let go for 3 s, engage, 1 m up, 2 s still | 3 + 8 |
| Row 2 | let go, engage, 5 m to the left, photos | 3 + 22 |
| Step up | as before | 3 + 8 |
| Row 3 | let go, engage, 5 m to the right, photos | 3 + 22 |
| Land | let go, land beside the wall | about 10 |

**Structure Hold** (`sim2real/px4/job_flight.py --controller hold`) flies it as an operator can
today, with parameters only: `SH_PASS_LEN` and `SH_PASS_DIR` are set while the drone sits in PX4's
Position mode between two legs, and every leg is a new engage that starts from wherever the drone
is. It lands through Structure Land. A watchdog trip locks the mode out until the drone is
disarmed, so a trip ends the job.

**Tuned PX4** flies the same legs in Offboard from a companion script that streams position, speed
and acceleration: one path for the whole job, fixed at the first engage, following EKF2's own
position resets as a careful integrator would. It never lets go in between, and lands with PX4's
Land.

```
python -m sim2real.px4.run_job --label whole_job --params eval/baselines/px4_tuned_v2.params \
    --seeds 1 2 3 4 5 6 7 8
```

`run_job.py` scores the true position against the job that was asked for: the rows drawn parallel
to the real wall from where the drone was at the first engage.

## Pass mark

Written after one trial flight of the new script (v24, seed 1) and before the batch.

1. v24 finishes the job on 8 of 8 seeds: every leg at least 90 % flown, no watchdog trip, landed.
2. It never comes closer to the wall than 0.6 m, landing included, and touches it on no seed.
3. Over the whole job its true distance to the wall strays less than tuned PX4's (mean over the
   seeds of the 95th percentile).
4. The joins do not add up: on the last row the distance to the wall strays at most 0.10 m more
   than on the first (mean over the seeds). The trial flight already says this one is at risk.

## Results

Flown on 2026-12-25 in the cloud, 32 flights: tuned PX4, v24 as released, and v24 with the module
fixed (twice: the second batch flies the final module, after the racking work of the same day).
The numbers of the last column are the final module's. Means over the seeds that finished, the
worst seed in brackets.

| | Tuned PX4 | v24, module as released | v24, module fixed |
| --- | --- | --- | --- |
| Touched the wall | **2 of 8** (seeds 3 and 6) | 0 of 8 | 0 of 8 |
| Flew every leg and landed | 6 of 8 | 8 of 8 | 8 of 8 (one step up was 0.70 m of the 1 m, see below) |
| Closest to the wall | the wall; 0.81 m on the other six | 0.69 m | 0.56 m on seed 6, 0.81 m on the other seven |
| Distance to the wall over the job, p95 | 0.38 m (0.74) | 0.56 m (0.89) | **0.17 m** (0.39) |
| The same on rows 1, 2, 3 | 0.33, 0.30, 0.35 m | 0.09, 0.48, 0.56 m | 0.10, 0.17, 0.17 m |
| Height of the rows, p95 | **0.07 m** (0.09) | 0.18 m (0.37) | 0.23 m (0.39) |
| Photo stop: furthest from where the photo was asked for | 0.50 m (1.52) | 0.65 m (1.03) | 0.34 m (0.97) |
| Photo stop: movement in the 8 s, p95 | **0.09 m** | 0.14 m | 0.14 m |

**Against the marks:** 1 met in what it means and missed by the letter (seed 7's first step up was
0.70 m); 2 missed on one seed of eight (0.56 m, no touch); 3 and 4 met with the fix, and both
missed without it.

### What the job found: every slanted row ended too far out

As released, v24 flew the first row 0.09 m true to the wall and the third 0.56 m, always on the far
side. A row is drawn square to the drone's heading. By the second leg the heading was a few degrees
off, the line leaned into the wall, and the wall guard moved the hold point back, as it should. The
fault was what came next: the rangefinder input's reference was moved back by as much, so the
drone was told to keep the extra distance for the rest of the leg, and the next leg engaged from
there. The reference now stays the distance of the engage (`docs/wall-range.md`, "A line that leans
and a face that is not even"). A single hold or a single pass from a square start never showed it.

### What is left

- **Between two legs nothing keeps the drone off the wall.** Seed 6's camera jumps by 1.25 m at the
  end of row 1, just as the module is let go. PX4's Position mode takes over for the 3 s until the
  next engage, follows the wrong position, and the drone drifts from 1.0 to 0.7 m from the wall; the
  next leg engages there and keeps that distance, 0.56 m at the closest. The wall guard works only
  while the module flies. A job flown as one engage, with the rows as one path inside the module,
  would close the gap; until then an operator should look at the distance the ground station shows
  at each engage.
- **Height.** Each engage starts from wherever the drone is, so a height error is carried on to the
  next leg; tuned PX4 flew one path from start to end and kept its rows within 0.09 m. On seed 7 a 2.6 s
  camera dropout fell just before the step up: the drone began the step 0.2 m
  too high and ended it at the right height, so the step itself was only 0.70 m. The same one path
  would fix this too.
- **Photos.** v24 moves more than tuned PX4 while it stands for a photo, 0.14 against 0.09 m, though it
  stands closer to where the photo was asked for.
- Tuned PX4 hit the wall after a jump of the camera's position on both seeds: 6 s after a 1.5 m one on
  seed 3, 15 s after a 1.3 m one on seed 6. It has no way of knowing that the position moved and not
  the drone.
