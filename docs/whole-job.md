# A whole inspection job in one flight

Every result so far is one thing at a time: a hold, a pass, a fault. A visit to a wall is all of
them joined up, and the joins had never been flown: engage, fly a row, keep still for the photos,
let go, engage again. This page flies a small but complete job in Gazebo, v24 with its forward
rangefinder against tuned PX4. Nothing in the flight software is new.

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

Not flown yet.
