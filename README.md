# GPS-Denied Drone Navigation

Software that lets a small quadrotor fly reliably without GPS (indoors, in tunnels, under
bridges, in confined spaces) on the position estimate the drone already has, for example
camera + IMU visual-inertial odometry (VIO). It is built to stay safe when that estimate is
noisy, late, jumpy, frozen or missing for a while. We do not build the estimate itself.

Focus: civilian inspection. Customers: small and mid-sized drone makers who fly PX4.

**Software only.** There is no drone, VIO computer or test rig of our own. The benchmark
drone is the PX4 Gazebo x500, and real flights are planned on a design partner's drone.
**Nothing has flown on real hardware yet:** every result below is from simulation (our
training simulator, PX4 SIH and PX4 + Gazebo software-in-the-loop) and unit tests.

## The product: Structure Hold

One onboard PX4 flight mode that holds a drone steady 1 to 3 m from a structure (a wall, a
pier, the underside of a bridge deck) in gusts, without GPS.

- A small learned controller (a neural network trained with reinforcement learning, PPO)
  sends body rates and thrust to PX4's own rate controller. It is compiled into the
  firmware as plain C++: no ML runtime, no heap.
- A classical watchdog with no learning in it checks every tick and hands control back to
  stock PX4 the moment anything looks wrong (estimate invalid, missing for too long, frozen
  or running away, too much tilt, too far off the hold point).
- A forward rangefinder keeps the hold point off the wall (the wall guard), and brings it
  back slowly once there is room again.
- Every result is measured against a properly tuned stock PX4.

### Where it stands (December 2026)

**Released policy: v24** (2026-11-10), for a drone with a forward rangefinder: it reads the
distance to the wall (`docs/wall-range.md`). v22 is the fallback for a drone without one.

What v24 does in PX4 + Gazebo against tuned PX4, 8 seeds per row, scored on the drone's true
position. The distances are the 95th-percentile error, averaged over the seeds:

| Test | v24 | Tuned PX4 | Details |
| --- | --- | --- | --- |
| 60 s hold 1 m from a wall, calm to 8 m/s wind (the benchmark) | **0.18 m**, 0 crashes | 0.33 m | `docs/baseline.md` |
| 10-minute hold, 4 m/s wind | **0.38 m**, never closer to the wall than 0.89 m | 0.52 m, came as close as 0.32 m | `docs/long-holds.md` |
| Nine estimate faults (VIO reset, restart, silence, freeze, drift, dust and fog, GPS jump, RTK float, GPS loss) | touched the wall in **0 of 72** flights | 18 of 72 | `docs/fault-rates.md` |
| Under a bridge deck and beside a pier, 8 m/s wind | **0.19 m** | 0.33 to 0.34 m | `docs/bridge-holds.md` |
| Wind of 10 to 14 m/s (outside the 8 m/s limit in the safety manual) | **0.20 to 0.28 m**, 0 crashes | 0.34 to 0.35 m | `docs/hold-datasheet.md` |
| The same faults during a 5 m pass, and two faults at once (nine tests) | touched the wall in **0 of 72** flights; the hardest of the nine (dust, then no camera) flown 16 times more on the module of today: no touch (2 light ones before its last fix) | 22 of 72 | `docs/combined-faults.md` |
| A whole inspection job: take off, three 5 m rows with stops for photos, land | landed **8 of 8**, no touch | landed 6 of 8, 2 hit the wall | `docs/whole-job.md` |
| Warehouse racking, front of posts, beams and gaps | **0.21 m**, never too close in 24 flights | 0.33 m | `docs/racking.md` |
| Passes round a pier, inside a tank, past a column and along ribs, error in the distance to the surface | **0.12 to 0.41 m**, touched nothing in 32 flights | 0.33 to 1.28 m, and into the wall in the tank; closer than its props allow in 11 of 32 | `docs/uneven-faces.md` |
| Between two bridges, 7 m/s with strong up and down gusts | **0.18 m**, 0 crashes | 0.35 m | `docs/wind-by-place.md` |
| 5 m pass into a 12 m/s jet at a corner or in a gap, error in the distance to the wall | **0.15 to 0.16 m** | 0.42 m | `docs/wind-by-place.md` |
| Other drone sizes, 8 m/s wind: 300 g and 3 kg, each against a PX4 tuned for that drone | **0.18 m and 0.21 m**, no touch in 16 | 0.34 m and 0.34 m | `docs/sizes-gazebo.md` |
| No camera at all, only a flow sensor underneath and the forward rangefinder: blank floors and running water | touched the wall in **0 of 24** flights; drifts along the wall with the water | 13 of 24 | `docs/flow-only.md` |
| A chipped propeller, a weak motor, or a load hung to one side, 8 m/s wind | **0.19 to 0.20 m**, as on a healthy drone, 0 crashes in 32 | 0.33 to 0.34 m | `docs/damaged-prop.md` |
| Errors of a real camera program (Basalt) recorded in clear air, dust and the dark, played back in flight | touched the wall in **0 of 32** flights, none flew off (one did, until a fix on 2026-12-26) | 2 of 32, three flew off | `docs/vio-render.md` |
| The same camera program in front of a flickering lamp and the drone's own lamp | **0.07 m**, 0 crashes in 16 | 0.12 to 0.13 m | `docs/camera-scenes.md` |
| The same camera program steering the drone live: clear air, running water, a dust cloud | touched the wall in **0 of 12** holds (one drone hit it 5 s after the hold, in PX4's own Position mode); refused one take-off on a camera that had started wrong | 2 of 12, and one crash at the take-off (the module now blocks that take-off too, `docs/wrong-start.md`) | `docs/camera-live.md` |
| Beam going through glass (v24 only) | **0.18 to 0.19 m**, the same as at a plain wall | not flown | `docs/wall-range.md` |
| 5 m pass along the wall in 4 and 8 m/s wind, error in the distance to the wall (off by default) | **0.07 m** | 0.35 to 0.53 m | `docs/surface-passes.md` |

Known limits, all simulation too: when the position estimate is gone, or runs away in heavy dust,
the rangefinder keeps the drone off the wall but nothing measures how it moves along the wall. It
slid up to 1.4 m after the camera froze or cut out (5.7 m in dust) and 22 to 65 m in 25 s after a
runaway, so the pilot has to take over (`docs/combined-faults.md`, `docs/field-faults.md`). In dust,
short rangefinder readings can still put the drone up to 0.6 m further out than asked, on the side
away from the wall (2 of 16 flights; `docs/vio-render.md`). Water
running down the wall makes the camera believe that it climbs, and the drone sinks: the module stops it after up to
1.3 m, tuned PX4 went to the ground in 3 of 8 flights, and such a wall is not to be flown at
(`docs/falling-water.md`). And
PX4's own Return on radio loss or low battery climbs into whatever is overhead, with or without our
module, when home is more than about 2 m away, so set it to land in place
(`docs/failsafes-near-a-wall.md`).

| What | Status |
| --- | --- |
| Gate 1 (simulator) | **Passed** on the x500 through an EKF2-like estimator, normal and stress test sets, against a classical PD controller (`docs/gate1.md`). Customer interviews, the other half of Gate 1, are still open. |
| Gate 2 (PX4 + Gazebo against tuned PX4) | v24 holds 44 to 45 % tighter and v22 39 to 41 % tighter than tuned PX4 on the benchmark, 0 crashes. Holds are scored like for like since 2026-11-10; numbers quoted before that used an older scoring (`docs/baseline.md`, "Scored like for like"). |
| Gate 3 (real flight) | Not started: it needs a design partner's drone. What the partner loads and fills in is ready (`docs/partner-pack.md`). |
| Safety manual | Version 1.25 (`docs/safety-manual.md`) covers the changes since 2026-12-31 (slow camera drift, a wall guard out of room, water running down the wall, camera and rangefinder lost at once, a camera that starts wrong on the ground) and is not signed yet; 1.20, the last signed version, was signed by the owner that day. A signature covers the simulation results and a partner's supervised test flights. It is not a certification. |
| Glass, water and wet faces | Allowed since 2026-12-12 for a v24 build with GPS off. While the beam goes through the glass or off the water, the wall guard protects nothing. Water spray stays out. |
| PX4 versions | v1.17.0 is the benchmark. The module also builds and flies in simulation on v1.16.2 and v1.18.0, with no hold numbers claimed there (`docs/px4-versions.md`). |
| Other drone sizes | In our training simulator, against a PD controller, the same policy holds a 300 g, a 3 kg and a 16 kg drone without a retrain, as long as the rotors answer quickly and there is thrust to spare (`docs/airframe-sizes.md`). |

What the module does to stay safe, each with its own test:

- Hands back in a fixed order when it trips: next to a wall a guarded hover first, on the
  rangefinder alone if the position estimate is gone, then stock PX4 modes.
- Trips when the VIO freezes or its speed runs away from the IMU's, and refuses arming while
  the VIO reports motion on a drone that is standing still.
- Keeps the hold point away from other obstacles that PX4's collision-prevention sensors see.
- Clamps its own parameters, refuses to engage on the ground, and stops on disarm.
- Tells the pilot in QGroundControl, in plain English, about every trip, refused engage and
  wall-guard action, and warns when a hold gets close to a limit (`docs/pilot-status.md`).

Gate dates: Gate 1 31 Jan 2027, Gate 2 30 Apr 2027, Gate 3 (real flight on a partner's
drone) 31 Jul 2027.

### Tools for a drone maker

- **Evaluation kit** (`./evaluate.sh`, `docs/eval-kit.md`): flies six field failures with
  Structure Hold and with tuned PX4 in one command and prints the comparison table. A
  partner's real flight session becomes a one-page benchmark report.
- **Log health check** (`eval/log_health.py`, `docs/log-health.md`): reads one PX4 flight log
  and says in plain English whether PX4 is really flying on the VIO, and what to set if not.
- **Outdoor scoring** (`eval/rtk_truth.py`, `docs/rtk-truth.md`): scores a partner's outdoor
  flights against RTK GPS, logged but not used by the drone.
- **Wind fit** (`eval/fit_wind.py`, `docs/wind-fit.md`): fits the simulator's drag, wind,
  turbulence and near-wall shelter from flight logs. Checked on Gazebo holds with known
  wind: within about 3 %.
- **Airframe fit** (`eval/fit_airframe.py`, `docs/airframe-fit.md`): turns one PX4
  autotune flight into a simulator model of the customer's drone (thrust, motor lag,
  torque, rate gains), so the policy can be fine-tuned on it. Checked on the Gazebo x500:
  within 1 to 3 %.
- **VIO error fit** (`eval/vio_fit.py`, `docs/vio-fit.md`): fits the simulator's estimate
  errors to real VIO. Done on three public drone datasets (EuRoC, UZH-FPV, TUM-VI) with two
  open-source VIOs, Basalt and OpenVINS.
- **Height settings** (`docs/height-from-range.md`): how to set PX4 up to hold height on a
  downward rangefinder, over floors that climb and with doors slamming.
- **Integration guide** (`docs/integration-guide.md`): the interface spec (inputs,
  outputs, modes, trips, parameters, messages, resource budget). Confidential, for drone
  makers under agreement.
- **Safety manual and failure table (FMEA)** (`docs/safety-manual.md`): operating limits,
  do-not-use cases, safety layers, pilot messages, and each failure mode with the test that
  covers it. The parts list and standards mapping are in `docs/assurance-pack.md`.
- **Auterion app** (`docs/auterion-app.md`): the same flight code as an app for drones that
  run AuterionOS. Flown on stock PX4 in simulation only, not on a real Skynode.

## Second capability: Route Follow

Fly an operator-given route (PX4 mission waypoints) through tunnels and corridors on the
same position estimate, with optional 1D rangefinders to keep off the walls
(`docs/route-follow.md`). Started 2026-11-01, simulation only. On four benchmark routes in
Gazebo the policy (v3) touched no wall in 32 flights, where tuned PX4 in Mission mode touched
in 4, and stayed within 0.12 to 0.16 m of the route against 0.32 to 0.39 m. It also turns back in
a corridor and flies out of a tunnel into an 8 m/s side wind (`docs/route-turns-exits.md`). In 300 m of
tunnel the camera's position drifts by a metre or more: tuned PX4 follows it into the wall in 7 of 8
flights, while the policy, with five rangefinders keeping that position to the middle of the tunnel,
touched in none and stayed within 0.11 m of the line (`docs/route-centre-filter.md`). On random routes
where four or five things go wrong at moments nobody planned (the camera jumps, freezes or goes
silent, a rangefinder hangs, a blast of air), it touched a wall in 2 of 16 flights and tuned PX4 in 12
(`docs/surprises.md`). On models of five real places (a warehouse, a bridge, a steep water pipe, a 35 m
shaft and a stairwell) it came too close to something in 4 of 40 flights, all four at the corners of the
narrow stairs, where tuned PX4 did in 10, and it stayed nearer the line in all five places
(`docs/route-places.md`). The policy is not released and not a PX4 mode yet. Structure Hold stays the main
product.

## Not in scope

VIO or SLAM, mapping, path planning, obstacle avoidance, a ground station, and vision in
the policy (`docs/decisions.md`). The module uses the drone's existing position estimate.

## Layout

| Folder | What lives there |
| --- | --- |
| `envs/` | Wind and near-wall model, estimate errors and an EKF2-like estimator, simulator backends, the Structure Hold and Route Follow tasks |
| `training/` | `launch.py` (runs everything, enforces the rules), training scripts, configs, released policies |
| `eval/` | Scoring (on true position), Gate 1, the tuned-PX4 baseline and SITL benchmark, the fit tools |
| `sim2real/` | PX4 SITL Docker image, Gazebo worlds and wind plugin, the estimate bridge and field faults, the PX4 module, the Auterion app, the partner's files |
| `experiments/LOG.md` | One line per real run, failures included |
| `docs/` | Design notes, results and decisions (`decisions.md` is the record of what is settled) |

## Quick start

```
conda env create -f environment.yml && conda activate dronenav   # or: pip install -e .[dev,torch]
ruff check . && pytest -rs
python -m training.launch --config training/configs/selfcheck.yaml --smoke --device cpu
```

`launch.py` refuses a busy GPU, more than 1 GPU, or a run expected to take over 1 hour
unless `--approved` is passed. It writes each run to its own folder under `runs/` and logs
real (non-smoke) runs in `experiments/LOG.md`. More commands, including SITL and the PX4
module's tests, are in `CLAUDE.md` and `sim2real/px4/README.md`.

## Compute

Policies train in our own batched PyTorch simulator. The Gazebo benchmarks fly in cloud
containers. Longer training and scoring runs go on a shared university GPU server (RTX 4500
Ada cards), always inside Docker and on at most 2 free GPUs (`docs/gpu-server.md`). Isaac Lab
is wired in behind the same interface but has not passed our parity check yet
(`docs/isaac-lab.md`).

## License

Proprietary. Copyright (c) 2026 Zain Ali, all rights reserved. No use, copying or
distribution without written permission; see `LICENSE`.
