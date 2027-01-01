# Working in this repo

**Structure Hold**: one onboard PX4 flight mode that holds a quadrotor 1 to 3 m from a
structure (wall, pier, deck underside) in gusts without GPS, robust to a noisy, late, jumpy
or missing position estimate, with a classical watchdog that hands back to stock PX4.
A small learned outer loop (RL, PPO) commands body rates + collective thrust to PX4's stock
rate controller. Customers: small/mid PX4 drone makers selling into civilian inspection.
Every result is measured against a properly tuned stock PX4.

**Route Follow** (second capability, started 2026-11-01, `docs/route-follow.md`): fly an
operator-given route (PX4 mission waypoints) through tunnels and corridors on the same
estimate, tracking a target moving along the route, with optional 1D rangefinders to keep
off the walls. Mock and CPU only until the GPU server is up; Structure Hold is unchanged.
The tracked Route Follow policy is v3 (`training/policies/route_follow_v3.*`, not released; flown on
all seven Gazebo routes on 2026-12-28, `docs/route-turns-exits.md`, and on 2026-12-29 with the centre filter, a small
classical filter in front of it by which the rangefinders keep the estimate to the middle of the passage: no wall contact
in 56 flights, `docs/route-centre-filter.md`), and since 2026-12-30 with a guard against leaps and frozen pictures and a
target that waits for a silent camera, built on random flights where anything can go wrong (`docs/surprises.md`); v2 stays in the repo because the worlds and
stress configs score it against the PD yardsticks. Its SITL baseline (Nov 2026) is tuned PX4 Mission mode flying four fixed route worlds in Gazebo
(`sim2real/route_follow/`), scored on the mock's own walls.

Out of scope (docs/decisions.md): VIO/SLAM, mapping, planning, obstacle avoidance, ground
station, vision in the policy. The module consumes the drone's existing position estimate.

## Rules (from the owner, Zain; these override any default)

- **Attribution:** commits are authored by the repo owner's git identity only. No Claude or
  Claude Code attribution anywhere: no Co-Authored-By, no Claude-Session, no "Generated
  with" lines in commits, PR bodies, comments or issues. CI (`repo-hygiene`) rejects them.
- **Folders:** on Zain's Mac, `~/Desktop/Projects/DroneMedic` is read-only reference; never
  edit, move or delete anything there. All new code goes in this repo.
- **Merging:** merge your own PR once CI is green and it does what it was meant to. Ask
  first only for big things: changing a Decided row in `docs/decisions.md`, runs over 1 h
  or on more than 1 GPU, installing system software on the Mac, spending money, anything
  hard to undo. Chains of sub-1 h checkpointed runs (`params.resume`) are fine.
- Every training script has a smoke mode (`--smoke`: a few iterations, 1 GPU or CPU).
  Run it before saying anything works. Launch runs through `training/launch.py`.
- Real runs are logged in `experiments/LOG.md` (date, commit, config, result, baseline),
  failures included; smoke runs never are. Every reported result is compared against the
  tuned-PX4 baseline (`eval/baselines/px4_tuned_v2.params`), or in the mock against the
  cascaded PD yardstick, saying which.
- Run `nvidia-smi` before any GPU job; use only free GPUs. Ask before any run over 1 hour
  or on more than 1 GPU (`launch.py` enforces both; `--approved` overrides only with a yes).
- Never commit secrets, datasets, or files over 50 MB. Checkpoints and ulogs stay out of
  git (`runs/` is ignored); only released policies in `training/policies/*.onnx` (tens of KB)
  are tracked. Customer interview notes stay out unless fully anonymised.
- Frames and units follow `docs/conventions.md`. Decisions live in `docs/decisions.md`.

## Stack

- Python 3.10 to 3.12 (conda env `dronenav`, Python 3.11). Shared core is **NumPy + PyYAML
  only** so it imports in Isaac Lab, the SITL image and the Mac; PyTorch only in the
  batched sim and training (`.[torch]`: torch, `rsl-rl-lib==5.5.1` pinned, onnx, onnxruntime).
- RL: rsl_rl PPO, asymmetric actor-critic, 64x64 ELU MLP actor on a 15-step observation
  history, exported as `policy.onnx` + `policy.json`.
- Simulators: batched PyTorch mock (`envs/sims/torch_quad.py`, CPU, used for all training
  so far) and Isaac Lab 2.3.2 / Isaac Sim 5.1 behind the same seam (`envs/sims/isaac_quad.py`,
  Proposed until it passes `eval/sim_parity.py` on the GPU server; docs/isaac-lab.md).
- Flight stack: **PX4 pinned at v1.17.0** (moving it means re-tuning the baseline), Gazebo
  Harmonic, headless SITL in Docker (Ubuntu 24.04, MAVSDK-Python 3.17.4), MAVLink ODOMETRY
  into EKF2 as external vision, GPS off. No ROS 2 in the loop. The module and both
  simulators also build and fly on PX4 v1.16.2 and v1.18.0, compatibility only, no
  benchmark numbers there (Decided 2026-11-09, `docs/px4-versions.md`).
- Onboard module: plain C++ PX4 module, policy compiled in as an MLP header (no ONNX
  runtime, no heap). Software only (decided 2026-10-30): no drone of our own; the PX4
  Gazebo x500 is the benchmark drone, and real flights go on a design partner's drone.
- Auterion variant (decided 2026-11-02, `docs/auterion-app.md`): the same flight code as an
  AuterionOS app; ROS 2 Humble + `px4_ros2` inside that app only. Nothing signed up or paid
  for at Auterion (Skynode Developer program, Suite) without asking Zain.
- Lint/test: ruff (line length 100, rules E F W I B UP), pytest. CI installs CPU-only torch.

## Layout

| Path | What lives there |
| --- | --- |
| `envs/disturbance/` | Stateless wind + near-wall force model (NumPy core, torch adapter); near-wall flow terms off by default (`docs/near-wall-flow.md`); wind that changes along the wall (`zones`, off by default, `docs/wind-by-place.md`); an optional second surface (a deck overhead: its shelter and edge shedding; `docs/bridge-holds.md`) |
| `envs/ambient/` | The air and the power (NumPy only; `ambient:` in an env config, off by default): air density from temperature, altitude and humidity, battery level and sag, rain, ground, ceiling and wall effect on the rotors, wind on the barometer's port. The list of every environmental factor, where each one lives and what is still missing is `docs/environment-factors.md` |
| `envs/estimate/` | Estimate corruption (delay, noise, bias, jumps, dropouts, dead-reckoning), the EKF2-like fusion (`ekf.py`; barometer pressure steps, `baro_step_*`; a downward rangefinder as the height reference, `height_source: range`; PX4 v1.17's own height path, `range_ctrl` (EKF2_RNG_CTRL) with a terrain state, bias estimators and `ev_height`, checked against PX4's EKF2 code, `docs/height-from-range.md`; floors with slopes and things on them, `floor.py`, `floor:` in an env config), poor seeing per episode (`degrade_*`: flicker, glare, blank or wet walls, smoke; severities assumed), the position guard (`guard.py`, `guard:` in a Route Follow env config, off by default: a position that leaps or a camera that repeats itself is not believed; NumPy or torch; `docs/surprises.md`) and the heading error a compass near steel puts in the attitude (`heading.py`, `heading_error:` in an env config, off by default; `docs/heading-error.md`) |
| `envs/sims/` | Simulator backends behind one seam (thrust, body torque, external force in; `QuadState` out), PX4-shaped rate PID |
| `envs/structure_hold/` | The task: env, reward, airframe presets (`airframes.py`: `gz_x500`, `gz_x500_sitl`, and other sizes built from published specs: `small_300g`, `mid_3kg`, `heavy_16kg`; `docs/airframe-sizes.md`), PD yardstick, fallback, surface passes (`passes.py`: the hold point moving 5 m along or up the wall, `surface_pass`, off by default; `docs/surface-passes.md`) |
| `envs/route_follow/` | Route Follow (second capability): random corridor and tunnel routes, plus arched drifts, narrowed stretches and side branches (`routes.py`), turns past 100 degrees made at rest, tunnel exits into wind (`open_prob`, `open_air`), walls, target and rangefinder beams on tensors (`geometry.py`), the env (with `push`, off by default: the accelerometer's reading of how hard the air pushes, two more inputs; `docs/route-turns-exits.md`), the centre filter (`centre.py`, `centre:` in an env config, off by default: the rangefinders keep the estimate to the middle of the passage before any controller sees it; it assumes the route runs down the middle; `docs/route-centre-filter.md`), random surprises (`surprise.py`, `surprise:`, off by default: fourteen kinds of thing that go wrong at a random moment, the same draws in the mock and in Gazebo) and the target that waits while the camera is silent (`wait:`, off by default; `docs/surprises.md`), the PD yardsticks (estimate only, and with range centring); `ambient:` acts on the nearest wall, floor or roof (`docs/environment-factors.md`) |
| `envs/frames.py` | The only place ENU/FLU <-> NED/FRD conversions live; also latitude, longitude and altitude to ENU metres (`geodetic_to_enu`, WGS84) |
| `training/` | `launch.py` (`--gpu N` pins a card, `--set params.KEY=VALUE` overrides one value; a numeric path segment steps into a list, `params.controllers.1.policy`), `queue.py` (runs a `queues/*.yaml` job list, `server_week1.yaml` first, then `server_week2.yaml`, `heading_error.yaml`, `route_gazebo.yaml`, `baro_successor.yaml`: every free GPU busy, SITL batches on the other cores, chains of sub-1 h parts; `docs/gpu-server-plan.md`), `isaac_parity.sh` (the Isaac Lab first hour as one command), `train_ppo.py`, `train_route_ppo.py` (Route Follow), `mirror_policy.py` (makes a trained Route Follow policy left-right symmetric; every route policy goes through it before it flies), `eval_policy.py`, configs, released `policies/` (README lists each version) |
| `eval/` | `metrics.py` (one scorer for sim/SITL/real, on TRUE position), `gate1.py`, `gazebo_check.py`, `sim_parity.py`, `vio_fit.py` (fits `envs/estimate` to real VIO error, drift per time and per distance flown; `vio_basalt/` runs Basalt VIO on EuRoC, UZH-FPV and TUM-VI in Docker, `vio_openvins/` OpenVINS without ROS on the same flights, evaluation only), `vio_render/` (renders hold flights in fog, dust and low light as stereo + IMU datasets, NumPy ray caster or Isaac Sim, and runs Basalt on them; `tracks.py` turns its error into recordings the estimate bridge plays back; `hazards.py` adds glare, flicker, tiles, wet walls, people and smoke, `docs/camera-scenes.md`; `docs/vio-render.md`), `vio_live/` (the tracker in the loop: Basalt runs on pictures drawn from where the drone really is, in the mock and, through a server on the host, in Gazebo at a quarter of real time; `docs/camera-live.md`; `ground_start.py` starts it again and again on a resting drone, no simulator, `docs/wrong-start.md`), `settle_split.py` (settle vs steady hold), `pass_score.py` (a Gazebo pass scored against the moving hold point: standoff, along-pass error and the true distance to the wall, `wall_p95_m`), `long_hold.py` (10-minute Gazebo holds minute by minute; `docs/long-holds.md`), `height_split.py` (a Gazebo batch's hold error split into horizontal and vertical, how much of the vertical part is a height offset EKF2 already had on the ground, and the score against a fixed hold point; a read-out: the Gazebo runners take that offset out and score against the fixed point themselves since 2026-11-10, `eval/ulog.py` `gazebo_reference`), `partner_session.py` (scores a partner's real flight session against tuned PX4, on mocap truth or outdoors on RTK), `rtk_truth.py` (RTK GPS as the outdoor truth: RTK-fixed `sensor_gps` samples only, logged and not fused, the wall from surveyed points, coverage reported and a warning when EKF2 fused GPS; `rtk_check.py` checks it on Gazebo flights where the truth is known; `docs/rtk-truth.md`), `route_follow.py` (scores Route Follow controllers on true position against the PD yardsticks; `params.only` runs some sets), `route_places.py` (the same on one route file's own walls and boxes; `docs/route-places.md`), `field_faults.py` (scores Gazebo flights on the scripted field faults), `eval_kit.py` (the evaluation kit behind `./evaluate.sh`: the five field faults flown with Structure Hold and tuned PX4 in one command, one comparison table; `docs/eval-kit.md`), `partner_report.py` (one-page HTML benchmark report from a scored partner session), `fit_wind.py` (fits `envs/disturbance`'s drag, wind, turbulence and wall shelter to flight logs; `docs/wind-fit.md`), `fit_airframe.py` (fits a drone's thrust curve, motor lag, torque per axis and rate gains from one PX4 autotune log into an env airframe YAML that `airframe:` loads; `docs/airframe-fit.md`), `hold_datasheet.py` (the hold datasheet from three `gate1` wind sweeps: the wind at which each controller still holds, per direction, distance and estimate quality; `docs/hold-datasheet.md`), `environment_factors.py` (each environmental factor on, one cell each, against the same hold without it: v22, v24 and the PD in the mock, in three parts under an hour; `docs/environment-factors.md`), `fault_rates.py` (crash rate per scripted estimate fault with a Wilson 95 % bound, tens of thousands of episodes in the mock, v22 and the PD; `docs/fault-rates.md`), `vio_runaway.py` (the module's VIO runaway check in the mock: false trips per hour and time to trip; `replay` runs it over a ulog), `log_health.py` (reads one PX4 ulog and says in plain English whether EKF2 really fuses the external position source, in the right frame, with the right heading source and `EKF2_EV_DELAY`, frame and delay measured against the IMU; `docs/log-health.md`), `baselines/` (tuned PX4, `run_baseline.py`; `--rescore` scores a flown batch again from its logs) |
| `sim2real/docker/` | PX4 SITL + Gazebo image (`run.sh build|hover-test|sitl|shell`); `build_kit.sh` packages the evaluation kit for a buyer, binary only (Decided 2026-11-02) |
| `sim2real/gazebo/` | `wall_slab`, `bridge_deck` and `bridge_pier` worlds (a scenario names its `world`; one with a `pass` block is a surface pass, `wall1m_pass_*`), C++ wind plugin (parity-tested against the Python model, second surface included), scenarios (a `payload` block fixes a mass under the x500, `*_payload25/35/50`, beside its middle in `*_payloadside`; a `prop` block damages one propeller, `*_propweak/propchip/propbad`, `sim2real/docker/damage_prop.py` and the `RotorImbalance` plugin; a `zones` list changes the wind along the wall, `wall1m_pass_corner_8ms`, `wall1m_pass_gap_8ms`; `bridge_gap_7ms` hovers between two decks; `faces.py` draws the four walls that are not flat, `pier_round_pass`, `tank_inside_pass`, `wall_column_pass`, `wall_ribs_pass`, from the lines in `envs/faces.py`, which the mock flies along with `wall_face`; an `airframe` block flies the x500 resized to 300 g or 3 kg, `*_small_300g`, `*_mid_3kg`, `airframe.py` and `sim2real/docker/resize_model.py`; the runners refuse a flight by the wrong drone; `docs/sizes-gazebo.md`) |
| `sim2real/estimate_bridge/` | Gazebo truth -> `envs/estimate` -> MAVLink ODOMETRY into EKF2; profiles (`vio_at_engage`, `vio_at_hover`, ...), scripted field faults (`field_faults.py`: VIO reset, restart, silence, freeze, drift, degrade (dust, fog, low light), runaway, a rangefinder stuck on one distance; `field_*` profiles, `docs/field-faults.md`), recorded Basalt errors played back (fault kind `replay`, `vio_tracks/`, `basalt_*` profiles; `docs/vio-render.md` "Flown in Gazebo"), wiring mistakes on purpose for the log health check (`frame_mistake`; `health_*` profiles), a scripted GPS/RTK receiver beside the VIO (`gps.py`, HIL_GPS; profiles with a `gps` block fly with GPS on, `gps_on.params`, `field_gps_*` and `field_rtk_float` faults; `gps: {fused: false}` logs the receiver without fusing it, `gps_logged.params`, `rtk_truth_*` profiles), two or three field faults drawn from the seed (`random_faults.py`, `field_random_*` profiles; `docs/surprises.md`), doors slamming on the real barometer path (`doors.py`; `doors_*` profiles), a scripted heading error through the vision yaw (`vision_yaw.py`; profiles with a `vision_yaw` block fuse it, `vision_yaw.params`, `field_heading_*`), a downward flow sensor and rangefinder in place of the VIO (`flow.py`, `flow.params`, `flow_*` profiles; `docs/flow-only.md`), the live camera tracker (`camera.py`, `camera_*` profiles; `docs/camera-live.md`) |
| `sim2real/px4/` | The Structure Hold module (`structure_hold/`), watchdog, keep-out (`KeepOut.hpp`), the surface pass's path (`PassPath.hpp`, `SH_PASS_LEN`), header exporter, SIH and Gazebo flight scripts (`pass_flight.py`: stock PX4 flying a pass in Offboard on trajectory setpoints, the pass yardstick; `run_failsafe.py`: radio loss and low battery beside a wall or under a deck, both controllers), `run_job.py` with `job_flight.py` (one whole inspection job in one flight: take-off, rows of passes, photo stops, the way back, landing; `docs/whole-job.md`), `boards/structurehold.px4board` (multicopter-only variant that fits a 2 MB flight controller), `tools/params_yaml.py` (generates `structure_hold_params.yaml`, the form PX4 v1.18 reads, from `structure_hold_params.c`; a test fails when it is stale), `version_check.sh <px4_tag>` (clone, build, parameter compare and SIH flight on one PX4 release), `ekf2_height/` (PX4's own EKF2, through its unit-test harness, on height scenarios beside the mock's fusion; `run.sh <PX4_DIR>`) |
| `sim2real/route_follow/` | Route Follow in Gazebo: four benchmark routes and three more (`routes/*.yaml`: `tunnel_long`, `tunnel_exit`, `there_and_back`) and five real places (`warehouse_aisles`, `under_bridge`, `pipe_steep`, `shaft`, `stairwell`; `docs/route-places.md`), drawn as worlds from `wall_slab.sdf`, the mock's route geometry in NumPy (`walls.py`; places built of solid boxes, `kind: open`, in `scenes.py`), stock PX4 Mission mode flying them on the estimate bridge (`mission_flight.py`, MAVSDK), random routes with random surprises (`--routes random`, `surprise.py`), or a route policy in Offboard (`policy_flight.py`, `run_mission --policy`, `--centre` / `--no-centre`, `--guard` / `--no-guard`; at most two at once on 4 cores), the host runner and scorer (`run_mission.py`, `--jobs`, `--rescore`); estimate profiles `route_*`; server queue `training/queues/route_gazebo.yaml` |
| `sim2real/assurance/` | The buyer's software parts list (`sbom.cdx.json`, CycloneDX, regenerated by `make_sbom.py`; CI fails when it is stale) for `docs/assurance-pack.md` |
| `sim2real/auterion/` | Structure Hold as an AuterionOS app (`docs/auterion-app.md`): a PX4 external mode in a ROS 2 node via `px4_ros2`, flying the module's own headers (`HoldCore.hpp`); AuterionOS package pinned to AuterionOS 4.6.2, SITL image and SIH flight against stock PX4 (`sitl_app_test.sh`) |
| `sim2real/partner/` | What a design partner loads and fills in: flight parameters, the session run sheet and `rtk_truth.params` for an outdoor session scored on RTK (`docs/partner-pack.md`) |
| `viz/` | Three.js log replay (built after Gate 3) |
| `experiments/LOG.md` | One line per real run |
| `docs/` | `decisions.md`, `conventions.md`, `metrics.md`, `gate1.md`, `baseline.md` (Gate 2 evidence), `gazebo_check.md`, `fallback.md`, `isaac-lab.md`, `real-flight-gap.md`, `bench-test.md`, `logging-flight.md`, `fan-rig.md`, `near-wall-flow.md`, `vio-fit.md`, `vio-render.md` (real Basalt VIO on rendered flights in fog, dust and low light, and Structure Hold flown on its recorded errors in Gazebo), `hold-offset.md`, `wall-range.md` (the rangefinder policy input), `gpu-server.md` (server setup, Claude access, parallel SITL), `gpu-server-plan.md` (the server's first week: the job queue in order, lanes, times, go/no-go checks, what needs Zain's yes; "Week 2" is the approved eight-item follow-on), `hold-datasheet.md` (where Structure Hold breaks over wind speed, direction, distance and estimate quality), `fault-rates.md` (failure rates per FMEA fault with 95 % bounds), `partner-pack.md` (confidential flight test pack for a partner drone maker), `route-follow.md` (the second capability: route flying through tunnels and corridors), `route-scenarios.md` (the route policy v2 flown in Gazebo against the tuned PX4 Mission, and the three routes added in Dec 2026), `route-turns-exits.md` (why v2 failed half turns and windy tunnel exits, what fixed it, and v3 flown on all seven routes), `route-centre-filter.md` (why v3 touched the wall in 300 m of tunnel and strayed in the narrow pipe, the centre filter that fixed both, its pass marks, results and limits), `surprises.md` (random flights where anything can go wrong, for the route policy and the wall hold: what broke, the guard, the wait and the filter's new rules, results against tuned PX4, what still goes wrong), `runaway-limit.md` (stricter limits for the VIO runaway check, `SH_WD_VIO_DV`, tested on the same flights: why 0.8 stays, what a false alarm costs, and the range hover's fault in a burst of dust), `slow-drift.md` (a camera that drifts off slowly along the wall: why the old check cannot see it, the raw gyro and accelerometer as the witness (`CleanInertial.hpp`, `SH_WD_SLOW_DV`), the brake after an alarm, its marks and results), `guard-cap.md` (a camera that walks away from the wall until the wall guard's 3 m are used up: the hand-over to the backup hover (trip `guard_cap`), the step back by which it finds out which sensor is wrong, its marks and results), `both-sensors-lost.md` (the camera lost and the rangefinder stuck or silent: how a stuck one is found out, the blind hold, and whether handing over at once is better), `wrong-start.md` (a camera that starts wrong on the ground and then stands still: no take-off until it restarts), `range-hover-dust.md` (that fault's cause, the fix (`WallTrack` in `RangeHover.hpp`: the wall is followed before the alarm too, four agreeing readings for a new surface), its marks and results), `frozen-camera.md` (a camera picture that freezes for good: why the height walked and Position mode crashed, what the module now takes out of EKF2 and when (`VisionCut.hpp`), its marks and results), `market-research.md` (what drone engineers need, ranked gaps, Nov 2026), `field-faults.md` (VIO reset, restart, link loss, freeze and drift flown in Gazebo vs tuned PX4), `wind-fit.md` (the wind model fitted from flight logs, checked on Gazebo holds with known wind), `airframe-fit.md` (a customer's drone fitted from one autotune flight, checked on the Gazebo x500), `airframe-sizes.md` (bring your own drone: v22 and v24 scored on a 300 g, a 3 kg and a 16 kg drone and on the x500 with a payload, the two limits found (thrust headroom and rotor lag), the v27 and v27 heavy training recipes; queue `training/queues/airframe_sizes.yaml`), `log-health.md` (the log health check: what it checks, how frame and delay are measured, tested on Gazebo logs with wiring mistakes made on purpose), `integration-guide.md` (confidential interface spec for a drone maker: inputs, outputs, modes, trips, parameters, ground-station messages, resource budget; its parameter table is pinned to the module by `sim2real/px4/tests/test_integration_guide.py`), `assurance-pack.md` (confidential buyer paperwork: parts list, statement of origin, standards mapping against ASTM F3201/F3269 and others, pointer to the safety manual sign-off; claims no certification), `eval-kit.md` (the one-command evaluation kit and the one-page partner benchmark report), `safety-manual.md` (operating envelope, do-not-use cases, safety layers, pilot messages and the failure table (FMEA) with a test reference per row, and a sign-off block; its messages and defaults are pinned to the module by `sim2real/px4/tests/test_safety_manual.py`), `failsafes-near-a-wall.md` (PX4's Return climbs into whatever is overhead when home is more than about 2 m away; land in place instead), `long-holds.md` (10-minute holds against tuned PX4: why the wall guard gives the hold point back, `SH_WALL_BACK`), `surface-passes.md` (the 5 m passes along a wall: a moving hold point in the mock, its Gate 1 style scorer and the server training job), `heading-error.md` (a wrong heading near steel: what it does to a hold, the mock model, the Gazebo vision-yaw profiles, the server queue), `bridge-holds.md` (holds under a bridge deck and in a pier's wake: the second surface, the two Gazebo worlds, v22 vs the PD in the mock, the server queue `training/queues/bridge_holds.yaml`), `baro-successor.md` (v28: v22 continued on barometer height, its check and server queue, and why it is parked), `rtk-truth.md` (RTK GPS as the truth for outdoor partner flights: what the scorer does and refuses, the logging parameters it needs, checked on Gazebo flights against the simulator's truth), `height-from-range.md` (holding height with a downward rangefinder over floors that climb, doors on the barometer and things under the drone: every EKF2 height set-up scored, the mock's height path checked against PX4's own EKF2 code with `sim2real/px4/ekf2_height/`, and the EKF2 settings to give a drone maker), `environment-factors.md` (every environmental factor that touches the flight: which simulator models it, where, what is assumed and what is missing; the mock's `ambient`, pressure-step, poor-seeing, IMU-bias and glass options and how v22 and v24 fly with each on), `pilot-status.md` (what the pilot sees while the module flies: status lines, near-limit warnings and the live `DEBUG_FLOAT_ARRAY` "SH_STATUS" for QGroundControl; `PilotStatus.hpp`), `combined-faults.md` (field faults during a 5 m pass and two at once, v24 against tuned PX4, and the module faults they found: the range hover's brake and its rules in dust, the `blind_close` trip), `whole-job.md` (one whole inspection job in one flight and why the range input's reference no longer moves with the wall guard), `racking.md` (holds and passes along warehouse racking: the beam pattern both simulators share, `sim2real/gazebo/racking.py`, and why the range input is dropped along an uneven front), `uneven-faces.md` (passes round a pier, inside a tank, past a column and along ribs, both simulators), `route-places.md` (Route Follow through a warehouse, under a bridge, up a steep water pipe, a shaft and a stairwell), `flow-only.md` (a drone with no VIO, only a downward flow sensor), `sizes-gazebo.md` (a 300 g and a 3 kg drone in Gazebo, each against a tuned PX4 of its own), `camera-scenes.md` and `camera-live.md` (harder scenes for the camera tracker, and the tracker in the loop), `wind-by-place.md` (a pass into the jet at a building's corner or a gap between two, and a hold between two bridge decks), `damaged-prop.md` (a weak motor, a chipped propeller, both, and a load hung off-centre), `px4-versions.md` (the PX4 releases the module builds and flies on in simulation, v1.16.2, v1.17.0 and v1.18.0: what was checked on each, what v1.18 changed and how the module detects it at build time, what was not checked) |

## Conventions (details in docs/conventions.md)

- ENU world / FLU body in all Python; NED/FRD only at the PX4 boundary (SITL harness,
  estimate bridge, C++ module), via `envs/frames.py`, never ad hoc sign flips. Structure
  frame: x from drone to surface along the normal, z up.
- SI units everywhere (degrees only in human-facing configs). Quaternions `(w, x, y, z)`,
  body to world. Batched arrays `(num_envs, ...)`. Explicit `dt` and explicit seeds; no
  global RNG.
- Every run takes one YAML config and writes one folder under `runs/` (`config.yaml`,
  `stdout.log`, `metrics.jsonl`, `summary.json`).
- Seeds 9000 to 9999 are held out for Gate 1; training refuses them.
- `docs/decisions.md` rows change only in their own PR with the reason. Scope creep goes in
  its "Ideas parked" table, not into code. Keep `pyproject.toml` deps, `experiments/LOG.md`
  and `docs/decisions.md` append-only in spirit: add rows, don't rewrite history.
- Match the surrounding code: small modules, no premature abstraction or registries, plain
  prose comments that say why.

## Commands

```
conda env create -f environment.yml && conda activate dronenav   # or: pip install -e .[dev,torch]
ruff check . && pytest -rs
python -m training.launch --config training/configs/selfcheck.yaml --smoke --device cpu

# Train / score (mock, CPU)
python -m training.launch --config training/configs/structure_hold_ppo_v19.yaml --smoke --device cpu
python -m training.launch --config eval/configs/gazebo_check.yaml --device cpu        # ~25 min, release gate
python -m training.launch --config eval/configs/gate1_x500_ekf_v19.yaml --device cpu  # Gate 1, x500 fused
python -m training.launch --config eval/configs/gate1_x500_ekf_pass.yaml --device cpu # surface passes

# Route Follow (mock, CPU; docs/route-follow.md)
python -m training.launch --config training/configs/route_follow_ppo.yaml --smoke --device cpu
python -m training.launch --config eval/configs/route_follow_baseline.yaml --device cpu  # yardsticks
python -m sim2real.route_follow.run_mission --label <name> --jobs auto \
    --params eval/baselines/px4_tuned_v2.params --profile route_vio --seeds 1 2   # Gazebo Mission

# PX4 module unit tests (as CI runs them)
cd sim2real/px4/tests
g++ -std=c++17 -Wall -Wextra -Werror -I../structure_hold test_watchdog.cpp -o test_watchdog && ./test_watchdog
g++ -std=c++14 -O2 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-equal \
    -I../structure_hold test_policy.cpp -o test_policy && ./test_policy
g++ -std=c++14 -O2 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-equal \
    -I../structure_hold test_wall_guard.cpp -o test_wall_guard && ./test_wall_guard
# also test_params.cpp, test_handback.cpp, test_range_hover.cpp, test_vision_cut.cpp, test_clean_inertial.cpp,
# test_height_walk.cpp, test_pilot_status.cpp, test_keep_out.cpp and test_pass_path.cpp, same flags (sim2real/px4/README.md "Unit tests")
# Auterion app core (sim2real/auterion/README.md): test_hold_core.cpp, -std=c++17, same warnings,
#   -I../include -I../../../px4/structure_hold; SIH flight: sim2real/auterion/sitl_app_test.sh <PX4_DIR>

# GPU server, once (docs/gpu-server.md): env, tests, smoke runs, SITL image, parallel check
bash training/server_setup.sh
# then the first week's queue (docs/gpu-server-plan.md): --dry-run shows the plan, --smoke
# runs every job's smoke, --approved covers the jobs listed there for Zain's yes
python -m training.queue training/queues/server_week1.yaml --dry-run
python -m training.queue training/queues/server_week1.yaml --smoke

# SITL (needs Docker: the GPU server; --jobs auto flies many seeds at once on CPU cores)
sim2real/docker/run.sh build && sim2real/docker/run.sh hover-test
python -m eval.baselines.run_baseline --runner hold --label <name> --jobs auto \
    --params eval/baselines/px4_tuned_v2.params -- --profile vio_at_engage    # policy
python -m eval.baselines.run_baseline --label tuned_v1 --jobs auto \
    --params eval/baselines/px4_tuned_v2.params -- --profile vio_at_hover     # tuned PX4
./evaluate.sh        # evaluation kit: 5 field faults, Structure Hold vs tuned PX4, one table
```

CI (`.github/workflows/ci.yml`): ruff + pytest on 3.10/3.11/3.12 with CPU torch, the
launch smoke run, the module's C++ tests, a 50 MB file check and the no-attribution check.
`sitl-image.yml` builds the image and flies the hover test on PRs that change `sim2real/`.
Actions minutes are capped monthly (they ran out late Oct 2026), so PRs run the full set,
the after-merge run on main runs Python 3.11 only, sitl-image does not re-run on main
(`workflow_dispatch` to run it by hand), and a new push cancels a PR's older run.

## Current state (late Oct 2026; check docs before relying on it)

- Released policy: **v24** (`training/policies/structure_hold_v24.*`, since 2026-11-10,
  Zain's yes), for a drone with a forward rangefinder: v22 plus inputs 22 and 23, the
  rangefinder's wall distance (next bullet). The module's `PolicyWeights.hpp` and test
  vectors are generated from it. **v22** (released 2026-10-31: v19 plus a 21st input, the
  time since engage, `docs/hold-offset.md`, read when the header has `HAS_ENGAGE_TIME`) is
  the fallback for a drone without a forward rangefinder: export the header from its ONNX
  for that build, do not commit it (`sim2real/px4/README.md`). Every result written before
  2026-11-10 that says "the released policy" means v22.
- Wall-range input (Nov 2026, `docs/wall-range.md`): inputs 22 and 23 are the forward
  rangefinder's distance error against a reference latched at engage and its usable flag
  (mock: `cfg.range`, `RangeSensor`, off by default; module: `RangeReference` in
  `WallGuard.hpp`, read when the header has `HAS_WALL_RANGE`). v24, the first policy
  released with it: its Gazebo re-fly with `--rangefinder` (cloud, 2026-11-09) came out
  tighter than v22 (mean p95 0.18 against 0.20 m, -5 to -12 %, 18 to 38 % less toward the
  wall, smoother, 0 crashes) and 44 to 45 % tighter than tuned PX4. Without a rangefinder
  it only ties v22 in the mock.
  On 5 m surface passes in the mock (rangefinder on, run `20261126-200259`) it passes 7/7
  against the PD, 12 to 21 % tighter than v22 in every cell, no crash. In Gazebo (2026-12-24,
  `docs/surface-passes.md`) it keeps its distance to the wall on a pass whose line is not
  parallel to it, which tuned PX4 cannot.
- Long range readings (2026-11-26, Proposed, `docs/wall-range.md` "Readings that are too
  long"): glass, a wet or mirror-like face and water make the rangefinder read too far, and
  v24 flew at the wall in the mock (59 % of episodes). `RangeReference` and the mock's gate
  (`range.long_step_check`, on by default) now take a step to a longer distance only when
  the position estimate moved away from the wall by as much; the wall guard's gate is
  unchanged. Mock, reference latched at engage as the module does (`range.latch_reference`):
  no glass episode touches the wall (112 of 768 without the check); a beam already through
  the glass at the engage still made v24 back away. Since 2026-12-10 (Proposed,
  `docs/wall-range.md` "Glass and water: the surface memory") `RangeReference` and the mock
  (`range.surface_memory`, on by default) remember what the beam hits: a quick step, or one
  after a dropout the estimate did not see, is a change of surface kept as an offset, and
  Structure Hover on the rangefinder has a memory of its own (`WallTrack`). v24 on glass holds as tight
  as without it in the mock and in Gazebo (`glass_*` estimate-bridge profiles,
  `eval/configs/glass_water.yaml`). Since 2026-12-12 (Decided, Zain) such faces are inside
  the envelope for a v24 build with the surface memory, GPS off, with the rangefinder's
  guards accepted as lost there; water spray stays out (safety manual 1.16, F15, F54, F55).
- Gate 1 (sim): passed on the x500 through the EKF2-like fusion, nominal and stress
  (dropout cell capped at 3 s; 3 to 5 s is a known estimator limit, the 5 s watchdog
  `SH_WD_EST_TO` takes over). Interviews, the other half of Gate 1, are still open.
- Gate 2 (Gazebo SITL vs tuned PX4, 8 seeds): on barometer height (`px4_tuned_v2.params`,
  Decided 2026-11-01; `EKF2_HGT_REF` 0, flown in the cloud 2026-11-09) tuned PX4 0.33 m,
  v22 0.20 m, mean p95 -39 to -41 %, 0 crashes (`docs/baseline.md` "Scored like for like").
  Gazebo holds are scored like for like since 2026-11-10 (Decided, `docs/metrics.md`,
  `eval.ulog.gazebo_reference`): the height EKF2 reads on the ground before take-off (0.01
  to 0.45 m on the barometer, a constant the old scoring counted as hold error) comes out
  of the reference, and both controllers are measured against the setpoint at the start of
  the hold, not one PX4 moves after an EKF2 reset. A flown batch is scored again from its
  logs with `run_baseline --rescore`; each flight keeps the old number as
  `p95_logged_setpoint_m`. Scored the old way the same flights read tuned PX4 0.49 to
  0.53 m and v22 0.29 to 0.33 m (-34 to -46 %); every Gazebo table older than 2026-11-09
  (the -54 to -55 % on vision height, the -43 to -45 % with `EKF2_HGT_REF` 1, v19's -47 to
  -48 %) is on the old scoring; its logs are not in the cloud. In plain words: v22 holds about
  0.2 m, tuned PX4 about 0.33 m; quote those. Vision height is not allowed in flight by
  the safety manual. Crash is judged on the 60 s
  hold only; seed 6 is the hard seed. The mock fusion has a barometer-height option
  (`fusion.height_source: baro`, numbers from EKF2 on Gazebo hovers; `docs/baseline.md`
  "The mock fusion on barometer height"); `gz_x500_sitl`, and with it the release check,
  training and Route Follow, fly on it since 2026-11-03 (Decided). The Gate 1 configs state
  their own vision-height fusion block, so the Gate 1 numbers stand; every policy up to v22
  trained and was gated on vision height, and its check numbers on the barometer are in
  `docs/gazebo_check.md` "Policies judged".
- Gazebo on a busy machine (2026-12-25, `docs/metrics.md` "Gazebo flights a busy machine spoiled"):
  on 4 cores more than four flights at once starve PX4 of IMU samples and loosen every hold while
  the real-time factor still looks fine. `run_baseline` writes `imu_lost` per flight and names the
  ones over 2 %: those are void for either controller, whatever the result, and are flown again.
  Nothing heavy (mock runs, builds) beside flights.
- Module hardening (Phase 2, Oct 2026): the wall guard (`SH_WALL_MIN`, a forward
  rangefinder keeps the hold point off the wall; since 2026-12-24 it eases the point back in
  Structure Hold once there has been room for 5 s, `SH_WALL_BACK`; `WallGuard.hpp`) and the props-off bench
  test (`sim2real/px4/bench_test.py`, `docs/bench-test.md`), and Structure Land (second
  module mode, ext2, `SH_LAND_EN`: PX4's position controller lands on an xy point the wall
  guard keeps off the wall; the scripted sequence lands through it, `--land stock` for the
  old ending) and Structure Hover (ext3, `SH_HB_GUARD`: a trip next to a measured wall
  hands back to this guarded hover first, then Position mode). The cloud container can build
  PX4 v1.17.0 SITL itself (Python 3.12 venv for PX4's requirements) and fly SIH, including
  `sitl_test.py --wall` with a simulated rangefinder, and real flight controller firmware
  (apt `gcc-arm-none-eabi`; stock fmu-v6c plus the module overflows flash, so build the
  `structurehold` variant, `sim2real/px4/README.md`). Real flights follow
  `docs/partner-pack.md` on a partner's drone and are scored by `eval/partner_session.py`
  (mocap truth indoors; outdoors RTK truth since 2026-11-09, `docs/rtk-truth.md`: the receiver
  must be logged at full rate, `SDLOG_PROFILE` bit 11, and not fused). Safety hardening (Nov 2026): the
  module clamps its own parameters (`ParamLimits.hpp`; PX4 does not), refuses to engage on
  the ground (`SH_BENCH` 1 lifts it for the bench test only), stops on disarm, and the
  handback order lives in `Handback.hpp` (decided rows, pinned by `test_handback.cpp`);
  `sitl_test.py` checks ground engage always, `--range-faults` and `--moving-engage` on demand.
  Field faults (Nov 2026, `docs/field-faults.md`): scripted VIO reset, restart, silence,
  freeze, drift and degrade (dust, fog, low light: a noisier, walking VIO and a spoiled
  rangefinder; the wall guard's spike gate keeps short returns from moving the hold point) flown
  vs tuned PX4; `SH_HB_RANGE` (on by default since 2026-11-02) keeps
  Structure Hover off the wall on the rangefinder alone when the position estimate is gone,
  and `SH_WD_FRZ_T` (1 s, on by default since 2026-11-02) trips on a VIO fix that stops moving.
  That hover follows the wall from the engage on (`WallTrack`, 2026-12-31, `docs/range-hover-dust.md`; before, a
  burst of short returns at the alarm could swing it into the wall). A frozen
  fix is also taken out of EKF2 (`VisionCut.hpp`, 2026-12-31, `docs/frozen-camera.md`; under `SH_WD_EV_CUT`):
  height and velocity at once, the position too once anything but that hover flies; before, the
  height walked and Position mode crashed on it.
  Heavy dust (Nov 2026, `docs/field-faults.md` "Heavy dust"): `SH_WD_VIO_DV` (0.8 m/s, on by
  default) trips on a VIO whose velocity runs away from the IMU's over 3 s (`RunawayFix`) and
  hands back as if the position were lost; `eval/vio_runaway.py` scores it in the mock and
  replays a ulog (`replay <ulg>`) to set the limit on a partner's own logs. A slow runaway, which EKF2
  explains away with its tilt, is caught against the raw gyro and accelerometer over 6 s
  (`SH_WD_SLOW_DV`, 0.8 m/s, `CleanInertial.hpp`, 2026-12-31, `docs/slow-drift.md`), and the same
  sensors brake the backup hover along the wall after any runaway alarm. A camera that walks away from the
  wall past the wall guard's 3 m cap trips `guard_cap` (`GuardSpent`, Decided 2027-01-01, `docs/guard-cap.md`):
  Structure Hover takes over and steps back 0.6 m to find out whether the camera or the rangefinder is wrong; the guard's
  push in that hover is limited to 0.5 m/s, because on a stuck rangefinder it chased the drone away.
  Without a position that hover checks its rangefinder against the raw gyro and accelerometer (`WallTrack::stuck()`),
  and with no distance to believe it holds still on them for 30 s, telling the pilot to take over, before it trips
  `range_lost` (2027-01-01, `docs/both-sensors-lost.md`; before, it flew 250 to 680 m away on a stuck one).
  Water running down the wall makes a VIO climb a few cm/s and the drone sink: `SH_WD_BARO_DZ` (0.45 m over 40 s,
  doors left out, `HeightWalk.hpp`, 2027-01-01, `docs/falling-water.md`) holds EKF2's height against the
  barometer's, trips `height_walk`, and Structure Hover stays at the height the drone really has. Before take-off
  (`SH_WD_GND_V`, 0.3 m/s, `StillFix`): a VIO that says it went over 0.3 m within 10 s while the vehicle sits
  disarmed and at rest blocks arming in every mode until it restarts (silent for 5 s, or its reset
  counter moved and 10 s still; since 2027-01-01, `docs/wrong-start.md`), through a fourth registration with
  commander (an arming check with no mode attached); `sitl_test.py --prearm` flies it.
  Keep-out (Nov 2026, `KeepOut.hpp`, `SH_KO_DIST`, -1 follows PX4's `CP_DIST`): PX4's
  collision-prevention data (`obstacle_distance`, side-facing `distance_sensor`s) keeps the
  hold point of all three modes that far from obstacles other than the structure; not
  avoidance. `structurehold.px4board` also drops the Septentrio GNSS driver so the fmu-v6x
  build still fits; with v24 it also drops three unused EKF2 options and is at 99.44 %
  then, 99.74 % (5.2 KB spare, three unused shell tools and the ICM-20602 driver dropped too) on
  2027-01-01: a bigger feature needs room made first.
  GPS on (2026-11-02, decided; `docs/field-faults.md` "GPS on"): the envelope allows a GPS or
  RTK receiver fused beside the VIO, with the forward rangefinder required (`SH_WALL_REQ` 1):
  on a 1.5 m GPS jump tuned PX4 hit the wall on 3 of 3 seeds, v22's wall guard held 0.70 m;
  no module code was added (safety manual 1.3). PX4 v1.17's `EKF2_HGT_REF` 1 is GPS height,
  not barometer (0); the benchmark set said 1 until 2026-11-02 and flew on the barometer only
  because there was no GPS; it says 0 now (`eval/log_health.py` warns on 1).
- Surface passes (Nov 2026, `docs/surface-passes.md`): the hold point moves 5 m along or up
  the wall at the same standoff. The velocity input is relative to the moving hold point, so
  no new input: v22 flies passes as it is. Mock: scored Gate 1 style by
  `eval/configs/gate1_x500_ekf_pass.yaml`. Module (2026-11-10, Proposed): `SH_PASS_LEN`
  (0 = off, the default), `SH_PASS_DIR`, `SH_PASS_SPD`, `SH_PASS_T0`; the wall guard and
  keep-out act on the moving point, and the pass waits once the fix is 2 s stale. Gazebo
  (`wall1m_pass_*`, 8 seeds each, cloud): v22 against tuned PX4 flying the same pass in
  Offboard on trajectory setpoints (`pass_flight.py`), scored by `eval/pass_score.py`; level
  with a healthy estimate, v22 ahead on the VIO-jump seed, no crash.
  `pass_s0` (`training/policies/structure_hold_pass_s0.*`) is the server's pass-trained
  candidate: a little tighter than v22 on the same Gazebo passes and on the 60 s hold
  benchmark (like for like 0.18 against 0.20 m, 7 to 15 %, 2026-11-10), not released: it
  fails the release check's ring rule by a small margin. Its recipe on two more seeds
  (2026-11-26) holds 21 to 23 % tighter than v22 in the check and fails the same ring rule
  each time (`docs/gazebo_check.md`); a release is Zain's call.
- Heading error near steel (2026-11-09, `docs/heading-error.md`): in the mock v22 holds a
  15 deg wrong heading but circles into the wall at 30 deg (100 % crash, the PD holds); the
  server queue `training/queues/heading_error.yaml` trains two heading candidates. In Gazebo
  (80 flights, cloud, same day) it went the other way: v22 held all 8 drift-to-30-deg flights
  where tuned PX4 hit the wall in 4 of 8. EKF2 did not keep a 30 deg vision-yaw offset
  (14 to 22 deg mean), so Gazebo is milder than the mock's fixed error, and the 30 deg-from-
  takeoff batches are muddied by stock PX4 circling before the engage.
  Candidates trained on a wrong heading in the mock (`structure_hold_ppo_heading_cloud.yaml`)
  hold a fixed 30 deg with ~0 crashes but lose true-heading tightness or smoothness; none
  passes the check and none is flown.
- Barometer-height successor (2026-11-09, `docs/baro-successor.md`): v28 is v22's recipe on
  the barometer with nothing else moved (`structure_hold_ppo_v28_baro.yaml`, check
  `gazebo_check_v28.yaml`, queue `training/queues/baro_successor.yaml`, three seeds). Ready
  but parked, not trained: the cloud's height split found v22's looser Gazebo holds on the
  barometer were a constant offset between EKF2's height and the truth that the scorer
  counted, not the policy; and the seed-repeatability retrains of v22's recipe, which
  trained on the barometer, came out 6 to 10 % tighter in the check, at the edge of seed
  luck. The successor worth a Gazebo re-fly is v24; the queue's v24 arm is switched off.
- Other drone sizes (2026-11-10, `docs/airframe-sizes.md`, mock only, against the PD): v22
  and v24 hold a 300 g, a 3 kg and a 16 kg drone and the x500 with up to a 35 % payload
  without a retrain, because the module asks for thrust as a share of weight and for body
  rates from the drone's own tuned rate loop. Two things limit it, neither of them weight:
  thrust headroom (hover at or below 0.88 normalised, the module's 0.9 clamp) and how fast
  the drone answers (rotor lag up to about 40 ms for v22, 60 ms for v24; at 120 ms, assumed
  for a 16 kg drone on 33 inch props, nothing holds, the PD included). `v27` (wide airframe
  spread) and `v27 heavy` (rotor lag to 150 ms, `airframe_rand.rate_loop_follows_lag`) are
  server training recipes, not trained yet. In Gazebo
  the 300 g and the 3 kg drone fly since 2026-12-31 (`docs/sizes-gazebo.md`), each against a tuned PX4 of
  its own (`eval/baselines/px4_tuned_<size>.params`): v24 0.18 and 0.21 m, tuned PX4 0.34 m on both.
- VIO fit (`docs/vio-fit.md`): Basalt on EuRoC (2026-11-01), then Basalt and OpenVINS on
  UZH-FPV and TUM-VI in the cloud (2026-11-26; the dataset hosts are allowed in the cloud
  environment, EuRoC's host answers 429). Drift goes with distance flown: near hover the
  default walk is right or safe, carried at walking pace 0.02 m/sqrt(s) (Route Follow's
  guess), racing 2 to 5 % of the distance; no run lost tracking; defaults unchanged.
- Next: the bench test on a partner's flight controller, Isaac Lab parity on the GPU
  server once it arrives. Gate dates: Gate 1 31 Jan 2027, Gate 2 30 Apr, Gate 3 31 Jul.

## Notes for future Claude sessions

- Read `docs/decisions.md` before changing behaviour; Decided rows are settled. A new
  finding that contradicts one is a Proposed row plus a question to Zain, not a silent edit.
- **Releasing a policy:** the mock score alone has not predicted Gazebo (v3, v8, v11, v12
  looked good and flew worse). A candidate must beat the released policy on
  `eval/configs/gazebo_check.yaml` before a Gazebo re-fly, and is released only if Gazebo
  confirms it. A check margin inside about 10 % in pooled p95, or a verdict that rests on one
  replay cell, is within seed luck (`docs/gazebo_check.md` "Seed repeatability"): train such a
  candidate on three seeds before believing it. Then regenerate both module headers
  (`sim2real/px4/README.md`) and the parts list (`python -m sim2real.assurance.make_sbom`),
  update `training/policies/README.md`, and add the decision row.
- Where things run: simulations go on the GPU server, not the Mac (Zain, 2026-10-31). The
  server turned out to be a shared university machine (2026-11-09, `docs/gpu-server.md` "The
  server we got"): reached only by `ssh gpu` from the Mac on the VPN, at most 2 GPUs at once,
  Gazebo batches fly in cloud containers for now and the server does GPU and mock work
  (CPU training there is too slow under other users' load).
  Every run on the server goes inside Docker (Zain, 2026-11-26): mock training and scoring
  through `training/docker/run.sh` (`docs/gpu-server.md` "Runs in Docker"), Gazebo in the SITL image.
  Until it is up, the cloud container (4 cores, no GPU) does mock training, scoring, C++
  unit tests, docs and PX4 SIH flights (`sim2real/px4/sitl_test.sh`), and it can run Docker
  too: `sudo dockerd &`, then `sim2real/docker/cloud_build.sh` builds the SITL image (PX4's
  Gazebo base image, as the OSRF apt host is blocked) and Gazebo flights run one or two at
  a time (`pip install -e .[dev,torch,sitl]`). The server's first hour is
  `bash training/server_setup.sh` then `python -m training.queue training/queues/server_week1.yaml`
  (`docs/gpu-server-plan.md`: Isaac parity, v24 re-fly, Route Follow pipes, 10 to 12 m/s wind,
  the benchmark moved over, in one queue; `docs/gpu-server.md`). SITL
  flights use CPU cores only; `run_baseline --jobs` pins each to its own. The Mac (Apple
  M4) flew every Gazebo batch up to v22; only one session works in its checkout at a time,
  left clean on `main`.
- PX4 versions (`docs/px4-versions.md`): CI builds the module on v1.17.0 only. A change to
  the module's PX4 glue (`StructureHold.cpp/.hpp`, its `CMakeLists.txt`) or a new parameter
  should be run through `sim2real/px4/version_check.sh` on v1.16.2 and the newest v1.18 tag
  too; after editing `structure_hold_params.c`, regenerate the YAML
  (`python -m sim2real.px4.tools.params_yaml`). The final v1.18.0 was
  checked on 2026-12-24 with v24, and the module of 2026-12-26 on all three releases.
- Keep runs under 1 h (split with `params.resume`), and use `--smoke` first. A release's
  `policy.pt` is gone with its run folder; continue a release with `params.init_actor_onnx`
  (actor from the ONNX, fresh critic warmed up first; `training/train_ppo.py`).
- Branch from `main`, one folder per piece of work, one topic per PR. Point to docs rather
  than copying numbers into new places; numbers live in `docs/` and `experiments/LOG.md`.
- Keep this file current: when a change is significant to the architecture, dependencies,
  development workflow or coding conventions, update CLAUDE.md in the same PR. Do not
  update it for minor code changes.
- Zain prefers plain, simple explanations and wants work kept moving without asking.
