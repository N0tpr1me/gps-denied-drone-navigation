# A damaged propeller or a load off centre

Chipped propellers, tired motors and cameras hung on one side are on every working fleet, and until
December 2026 neither simulator had any of them. This page flies four such drones in Gazebo, on the
hold benchmark's own wind, v24 with its forward rangefinder against tuned PX4.

## What was added

A scenario can now change the drone it flies (`sim2real/gazebo/scenario.py`), from take-off on:

- `prop: {rotor, thrust_loss, imbalance_gcm}`: one rotor pulls less at the same speed, its drag
  torque with it, and its missing piece pulls the hub round once per turn. `imbalance_gcm` is the
  missing mass times its distance from the axis. `sim2real/docker/damage_prop.py` writes it into the
  x500's model.
- `payload: {..., offset_right_m}`: the payload of `docs/airframe-sizes.md` hung to one side.

**Why a new Gazebo system.** PX4's x500 turns its rotors at a tenth of the real speed, so an
off-centre mass on the rotor itself would shake the drone a hundred times too weakly and ten times
too slowly. `sim2real/gazebo/plugin/RotorImbalance.cc` works out the pull `m r w^2` at the real speed
and applies it at the rotor's hub. In the hover that is about 770 rad/s, 122 turns a second, and
the damaged rotor turns faster still to make up for its lost pull. The simulator steps 250 times a second, so this is just under the fastest shake it can carry; a rotor
turning faster than 125 times a second shows up folded back, still above 90 Hz and far above PX4's
filters.

**Not modelled:** the frame bending and the camera's or autopilot's soft mounts, the shake a camera
tracker would see (the position estimate stays the standard one), and a propeller that breaks in
flight.

## What is flown

The 60 s hold 1 m off a wall in 8 m/s of `wall1m_wind_8ms`, eight seeds, each controller: 64
flights.

| Scenario | The drone | Shake at the hover |
| --- | --- | --- |
| `wall1m_wind_8ms_propweak` | Front right rotor pulls 15 % less: a tired motor or a worn propeller | none |
| `wall1m_wind_8ms_propchip` | About 1 cm gone from one blade tip: 0.15 g, 12 cm out, and 10 % less pull | 12 N round and round, 6 m/s^2 |
| `wall1m_wind_8ms_propbad` | About 2 cm gone from one blade tip: 0.31 g, 11.5 cm out, and 15 % less pull | 25 N, 12 m/s^2 |
| `wall1m_wind_8ms_payloadside` | 0.52 kg (25 %) hung 10 cm to the right: the centre of mass moves 2 cm | none |

The missing mass is worked out from a plastic 10 inch propeller of about 10 g; the loss of pull is
our estimate (a 5 mm cut off both tips of such a propeller is put at about 3 % by
[Propeller damage detection, classification and estimation in multirotor
vehicles](https://arxiv.org/abs/2410.05447)). PX4's own rule for too much vibration is that the
up-and-down acceleration trace touches the sideways ones in a hover
([Flight Review](https://docs.px4.io/v1.17/en/log/flight_review)): with nothing shaking up and down
that is 9.8 m/s^2 sideways, so the first chip is over halfway there and the second is past it.
`eval/vibration.py` reads the shake back out of each log; the undamaged x500 in Gazebo shows almost
none, which no real drone does.

```
python -m eval.baselines.run_baseline --runner hold --label damaged_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_wind_8ms_propweak \
    wall1m_wind_8ms_propchip wall1m_wind_8ms_propbad wall1m_wind_8ms_payloadside \
    -- --profile vio_at_engage --rangefinder
python -m eval.baselines.run_baseline --label damaged_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_wind_8ms_propweak \
    wall1m_wind_8ms_propchip wall1m_wind_8ms_propbad wall1m_wind_8ms_payloadside \
    -- --profile vio_at_hover
python -m eval.vibration runs/<flights>
```

## Pass mark, written before the first flight

1. v24 touches the wall in none of its 32 flights, and none of them crashes.
2. On each of the four drones v24 holds tighter than tuned PX4 (p95 on the true position, mean of
   eight seeds).
3. On each of them v24's p95 is at most 0.05 m more than on the healthy drone in the same wind.
4. The module's watchdog trips in none of the 32 flights. The check most likely to is the one that
   compares the camera's speed with the IMU's (`SH_WD_VIO_DV`), because the IMU is what shakes.

## Results

Flown 2026-12-25 and 26 in the cloud, 64 flights. v24 flew on the module of `docs/combined-faults.md`
(`5ca859f`). Three flights that a busy machine had starved, one of tuned PX4's and two of v24's, were
flown again; no flight that counts lost more than 2 % of the IMU samples (`docs/metrics.md`). The p95 is
the mean over eight seeds, with the worst seed in brackets.

| The drone | v24, p95 | Tuned PX4, p95 | v24 closest | Tuned PX4 closest | Touches and crashes | Shake read from the log |
| --- | --- | --- | --- | --- | --- | --- |
| Healthy, the same wind | 0.187 m (0.33) | 0.33 m | 0.86 m | | 0 | 0.1 m/s^2 |
| Front right rotor pulls 15 % less | **0.192 m** (0.33) | 0.326 m (0.71) | 0.89 m | 0.56 m | 0 of 16 | 0.1 m/s^2 |
| About 1 cm off one blade tip | **0.187 m** (0.32) | 0.331 m (0.72) | 0.90 m | 0.56 m | 0 of 16 | 5.5 m/s^2 |
| About 2 cm off one blade tip | **0.189 m** (0.31) | 0.340 m (0.71) | 0.87 m | 0.57 m | 0 of 16 | 11.7 m/s^2 |
| 0.52 kg hung 10 cm to the right | **0.198 m** (0.31) | 0.328 m (0.72) | 0.85 m | 0.54 m | 0 of 16 | 0.1 m/s^2 |

**All four marks are met.** No touch and no crash in 32 flights, v24 the tighter one on every
drone, at most 0.011 m looser than on the healthy one, and no trip of the watchdog in any flight.

- **Neither controller cares much.** Tuned PX4 is as good on the damaged drones as on the healthy
  one too (0.33 m). What deals with the damage is the rate controller underneath, which both of them
  share: about 4 s after take-off its integral has taken up the weak corner, and that rotor then runs
  at 81 % where the other three run at 73 %, long before either controller starts to hold.
- **The shake did not reach the checks that listen to the IMU.** The bigger chip shakes past the point
  that PX4's own rule calls too much (9.8 m/s^2). The check that compares the camera's
  speed with the IMU's (`SH_WD_VIO_DV`, trips at 0.8 m/s) saw at most 0.25 to 0.50 m/s on those
  eight flights and 0.24 to 0.63 m/s on the healthy drone's: a shake above 90 Hz adds up to nothing
  over the 3 s the check looks at.
- **What this does not say.** That a drone with a chipped propeller is fit to fly. The simulator has
  no soft mounts, no loose screws, no propeller that lets go, and a perfect camera; a real camera
  tracker blurs when it shakes. What it says is that v24 needs no special treatment to get such a
  drone home.
