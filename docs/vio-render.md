# A real VIO on rendered flights: fog, dust and low light

Every robustness number for Structure Hold flies a VIO model (`envs/estimate`) whose numbers
come from papers and from the EuRoC fits (`docs/vio-fit.md`), and the dust, fog and low-light
field fault (`docs/field-faults.md`, `degrade`) made its numbers up: 5 cm noise, 0.2 m/s
velocity noise, a 0.1 m/sqrt(s) walk and a half-second tracking loss every 4 s. Buyers ask
"what VIO did you test with, and what happens in dust?" (Freefly's third deal-breaker,
the GPU plan's item 8). This page is the pipeline that answers it with a real VIO: render
the hold flight as a stereo camera and an IMU would see it, in clear air and in each bad
condition, run Basalt on it, and measure the error the same way the EuRoC flights were
measured.

Two renderers sit behind one interface: a NumPy ray caster that runs anywhere (the cloud
container, CI, the server's CPUs) and Isaac Sim's RTX renderer on the GPU server. Everything
else (the flight, the IMU, the cameras, fog, dust, light, the camera's exposure and noise,
Basalt, the fit) is the same code for both, so the two differ only in how the clean scene
looks.

## The pipeline (`eval/vio_render/`)

| Step | File | What it does |
| --- | --- | --- |
| Flight | `trajectory.py` | 3 s on the floor (the VIO starts there), a 6 s take-off and approach, then a 70 s hold 1.5 m from the wall in 4 m/s blowing into it, with gust steps and turbulence. A point mass with a PID position loop and a lagged acceleration flies it; attitude follows from the acceleration (thrust along body z), so the IMU is exactly consistent with the motion. The IMU (200 Hz) outputs period means, with white noise, bias random walk, a turn-on bias and propeller vibration the VIO is not told about. Integrating the noise-free IMU lands on the truth to millimetres (`test_imu_integrates_back_to_the_truth`) |
| Scene | `scene.py` | A 10 x 5 m concrete wall at x = 0 and a floor (a tunnel is the other scene kind). Procedural concrete: broad stains, mottling, sand grain, pores and pour seams, at about 4 mm a texel, the pixel footprint at the hold |
| Cameras | `camera.py` | Global-shutter stereo pair, 640 x 480, 90 deg wide, 8 cm baseline, 10 cm ahead of the IMU, pitched 10 deg down, 20 Hz |
| Clean frame | `raster.py` / `isaac_backend.py` | Linear radiance and range per pixel. The NumPy renderer: Lambert shading, trilinear mip-mapped textures. Isaac Sim: the same quads and textures on USD meshes, a sun and a sky light, `HdrColor` and `distance_to_camera`; its first frame is checked against the NumPy renderer (range maps within 2 cm, else the run stops) and sets the radiance scale |
| Conditions | `degrade.py` | Fog by Koschmieder's law (contrast falls as `exp(-3.912 range / visibility)`, airlight fills in); dust as grains in 3D around the drone that drift with the wind and settle, seen by both cameras and from frame to frame, drawn as soft discs (out of focus when close), hidden behind the wall, plus the haze of the fine part; low light as a share of a lit hall |
| Camera | `degrade.py` `CameraModel` | Auto exposure up to 20 ms, then gain up to 16x; motion blur from the body's rotation during the exposure; shot noise, read noise, 8-bit output |
| Dataset | `euroc.py` | EuRoC ASL layout (what Basalt and `eval/vio_fit.py` read), Basalt's calibration and config. The calibration Basalt is told is slightly wrong, as on a real drone: focal length 0.3 % off, each camera's mounting 0.1 deg and 1 mm off, camera stamps 2 ms late against the IMU |
| VIO and fit | `render.py` | Basalt (`eval/vio_basalt`, the pinned commit) offline on each dataset, then `eval/vio_fit.py`'s measures per flight, pooled per condition over seeds |

The conditions all come from the same clean frame of the same flight, so a difference
between conditions is the air and the light, never the flight. Everything random is seeded
per seed, condition, frame and camera: a run is reproducible to the bit.

## Running it

```
# Basalt image (once): plain Docker on the server and the Mac; the cloud needs the proxy CA
docker build -t dronenav-basalt eval/vio_basalt          # or eval/vio_basalt/cloud_build.sh
# NumPy renderer, anywhere with Docker: 3 seeds x 9 conditions
python -m training.launch --config eval/configs/vio_render_wall.yaml --device cpu
# Isaac Sim on the GPU server, after the Isaac parity check passed: the whole thing
python -m training.queue training/queues/vio_render.yaml
```

The Isaac run is two steps because Isaac Sim runs inside its own container and Basalt in
another: `eval/vio_render/isaac_render.sh` renders one seed per GPU job and keeps the images
(`vio_render_wall_isaac.yaml`), then `vio_render_pool.yaml` runs Basalt and the
fit on the host with `params.from_run` naming the render runs. The queue does both, waits
for `server_week1`'s `isaac_parity` to have passed, and never uses more than two GPUs.
`eval/tests/test_vio_render.py` checks that the three configs fly the same flights, scene and
conditions.

## First result: NumPy renderer, 3 seeds x 11 conditions (2026-11-09, cloud)

Three hold flights (seeds 1 to 3, 1.5 m from the wall, 4 m/s into it with gusts), each
rendered under eleven conditions, Basalt on every one: runs `20261109-162529`,
`20261109-164347`, `20261109-170144` (one seed each, about 18 min on the 4 cloud cores),
pooled by `20261109-171941_vio_render_pool` (`experiments/LOG.md`). Fit as the EuRoC fits:
the first 10 s (floor and take-off) left out, every window is near hover. Per axis, metres:

| Condition | ATE (mean / worst seed) | Drift 20 s | Drift 60 s | Walk m/sqrt(s) | 60 s cap | Velocity noise m/s |
| --- | --- | --- | --- | --- | --- | --- |
| clear | 0.025 / 0.040 | 0.022 | 0.037 | 0.0036 | 0.07 | 0.007 |
| fog, 20 m visibility | 0.030 / 0.040 | 0.027 | 0.042 | 0.0042 | 0.08 | 0.008 |
| fog, 8 m | 0.028 / 0.034 | 0.025 | 0.029 | 0.0042 | 0.06 | 0.008 |
| fog, 4 m | 0.026 / 0.034 | 0.023 | 0.025 | 0.0041 | 0.05 | 0.010 |
| dust, light (200 grains/m^3, 30 m haze) | 0.027 / 0.035 | 0.024 | 0.028 | 0.0044 | 0.06 | 0.009 |
| dust, medium (600, 15 m) | 0.028 / 0.035 | 0.025 | 0.032 | 0.0041 | 0.07 | 0.010 |
| **dust, heavy (2000, 8 m)** | **0.24 / 0.26** | **0.19** | **0.26** | **0.012** | **0.51** | **0.043** |
| **heavy dust arriving 21 s into the hold** | **0.20 / 0.34** | **0.16** | **0.30** | **0.011** | **0.78** | **0.034** |
| dim (5 % light: 20 ms exposure, gain 3) | 0.031 / 0.044 | 0.028 | 0.040 | 0.0036 | 0.07 | 0.008 |
| dark (1 %: 20 ms, gain 16) | 0.029 / 0.039 | 0.027 | 0.031 | 0.0041 | 0.06 | 0.008 |
| **dark (2 %) with dust (800, 15 m)** | **0.86 / 2.46** | **0.99** | **2.45** | **0.029** | **7.1** | **0.012** |
| *Real Basalt, 10 EuRoC flights (`docs/vio-fit.md`)* | *0.045 to 0.25* | *0.064 (0.015 near hover)* | *0.085* | *0.009 (0.004 near hover)* | *0.19* | *0.017* |
| *`envs/estimate` defaults* | | *0.053* | *0.082* | *0.01* | *0.3* | *0.05* |
| *`degrade` field fault (made up)* | | | | *0.1* | | *0.2, plus a 0.5 s loss every 4 s* |

Basalt never lost tracking, reset or dropped a frame in any of the 33 flights (no gaps, no
jumps): when it fails, it fails silently.

What it says:

- **Clear air is realistic, not perfect.** With the calibration error, time offset and
  vibration in, the clear hold drifts like real Basalt hovering on EuRoC (walk 0.0036 against
  0.004 near hover), with smoother velocity (0.007 against 0.017 m/s). So the renders are a
  fair stand-in for a well-textured wall. They are optimistic on texture: real concrete can
  be blanker, and nothing here is wet, shiny or moving.
- **Fog, darkness and light or medium dust barely matter at a 1.5 m hold.** At most 20 % on
  the error, well inside the `envs/estimate` defaults every policy trains and is scored on.
  Fog takes the far background, and the wall 1.5 m away keeps its contrast; in the dark the
  camera's exposure and gain keep the image usable, at the cost of noise and blur that
  Basalt's patch tracking rides through. The `degrade` field fault's numbers (a 0.1 m/sqrt(s)
  walk, 0.2 m/s velocity noise, a tracking loss every 4 s) are 10 to 25 times rougher than
  any of these measured conditions.
- **Heavy dust is a slow walk, not noise or a loss.** Grains close to the cameras drift with
  the wind and some become tracked features, so Basalt takes part of the air's motion as its
  own: a walk 3 to 4 times faster than clear air, 0.2 to 0.3 m in a minute, up to 0.5 to 0.9 m
  at the worst seed's end, while its velocity still looks fine (0.04 m/s). When the dust
  arrives during a hold the error grows 0.36 to 0.5 m in the 20 s after it arrives on every
  seed. This is the `drift` field fault's shape (a steady walk the estimate itself cannot
  see), not the `degrade` fault's; it is the case the wall guard on the rangefinder is for
  (`docs/field-faults.md`).
- **Starting the VIO in moving dust can ruin it before take-off.** In one of three dark and
  dusty flights Basalt took the drifting grains for motion while the drone sat on the floor
  and ran off at up to 2.8 m/s before take-off, ending the hold 10 m off; in a first look
  (not logged) heavy dust from the start did the same by kilometres. Once airborne it held
  steady again, with a lasting offset. Nothing in its output flags it.

The numbers above are the VIO alone, open loop, on a scripted hold flight; the next section
flies Structure Hold on them.

## Flown in Gazebo

Basalt's error on each rendered flight, recorded and played back into the 60 s hold: v24 with
its rangefinder against tuned PX4, 8 seeds, one recording a seed, so both controllers get the
same error on the same seed.

- **The recordings** come from `eval/configs/vio_render_flown.yaml` (seeds 1 to 8, clear air
  and the three bold rows above) through `eval/vio_render/tracks.py`: Basalt's track is put on
  the truth over the take-off and approach, as an integrator lines the two up, and its error
  from the start of the hold is what the estimate bridge adds to the true position and
  velocity (field fault `replay`). They are in `sim2real/estimate_bridge/vio_tracks/`.
- **The profiles** `basalt_{clear,dust_heavy,dust_cloud,dark_dust}_at_{engage,hover}` switch
  the made-up noise, walk, jumps and dropouts off and keep the delay and the EKF2 fusion.
- **The rangefinder in the same dust** is assumed, not measured: `field_degrade`'s 5 cm of
  noise, a fifth of its returns lost, a tenth of them short.
- **What it is not:** the loop is still open. The recorded drone's motion made the error, not
  the flying drone's (wave 3's item, a camera in the loop, closes it). A flight whose VIO ran
  off on the floor would not be allowed to arm by the module's own check (`SH_WD_GND_V`), and
  is counted apart.

**Pass marks, written before the first flight:**

1. Clear air: v24 no looser than its benchmark 0.18 m p95 by more than a tenth, no crash.
2. Heavy dust and the dust cloud: v24 touches the wall in no flight and stays 0.5 m or more
   from it, all the way through.
3. Dust in the dark: the same, on the flights whose VIO was still on the floor.
4. v24's distance to the wall (p95 of how far it strays from 1 m) is smaller than tuned PX4's
   in all three kinds of dust.

**Flown 2026-12-26**, 64 flights, none thrown out (`experiments/LOG.md`; IMU loss 0.2 % or
less on every flight). Each flight is scored on its true position over the 60 s from the start
of the replayed error, also when the module handed back in between. "Stray" is the p95 of how
far the distance to the wall is from 1 m; "off its point" the p95 of the horizontal distance
from where the hold began; the mean over the flights, the worst in brackets. The props touch
at 0.40 m.

| Camera error | Flights | Touched, v24 / tuned | Closest, v24 / tuned | Stray, v24 / tuned | Off its point, v24 / tuned |
| --- | --- | --- | --- | --- | --- |
| Clear air | 8 | 0 / 0 | 0.97 / 0.89 m | 0.02 (0.03) / 0.05 (0.10) m | 0.05 (0.07) / 0.07 (0.13) m |
| Dust cloud arrives during the hold | 8 | 0 / 0 | 0.67 / 0.50 m | 0.27 (0.74) / 0.43 (0.65) m | 0.34 (0.75) / 0.46 (0.66) m |
| Dust in the dark, VIO still on the floor | 4 | 0 / 0 | 0.95 / 0.91 m | 0.14 (0.32) / 0.06 (0.07) m | 0.16 (0.33) / 0.08 (0.09) m |
| Heavy dust, VIO still on the floor | 1 | 0 / **1** | 0.83 / 0.08 m | 0.92 / 2.87 m | 0.92 / 3.99 m |
| VIO already running on the floor (7 heavy dust, 4 in the dark) | 11 | 0 / **1** | 0.83 / 0.11 m | see below | see below |

**The marks:** 1 met. 2 met: 0 of 16 touched, closest 0.67 m. 3 met: 0 of 4, closest 0.95 m.
4 **missed in one of three**: v24 strays less than tuned PX4 in the dust cloud and in heavy
dust (one flight only), but more in dust in the dark, 0.14 against 0.06 m.

**Why v24 strays more in the dark.** Basalt was good there (5 cm), and tuned PX4 simply flies
on it. v24 also uses the rangefinder, whose dust is assumed, and the wall guard was fooled by
it: two short readings in a row that agree pass its spike gate, and it then moves the hold
point back to 0.70 m from a wall that is not there. By the end of the minute the hold point was
0.4 to 0.6 m too far out on all four flights, with a camera error of 3 cm or less. It stays
there, because the guard gives a point back only after 5 s of unbroken good readings, which
this dust never has. v24 mostly stays near 1 m all the same, on its range input, until that input drops
out too (seed 7, 1.3 m at the end). The same steps are in the dust cloud (0.1 to 0.4 m on 7 of
8). On heavy dust seed 1 most of the retreat was right when it happened, the camera error had
reached 0.97 m, but the error faded and the drone stayed 1 m too far out. It is always the safe
side while the camera works, and it is known (safety manual F37); there it costs accuracy in
dust, not clearance. Just after a lost camera comes back it can cost clearance too (below).

**When the VIO had already run off on the floor** (7 of 8 heavy dust starts, 4 of 8 in the
dark), the module would not have armed: `SH_WD_GND_V` looks for exactly this. The replay starts
at the engage, so here it could not see it, and these flights show what is behind that check:

- Five of them ran away for good, at metres per second. v24: four tripped `estimate_runaway`
  0.8 to 1.2 s in, the VIO came out of EKF2 and Structure Hover held 0.83 to 1.26 m from the
  wall while the drone slid 2 to 17 m along it. **On the fifth (seed 6) the drone flew off,**
  3 km in the minute, on a mistake in the check: two VIO messages arrived with the same sample
  time just as the VIO ran off, the check took that for a restarted clock and threw its 3 s of
  history away, and was blind until 4.3 s. By then the estimate was 2 m off the hold point, the
  trip was `position_error`, and Position mode followed the VIO. Corrected, and flown again
  below. 14 of the 32 v24 flights had one such pair of messages; only here did it matter.
- Tuned PX4 on the same five: two were on the ground 7 to 8 m from the wall within 3 s, two
  struck the ground and went on, 32 and 440 m away by the end, one flew off 3 km.
- The other six had an offset or a slow walk: v24 0 of 6 touched, closest 0.84 m, up to
  3.0 m from the wall; tuned PX4 touched on one (0.11 m, seed 8 in the dark, after a fall),
  closest 0.58 m on the rest.

**The runaway check corrected, flown again.** Pass marks, written before the first flight
(v24 with its rangefinder, 4 m/s, 8 seeds a batch):

1. Heavy dust, the same recordings: all five runaways trip `estimate_runaway` within 2 s of the
   replay's start, none ends in Position mode, 0 of 8 touch and none comes under 0.5 m.
2. The scripted runaway (`field_runaway`): caught on 8 of 8, 0 touched, none under 0.5 m.
3. Dust, then the camera link dies (`field_dust_silence`): 0 of 8 touched.
4. The healthy benchmark hold: no runaway trip, p95 no more than a tenth over 0.18 m.

Mark 3 was missed on that build (2 of 8 went round the end of the wall), for a reason of its own,
corrected since. Pass marks for the flights with both corrections, written before the first: marks
1 and 2 again, and on `field_dust_silence`, 16 flights this time, 0 touched and every trip hands
back to Structure Hover. The benchmark hold has no trip in it and is not flown again.

| Test | Runaway check corrected (32 flights) | Hand-over corrected too (32 flights) |
| --- | --- | --- |
| Heavy dust, the five runaways | all `estimate_runaway`, 0.5 to 1.3 s in; 0 of 8 touched, closest 0.80 m | all `estimate_runaway`, 0.8 to 1.1 s in; 0 of 8 touched, closest 0.82 m; up to 26 m along the wall |
| `field_runaway` | 8 of 8 caught, 0 touched, closest 0.57 m | 8 of 8 caught, 0 touched, closest 0.61 m; 22 to 65 m along the wall in 25 s |
| `field_dust_silence` | **2 of 8** went to Altitude mode and round the end of the wall | 16 of 16 to Structure Hover, 14 clear (closest 0.59 m), **2 touched**, 0.390 and 0.397 m (props touch at 0.40 m) |
| Healthy hold, 4 m/s | p95 0.178 m (0.187 m before), 0 of 8 touched, no trip | not flown |

None void. Marks 1, 2 and 4 are met: seed 6, which had followed the VIO for 3 km, now trips after
0.9 to 1.0 s and stays 0.89 m from the wall. Mark 3 is **missed again**, for another reason:

- The two touches are one dust pattern flown twice (seed 3). The camera came back, the hover
  went from the rangefinder to the position estimate, and just then two short returns in a row
  (0.24 and 0.22 m, with the wall at 0.79 m) passed the wall guard's two-reading gate. The hold
  point jumped 0.48 m back, PX4 swung the drone out to 2.0 m, back in to 0.39 m, and settled.
- In these 16 flights no gap of the rangefinder fell on a trip (the oldest reading was 0.19 s), so
  they show that the corrected hand-over breaks nothing. That it works is shown by the forced gap
  in PX4 SIH and the unit test (`docs/combined-faults.md`).

**The retreat in dust: a third reading.** The wall guard moved the hold point back on two short
readings that agree, and in dust two short returns agree often enough (above). Zain chose on
2026-12-26 that it waits for a third (`docs/decisions.md`, `WallGuard.hpp`): the policy's input and
Structure Hover on the rangefinder still use the second. A surface that really comes nearer is
answered one reading (0.05 s) later. Replayed on the flights above, before flying: the jump on the
two touches goes from 0.48 to 0.09 m and from 0.46 m to nothing, the mean retreat over a hold from
0.06 to 0.02 m in the dust cloud and from 0.39 to 0.04 m in the dark on the four starts without a
runaway or a floor offset, and clear air is unchanged.

Pass marks for the flights with it, written before the first (v24 with its rangefinder, 4 m/s,
8 seeds a batch, 64 flights; "before" is the same batch on the module without it):

1. `field_dust_silence`, 16 flights: 0 touched (props touch at 0.40 m), every trip hands back to
   Structure Hover.
2. The Basalt dust cloud and dust in the dark: 0 touched, mean retreat of the hold point smaller
   than before (0.06 and 0.48 m) and the wall distance no further off (0.27 and 0.42 m).
3. Where the guard must act, one reading later: the 1.5 m GPS jump (`field_gps_jump`) and the
   racking pass that starts in front of an empty slot (`rack_pass_from_gap`), 0 touched, closest
   no more than 0.05 m nearer than before (0.91 and 0.89 m).
4. Glass (`glass_at_engage`) and the healthy benchmark hold: 0 touched, p95 no more than a tenth
   over before (0.157 and 0.178 m).

| Test (v24, 8 seeds unless said) | Two readings | Three readings |
| --- | --- | --- |
| `field_dust_silence`, 16 flights | **2 touched** (0.390 and 0.397 m) | **0 touched**, closest 0.45 m; 16 of 16 to Structure Hover; up to 5.7 m along the wall |
| Dust cloud (Basalt) | 0 touched, closest 0.67 m; retreat 0.06 m; wall distance 0.27 m off | 0 touched, closest 0.68 m; retreat 0.02 m; wall distance 0.32 m off |
| Dust in the dark (Basalt) | 0 touched, closest 0.84 m; retreat 0.48 m; wall distance 0.42 m off | 0 touched, closest 0.86 m; retreat 0.24 m; wall distance 0.41 m off |
| 1.5 m GPS jump | 0 touched, closest 0.91 m | 0 touched, closest 0.91 m |
| Racking pass from an empty slot | 0 touched, closest 0.89 m | 0 touched, closest 0.82 m |
| Glass | p95 0.193 m, closest 0.88 m | p95 0.175 m, closest 0.88 m |
| Healthy hold | p95 0.178 m | p95 0.176 m, closest 0.89 m |

None void. Marks 1 and 4 are met (the 0.157 m of mark 4 is glass without the height, 0.151 m now;
the table has both with it). The closest 0.45 m is the drone coasting blind after the camera
died, before the hand-over (F61 in the safety manual), not the guard: when the camera came back on
that seed the hold point moved 0.07 m, where it had jumped 0.48 m. Two misses, neither from the
third reading:

- **Mark 3**, by 0.02 m: the worst racking flight came to 0.82 m, 0.07 m nearer than before. The guard
  did not move the hold point on any racking flight, before or after.
- **Mark 2**: less retreat, but the wall distance in the dust cloud was 0.05 m further off. Replayed
  from the logs, the policy's own range input did that, and it does the same with either rule: a
  return a little short (0.69 m after 0.91) passes its 0.25 m gate as motion, and the wall behind it
  then counts as a new surface 0.4 m farther away. The drone goes out to it. The input ended on a
  wrong distance on 6 of the 16 dust flights before and 10 of 16 after, up to 0.8 m, and the drone
  ended where the replay puts the input, within 0.15 m on all but two.

To separate the two, both dust batches were flown again side by side, with and without the third
reading. Written before those flights: the rule passes if, over all 16 flights a build, 0 touch, the
retreat is smaller with it, and the wall distance, less what the replayed range input explains, is no
further off with it than without.

| 16 flights a build, side by side | Two readings | Three readings |
| --- | --- | --- |
| Touched, closest | 0, 0.67 m | 0, 0.68 m |
| Mean retreat of the hold point, dust cloud / dark | 0.07 / 0.49 m | 0.02 / 0.24 m |
| Wall distance off, dust cloud / dark | 0.34 / 0.52 m | 0.31 / 0.40 m |
| Flights whose range input ended on a wrong distance | 9 | 9 |

It passes, and needs no allowance for the range input: with the third reading the drone kept its
distance better in both. The difference in the first round was chance. The range input's own mistake
is a separate one, corrected next.

**The range input in dust: a wall taken for a new one.** The policy's range input follows a reading
within 0.25 m of the last one as motion, and takes a bigger step for a new surface (glass, a gap in a
rack; `docs/wall-range.md`). A return only a little short passes as motion, 0.69 m after 0.91, and the
wall behind it is then a bigger step from that one: a "new surface" 0.4 m farther away, and the drone
goes out to it. The module also follows the distance with the vehicle's own speed, which such a
return does not move, so a reading within the gate of that distance is now motion too
(`RangeReference::step`, and the same in the mock). Replayed on the 64 dust flights above, the input
ended too far out on 30 flights and now on 3; glass is the same on all 8 flights. The price: it ended
0.22 to 0.25 m too near on 4 flights and now on 8, all of them seed 3. That step comes from a VIO whose
speed is wrong (the drone moves, the speed says it does not, so the wall must have), not from this
change; before, the mistake above happened to undo it on half of them.

Pass marks, written before the first flight (v24 with its rangefinder, 8 seeds a batch, 64 flights;
"before" is the third-reading module above):

1. Dust cloud and dust in the dark: the replayed input ends on a wrong distance on at most 5 of 16
   flights (9 and 10 before), 0 touched, closest no more than 0.05 m nearer than before (0.68 and
   0.86 m; seed 3, whose input stays too near, is looked at by itself), wall distance no further off
   (0.32 and 0.40 m).
2. Dust, then the camera link dies: 0 of 8 touched, all to Structure Hover.
3. Where a new surface is real: glass, the racking pass, the racking pass from an empty slot and the
   beam on a box's edge: 0 touched, p95 no more than a tenth over before (0.175, 0.249, 0.171,
   0.206 m).
4. The healthy hold: p95 no more than a tenth over 0.176 m.

| Test (v24, 8 seeds) | Before (third reading only) | Range input corrected too |
| --- | --- | --- |
| Dust cloud | closest 0.68 m; wall distance 0.32 m off | 0 touched, closest 0.67 m; **0.16 m off** (tuned PX4 0.43) |
| Dust in the dark | closest 0.86 m; wall distance 0.40 m off | 0 touched, closest 0.60 m; **0.24 m off** (tuned PX4 0.06 on the four sound starts, v24 0.20 there) |
| Dust, then the camera link dies | 0 of 16 touched, closest 0.45 m | 0 of 8 touched, closest 0.48 m, all to Structure Hover |
| Racking pass | p95 0.249 m, closest 0.76 m | p95 0.173 m, closest 0.89 m |
| Racking pass from an empty slot | p95 0.171 m, closest 0.82 m | p95 0.170 m, closest 0.83 m |
| Beam on a box's edge | p95 0.206 m, closest 0.59 m | p95 0.186 m, closest 0.79 m |
| Glass | p95 0.175 m, closest 0.88 m | p95 0.175 m, closest 0.89 m |
| Healthy hold (tuned PX4 0.33 m) | p95 0.176 m, closest 0.89 m | p95 0.181 m, closest 0.89 m |

None void, 0 of 64 touched. The racking pass and the box's edge "before" are the module of
2026-12-25, not flown with the third reading. Marks 2, 3 and 4 are met, and mark 1 but for one
flight. The input ended on a wrong distance on 4 of the 16 dust flights; on the same readings the old
rule gives 11. **Part of mark 1 is missed:** seed 8 in the dark came to 0.60 m, where it had
stayed at 0.86. Its VIO had run off on the floor before take-off and was 4.5 m wrong in the air (the
pre-arm check would not have let it arm), so only the range input held the distance, swaying about
0.3 m either way. It now sways about the 1.0 m asked for; before, a wrong step had put it about
1.3 m out, which hid the sway. (2026-12-31: that one flight was lucky. Flown 13 times more, this recording
puts the drone into the wall on 9; `docs/slow-drift.md`, "Nothing else moves".)

What is left in dust: seed 3's step of 0.2 m toward the wall, held off by the guard's 0.7 m, and a
step outward of 0.4 to 0.6 m on 2 of 16 flights.

In any case: do not take off with the pre-arm check off, and keep the pilot's hand on the stick
in dust.

## Next

1. **Isaac Sim renders on the server** (`training/queues/vio_render.yaml`, after the Isaac
   parity check): the same flights and conditions with real shading; the table above is
   the NumPy reference they are compared against.
2. **Fly the measured errors.** Done in Gazebo (above, v24 against tuned PX4). The mock half
   is ready and waits for the server: `eval/configs/fault_rates_dust_measured.yaml` puts the
   three bold rows above into `envs/estimate` terms (the walk, its cap and the velocity noise,
   with the rangefinder spoilt as in `field_degrade`) and scores v22, v24 and the PD on 20,480
   episodes each (`training/queues/server_week3.yaml`). A 128-episode first look in the
   cloud (`experiments/LOG.md`, 2026-11-09 19:49) had no crashes, with v22 and the PD
   following a dust cloud's walk about 0.3 m toward the wall and v24 holding on its range
   input (0.05 m).
3. **Replace the `degrade` fault's made-up numbers** with these (a Proposed row, since the
   field-fault set is a buyer-facing benchmark), and add a dust walk as its own fault.
4. **A pre-take-off check that the VIO is still.** Built (`SH_WD_GND_V`, Decided 2026-11-10):
   arming is refused while a landed vehicle's VIO reports motion. The flights above show what
   it stops.
5. **Closed loop**: Basalt fed live from the renderer while Structure Hold flies the
   rendered drone, so the controller's own motion and the VIO's error interact.
