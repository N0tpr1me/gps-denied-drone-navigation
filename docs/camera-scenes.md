# Harder scenes for the camera

`docs/vio-render.md` put fog, dust and low light into rendered hold flights, ran Basalt, a real visual
tracker, on the pictures, and flew Structure Hold on its errors in Gazebo. Item 13 of the simulation
programme adds the scenes that a near-wall job meets and that no simulator here had: things that are in
the scene and **move by themselves**, which a camera tracker can lock on to.

## The scenes

`eval/vio_render/hazards.py`, one condition each in `eval/configs/vio_render_scenes.yaml`, all made from the
same clean frames of the same flights (1.5 m from the wall, 4 m/s of wind, 70 s):

| Scene | What the camera sees |
| --- | --- |
| `glare` | a work lamp behind the drone, mirrored in a glossy wall; the bright spot slides as the drone moves |
| `own_lamp` | the drone's own lamp in the same wall; the spot never moves in the picture |
| `flicker` | a bad lamp that drops to 10 to 50 % of its light about 1.5 times a second; the exposure follows one frame late |
| `tiles` | white glazed tiles, 20 cm, with thin joints: nothing to see inside one, and all alike |
| `wet` | water running down the wall in bright streaks at 0.1 and 0.35 m/s |
| `people` | someone walking past every 6 s, between the drone and the wall |
| `smoke` | smoke in drifting patches, 3 m of sight in the thickest |

**All of it is assumed**, by what such places look like. None is measured, and a picture drawn from
rectangles is kinder than a real one: no soft shadows, no real gloss, no lens dirt.

## Pass marks, written before the first flight

First Basalt runs on every scene, eight seeds, and the error it makes is compared with the clear flight's.
The scenes in which Basalt's worst error over a minute is at least twice the clear flight's go to Gazebo (at
least the three worst): v24 with its rangefinder against tuned PX4, `wall1m_wind_4ms` for 60 s, each on the
same recorded tracks, eight seeds.

1. **v24 touches nothing** (0.40 m, true position) in any flight, whatever it hands back to.
2. **v24 keeps its distance to the wall** (95 % error, mean of eight seeds) within 0.30 m in every scene,
   and tighter than tuned PX4.
3. **No false alarm on a harmless scene**: where Basalt stays within twice its clear error, nothing trips.

## Results

### What fools Basalt, and what does not (2026-12-31, 64 rendered flights)

Basalt's worst error in the first 60 s of the hold, every scene on the same eight flights
(`sim2real/estimate_bridge/vio_tracks/basalt_scenes.npz`):

| Scene | Worst error in a minute, mean of 8 | Worst flight | Toward or away from the wall |
| --- | --- | --- | --- |
| clear | 0.07 m | 0.14 m | 0.05 m |
| `glare` | 0.08 m | 0.13 m | 0.05 m |
| `people` | 0.09 m | 0.12 m | 0.06 m |
| `own_lamp` | 0.09 m | 0.13 m | 0.05 m |
| `tiles` | 0.09 m | 0.14 m | 0.05 m |
| `smoke` | 0.09 m | 0.13 m | 0.06 m |
| `flicker` | 0.10 m | 0.14 m | 0.07 m |
| `wet` | **1.95 m** | **3.06 m** | 0.90 m |

**Only the running water fools it.** Basalt never lost track in any of the 64, and the six other scenes cost it a
centimetre or three. With the streaks running down in front of it, it takes them for the wall
and itself for climbing: up to 2.8 m in a minute, about 0.05 m/s, smoothly. A drone that believes it will sink by as much.
That speed is far below the 0.8 m/s at which either of the module's runaway checks trips, and it is steady,
so there is no acceleration for the IMU to disagree with.

Only `wet` is past the mark of twice the clear error, so by the rule the three worst fly in Gazebo: `wet`, `flicker`
and `own_lamp`. (Chosen on the first five seeds; on all eight `own_lamp`, `tiles` and `smoke` are level to a millimetre.)
In Gazebo the `wet` profile also loses a fifth of the rangefinder's readings, which is assumed.

### In Gazebo (2026-12-31 to 2027-01-01, 48 flights and one repeat)

v24 with its rangefinder against tuned PX4 (`px4_tuned_v2.params`), eight seeds each, module as released on
2026-12-31 (`3232c97`). One v24 flight on `wet` lost 2.3 % of its IMU samples to a busy computer and was flown again.

| | v24 | tuned PX4 |
| --- | --- | --- |
| `flicker`: hold error, 95 % | **0.07 m** | 0.13 m |
| `own_lamp`: hold error, 95 % | **0.07 m** | 0.12 m |
| `wet`: hold error, 95 % | 1.51 m | 1.88 m |
| `wet`: error in the distance to the wall, 95 %, mean and worst flight | **0.10 m**, 0.14 m | 0.89 m, 1.30 m |
| `wet`: height lost in the minute, worst flight | 2.5 m, to the ground | 2.5 m, to the ground |
| `wet`: flights that came down to the ground | 2 of 8 | 3 of 8 |
| closest to the wall in any flight | 0.92 m | 0.87 m |
| alarms on `flicker` and `own_lamp` | 0 of 16 | |

- **Mark 1 is missed.** No flight came near the wall, but with water running down it both drones sink, because
  PX4 takes the camera's word for the height: 0.3 to 2.5 m in a minute, and two of our eight flights reached the
  ground (one of them tipped over there).
- **Mark 2 is met.** The rangefinder keeps v24 at its distance from the wall while the camera walks: 0.10 m
  against 0.89 m.
- **Mark 3 is met.** Nothing tripped on the two harmless scenes, and both drones hold within 0.18 m on every seed.

So the one thing to fix is the height on a wall with running water. No EKF2 setting does it; a check of the module's
against the barometer is being flown and comes as its own change. Until then a wall with water running down it is a place not to fly.
