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

To come.
