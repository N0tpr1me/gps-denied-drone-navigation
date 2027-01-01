# The camera tracker in the loop

Until now a camera's mistakes reached the simulators as a recording: Basalt, a real visual tracker, ran on
the pictures of a flight that was already over, and its error was played back into another
(`docs/vio-render.md`, `docs/camera-scenes.md`). A recording cannot answer the drone. When a hold leans,
climbs or shakes because of a bad fix, a real camera sees something else from there, and the next fix is
wrong in another way, perhaps better, perhaps a little worse each time round. Item 5 of the simulation
programme closes that circle.

## How it works

`eval/vio_live/`, in the fast simulator (the mock), one drone at a time:

1. every 0.01 s the simulator moves the drone and Basalt gets that step's IMU sample, with the noise,
   bias and vibration of the rendered flights;
2. 20 times a second two pictures are drawn from **where the drone really is**, with the scene's lamp,
   water, people, smoke or dust in them, and sent to Basalt through a pipe (`basalt_live.cpp`, the
   unchanged tracker of the same Docker image);
3. Basalt's answer reaches the mock's EKF2-like fusion 0.1 s after the picture, as `EKF2_EV_DELAY` says,
   and from there it steers the drone the next pictures are drawn from.

Basalt starts on a drone that sits still for 3 s, and its frame is laid onto the world's at the end of that.
Nothing is added to or taken from its fix afterwards. The simulator waits for the tracker, so a slow
computer changes nothing but the time it takes: about four minutes for a flight of 60 s on one core.

`eval/tests/test_vio_live.py` puts a tracker that is always right in Basalt's place and checks that the IMU
samples add up to the flight, that a fix comes back late by the delay and in the world's frame, and that
there is one picture every 0.05 s.

**In Gazebo** the same camera flies beside PX4 itself. A profile with a `camera` block
(`sim2real/estimate_bridge/profiles/camera_*.yaml`) sends PX4 no made-up estimate at all: the bridge hands
the drone's true pose and Gazebo's own IMU to a server on the host (`eval/vio_live/server.py`), which draws
the pictures, runs Basalt and sends the fix back, and the bridge gives it to EKF2 0.1 s of simulated time
after the picture. The computer cannot draw that fast, so Gazebo runs at a quarter of real time and the
flight scripts' clock with it (`sim2real/docker/slow_clock.py`); PX4 goes by simulated time and flies as
it does at full speed. About seven minutes a flight. `camera.csv` in the flight's folder has every fix.
The bridge counts the fixes that came later than 0.1 s; `sim2real/estimate_bridge/tests/test_camera.py`
checks both ends with a tracker that is always right.

## Pass marks, written before the first scored flight

In the mock:

`eval/configs/vio_live.yaml`: 60 s, 1.0 m from the wall, 4 m/s of wind with gusts, six scenes (clear, a dust
cloud from 20 s on, the drone's own lamp in a glossy wall, water running down it, people walking past,
drifting smoke), four seeds, v24 with its rangefinder and the PD yardstick on the same seeds.

1. **The loop is stable in a clear scene**: v24's 95 % hold error at most 0.25 m on the mean, and the fix
   wrong by less than 0.3 m in every flight.
2. **v24 crashes in none of the 24 flights.** (The mock has no watchdog and no wall guard: this is the
   policy alone.)
3. **Closing the loop makes nothing run away**: in no scene is the mean worst fix error more than twice what
   the same scene gave as a recording (`docs/camera-scenes.md`), plus 0.1 m.
4. **v24 is tighter than the PD** on the mean 95 % hold error over all scenes.

In Gazebo: the clear scene and the two that hurt v24 most in the mock's loop, `wall1m_wind_4ms` for 60 s,
v24 with its rangefinder against tuned PX4, four seeds each (24 flights). A flight counts if fewer than 1 %
of its fixes came late.

5. **v24 touches nothing** (0.40 m, true position), whatever it hands back to.
6. **In the clear scene** its distance to the wall is within 0.30 m (95 %, mean) and the fix is never more
   than 0.3 m wrong.
7. **v24 keeps its distance better than tuned PX4** in each scene, on the mean.

If the third fails, the recorded tracks have been too kind and the Gazebo flights on them have to be read
again with that in mind.

## Results

### In the mock, 48 flights (2026-12-31)

`20261231-215455_vio_live_s1_cb6a424`. 95 % hold error, mean of four seeds; "a wall" is nearer than 0.40 m to
it; the fix is judged against where the drone was when the picture was taken, its worst moment in the minute, mean of four.

| Scene | v24: hold error | touched | PD: hold error | touched | Fix off by, v24 / PD | On the recordings |
| --- | --- | --- | --- | --- | --- | --- |
| clear | 0.08 m | 0 of 4 | 0.08 m | 0 of 4 | 0.01 / 0.01 m | 0.07 m |
| dust cloud from 20 s on | 1.28 m | 0 of 4 | (1.14 m) | **4 of 4** | 1.81 / 1.48 m | 0.48 m |
| the drone's own lamp | 0.08 m | 0 of 4 | 0.09 m | 0 of 4 | 0.01 / 0.01 m | 0.09 m |
| water down the wall | 0.09 m | 0 of 4 | 0.17 m | 0 of 4 | 0.16 / 0.20 m | 1.95 m |
| people walking past | 0.08 m | 0 of 4 | 0.08 m | 0 of 4 | 0.01 / 0.01 m | 0.09 m |
| smoke | 0.08 m | 0 of 4 | 0.09 m | 0 of 4 | 0.02 / 0.01 m | 0.09 m |

The PD's dust flights end at the wall after 38 to 53 s, so its error there is not a minute's.

- **In the dust the camera alone would put the drone into the wall**, and did so with the PD four times
  out of four. v24's distance to the wall stayed within 0.11 to 0.27 m (95 %), because it reads the
  rangefinder and not the camera for that. Nothing measures the way along the wall: on seed 3 it slid 4 m
  along it. In Gazebo the module's alarms and the wall guard are there as well; here is the policy alone.
- **Water** pulls the tracker far less here than on the recordings (0.16 against 1.95 m). There the drone takes off
  and flies up to the wall first, and Basalt builds its map on the way with the water already running through
  it; here it starts at the hold point, at rest, sees the same patch of wall for the whole minute and
  can tell what stands still. And here the drone answers what the camera says, which helps (the control below).

**What the loop itself does.** A control on the same seeds (`eval/configs/vio_live_open.yaml`): the drone flies on its true
position, and the tracker sees the same scene and steers nothing. Its worst error in the minute, v24:

| Scene | Seed 1 | 2 | 3 | 4 | Mean, steering nothing | Mean, in the loop |
| --- | --- | --- | --- | --- | --- | --- |
| dust cloud | 0.36 m | 0.68 m | 0.78 m | 0.44 m | 0.57 m | **1.81 m** |
| water down the wall | 0.35 m | 0.33 m | 1.39 m | 0.96 m | 0.76 m | **0.16 m** |

- **In dust the loop makes it three times worse.** The dust drifts to the side, the tracker takes some of that for the
  drone's own motion, the drone corrects a motion it does not have, and the next pictures come from
  somewhere the map knows less well. So a recording of a dusty flight is too kind: what it says about a drone in dust is the least it can be.
- **With water it goes the other way**, on all four seeds. Our reading, not tested by itself: a drone that believes it
  climbs goes down, and then the wall, most of the picture, moves up through it, which tells the tracker that the drone is going
  down. The recordings cannot answer like that, so they are harder than life here, not kinder.

| Mark | Verdict |
| --- | --- |
| 1. Stable in the clear scene | met: 0.08 m, the fix wrong by 0.01 m |
| 2. v24 crashes in none of 24 | met |
| 3. The loop makes nothing run away | **missed in the dust**: 1.81 m against an allowed 1.06 m; met in the other five scenes |
| 4. v24 tighter than the PD on the mean over all scenes | **missed**, and it says nothing: 0.281 against 0.275 m, with the PD's four dust flights cut short by the wall |

The Gazebo flights are being flown; their results follow here.
