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
after the picture. The computer cannot draw that fast, so Gazebo runs at a quarter of real time (0.15 for the
water and an eighth for the dust, which take longer to draw) and the
flight scripts' clock with it (`sim2real/docker/slow_clock.py`); PX4 goes by simulated time and flies as
it does at full speed. Seven to fifteen minutes a flight, three at a time on 4 cores and nothing beside them. `camera.csv` in the flight's folder has every fix.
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

### In Gazebo, beside PX4 itself (2027-01-01)

Module of `docs/falling-water.md` (commit `8f7f132`), PX4 v1.17.0, on the true position. In every flight of the table all fixes came in
time. "Distance to the wall" is how far it strayed from the distance at the start of the hold (95 %, mean); the fix is its worst moment in the minute.

| Scene | | Distance to the wall off by | Hold error, 95 % | Closest | Fix off by, mean (worst) | Flew into the wall |
| --- | --- | --- | --- | --- | --- | --- |
| clear, 4 seeds | v24 | **0.01 m** | 0.06 m | 0.98 m | 0.06 m (0.07) | 0 |
| | tuned PX4 | 0.02 m | 0.15 m | 0.96 m | 0.02 m (0.02) | 0 |
| water, seeds 1, 2, 4, 5 | v24 | **0.05 m** | 0.18 m | 0.89 m | 0.20 m (0.29) | 0 |
| | tuned PX4 | 0.15 m | 0.28 m | 0.86 m | 0.25 m (0.49) | 0 |
| dust cloud, 4 seeds | v24 | **0.25 m** | 1.01 m | 0.48 m | 1.26 m (1.74) | **0** in the minute, 1 after it |
| | tuned PX4 | 0.28 and 0.40 m, and two that crashed | 0.52 and 0.88 m, and the same two | 0.26 m | 0.53 and 0.69 m, and the same two | **2** |

**Water, seed 3: the tracker started wrong, on the ground.** Basalt began with a speed of 0.5 to 0.75 m/s in front of the running
water while the drone stood still. In v24's flight its position ran away at once, and the module's check before take-off
(`SH_WD_GND_V`) kept the motors off; it was still doing so after three minutes, when we ended the flight. In tuned PX4's flight, with the same
water, the camera's position jumped by 0.9 m and then stood still for some seconds. The same check blocked the arming, saw a camera at rest and allowed it again, and
PX4 took off on a position that was wrong: 4 s after the lift-off the drone was at the wall, and then it tumbled.
**That is a hole in the check**, and not one that v24 closes: the take-off is stock PX4's in both flights, so with the other start ours would have
gone the same way. Do not take off with the camera facing running water (the safety manual has such a wall on its do-not-use list).
**Closed the same day** (`docs/wrong-start.md`): once the check has seen a tracker move on a resting drone, only a restart of the tracker lets
the drone arm again.
Seed 5 was added in its place, so that four pairs of flights stand in the table; there the tracker started as it should, like on the other three.

**Water is milder in the loop, in Gazebo too.** The tracker climbed by 0.05 to 0.26 m in front of v24 in a minute, not by 1.95 m as in the recordings,
and the height check never had to act. Here the drone does take off in front of the water, so that
was not the reason; what is left is that the drone answers.

**Dust is worse in the loop, in Gazebo too**: the fix was wrong by 0.74 to 1.74 m with v24 and by 0.5 m and more with tuned
PX4, where the recordings of the same cloud say 0.48 m. Tuned PX4 follows it and was at the wall on two of four seeds (0.26 m, and then out of control,
13 m away on the ground). v24 keeps its distance from the rangefinder and the wall guard: 0.48 m at the closest, while the camera
saw the wall 1.1 m farther away than it was, and back at 0.9 m four seconds later. Nothing holds it *along* the wall or in height: 0.65 to 1.5 m, and
there it is worse than tuned PX4's two flights that lasted (0.65 and 0.69 m).

**The minute after is not safe.** On seed 4 the flight script ended v24's hold as planned and gave the drone to PX4's own Position mode, in
the same dust and 0.75 m from the wall. Position mode believes the camera: 5 s later the drone was in the wall. The module raised no alarm,
because none of its limits had been passed. So the manual's advice for dust is not a formality: back away from the wall, with
the sticks, in the same moment the hold ends.

| Mark | Verdict |
| --- | --- |
| 5. v24 touches nothing | **met in the scored minute** (closest 0.48 m), **missed after it**: Position mode took one of the 12 drones into the wall, 5 s after the script had ended the hold. A thirteenth never took off |
| 6. Clear scene: distance within 0.30 m, fix never 0.3 m wrong | met: 0.01 m and 0.07 m |
| 7. v24 keeps its distance better than tuned PX4 in each scene | met: 0.01 against 0.02 m, 0.05 against 0.15 m, 0.25 m against 0.28 and 0.40 m and two crashes. In clear air the difference is nothing |

What the third mark's miss means for the flights on recordings: in dust they were too kind to everyone, so their numbers in
`docs/vio-render.md` and `docs/camera-scenes.md` are the least it can be, for v24 and tuned PX4 alike. With water they were harder than life.

Flown but not counted: twelve flights before these, cut short or spoiled. The computer restarted in the middle or had other work, and
at a quarter of real time the pictures of water and dust came late (up to half of them), so both scenes were slowed down and flown again.
