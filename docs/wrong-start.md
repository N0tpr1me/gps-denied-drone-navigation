# A camera that starts wrong on the ground: no take-off until it restarts

**Status.** Decided by Zain on 2027-01-01 ("Yes, wait for a restart"): once the check before take-off has seen the
camera's tracker move while the drone stands still, the motors stay off until the tracker restarts. Before, ten
quiet seconds were enough. Built, flown in simulation and merged the same day; the marks below were written
before the first flight. Safety manual 1.25 describes it and waits for Zain's signature.

## What went wrong

In front of running water (`docs/camera-live.md`, seed 3) Basalt began by reporting up to 0.7 m/s on a drone that
stood still, moved its position by 0.9 m in two seconds, and came to rest. The check (`SH_WD_GND_V`, `StillFix` in `Watchdog.hpp`)
blocked the arming, saw ten quiet seconds and allowed it. PX4 took off, the tracker went wild with the
first real movement, and 4 s after the lift-off the drone was at the wall. A tracker that stands still again is not
a tracker that is right again: what it got wrong is inside it, and only a fresh start clears that.

Played back, the same 17 seconds showed a second weakness. The check wants two slots of 1 s in a row over 0.3 m/s.
This start was over it for about a second and a half, so it was seen only because the slots happened to begin with it: moved
in steps of 0.1 s, one of ten timings is caught.

## The rule

- **Blocked stays blocked.** Only a restart lifts it: the tracker is silent for 5 s (what comes back is a new
  start), or it moves its own `reset_counter` and then stands still for ten slots at rest.
- **It is the distance that counts, not the speed.** Blocked as soon as the tracker's own velocity adds up to more than
  0.3 m (the limit times 1 s) within ten seconds at rest, whether it went there fast or slowly, early or late. Until now it took two seconds in a row
  over 0.3 m/s. (A first version of this change only asked for one second over 0.3 m/s in a start's first ten. The real
  tracker showed that this is not enough, see "The real tracker, started again and again".)
- A runaway that the IMU comparison catches while the drone is disarmed and moved about (carried, say) is treated the same. While it
  rests on the ground that comparison is left out: see "A false block from the other check".
- The pilot reads what to do: "arming blocked, the VIO moved while the vehicle stood still: stop it for 5 s, then
  restart it". No new parameter; `SH_WD_GND_V` 0 still turns the check off.

## Marks (written before the flights)

| | Mark |
| --- | --- |
| 1 | The scripted wrong start (`field_wrong_start`): the drone never arms, with either controller. The module as it was lets it arm |
| 2 | Stopped and started again (`field_wrong_start_restarted`): it arms only after the restart, and then flies as with a healthy camera: v24 within 0.05 m of its healthy error, nobody at the wall |
| 3 | A tracker that says it started over (`field_wrong_start_reset`): allowed 10 to 16 s after that, same flight |
| 4 | The real thing, Basalt in front of the same water (seed 3): no take-off on the wrong start. After a restart a start that is right flies, and one that is wrong again is blocked again |
| 5 | No false block: every stored Gazebo flight, played back from the first fix to the lift-off, and a healthy benchmark batch (`vio_at_engage`, `vio_at_hover`) at today's 0.18 m |
| 6 | The acceptance flight passes on PX4 v1.16.2, v1.17.0 and v1.18.0, with the check's own part (`--prearm`) |

Mark 4 needed a second step. Flown again on 2027-01-01, the same water and seed started *right* in both flights: how Basalt
starts in front of water hangs on a few milliseconds and on the IMU's noise. So the real tracker is first started many times on a drone that
stands still, without a simulator (`eval/vio_live/ground_start.py`), and its marks, written before that run, are:

| | Mark |
| --- | --- |
| 4a | No start in clear air is blocked |
| 4b | In front of water and in dust, every start that is off by more than 0.3 m within 10 s *and* was ever faster than the limit for a second is blocked; starts that go wrong more slowly are counted and written down, since the check cannot see them |
| 4c | A restart starts right at least as often as a first start |

What that run showed changed the rule (from speed to distance). The marks for the wider rule, written on 2027-01-01 at
13:05 UTC, before anything was started or flown with it, the 4b starts above aside:

| | Mark |
| --- | --- |
| 7a | 24 new starts in front of water and a restart after each (other water, other IMU errors): every start that is ever off by more than 0.3 m in the 13 to 16 s watched is blocked, no other start is |
| 7b | A slow scripted wrong start (`field_wrong_start_slow`, 0.1 m/s for 7 s, 0.7 m in all): the drone never arms, with either controller; with the module before, and with the first version, it does |
| 7c | Marks 1 to 3, 5 and 6 hold with the wider rule too (marks 1 to 3 on one seed each) |

## Played back before flying

The module's own `StillFix`, compiled on the host, over the ground part of every flight on disk, from the first fix to the
lift-off: **1,832 Gazebo flights with a scripted estimate: no block**. At rest the 1 s means read 0.00 to 0.02 m/s, and the distance within ten
seconds 0.04 m in the middle and 0.08 m at most, against the limit of 0.3. **36 flights with a live
camera (clear, dust, water): the two of water seed 3 blocked after 1.0 s, none of the other 34.** The same with the first version of the rule and the last. (A flight begun on 2027-01-01 for mark 4, water seed 3 again, drifted 0.33 m in its first seven seconds on the ground: the last
version stops it, the first let it take off.)

The crashed flight's start, with the slots moved in steps of 0.1 s: blocked at ten of ten timings (one of ten before). Its
largest 1 s mean lies between 0.40 and 0.64 m/s, so the margin over the limit of 0.3 is not large.

## The real tracker, started again and again

Basalt itself, as it flies in `docs/camera-live.md`, started on a drone that stands still 1 m from the wall, stopped after 13 s and started again
6 s later (`eval/vio_live/ground_start.py`, no simulator). Its water, its dust and its IMU's errors differ from start to start. "Wrong" means its position was
ever off by more than 0.3 m while it was watched (13 s the first time, 16 s after the restart).

| Scene | Start | Starts | Wrong | Blocked by the distance rule | by the rule of November, or the first version | A right start blocked | Largest error let through |
| --- | --- | --- | --- | --- | --- | --- | --- |
| running water | first | 24 | 2 | **2** | 1 | 0 | 0.12 m |
| | after a restart | 24 | 2 | **2** | 0 | 0 | 0.17 m |
| cloud of dust | first | 8 | 6 | 3 | 0 | 0 | 0.33 m |
| | after a restart | 8 | 5 | 3 | 0 | 0 | 0.38 m |
| clear air | first | 8 | 0 | | | 0 | 0.00 m |
| | after a restart | 8 | 0 | | | 0 | 0.00 m |

Marks 4a and 4b held for the rule as it was then, and 4b is what showed its hole: one of the 15 wrong starts was ever over 0.3 m/s for a second. Mark 4c
failed by a hair: within the first 10 s three of 40 first starts went wrong and four of 40 restarts.

**24 new starts in front of water and a restart after each**, with other water and other IMU errors, as the test of the wider rule (mark 7a):

| Scene | Start | Starts | Wrong | Blocked by the distance rule | by the rule of November, or the first version | A right start blocked | Largest error let through |
| --- | --- | --- | --- | --- | --- | --- | --- |
| running water | first | 24 | 1 | **1** | 0 | 0 | 0.22 m |
| | after a restart | 24 | 1 | **1** | 1 | 0 | 0.29 m |

**Mark 7a holds**: the two wrong starts (0.61 m off, and one that ran away at 2 m/s and was 17 m off after 16 s) are blocked, the other 46 are not.

- **In front of running water about one start in sixteen goes wrong** (6 of 96), by 0.5 to 17 m, as often after a restart. So a restart is no cure by itself; the
  check judges the new start just as hard.
- **Most of them go wrong slowly.** Four of these six never went over 0.3 m/s for a second, so neither the rule of November nor the first version of
  this change (one second over the limit in a start's first ten) saw them. The distance sees all six.
- **In a cloud of dust that blows past the lens from the first second the tracker walks** the whole time, 0.1 to 1.1 m while it was watched. Every
  start that got further than 0.4 m is blocked; between 0.3 and 0.4 m it is a matter of chance, since some of that way the
  tracker's velocity does not show (its position is corrected without a word). In dust like this a restart mostly ends at the same message, and
  that is right: wait until the dust has settled.
- In clear air it stands still to the centimetre, and nothing was blocked.

## Flown

Gazebo in the cloud, PX4 v1.17.0, `wall1m_wind_4ms` (1 m from the wall, 4 m/s toward it with gusts), a 60 s hold, seeds 1 and 2,
judged on the true position. "Before" is the module as released on 2027-01-01 in the morning. v24 flies with its rangefinder, tuned PX4 is
`px4_tuned_v2.params` in its own Hold mode; the same firmware and so the same check is in both.

**A scripted wrong start** (over 0.6 m/s toward the wall for 1.3 s, 0.8 m in all, then still), with the first version of the rule:

| What the camera does next | Module | Who flies | Lift-off after the camera's start | Its position wrong by, at the lift-off | 95 % hold error |
| --- | --- | --- | --- | --- | --- |
| nothing, it stands still | before | tuned PX4 | 20.1 / 19.1 s, not blocked at all | **0.88 / 0.93 m** | 0.91 / 0.94 m |
| | before | v24 | 22.2 / 22.3 s, not blocked at all | **0.85 / 0.96 m** | 0.84 / 0.93 m |
| | now | tuned PX4, v24 | **never** in 185 and 300 s | | |
| stopped after 40 s, started 6 s later | now | tuned PX4 | 55.1 / 55.0 s | 0.03 / 0.06 m | 0.20 / 0.17 m |
| | now | v24 | 57.5 / 57.7 s | 0.04 / 0.12 m | 0.11 / 0.17 m |
| starts over by itself after 40 s and says so | now | tuned PX4 | 56.1 / 56.1 s | 0.05 / 0.09 m | 0.18 / 0.15 m |
| | now | v24 | 59.8 / 59.8 s | 0.09 / 0.05 m | 0.09 / 0.07 m |

The hold errors of 0.84 to 0.94 m are the camera's offset, not wobble: the drone stood as still as in the other flights (within 0.09 m of its
own middle), but 0.9 m away from where its software believed it was. This scripted camera behaves from then on, so nobody hit the wall; Basalt did not behave.
Nobody came closer to the wall than 0.87 m.

**With the last version**, which goes by distance, seed 1 or 2:

| The scripted start | Module | Tuned PX4: lift-off, position then; 95 % hold error | v24 |
| --- | --- | --- | --- |
| slow (`field_wrong_start_slow`: 0.1 m/s for 7 s, 0.7 m in all) | first version | took off after 20.1 s on a position 0.70 m wrong, not blocked | 22.3 s, 0.66 m wrong, not blocked |
| | last version | **never** took off in 182 s | **never** in 299 s |
| fast | last version | **never** in 184 s | **never** in 299 s |
| fast, stopped after 40 s and started 6 s later | last version | 55.1 / 55.1 s, 0.05 / 0.08 m wrong; 0.20 / 0.14 m | 57.6 s, 0.10 m wrong; 0.09 m |
| fast, starts over after 40 s and says so | last version | 56.1 s, 0.07 m wrong; 0.13 m | 60.0 s, 0.09 m wrong; 0.08 m |

Two tuned PX4 flights in this group, one restarted and one healthy, never began: PX4 said "ready for takeoff", and a second later its own estimator check ("velocity
unstable") refused the arming, which our flight script tries only once. The check of this page had no part in it
(`arming_blocked` false at that moment). Both were flown again. A pilot would have pressed a second time.

**A healthy camera, the benchmark flight**, last version: v24 0.18 m on average over seeds 1 to 8 (0.13 to 0.31 m), as before the change; tuned PX4
0.65, 0.16, 0.32 and 0.17 m over seeds 1 to 4. No flight was blocked, and every one lifted off at the usual moment (19 to 22 s after the camera's start). The first version read 0.18 m
for v24 over the same eight seeds.

### A false block from the other check

Looking for such refusals in the older flights turned up one of our own making: on 2026-12-31 a healthy camera on the 300 g drone was blocked
16 s after the start, and the flight never began. The camera stood still (under 0.02 m/s). What blocked it was the other runaway check, `SH_WD_VIO_DV`,
which compares the change of the camera's velocity with EKF2's acceleration over 3 s. EKF2 had the accelerometer's vertical offset wrong by up to
0.28 m/s^2 while the drone stood on the ground, and 3 s of that are 0.84 m/s, over the limit of 0.8. That was the only such block in the 2,294
stored flights with no scripted fault on the ground, but on the ground the comparison is often half-way there: over 125 flights with the number in the log its
highest reading before arming was 0.14 m/s in the middle case, over 0.46 in one of ten, and 0.64 at most besides this flight. Ten quiet seconds used to lift such a block.
With the new rule it would stay until the camera restarts, for nothing.

So the comparison is now left out while the drone rests on the ground and the check of this page is on. Nothing is lost by it: a camera that runs while the drone
rests is caught by its own velocity, sooner (0.3 m against 0.8 m/s over 3 s). It is back as soon as the drone is moved or armed.

Marks, written before the flights (the fault cannot be called up, so `SH_WD_VIO_DV` is set to 0.05 m/s, which every start goes over): the version
without this change blocks a healthy camera on the ground, the one with it lets it fly. At the usual 0.8 m/s a healthy camera flies as before, a wrong start
never arms, a restarted one does, and a camera that runs away in the air is caught as before.

**They hold** (Gazebo, `wall1m_wind_4ms`, 10 flights). With the limit at 0.05 m/s a healthy camera was blocked from the start on with the version before
(never took off in 184 s) and took off after 20.1 s with the correction. At 0.8 m/s: v24 0.17, 0.14, 0.13 and 0.17 m on seeds 1 to 4, never blocked; the 300 g drone
with the same wind and the same camera errors as on 2026-12-31 took off and held at 0.19 m (tuned PX4); the scripted wrong start never took off in 300 s; the restarted
camera took off after 57.6 s and held at 0.08 m; a camera that ran away in the air (`field_runaway_at_engage`) ended the hold by its alarm as before, 0.87 m from the wall at the closest.

**The acceptance flight** in PX4's own simulator, last version with the correction above: passes on v1.16.2, v1.17.0 and v1.18.0: 23 of 23 checks, and 31 of 31
with the part for this check (`sitl_test.py --prearm`): blocked 1.4 s after the camera starts to run, still blocked 15 s after it stands still, free 10.3 to
10.4 s after it says it started over and 5.1 s after it goes silent; a wrong start of 1.3 s is blocked after 1.4 to 1.6 s. The first version passed them all too. The
firmware for the fmu-v6x board builds at 99.74 % of its flash, 5.2 KB spare (`sim2real/px4/README.md`).

**The real tracker in the loop** (mark 4; `camera_wet_restarted`): Basalt steers PX4 on pictures of running water, seed 3, and the pilot stops it 40 s after it
came up and starts it again 6 s later. It started wrong in each of these three flights, and ran away:

| | v24, first flight | v24, second flight | Tuned PX4 |
| --- | --- | --- | --- |
| Wrong by, 14 s after the start / when it was stopped | 4 / 437 m | 8 / 403 m | 4 / 340 m |
| Arming | blocked until the restart | blocked until the restart | blocked until the restart |
| After the restart: lift-off at, position wrong by then | 66.5 s, 0.01 m | 64.3 s, 0.01 m | 60.8 s, 0.01 m |
| The hold, 60 s: 95 % error, closest to the wall | void, see below | **0.10 m, 0.93 m** | 0.15 m, 0.92 m |

**Mark 4 holds**: no take-off on a wrong start, and the start after it was right and flew. (A wrong start after the restart did not turn up in these three flights;
the study above has three of them, all blocked.) The first flight's hold does not count: at 0.15 of real speed the pictures were drawn too slowly in the air and the fixes came up
to 1.8 s late, a fault of the test bench. The other two flew at 0.1 of real speed with no late fix.

**What a restart of the tracker does not repair is PX4's height.** On the ground EKF2 had followed the runaway up and still read 243 and 245 m after the restart. Nothing in the flight
went wrong by it, since take-off, hold and landing are all relative to where the drone stood, but the pilot reads a wrong height. So: look at the position *and* the height before
arming, and if the height is off, restart the flight controller too, after the tracker.
