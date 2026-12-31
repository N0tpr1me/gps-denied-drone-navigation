# Structure Hold: safety manual and failure table (FMEA)

| | |
| --- | --- |
| Document | Structure Hold safety manual, with the failure table (FMEA) |
| Version | 1.21, **not signed yet**; the last signed version is 1.20 (2026-12-31, section 8), which covers the changes of 1.19; 1.18 was signed on 2026-12-26 and 1.17 on 2026-12-25, 1.0 to 1.16 were not signed |
| Date | 2026-12-31 |
| Checked against | `main` at `868aeb4` (1.0) plus the pilot status messages of 1.1, the `field_degrade` flights of 1.2 (`def668f`), the GPS-on flights of 1.3 (`abc8fe7`, module unchanged), the height-reference value of 1.4, the wall guard spike gate of 1.5 (`9e0324e`), the keep-out of 1.6 (`cbb68ba`), the guarded modes' back-off of 1.7, the guards' retreat cap of 1.8 (`SH_SHIFT_MAX`), the VIO runaway trip and pre-arm VIO check of 1.9 (`SH_WD_VIO_DV`, `SH_WD_EV_CUT`, `SH_WD_GND_V`) the surface pass of 1.10 (`SH_PASS_LEN`, off by default) and the Gate 2 numbers scored like for like of 1.11 (F8, no module change), the rangefinder's surface memory of 1.15 (`RangeReference`, range input and Structure Hover on the rangefinder) the glass and water envelope row of 1.16 (no module change) the wall guard giving the hold point back of 1.17 (`SH_WALL_BACK`) and the range input, range hover, runaway check, hand-over and wall guard changes of 1.18 (`RangeReference`, `RangeHover.hpp`, `RunawayFix`, `WallSeen`, `WallGuard::apply`'s third reading; no new parameter) and the range hover's own wall track of 1.19 (`WallTrack` in `RangeHover.hpp`; no new parameter) and a frozen fix taken out of EKF2 of 1.20 (`VisionCut.hpp`, under `SH_WD_EV_CUT`; no new parameter) and the slow runaway check and the brake after a runaway of 1.21 (`CleanInertial.hpp`, `SH_WD_SLOW_DV`): module parameters, trips, handback order and pilot messages as in `sim2real/px4/structure_hold/`; results as in `docs/baseline.md`, `docs/field-faults.md` and `docs/surface-passes.md` |
| Owner | Zain |
| Companion | `docs/integration-guide.md` (the interface: inputs, modes, trips, parameters, messages) |

This is the safety case a drone maker's reviewer reads before flying Structure Hold (gap 4
of `docs/market-research.md`). It says where the mode may be used, how it is built to fail
safely, what the pilot sees, and every failure we know of with the test behind it. It is
our own engineering document, not a certification.

**Status, in one line: every result here is from simulation (the mock, PX4 SIH and Gazebo
SITL) and unit tests. Structure Hold has not flown on a real drone.** Each row of the failure
table names the test behind it, so a reviewer can rerun it, and says plainly where there is
no test yet.

### Words used

- **VIO**: visual-inertial odometry, the camera-based position source the drone already has.
- **EKF2**: PX4's state estimator; it fuses the VIO with the IMU and the barometer.
- **Estimate**: EKF2's position, the only position the module sees.
- **Policy**: the small learned controller inside the module.
- **Trip**: the watchdog stopping the policy and handing control back.
- **Handback**: the switch from Structure Hold to a stock or guarded mode after a trip.
- **Structure Hover, Structure Land**: the module's two guarded modes. PX4's own position
  controller flies them; the module only keeps their target point off the wall.
- **p95**: the hold error that 95 % of the flight stays inside.

## 1. What Structure Hold is, and is not

Structure Hold is one onboard PX4 flight mode (a plain C++ module in PX4 v1.17.0, registered
as an external mode, `sim2real/px4/structure_hold/`). It holds a multicopter still 1 to 3 m
from a flat structure (a wall, a pier, a deck underside) in gusts, without GPS, on the
position estimate the drone already has (VIO into EKF2). The policy is a small neural
network (about 25,000 numbers, compiled into the firmware: no runtime, no memory allocated
in flight). It commands body rates and total thrust to PX4's own rate controller. A
classical watchdog, with no learning in it, checks every control step and hands control back
to stock PX4 modes when anything is wrong.

With `SH_PASS_LEN` set (it is 0, off, by default) the hold becomes a **surface pass**: after a
few seconds at the engage point the hold point moves that far in a straight line along the
structure, or up or down it, at the same standoff, and then holds at the end. The same policy
flies it; the path is plain arithmetic with no learning in it (`docs/surface-passes.md`).

It is not: a navigation system, VIO or SLAM, obstacle avoidance, a planner, a landing
system for unknown ground, or a replacement for the pilot. It cannot make a bad position
estimate good. It is built to stay safe while the estimate is bad for a short time, and to
hand back when it is bad for too long (`docs/decisions.md`, scope rows).

## 2. Operating envelope

Tested in simulation inside this envelope. Outside it, nothing is claimed.

| Item | Envelope | Where it comes from |
| --- | --- | --- |
| Airframe | A quadrotor like the PX4 Gazebo x500 (2 kg, 0.36 m prop reach). Another airframe needs its own fit and test | `envs/structure_hold/airframes.py`, `docs/airframe-fit.md`, `docs/partner-pack.md` step 0 |
| Flight stack | PX4 v1.17.0 exactly, multicopter, with the module built in (`boards/structurehold.px4board` on 2 MB flight controllers) | `docs/decisions.md` (PX4 pin) |
| Position source | VIO (or another external position) into EKF2 as `ODOMETRY` VISION/VIO, 20 Hz or faster, its latency set in `EKF2_EV_DELAY` | `docs/partner-pack.md` step 2 |
| Height source | Barometer (`EKF2_HGT_REF` 0) or a downward rangefinder (2). **Not vision** (3, see F5), and not GPS (1, PX4's default) | `eval/baselines/px4_tuned_v2.params`, `docs/field-faults.md` |
| GPS | Off, or on (a GPS or RTK receiver fused by EKF2 beside the VIO) **with the forward rangefinder and `SH_WALL_REQ` 1**: with GPS on, the rangefinder is the only thing that keeps the drone off the wall when the GPS solution moves (F27, F36 to F38). The benchmark numbers are GPS-off | `docs/field-faults.md`, "GPS on"; `docs/decisions.md` 2026-11-02 |
| Forward rangefinder | Required for the wall guard and the guarded modes: a forward-facing `distance_sensor` that reads 0.3 to 5 m on the wall | `docs/partner-pack.md` step 2 |
| Obstacle sensors | Optional: PX4 collision-prevention data (`obstacle_distance` from a 360 deg lidar or a companion, side-facing `distance_sensor`s). With them the keep-out holds the hold point `SH_KO_DIST` (default: PX4's `CP_DIST`) from obstacles other than the structure. Tested in SIH with one simulated lidar and one pole | `docs/decisions.md` (keep-out row), `sitl_test.py --keep-out` |
| Distance from the structure | Engage 1 to 3 m from it, facing it (nose within 35 deg of square to the wall) | Gate 1 and Gate 2 scenarios |
| Wind | Mean wind up to 8 m/s with gusts. The mock trains every direction; Gazebo flew 0, 4 and 8 m/s straight into the wall, the hardest case | `docs/gate1.md`, `docs/baseline.md` |
| Estimate faults trained on | Delay 50 to 150 ms, noise, slow bias drift, jumps, dropouts up to 3 s | `envs/estimate`, `docs/decisions.md` |
| Surface pass (`SH_PASS_LEN`, off by default) | One straight line of up to 10 m along the face, or up or down it, at 0.1 to 1 m/s, at the standoff of the engage. Flown in simulation at 5 m and 0.5 m/s. The face must be flat and the line clear for the whole length: the wall guard keeps `SH_WALL_MIN` on the rangefinder along it, and the keep-out stops the pass before an obstacle the collision-prevention sensors see, but **without those sensors nothing on board sees an obstacle on the line** (F48). The pilot watches the whole pass | `docs/surface-passes.md`, `sitl_test.py --pass-len` |
| Glass, wet or mirror-like faces, water (since 1.16) | Allowed only with all of these: a v24 build of the module with the rangefinder's surface memory (1.15 or later); GPS off; and the reviewer accepts that while the beam is through the glass or off the water, the wall guard, Structure Land's guard and the range hover's distance guard nothing, the same terms as flying without the forward rangefinder (F15). In simulation v24 holds as tight on glass as without it and backs away from none of it (F54, F55). The glass numbers (how far, how often, how long the beam goes through) are assumed, not measured on a real sensor | `docs/wall-range.md` "Glass and water: the surface memory"; `docs/decisions.md` 2026-12-12 |
| Height above ground | Tested 2 to 3.5 m. Engaging on the ground is refused | `sitl_test.py` ground-engage check |
| Visibility | The VIO must keep tracking: dust, fog, steam or darkness that make it noisier and walk off are simulated (F36, F37) but only up to a VIO that still runs, with its noise about 5 cm, losses under a second and a walk of 0.1 m/sqrt(s). A VIO that stops is F4. A VIO that runs away (heavy dust) trips the hold and is taken out of EKF2; the drone then slides a few metres along the structure and goes on creeping until the pilot stops it (F46): stop the hold when the VIO degrades | `docs/field-faults.md` (degrade, heavy dust) |

### Do not use Structure Hold

- Without a pilot holding the sticks and the mode switch, able to take over in Position mode.
- With vision as EKF2's height reference (`EKF2_HGT_REF` 3).
- Without a working forward rangefinder pointing at the structure, unless the reviewer
  accepts losing every guard that uses it (wall guard, Structure Hover, Structure Land's
  guard, `SH_HB_RANGE`). With GPS on, never: a GPS jump walked the unguarded hold into the
  wall (F27).
- Next to a structure the rangefinder cannot see reliably: thin poles, mesh, or a face more
  than 35 deg off the heading.
- **Facing glass, a mirror-like or polished face, a wet face or standing water** outside
  the conditions of the envelope row (section 2 table): with a build older than 1.15 or
  one without the range input (a v22 build), with GPS on, or where the reviewer has not
  accepted losing the rangefinder's guards there. Before 1.15 a long reading backed the
  drone off by metres or, with the range hover, flew it at the wall (F54, F55).
- **In water spray** (a jet, a waterfall, spray off a hull): it puts short returns on the
  rangefinder (F37) and water on the camera; treat it as the visibility item below.
- In dust, fog, steam, smoke or darkness that the VIO cannot track through: the drone holds
  what the VIO says, so when the VIO walks off, the drone walks with it (F36). Stop the
  hold and back off as soon as the ground station shows VIO quality dropping, the hold
  starts to wander, or the camera image goes dark or grey. Lights help the camera; they do
  not help in dust or fog, which reflect them.
- Within 2 m of the ground or a loose surface where the rotors throw up dust or spray,
  unless the VIO and the rangefinder are known to work in it.
- For a surface pass (`SH_PASS_LEN` not 0): along a face that is not flat for the whole
  length, with anything on or near the line of the pass (a pipe, a ledge, a cable, a
  person), or where the pilot cannot see the whole line. Obstacle sensors in PX4's collision
  prevention are a backstop for this, not a licence (F48).
- In mean wind above 8 m/s, in rain or icing, or on an airframe it has not been fitted to.
- With a VIO whose latency is unknown or above about 150 ms.
- With people closer than 5 m, or between the drone and the structure.
- Near magnetic disturbance (steel) on a magnetometer heading, unless the VIO's yaw is fused.

## 3. Safety design

Each layer works without the one above it. Only the first contains learning.

| Layer | What it does | Learned? |
| --- | --- | --- |
| Policy | Holds the point in wind and through short estimate faults | Yes |
| Last-step check | A non-finite rate becomes 0 and a non-finite thrust becomes hover thrust; rates are clamped to the policy's range | No |
| Brake-and-hover fallback | After `SH_FB_T` (0.5 s) without a fresh fix, brakes to a level hover (`docs/fallback.md`). Off for v24 (and v22), which fly dropouts themselves (`SH_FB_EN` -1 follows the policy's own setting); `SH_FB_EN` 1 turns it on | No |
| Watchdog | In Structure Hold it trips on: a test fault, an invalid estimate (EKF2 flags or a NaN), a stale estimate (`SH_WD_EST_TO`, 5 s), a frozen fix (`SH_WD_FRZ_T`, 1 s), a VIO velocity that runs away from the IMU's (`SH_WD_VIO_DV`, 0.8 m/s over 3 s, and for a slow one `SH_WD_SLOW_DV`, 0.8 m/s over 6 s against the raw gyro and accelerometer; both also count the horizontal estimate as lost, so the handback skips Position mode), tilt (`SH_WD_TILT`, 45 deg), hold error (`SH_WD_POS_ERR`, 2 m). In Structure Hover on the rangefinder alone it trips when the range is lost for 0.5 s, or does not come within 0.5 s of the start. A trip latches until disarm. After a runaway or a frozen fix the module also takes the VIO out of EKF2 (`SH_WD_EV_CUT` 1, a write to `EKF2_EV_CTRL`): all of a runaway; of a frozen fix the height and velocity at once, so the barometer holds the height, and the horizontal position 0.5 s after anything but Structure Hover on the rangefinder flies, so that Position mode or a landing never follows a picture that stands still. It gives the VIO back when it restarts (runaway) or has been moving for 1 s (frozen fix), or on disarm | No |
| Handback order | Decided rows, pinned by `test_handback.cpp`. Next to a measured wall: Structure Hover (with `SH_HB_RANGE` 1 also when the position estimate is gone). Otherwise Position mode (Altitude mode if there is no horizontal estimate), then Hold, then Land, with Land asked for again until it takes. A trip in Structure Land goes to stock Land first | No |
| Surface pass | Off by default (`SH_PASS_LEN` 0). The hold point moves along a straight line parallel to the wall at a limited speed and acceleration (`PassPath.hpp`); every layer below acts on the moved point. It waits once the position fix has been stale for 2 s (from `SH_FB_T` with the brake-and-hover fallback on) and goes on when it is fresh. It brakes to a stop, for the rest of the hold, when an obstacle is within the keep-out of where it would come to rest, when the wall guard has used up its retreat cap, or within 1 m of the ground on a pass down; the pilot is told | No |
| Wall guard | The hold point never comes closer than `SH_WALL_MIN` (0.7 m) to the wall the rangefinder measures, whatever the estimate says. It moves the point back at most `SH_SHIFT_MAX` (3 m) in one hold, then stops and says so. In Structure Hold it gives the point back (`SH_WALL_BACK`, 0.1 m/s): only once the rangefinder has shown at least `SH_WALL_MIN` + 0.1 m for the drone and for the point for 5 s without a break, on the same surface, with a fresh position fix and no keep-out in use, and never past where the point was first. Structure Hover and Structure Land never give it back | No |
| Keep-out | With collision-prevention sensors, the hold point (in all three modes) never comes closer than the keep-out to an obstacle they see; the structure ahead keeps `SH_WALL_MIN` instead. It only moves the point away, it does not avoid or plan, and at most `SH_SHIFT_MAX` (3 m) in one hold | No |
| Guarded modes | Structure Hover and Structure Land: PX4's own position controller, with the wall guard on its target point, and a back-off away from the wall when the vehicle itself is inside `SH_WALL_MIN` on the measured range (PX4's loop carried past the point). With `SH_HB_RANGE` 1, Structure Hover holds the wall distance on the rangefinder alone while the position estimate is gone, on a distance the module has followed since the engage with the rangefinder and the IMU together, brakes along the wall on the IMU (1.5 m/s^2 at most; after a runaway on the raw gyro and accelerometer, fading after 3 s), and goes back to the estimate only when its speed has agreed with the rangefinder's for 2 s | No |
| Entry checks | Refuses to engage on the ground, while a trip is latched, on an invalid, frozen or runaway estimate, and (optionally) right after an EKF reset (`SH_RST_HOLD`) or without a usable range (`SH_WALL_REQ`) | No |
| Pre-arm VIO check | While the vehicle is disarmed and at rest (the land detector's IMU-only flag), a VIO that reports more than `SH_WD_GND_V` (0.3 m/s) for 2 s blocks arming in every mode, stock modes included, through an arming check the module registers with PX4. It lifts after the VIO has been still for 10 s, or silent for 5 s. It never acts once armed | No |
| Parameter clamps | The module clamps every `SH_` parameter to its range (`ParamLimits.hpp`); PX4 itself does not enforce limits | No |
| Ground station | Every safety action is sent to QGroundControl as a text message (section 4), and so is a warning when the vehicle nears a watchdog limit, before the trip; a status line and a live number array show the hold while it flies (`docs/pilot-status.md`) | No |
| PX4 itself | Stock failsafes (battery, RC loss, geofence) and the pilot's mode switch override the module at any time | No |

## 4. What the pilot sees, and what to do

| Message in QGroundControl | Severity | Meaning | Pilot action |
| --- | --- | --- | --- |
| `Structure Hold: watchdog trip: <code> (<reason>), handing back` | critical | The watchdog stopped the policy. The reason names the limit, e.g. `tilt (tilted past SH_WD_TILT)` | Let the handback finish, or take Position mode. Back off and land |
| `Structure Hold: locked out until disarm` | info | After a trip the mode cannot be engaged again in this flight | Land and disarm before trying again; note the trip in the flight log |
| `Structure Hold: handing back to <mode>` | info | Which stock or guarded mode was asked for. The last one (Land) shows `(repeated until it takes)` | If it is Land and you do not want to land, take Position mode |
| `Structure Hold: engage refused: <code> (<reason>)` | critical | The switch into the mode was refused, e.g. `landed (on the ground)` | Fix the cause; stay in your stock mode |
| `Structure Hold: engage refused, EKF reset its position N s ago (SH_RST_HOLD N s)` | critical | `SH_RST_HOLD` is waiting out an EKF reset | Wait, then engage again |
| `Structure Hold: wall guard moved the hold point X m back, to Y m from the wall` | warning | The estimate put the hold point too close to the measured wall; it was moved back | Check the VIO; expect the drone to step back |
| `Structure Hold: wall guard has room again, hold point going back X m toward the wall` | info | The cause of the last step back has passed and the rangefinder has shown room for 5 s: the hold point returns at `SH_WALL_BACK` (0.1 m/s), X m at most | Expect the drone to move slowly toward the wall and stop where it was; take Position mode if it does not stop |
| `Structure Hold: uneven surface, distance no longer held on the rangefinder` | warning | The beam met three new surfaces within 10 s: racking, pipes, a broken face. Until the next engage the policy does not use the rangefinder and holds what the position estimate says; the wall guard still keeps `SH_WALL_MIN` from whatever the beam meets (F58) | Watch the distance yourself; on a face that is not really uneven, check the rangefinder |
| `Structure Hold: keep-out moved the hold point X m, to Y m from the nearest obstacle` | warning | An obstacle seen by the collision-prevention sensors was inside the keep-out; the hold point moved away from it | Check what it is; expect the drone to step away |
| `Structure Hold: keep-out has no room, holding between obstacles` | critical | Obstacles on both sides are closer together than twice the keep-out | Take Position mode and fly out |
| `Structure Hold: wall guard has moved the hold point X m back this hold (SH_SHIFT_MAX), not moving it further` | critical | The wall guard used up its retreat cap (3 m): a rangefinder stuck reading short, or a wall that really keeps coming. The hold point stays where it is | Take Position mode; back away and land. Check the rangefinder after landing |
| `Structure Hold: keep-out has moved the hold point X m this hold (SH_SHIFT_MAX), not moving it further` | critical | The keep-out used up its retreat cap: an obstacle kept coming (a person walking up). The hold point stays where it is | Take Position mode and fly away from the obstacle |
| `Structure Hold: keep-out X m is on but no obstacle data is coming in` | warning | At engage: the keep-out is set but no lidar scan or side range is arriving | Check the obstacle sensors, or set `SH_KO_DIST` 0 if the drone has none |
| `Structure Hold: pass X m at Y m/s` | info | A surface pass starts (`SH_PASS_LEN` X: positive to the right of the nose or up, negative to the left or down) | Watch the line of the pass; take Position mode to stop it |
| `Structure Hold: pass done` | info | The hold point has reached the end of the pass and holds there | Continue the hold, or disengage |
| `Structure Hold: pass stopped after X m: <reason>` | warning | The pass ended early and the hold point stays where it stopped. `<reason>` is `keep-out` (an obstacle on or near the line), `wall guard cap` (the wall kept coming closer, `SH_SHIFT_MAX`) or `ground` (a pass down the wall came within 1 m of the ground) | Do not start the pass again on the same line. Take Position mode and fly clear |
| `Structure Hold: fallback, braking on a stale estimate` / `fresh fix, policy flies again` | warning | The brake-and-hover fallback started or ended (only if `SH_FB_EN` turns it on) | Watch the drift; take over if the fix does not come back |
| `Structure Hold: policy produced a non-finite action` | critical | The last-step check replaced the output. It should never happen | Take Position mode and land; send the log |
| `Structure Hold: engaged on the ground (SH_BENCH 1), props off only` | warning | Bench-test setting left on | Props off. Set `SH_BENCH` 0 before any flight |
| `Structure Hover: position lost, holding X m from the wall on the rangefinder` | critical | `SH_HB_RANGE` 1: the horizontal estimate is gone and Structure Hover holds the distance on the range alone. Along the wall it brakes to a stop on the IMU and then drifts slowly, faster the longer it lasts | Take over and land soon; nothing measures the position along the wall |
| `Structure Hover: position back, holding on the estimate` | info | The estimate came back, and for 2 s its speed toward the wall has agreed with the rangefinder's | Continue or land |
| `<mode>: no position fix for X s, watchdog hands back at Y s` | warning | No fix for half of `SH_WD_EST_TO`; at Y s the watchdog hands back | Be ready for the handback; move away from the structure if you can |
| `Structure Hold: VIO velocity ran X m/s from the IMU's (<parameter>), VIO not trusted until it restarts` | critical | The VIO's velocity changed by more than the IMU says the drone's did over 3 s (`SH_WD_VIO_DV`) or ran off slowly over 6 s (`SH_WD_SLOW_DV`): a VIO running away in dust, fog or low light (F46). The watchdog trips with it, and the hand back treats the position as lost (Structure Hover on the rangefinder, else Altitude mode) | Take over: Position mode would fly the same runaway estimate. Back off on sight and land; check the VIO after landing |
| `Structure Hold: EKF2 stops fusing the VIO (EKF2_EV_CTRL X to Y) until it <restarts or moves again> or disarm` | critical | `SH_WD_EV_CUT` 1: the module took a runaway VIO (F46), or the height and velocity of a frozen one (F6), out of EKF2. Sent a second time when a frozen one's position goes out too. EKF2 dead-reckons, then holds the drone level; the position estimate goes invalid within 5 s of the position going out | Take over in Altitude mode (or stay in Structure Hover on the rangefinder), back off and land. Position mode drops to Altitude mode by itself after about 5 s: be on the sticks |
| `Structure Hold: EKF2 fuses the VIO again (EKF2_EV_CTRL X)` | info | The VIO restarted or moved again, or the vehicle disarmed: EKF2's setting is back as it was | Check the VIO before engaging again |
| `Structure Hold: arming blocked, the VIO reports motion with the vehicle on the ground (SH_WD_GND_V)` | critical | Disarmed and at rest, yet the VIO says the drone is moving (F47): a VIO that started in drifting dust, or one not yet initialised. PX4 refuses to arm in every mode (it says `Arming denied`); the message repeats every 15 s while it lasts | Do not take off. Wait for the dust to settle, or restart the VIO; arming comes back by itself once the VIO has been still for 10 s |
| `Structure Hold: arming allowed again, the VIO is still or silent` | info | The VIO reported under the limit for 10 s at rest, or stopped sending for 5 s | Check the VIO's position on the ground station before arming |
| `<mode>: position fix has not moved for X s, watchdog trips at Y s` | warning | The VIO repeats its last position (half of `SH_WD_FRZ_T`) | Be ready for the handback; check the VIO after landing |
| `<mode>: tilted X deg, watchdog trips at Y deg` | warning | Three quarters of `SH_WD_TILT`: the wind is near what the drone can hold against | Back away from the structure and land; do not hold in this wind |
| `<mode>: X m off the hold point, watchdog trips at Y m` | warning | Half of `SH_WD_POS_ERR` from the hold point | Watch the wall distance; take Position mode if it keeps growing |
| `<mode>: back inside the watchdog limits` | info | Every limit is under 40 % again after a warning | Continue |
| `<mode>: engaged, <wall>` | info | The mode took over; `<wall>` is the measured distance, `no wall range` or `wall guard off` | If it says `no wall range` next to a structure, the wall guard is blind: take Position mode |
| `<mode>: X m off the hold point, <wall>, fix Y s old` | info | The status line every `SH_GCS_PER` s (10 s) | None; it shows the hold is healthy |
| `Structure Hover: on the rangefinder, X m from the wall, holding Y m` | info | The same, while holding on the rangefinder alone | Take over and land soon, as above |

`<mode>` is Structure Hold, Structure Hover or Structure Land. A warning comes once per
crossing and at most every 10 s per limit; the levels and the reasons for them are in
`docs/pilot-status.md`, with the live number array (`DEBUG_FLOAT_ARRAY` "SH_STATUS") a
flight-test engineer can watch in QGroundControl's MAVLink Inspector.

`sitl_test.py` checks that the trip, wall-guard, engage and status messages and the live
array arrive in every SIH run (the near-limit warning with `--pilot-warning`), and
`sim2real/px4/tests/test_safety_manual.py` checks every message above against the module's
code.

## 5. Failure table (FMEA)

How to read it. **Sev** is how bad the effect would be if nothing caught the failure:
**4** wall contact or crash, **3** a large unplanned move or loss of height, **2** a looser
hold that stays clear of the wall, **1** a nuisance. **Residual** is how bad it still is
with the default parameters, inside the envelope above. **Evidence** is the test behind the
row: **U** unit test (`sim2real/px4/tests/`), **S** PX4 SIH check (`sitl_test.py`), **G**
Gazebo SITL flight, **M** mock simulator, **none** not tested yet.

Gazebo field faults (`docs/field-faults.md`) are one flight on one seed and one scenario (1 m
from the wall, 4 m/s wind blowing into it) unless a row says otherwise. F1, F2, F6 and F7
were flown on the earlier vision-height set-up; F4 was flown on barometer height, as the
envelope requires, over three winds and four seeds; F27 and F38 to F40 (GPS on) on barometer
height, F27 over three seeds.

### Position estimate

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F1 | Estimate snaps back to the VIO origin in flight | VIO reset | On barometer height (the envelope's set-up, 8 seeds at 4 m/s): EKF2 absorbs the snap; tuned PX4 moved 0.11 m at most, 0.91 m from the wall at closest. On vision height (not allowed, section 1) stock PX4 climbed 2.2 m and slid 0.39 m toward the wall | 3 | Hold error over `SH_WD_POS_ERR` | Barometer height, v22: no trip needed, moved 0.12 m at most, 0.91 m from the wall at closest, 8 of 8 still flying. This version with v24 (2026-12-25, 8 seeds): 0.93 m at closest, moved 0.11 m at most. Vision height: trip, Structure Hover, moved 0.09 m | 1 | G (`field_reset`, 8 seeds on barometer height, `docs/fault-rates.md`) |
| F2 | VIO restarts: a gap, then the same snap | VIO process crash | As F1: on barometer height tuned PX4 moved 0.29 m at most, 0.79 m from the wall at closest (8 seeds) | 3 | As F1 | Barometer height, v22: no trip, moved 0.21 m at most, 0.93 m from the wall at closest, 8 of 8 still flying. This version with v24 (2026-12-25, 8 seeds): 0.94 m at closest, moved 0.22 m at most. Vision height: trip, moved 0.08 m | 1 | G (`field_restart`, 8 seeds on barometer height) |
| F3 | Short dropout, under 3 s | Feature loss, link hiccup | Drift while EKF2 dead-reckons | 3 | Trained on (the policy sees how old the fix is) | Policy holds through it | 2 | M (Gate 1 stress: the 2 to 3 s cell passes) |
| F4 | Long silence, over 5 s | Companion computer or link lost | Drift into the wall | 4 | Invalid or stale estimate trip | Default (`SH_HB_RANGE` 1): Structure Hover holds the wall distance on the range; 0 of 12 flights touched, closest 0.84 m, all still flying. With `SH_HB_RANGE` 0: Altitude mode, and any wind into the wall carries it there (8 of 12 touched, every one at 4 and 8 m/s). Tuned PX4: 6 of 12 touched, all 12 landed by its failsafe. On 8 seeds at 4 m/s: v22 tripped on all 8, 0 touched, closest 0.92 m, all flying; this version with v24 on the same 8 (2026-12-25): 0 touched, closest 0.91 m, moved 0.92 m at most, all flying; tuned PX4 touched on 2 of 8 and its failsafe landed all 8 | **2 by default, 4 with `SH_HB_RANGE` 0** | G (`field_silence`, barometer height, 3 winds x 4 seeds, then 8 seeds at 4 m/s) |
| F5 | Height estimate freezes during a silence | `EKF2_HGT_REF` 3 (vision height): EKF2 puts the barometer's change into a bias | Sank to the ground unseen in 5.5 s | 4 | Nothing in the loop can see it | Prevented by the envelope: on barometer height it held 2.39 to 2.45 m | 1 with barometer height | G (`field_silence`, vision vs barometer) |
| F6 | Fix keeps arriving but stops moving | Stuck camera pipeline | EKF2 goes on fusing it. Position mode leans against an error that never shrinks and crashes; the height walks, because the frozen height outvotes the barometer. Tuned PX4 has no trip: a 5 s freeze carried it off 7 and 13 m on 2 of 8 seeds, into the wall and down; one that never came back carried it off 59 m in the median, 2 of 8 into the wall and 4 of 8 to the ground in 38 s | 4 | Frozen-fix trip, `SH_WD_FRZ_T` (1 s); `SH_WD_EV_CUT` takes the height and velocity out of EKF2 at once, and the position once anything but Structure Hover on the rangefinder flies. Only in the air: a parked drone's picture stands still because the drone does (1.20 did it on the ground too: Structure Hold selected before the take-off on a VIO that is still to 0.1 mm left the take-off without a position, and PX4 put the drone down at once; fixed in 1.21) | Trip after 1 s, Structure Hover on the rangefinder. *Picture back after 5 s* (8 seeds): 0 touched, closest 0.87 m, moved 0.6 m at most, position back 7.5 s after the trip. *Never back* (24 flights, 16 of them in heavy dust): 0 touched, closest 0.65 m, height within 0.30 m in clear air and 0.78 m in dust until the hold ended; it slides along the wall (2 m in the median in clear air, 7 m in dust, 29 m at most). The module up to 1.19: height 2.4 m down to 3.0 m up, 2 of 24 on the ground. *Then a landing* (stock Land or Structure Land, 8 flights): down upright at 0.7 to 0.9 m/s (up to 1.19: 1.5 to 2.9 m/s). ***Then Position mode with nobody on the sticks***: PX4 drops to Altitude mode after 4.6 s and the wind took the drone into the wall 8 to 10 s after the switch on 13 of 24 flights; it bounced off upright, 1 struck the ground and climbed away (up to 1.19: 11 of 24 tumbled and hit the ground). *No forward rangefinder* (4 seeds): no Structure Hover, Altitude mode 5 s after the trip, all 4 drifted into the wall 6 to 11 s after it, none came down (up to 1.19: 3 of 4 crashed) | **2 in Structure Hover; 3 once a stock mode flies and the pilot does not back off at once, or without a forward rangefinder; 4 with `SH_WD_FRZ_T` or `SH_WD_EV_CUT` at 0** | U (`test_vision_cut.cpp`), G (`field_freeze`, `field_freeze_long`, `field_freeze_land`; `docs/frozen-camera.md`) |
| F7 | Slow drift toward or away from the wall | VIO scale drift, a source walking off | Tuned PX4 followed it into the wall on 4 of 8 seeds (closest 0.31 m, props at 0.40 m) | 4 | Rangefinder (wall guard) | Stopped at `SH_WALL_MIN` 0.70 m: 0.67 to 0.70 m on 8 of 8, none touched. This version with v24 (2026-12-25, 8 seeds): 0.92 m at closest, moved 0.11 m at most. Drift along the wall, or away from it, is not caught | 2 | G (`field_drift`, 8 seeds) |
| F8 | Random jumps, noise, slow bias drift | A working but imperfect VIO | A looser hold | 2 | Trained on | Gate 2 on barometer height (`EKF2_HGT_REF` 0, flown 2026-11-09, scored like for like since 2026-11-10: the height offset EKF2 has on the ground taken out, a fixed hold point for both): v22 mean p95 0.198 / 0.195 / 0.195 m at calm / 4 / 8 m/s against tuned PX4's 0.327 / 0.325 / 0.329 m, 39 to 41 % below, 8 seeds, 0 crashes; v24 with the forward rangefinder (the release since 1.13, flown 2026-11-09) mean p95 0.18 m, 44 to 45 % below tuned PX4 and 5 to 12 % below v22 (`docs/wall-range.md`). Scored against the setpoint as logged the same flights read 0.29 to 0.33 m against 0.49 to 0.53 m (34 to 46 %, version 1.9); the 43 to 45 % and 54 to 55 % quoted up to version 1.8 were flown with `EKF2_HGT_REF` 1 and on vision height | 1 | M, G (`docs/baseline.md`) |
| F9 | Hold point taken from a jumped estimate at engage | Engage right after an EKF reset | Hold point on the wall face, contact | 4 | Wall guard; `SH_RST_HOLD` (off by default) | The guard moves the point back to `SH_WALL_MIN` | 2 | U, G (`docs/baseline.md`, wall guard on seed 3) |
| F10 | Latency above the trained range | Wrong `EKF2_EV_DELAY`, slow VIO | Oscillation, crash (an early policy crashed 68 % of runs at 150 to 250 ms in the mock) | 4 | Tilt or hold-error trip, late | Handback | 3: keep inside the envelope | M (`docs/gate1.md` stress) |
| F11 | EKF2 flags the estimate invalid, or a NaN | Estimator fault | Policy flies on garbage | 4 | Invalid-estimate trip, same step | Handback | 1 | U |
| F36 | VIO degrades but keeps running: noisier, walks off, loses tracking in bursts | Rotor-blown dust, fog, steam, a dark underside | Both the policy and stock PX4 follow the walk: tuned PX4 touched the wall on 3 of 6 flights (seed 1, every wind), and on 2 of 8 seeds at 4 m/s (closest 0.37 m) | 4 | Nothing: 5 cm of noise and 0.5 s losses are inside the trained range and under every trip; the rangefinder (wall guard) catches the walk toward the wall only | v24 with the rangefinder, 8 seeds at 4 m/s (2026-11-27): held through 20 s of it, 0 of 8 touched, closest 0.77 m (median 0.85), height within 0.65 m, no trip; it moved with the walk up to 1.09 m (median 0.72). Again on 8 seeds with the point given back (2026-12-24): 0 of 8 touched, closest 0.74 m (median 0.87), up to 1.23 m of movement (median 0.68), no trip. Again with this version (2026-12-25, 8 seeds): 0 of 8 touched, closest 0.67 m, up to 0.64 m of movement, no trip. v22 with the rangefinder on the same 8 seeds touched on 1 (seed 8, 0.36 m): the guard moved the hold point 0.55 m back and v22 did not close the gap (the first 6 flights with v22: 0 touched, closest 0.85 m). 0 of 8 rules out only rates above about 1 in 3 | **2 with v24 and the rangefinder, 3 for a v22 build with the rangefinder, 4 without it** | G (`field_degrade`, barometer height, 3 winds x 2 seeds with v22, then 8 seeds at 4 m/s with v22, v24 and tuned PX4; `docs/fault-rates.md`) |
| F46 | VIO runs away: position and velocity drift off together, on time, small noise, no tracking loss reported | Heavy dust (Basalt ran away in the dust renders, PR #152) | Every controller follows it, and EKF2 tilts its attitude to agree, so even modes that fly no position slide: v22 and tuned PX4 moved 77 to 78 m along the wall in 25 s at 0.5 m/s^2; at 0.2 and 0.4 m/s^2 tuned PX4 slid 29 and 61 m and touched the wall on 4 of 16 | 4 | Two VIO runaway checks, one trip: `SH_WD_VIO_DV` (0.8 m/s over 3 s, against EKF2's acceleration) for a fast one, and since 1.21 `SH_WD_SLOW_DV` (0.8 m/s over 6 s, against the raw gyro and accelerometer) for a slow one that hides in EKF2's tilt; `SH_WD_EV_CUT` takes the VIO out of EKF2 | Caught 2.5 s in at 0.5 m/s^2 and 3 to 6.4 s in at 0.4 down to 0.15 m/s^2, in the median, on 40 of 40 flights in dust; EKF2 stops fusing the VIO; Structure Hover holds the wall distance on the rangefinder and brakes along the wall on the raw gyro and accelerometer: 3 to 5 m of slide in the median 25 s after the start, 8.6 m at most, 0 touched, closest 0.58 m (2026-12-31, `docs/slow-drift.md`; the module of 1.20: 31 to 57 m, nothing caught at 0.2 m/s^2). The brake fades after about 8 s, and the drone then creeps on at 0.1 to 0.4 m/s. **Not covered**: the slow check is silent for 19 s after the engage's first camera fix, a camera restart, a gap of more than 2 s or a heading reset of EKF2 (the fast one is not); below 0.15 m/s^2 nothing was flown, and a camera that walks off without gaining speed looks like the drone moving (F7). Five recorded Basalt runaways replayed from the engage (2026-12-26, `docs/vio-render.md`) are all caught, 0.5 to 1.3 s in, 0 touched in two rounds, closest 0.80 m. All five had already run off on the floor, where the pre-arm check (F47) refuses to arm. *A false alarm* gives the same hand-over on a good camera: none of the slow check's; the fast one raised one on 4 of 8 flights in dust half as heavy again as section 2 allows (F55 for dust as such) | **3**: it does not hold a place along the wall, the pilot has to take over; 4 with `SH_WD_EV_CUT` or both checks at 0 | U (`test_watchdog`, `test_clean_inertial`, `test_range_hover`), M (`eval/vio_runaway.py`: 0 false trips in 85 h for the slow check, 31 h for the fast one), G (`field_runaway`, `field_runaway_0p15` to `_0p4`, 8 seeds each) |
| F47 | VIO runs away while the drone is still on the ground, before arming | A VIO started in drifting dust (Basalt ran off at up to 2.8 m/s on the floor in the renders, `docs/vio-render.md`), or one not yet initialised | EKF2 fuses it and PX4 arms on it. Tuned PX4 took off and flew 80 / 83 m along the wall at 5 to 8.5 m/s, within 0.10 / 0.07 m of it | 4 | Pre-arm VIO check, `SH_WD_GND_V` (0.3 m/s at rest for 2 s): arming refused in every mode | Refused until the VIO had been steady for 10 s, then a normal take-off and hover (moved 0.1 m, 0.92 m or more from the wall). A VIO drifting under 0.3 m/s, or one that starts to run in the last 2 s before arming, is not blocked (F46 then applies in the air); nothing is checked while the vehicle is not at rest | **1**: a wait on the ground; 4 with `SH_WD_GND_V` 0 | U (`test_watchdog`), S (`sitl_test.py --prearm`), G (`field_runaway_prearm`, 2 seeds, with and without the check) |
| F12 | Heading at engage is wrong | Magnetometer near steel | Wall direction wrong: guard and hold axes off | 3 | Only the rangefinder's 35 deg limit | The guard stops using ranges beyond 35 deg; the hold keeps the wrong axes | 3: fuse VIO yaw | none |
| F38 | GPS on: RTK fix drops to float, solution 0.8 m off | Fix lost under a structure | EKF2 walks 0.3 m toward the float solution; tuned PX4 went to 0.66 m from the wall | 3 | Rangefinder (wall guard) | Hold point held at `SH_WALL_MIN` 0.70 m (closest 0.72 m), no trip. This version on 8 seeds (v24, 2026-12-25): 0.91 m at closest, moved 0.11 m at most | 2 | G (`field_rtk_float`) |
| F39 | GPS on: receiver quiet for 10 s, comes back 1 m off (hand-over) | Receiver lost under the structure | EKF2 re-aligns the vision stream to the returning GPS over about 15 s: the estimate walks 0.3 m; tuned PX4 went to 0.69 m | 3 | Rangefinder (wall guard) | Held at 0.70 m (closest 0.73 m), no trip. This version with v24 (2026-12-25, 8 seeds): 0.92 m at closest, moved 0.17 m at most. The walk is not an EKF reset, so nothing else sees it | 2 | G (`field_gps_loss`) |
| F40 | GPS on: a 4 m glitch for half a second | Receiver glitch | None: EKF2's innovation gate rejects it | 1 | EKF2 | Nothing (moved 0.05 m, as tuned PX4) | 1 | G (`field_gps_glitch`) |

### Rangefinder

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F13 | No range, or broken readings (0, below minimum, beyond maximum, flagged invalid) | Sensor fault, bad surface | A false push or a missing guard | 3 | Each reading is checked: under 0.2 s old, inside the sensor's range, not flagged, angle under 35 deg, and within 0.25 m of the last accepted reading unless the next one agrees (spike gate) | The guard does nothing on a bad reading; `SH_WALL_REQ` 1 refuses to engage without a usable range | 2 | U, S (`--range-faults`) |
| F14 | Range lost while Structure Hover holds on it alone | Sensor fault during `SH_HB_RANGE` | Uncontrolled drift | 4 | No usable range for 0.5 s | `range_lost` trip, then Altitude mode (Position mode if the estimate is back), Hold, Land | 3 | U |
| F37 | Short returns off dust, fog or spray in front of the sensor | Same air as F36 | The guard reads a close wall and moves the hold point back; a long cloud keeps pushing the drone away from the structure (it did, 0.6 to 0.95 m in 20 s, before the gate), and a step back measured on dust is not given back once the air clears (F56's same-surface rule; 0.46 m on one of 8 flights, 2026-12-24) | 3 | Spike gate on the guard (0.25 m, since 2026-11-02): a reading that far from the last accepted one waits for the next to agree (the range hover has a rule of its own, F63). The guard moves the hold point only once three in a row agree (since 2026-12-26) | A lone short return moves nothing. Re-flown: the two seeds whose VIO did not walk toward the wall saw 0.00 to 0.02 m of shift (0.5 to 0.6 m before); the seed whose VIO did walk the drone toward the wall was backed off 0.6 m, which is the guard's job (F7). 0 of 6 touched, closest 0.82 m. Returns that get through the gate tick after tick stop at the cap | 2: three short returns in a row that agree within 0.25 m still pass, up to 3 m of retreat in all. With two, on camera errors recorded in dust, the hold point walked 0.1 to 0.6 m out, and as a lost camera came back two short returns threw it 0.48 m back and PX4 swung the drone into a light touch (2 of 16 flights). With three (2026-12-26, `docs/vio-render.md`): 0 of 16 touched on the same test, closest 0.45 m; in the dust cloud and in the dark 0 of 32 touched, closest 0.68 m, and the hold point walked half as far or less. The policy's range input took the wall for a new surface farther away after a return only a little short, and the drone sat up to 0.8 m further out than asked; corrected on 2026-12-26 (F54's surface memory), 0.16 m off in the dust cloud and 0.24 m in the dark, a step of up to 0.6 m left on 2 of 16 flights. With both corrections 0 of 24 touched in dust, closest 0.48 m after a lost camera and 0.60 m otherwise (a camera estimate 4.5 m wrong since the floor, which the pre-arm check blocks) | U (gate, cap), G (`field_degrade`, with and without the gate) |
| F15 | Range sees something other than the wall | Thin pole, mesh, glass, a person | Guard holds off the wrong thing, or not at all | 3 | Nothing for the guard. The policy's own range input: F54 | The guard follows what the range says | 3: keep inside the envelope | none |
| F54 | Range reads too far, reading after reading (policies that read the rangefinder, v24) | Glass, a mirror-like or wet face, water: the beam goes through or bounces away and reads what is behind, 0.5 to 3 m too far | The policy takes the wall to have moved away and flies at it: v24 struck the wall in 58.7 % of 768 simulated holds with such a sensor; v22, which does not read the range, in none. With only the long-step check of 1.12, a beam through the glass at the engage, or the face showing after a range dropout, backed the drone off by the extra distance | 4 | Surface memory on the policy's range input (`RangeReference`, since 1.15): a step past the 0.25 m gate within 0.25 s of the last reading, or after a dropout without the estimate moving by as much, is a change of surface, kept as an offset; a step back onto the remembered surface switches back exactly. Before 1.15: the long-step check of 1.12 | Holds on the estimate and on the face's distance as without glass. Mock, 3,072 glass holds (reference latched at the engage as the module does): 0 touched the wall, 1 backed away more than 3 m (a reference latched while still tilted from the start), p95 within 3 to 6 % of the hold without glass and tighter than v22; with the 1.12 check alone 0.75 to 0.90 m and 0.5 to 3.0 % backing away. Gazebo, beam through the glass 70 to 95 % of the time from take-off, 8 seeds at 4 m/s: 0 of 8 tripped, mean p95 0.18 m (v24's benchmark without glass 0.18 m); with the 1.12 check alone 4 of 8 backed off to the 2 m hold-error trip, none touched. With the beam through 20 to 80 % of the time: 0 of 8 tripped, 0.18 m; with the 1.12 check alone 3 of 8 tripped. Without glass, same build: 0.178 m | 2 during a hold and at the engage. A move during a range dropout that the estimate did not see is taken for a change of surface, so the input does not correct it (the policy then holds on the estimate as v22 does). The wall guard still guards nothing (F15) | U (`test_wall_guard.cpp`), M (`eval/configs/glass_water.yaml`), G (`glass_behind_at_engage`, `glass_at_engage`; `docs/wall-range.md` "Glass and water: the surface memory") |
| F55 | Range reads too far while Structure Hover holds on it alone (`SH_HB_RANGE` 1, position estimate gone) | Glass, a mirror-like or wet face, water, as F54 | The range hover took the long reading for the wall moving away and closed the gap: in a point-mass test of the module's range hover with the beam through the glass half of every second it went through the wall (closest -0.95 m). Found and fixed in 1.15; nothing had flown it | 4 | The range hover follows the distance with the IMU between readings (`WallTrack`, since 1.19; its own surface memory before). A reading more than 0.3 m from where the wall should be is not the wall. Four that agree are another surface, which never moves the distance held, and the wall seen again takes over at once | Holds the face's distance: 1.00 m in the same test, whether the glass shows during the hover or the beam is through it when the hover starts | 2 | U (`test_range_hover.cpp` `flyGlass`); no Gazebo flight of a range hover on glass |
| F56 | The wall guard gives the hold point back when there is no room | The range reads too far while the point returns (glass showing, a hole in the face), or the estimate jumps again | The hold point, and the drone, move toward the wall on their own | 4 | Room must show for 5 s without a break for the drone and the point, on the surface the step back was measured on (a change of surface stops it), with a fresh fix; 0.1 m/s; never past where the point was first, which is where it would be without the guard; a wall that comes closer is answered at once | v24, 8 ten-minute holds with jumps of the estimate: the point was given back on every one, 0 contacts, closest 0.90 m, the same as with the pure ratchet. All nine field faults on 8 seeds each: 0 of 72 touched, closest 0.74 m (degrade) | 2 | U (`test_wall_guard.cpp`), G (`docs/long-holds.md` "The guard gives the point back") |
| F57 | The wall guard moves the hold point back and the policy keeps the extra distance | A pass line that leans into the wall (it is drawn square to the heading, so a heading 10 degrees off leans it by 0.9 m over 5 m), or any other step back | Up to 1.17 the range input's reference moved back with the guard, so the drone ended every slanted row that much too far out: distance to the wall p95 0.56 m over a whole job against tuned PX4's 0.38 m. Never closer, always further | 2 | The reference is the distance of the engage and nothing moves it; what the guard adds is a floor the input may not go under | Whole job again, 8 seeds: error in the distance to the wall p95 0.17 m, 0 touches, closest 0.56 m | 1 | U (`test_wall_guard.cpp`), M, G (`docs/whole-job.md`, 8 seeds) |
| F58 | The face is not even: the beam meets one new surface after another | Racking, pipes, scaffolding, broken masonry | Each new surface leaves a small error in the range input's reference; along racking v24 strayed 1 to 2 m and came within 0.23 m of the boxes on 2 of 8 flights | 4 | A beam that slides along the side of something is told from motion by EKF2's speed; the third new surface within 10 s drops the input until the next engage, and the pilot is told | The policy flies on the position estimate, as a build without a rangefinder does; the wall guard goes on. Re-flown, 24 flights along and beside a rack: none within 0.40 m, closest 0.76 m on a pass and 0.59 m on a hold, the distance to the front 0.45 to 0.47 m off at p95. An uneven face stays outside the envelope (section 2) | 3 | U (`test_wall_guard.cpp`), M (mock racking), G (`docs/racking.md`, two runs of 8 seeds) |
| F59 | The range hover starts on a bad reading | A short return off dust in the very cycle the watchdog hands back | Up to 1.17 one bad reading at the start counted as a lost rangefinder: Altitude mode, and the wind took the drone to 0.24 m from the wall (1 of 8 flights in dust with the camera link lost) | 4 | Since 1.19 the wall is followed from the engage on, so one bad reading at the start changes nothing. Where no wall was followed yet it waits up to 0.5 s for one, level against the wind and braking | In the same test, 0 of 8 flights went to Altitude mode and 0 touched, closest 0.44 m (1.18) and 0 of 8, closest 0.55 m, (1.19) | 2 | U (`test_range_hover.cpp`), G (`docs/combined-faults.md`, 8 seeds) |
| F60 | The camera comes back in dust while the range hover flies, and is believed too early | A few seconds without the camera, then a noisy one: EKF2's position is good again before its speed is | PX4's position loop swung the drone a metre either way on a speed half the true one, while the range hover itself shook at 0.3 to 0.8 m/s on the dust's noise: 2 of 8 flights came to 0.29 and 0.36 m | 4 | The range hover takes the wall's speed from the rangefinder and the IMU together, and gives the drone back to the position estimate only after EKF2's speed toward the wall has agreed with it within 0.3 m/s for 2 s | In the same test 0 of 8 touched. The closest was 0.44 m, within a second of a hand-back that came with the drone 0.65 m from the wall and already moving at it on the wrong speed (F61); the hover then backed off to its 0.70 m | 2 | U (`test_range_hover.cpp`), G (`docs/combined-faults.md`, 8 seeds) |
| F61 | The camera goes silent while the speed estimate is already wrong | Dust, then the camera or its link dies in it | EKF2 flies on the IMU alone and calls its position good for about 4.5 s; the policy holds the wrong speed at zero and drifts, 0.8 m to contact on 1 of 8 flights | 4 | No fix for 1 s and the wall measured more than 0.1 m inside `SH_WALL_MIN` on three readings in a row: trip `blind_close` | Structure Hover holds the wall distance on the rangefinder at once, not after 4.5 s. Without a rangefinder, or with `SH_HB_RANGE` 0, nothing changes: F4. Of 16 flights with it, 0 touched, closest 0.44 m (16 more on 2026-12-26: 2 light touches once the camera was back, F37, corrected; 0 of 16 after that); on none of them did the drone come that far inside while the policy still flew, so the trip itself is shown on the log of the flight that hit (it steps in 2.7 s after the silence) and in the unit test | 2 | U (`test_watchdog.cpp`), G (`docs/combined-faults.md`, 8 seeds) |
| F62 | The hand-over falls in a gap of the rangefinder | Dust swallows the readings for 0.2 to 0.3 s just as the watchdog trips | Until 2026-12-26 the module then saw no wall. With the position gone it handed the drone to Altitude mode, and the wind took it 14 and 22 m along the wall and round its end (2 of 8 flights with dust and the camera link lost) | 4 | A good reading in the last 0.5 s counts as a wall (`WallSeen`) | Structure Hover takes over; with a 0.3 s gap forced at the trip in PX4 SIH it does, and on 16 flights of the same test every trip went there (no gap fell on one; 2 touched later, for F37's reason, corrected since). If the rangefinder is really dead it hands on after 0.5 s (F13) | 2 | U (`test_handback.cpp`), S (`sitl_test.py --range-gap-s`), G (`docs/combined-faults.md`) |
| F63 | The range hover starts in a burst of short returns | Dust, fog or spray: several short returns within half a second, at the moment the watchdog hands back | The module up to 1.18 took a short return, or two that agreed, for the wall, then the true readings for a wall moving away, and flew after it: 4 flights of 2026-12-31 touched, all the same dust, one of them with every setting at its default; on paper 1 alarm in 840 in the scripted dust and 1 in 55 in dust half as heavy again came within 0.40 m | 4 | `WallTrack`: the distance and its speed come from the readings and the IMU since before the alarm; a reading more than 0.3 m from that is dust until four agree; no reading moves the distance by more than 10 cm | 0 of 48 flights touched with alarms in dust, in or near a burst, closest 0.59 m; on the dust of the flights that hit, 0.83 to 0.92 m (the module of 1.18: 0.22 to 0.27 m). On paper 0 of 200,000 alarms in the scripted dust came within 0.40 m, 1 in 4,651 in the heavier dust | 2 | U (`test_range_hover.cpp` `flyBurst`), G (`docs/range-hover-dust.md`, 80 flights of this version) |
| F64 | Power lost in flight while the VIO is out of EKF2 | Battery out or a hard crash after a runaway or a frozen fix, before the disarm that puts `EKF2_EV_CTRL` back | The next flight starts with the cut value saved: 0 (no VIO at all) or 1 (its horizontal position only) | 2 | At 0 PX4's own preflight check fails for want of a position. At 1 nothing says so | At 1 the hold flies on the VIO's position without its velocity, a set-up never flown here | 3: after a power cut in flight, check `EKF2_EV_CTRL` in the pre-flight parameter list | No test |

### Obstacle sensors (keep-out)

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F41 | An obstacle beside or behind the hold point, inside the keep-out | Engaged next to a pole, pipe or side wall; the estimate drifts toward it | Contact with something other than the wall | 4 | Keep-out on the collision-prevention sensors (`SH_KO_DIST`, or `CP_DIST` by default) | Moves the hold point straight away until it is the keep-out from the obstacle; warning. Without obstacle sensors nothing catches it | **2 with obstacle sensors, 4 without** | U, S (`--keep-out`: pole at 0.5 m, keep-out 1 m) |
| F42 | Obstacles on two sides closer together than twice the keep-out | Narrow gap, corridor | Contact on either side | 4 | Keep-out has no room | Holds between them; critical message | 3: pilot flies out | U |
| F43 | An obstacle keeps coming (a person walking up) | Moving obstacle | The hold point is pushed away without limit, possibly toward something no sensor sees | 3 | Retreat cap (`SH_SHIFT_MAX`, 3 m per hold, since 2026-11-03): the hold point stops there and the pilot is told (critical); the hold-error trip moves with the point | Steps away up to 3 m, then holds; the obstacle can still reach it | 2: no people within 5 m (envelope), and the pilot takes over at the message | U (cap) |
| F44 | False obstacle points | Dust, spray, the drone's own props or legs in the lidar's view | A false push away from nothing | 2 | Bins at or below the sensor's minimum or at its maximum are ignored; scans over 0.5 s old are ignored | Moves away from the false point only | 2 | U |
| F45 | Keep-out set but no obstacle data | Sensor unplugged, wrong MAVLink routing | No keep-out | 3 | Warning at engage | Holds as without the keep-out | As F36 without sensors | U |

### Surface pass (`SH_PASS_LEN`, off by default)

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F48 | Something on the line of the pass | A pipe, bracket, cable, scaffold or person the pilot did not see | The drone flies into it at up to 1 m/s | 4 | Keep-out look-ahead on the collision-prevention sensors: an obstacle within the keep-out of where the hold point would come to rest | The pass brakes to a stop and stays there; warning. SIH, pole on the line at 3.5 m, keep-out 1 m, 0.5 m/s: stopped after 2.4 m, the drone came no closer than 0.92 m. Without obstacle sensors nothing catches it | **2 with obstacle sensors, 4 without**: the line must be clear and in the pilot's sight | U, S (`--pass-len 5 --keep-out --pass-pole-m 3.5`) |
| F49 | The face steps toward the drone along the pass | A buttress, a thicker pier section, a face not parallel to the pass | Closer than the standoff, contact | 4 | Wall guard on the forward rangefinder, on the moving point | The hold point is moved back to `SH_WALL_MIN` and the pass goes on at the new standoff; warning. SIH, a 0.5 m step half way along a pass 1 m off the wall: settled 0.79 m from the stepped face, closest 0.57 m as the step came into the beam. A step the beam does not see before the rotors reach it (a ledge beside the nose) is not caught | 3: flat faces only (envelope) | S (`--pass-len -5 --wall --pass-wall-step-m 0.5`) |
| F50 | The face falls away, or the pass is not parallel to it | Engaged with the nose not square to the wall (the pass runs at right angles to the heading at engage); a curved face | The standoff grows along the pass: 0.09 m per metre for each 5 deg | 2 | Nothing: the guard only stops the point coming closer | Flies the line it was given; the camera ends further from the surface | 2: square up before engaging | none |
| F51 | Position fix lost or stale during a pass | VIO dropout while the point moves | The drone flies along the wall on dead reckoning; on a long dropout the point runs on ahead of a drone that cannot see it, and on the fix's return the drone chases it | 3 | The fix's age: the pass waits once it is 2 s old (from `SH_FB_T`, 0.5 s, when the brake-and-hover fallback is on) | Under 2 s the pass goes on, on EKF2's dead reckoning (at most 1 m at 0.5 m/s, 2 m at 1 m/s). Then the hold point brakes at 0.5 m/s^2, waits, and goes on when the fix is fresh; the stale-estimate trip and the handback are as in a plain hold (F3, F4) | 2 | U (`test_pass_path`: `passWaits`, held back mid pass, never past its length), G (two 1.5 s dropouts in the cruise, `docs/surface-passes.md`) |
| F52 | A pass down the wall reaches the ground | `SH_PASS_LEN` longer than the height | Descends into the ground | 3 | PX4's distance to the ground under 1 m, when PX4 has one (a downward rangefinder) | The pass stops; warning. Without a valid ground distance nothing stops it but the pilot | 3: keep a pass down shorter than the height above ground, less 1 m | none |
| F53 | `SH_PASS_LEN` left set from an earlier flight | Operator error | Every engage flies off along the wall after `SH_PASS_T0` (3 s) | 3 | The pass line in the ground station at the start of each pass; the parameter is clamped to 10 m | Flies the pass | 3: check `SH_PASS_LEN` in the pre-flight parameter list; 0 for a plain hold | S (the line is checked in every pass run) |

### Controller and module

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F16 | Policy commands a large tilt or oscillates | Outside its training: airframe, wind, latency | Crash | 4 | Tilt trip (`SH_WD_TILT` 45 deg), hold-error trip (2 m) | Handback | 2 | U, S (an early policy on the SIH quad tripped `tilt` in 1.5 s, LOG.md 2026-10-22) |
| F17 | Non-finite policy output | Numerical fault | Motors commanded with NaN | 4 | Last-step check | Rate 0, hover thrust, critical message | 1 | U |
| F18 | Out-of-range or NaN parameter | Operator error | A negative gain flies | 4 | `ParamLimits.hpp` clamps every `SH_` value | Clamped or default, with a warning | 1 | U (`test_params.cpp`) |
| F19 | Engage on the ground | Pilot error | Takes off toward a hold point on the ground | 3 | Land detector | Refused (`landed`), idle thrust, not latched | 1 | S (every run) |
| F20 | Engage while moving | Re-engage in a gust | Overshoot | 2 | Policy | Stops and holds without a trip | 1 | S (`--moving-engage`) |
| F21 | Disarm or kill switch while engaged | Pilot action | Controller keeps running on the ground | 3 | Arming state | Stops, clears the latch | 1 | U, S |
| F22 | PX4 refuses a handback mode | No RC for Position, no position for Hold | Stuck in the mode | 4 | Mode not taken after a short wait | Next mode in the order; Land asked for again until it takes | 1 | U (`test_handback.cpp`) |
| F23 | Trip during Structure Land | Estimate fault in the landing | Hovers in Position mode near the ground | 2 | Watchdog | Stock Land first (decided 2026-10-28) | 1 | U, G |
| F24 | Control step overruns | Slow flight controller | Late commands | 3 | Loop time in `structure_hold_status`; worst step in `structure_hold status` | Nothing automatic | 2 | Bench test (`docs/bench-test.md`) |
| F25 | Firmware policy differs from the released one | Build error | Untested behaviour | 4 | `test_policy_header.py` and the `test_policy.cpp` test vectors in CI | CI fails the build | 1 | CI |

### Outside the module

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | What the drone does | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F26 | Low battery, RC loss, geofence | PX4 failsafes | — | — | PX4 commander | PX4's failsafe overrides the external mode; the module stops when PX4 leaves it. **PX4's Return climbs first:** with home more than about 2 m away it flew into the deck or slab overhead in 24 of 24 flights, with Structure Hold and with tuned PX4 alike. Set `NAV_RCL_ACT` 3 and the low-battery action to land in place under or beside a structure (8 of 8 landed clean) | As stock PX4: 4 under a structure on PX4's Return, 2 landing in place | G (`run_failsafe.py`, `docs/failsafes-near-a-wall.md`) |
| F27 | GPS on: the GPS solution steps 1.5 m and stays (inside EKF2's gate) | Multipath under a deck, base-station change | EKF2 follows it fully and the controller walks into the wall: tuned PX4 touched the wall on 8 of 8 seeds and 4 of them ended on the ground; Structure Hold without a rangefinder touched it too (`position_error` trip at the wall) | 4 | Rangefinder (wall guard) | Held at 0.68 to 0.70 m on 8 of 8 seeds, no trip. This version with v24 (2026-12-25, 8 seeds): 0.91 m at closest and 0.15 m of movement at most, since the range input now keeps the wall distance of the engage. A step along the wall is not caught (nothing measures that axis) | **2 with the rangefinder, 4 without** | G (`field_gps_jump`, 3 seeds with and without the rangefinder, then 8 with it, then 8 with v24) |
| F28 | Air pushed back off the wall (near-wall flow) | Prop wash on the face | Pulled toward the wall | 3 | Hold-error trip, wall guard | The model exists but is off by default; v24 was tested against it in the mock | 3 | M (`docs/near-wall-flow.md`) |

### Fitting the simulator to a new drone (offline)

These faults happen on the ground, not in flight. The danger is a simulator that does not
match the drone, and a policy trained on it being released for that drone.

| # | Failure | Cause | Effect if not caught | Sev | How it is caught | Residual | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- |
| F29 | Wrong drag coefficient from the wind fit | Wrong mass entered: drag scales with it | Policy trained on the wrong wind response | 3 | Release rule: beat the released policy on `gazebo_check`, then a Gazebo re-fly; partner bench and tethered steps before any scored flight | 2 | `eval/fit_wind.py`, `docs/wind-fit.md` |
| F30 | Wind heading and crossflow turned | Heading error in the logged attitude (compass near steel) | As F29 | 3 | As F29 | 2 | As F29 |
| F31 | Turbulence strength and time constant off by 10 to 30 % | A 60 s hold shows only part of the gust spectrum | Training wind too mild or too harsh | 2 | Fit several holds; as F29 | 2 | As F29 |
| F32 | Max thrust wrong | Thrust curve fitted over the narrow band an autotune flies, then extrapolated | Policy expects power the drone lacks in strong gusts | 3 | As F29; tilt and hold-error trips in flight | 2 | `eval/fit_airframe.py`, `docs/airframe-fit.md` |
| F33 | Axis cross-coupling missing | Measured but not modelled in the env (the x500 shows about 10 % yaw into roll) | Hold looser than the mock predicts | 2 | As F29 | 2 | As F32 |
| F34 | Wrong rate gains in the env | A parameter file that is not the one flown | Policy tuned to a different rate loop | 3 | As F29 | 2 | As F32 |
| F35 | Log without the needed topics | `SDLOG_PROFILE` not 147 | No fit | 1 | The fit tool refuses the log | 1 | As F32 |

## 6. What a reviewer should set or decide

| Setting | Default | Recommendation | Why |
| --- | --- | --- | --- |
| `EKF2_HGT_REF` | PX4's | 0 (barometer) or 2 (downward rangefinder); PX4's default 1 is GPS | F5 |
| `SH_WALL_MIN` | 0.7 m | Prop reach plus at least 0.3 m | F7, F9 |
| `SH_WALL_REQ` | 0 | 1; required with GPS on | F13, F27 |
| `SH_HB_RANGE` | 1 | Keep 1 if the rangefinder is reliable on your structure | F4 is 2 with it, 4 without |
| `SH_WD_FRZ_T` | 1 s | Keep 1 s | F6 |
| `SH_WD_VIO_DV` | 0.8 m/s | Keep 0.8 m/s; replay a few of your own healthy logs first (`python -m eval.vio_runaway replay <ulog>`) and keep it at least twice their largest value | F46 |
| `SH_WD_SLOW_DV` | 0.8 m/s | Keep 0.8 m/s | F46: a runaway too slow for `SH_WD_VIO_DV`, which EKF2 explains away with its tilt |
| `SH_WD_EV_CUT` | 1 | Keep 1 | F6 and F46: without it EKF2 keeps fusing the VIO. The drone follows a runaway through its attitude, whatever mode flies; on a frozen picture the height walks and Position mode crashes. After a power cut in flight check that `EKF2_EV_CTRL` is back at your value (F64) |
| `SH_WD_GND_V` | 0.3 m/s | Keep 0.3 m/s; it blocks arming in every mode, so check on the ground that your VIO's speed at rest stays well under it (a healthy one reports a few cm/s) | F47 |
| `SH_WD_EST_TO` | 5 s | Keep | F4 |
| `SH_WD_POS_ERR` | 2 m | 1 m for first flights | Earlier trips while building trust |
| `SH_WD_TILT` | 45 deg | 30 deg for first flights | Earlier trips while building trust |
| `SH_KO_DIST` | -1 | Keep -1 and set PX4's `CP_DIST` if the drone has collision-prevention sensors | F41 |
| `SH_SHIFT_MAX` | 3.0 m | Keep 3 m; never below the biggest estimate jump the drone can meet (1.5 m with GPS on) | F37, F43 |
| `SH_WALL_BACK` | 0.1 m/s | Keep 0.1 m/s. 0 keeps the hold point back for the rest of the hold after every step (the behaviour up to 1.16) | F56 |
| `SH_PASS_LEN` | 0 m | 0 unless the flight is a planned pass on a clear, flat face in the pilot's sight; set it back to 0 afterwards | F48 to F53 |
| `SH_PASS_SPD` | 0.5 m/s | Keep 0.5 m/s, the speed tested | F48 |
| `SH_RST_HOLD` | 0 s | Operator choice | F9 (stock PX4 has the same settling problem) |
| `SH_BENCH` | 0 | Always 0 in flight | Bench test only (`docs/bench-test.md`) |

`SH_HB_RANGE` and `SH_WD_FRZ_T` are on by default since 2026-11-02 (`docs/decisions.md`);
setting either to 0 goes back to the earlier behaviour in F4 and F6. The defaults in this
table are checked against the module by `sim2real/px4/tests/test_safety_manual.py`.

## 7. Open items

- **No real flight.** Gate 3 is on a partner's drone (`docs/partner-pack.md`). Every
  residual above is a simulation number.
- F1, F2, F4, F6 and F7 are flown on 8 seeds at one wind (4 m/s, F4 also at 0 and 8 m/s); a silence of
  more than 8 s has not been flown.
- The range hover (F4, F59, F60, F63, `docs/combined-faults.md`, `docs/range-hover-dust.md`) has been
  flown for at most 35 s at a time, in clear air and in scripted dust, on a flat wall. Along the wall
  it brakes on the IMU alone, which drifts: in that time it slid under 1 m after a lost link in clear
  air, up to 29 m after a picture that froze in dust and, since 1.21, up to 9 m in 25 s after a
  runaway (up to 135 m before). It buys time to take over, it does not hold a place. Its height is the barometer's: after a frozen picture in dust it
  swung by up to 0.78 m and took 15 s to come back (F6).
- **Taking over near the wall without a position (F6, F46).** Position mode drops to Altitude mode, which
  does not hold a place: in 4 m/s of wind toward the wall, from 1 m, the drone was in the wall 8 to 10 s
  after the switch on 13 of 24 flights with nobody on the sticks. Stay in Structure Hover until you are on the
  sticks, then back off at once.
- The check for a slow runaway (F46) trusts the raw gyro and accelerometer. It takes a steady error
  of theirs out by itself (0.05 deg/s, one sigma, in the fast simulator; Gazebo's own sensors have less);
  an error that swings by more than about 0.1 deg/s within half a minute, from heat or shake, could
  raise a false alarm. With a 2 cm piece gone from a propeller it read 0.52 of its 0.8 m/s. Look at
  `vio_slow_dv` in the logs of the first flights on a new drone.
- **A wall guard at its cap has no way out (F7, F37).** When the camera has walked off by more than `SH_SHIFT_MAX`
  (3 m) the hold point stops moving back, the pilot is told, and only the range input still keeps the distance.
  On one recording of a real VIO that had run off on the floor (which the pre-arm check, F47, refuses) the
  drone swayed into the wall 24 to 42 s after that message on 5 of 7 flights, and on 4 of 6 with the module before 1.19.
  Take over at the message. A hand-over to Structure Hover by itself is not built.
- A frozen picture was flown on one wall and one wind, with GPS off and the compass as the heading. A picture
  that freezes while a stock mode flies is not touched by the module: that is stock PX4 on a frozen camera.
- When the camera goes silent, PX4's own failsafe can act in the same instant as the module's
  trip and take the vehicle down (Descend) before Structure Hover is reached: 1 of 8 flights in
  dust, 0.97 m from the wall. The operator's failsafe settings decide this
  (`docs/failsafes-near-a-wall.md`).
- Between the legs of a planned job the module is not in charge: stock PX4 flies the drone from
  one pass to the next with no wall guard (`docs/whole-job.md`).
- No test yet for F12 (wrong heading) or F15 (wrong surface). F54 (a rangefinder reading
  long on glass or a wet face) is unit tests, mock episodes and Gazebo flights with a
  scripted reading and assumed numbers (0.5 to 3 m too far, 20 to 80 % or 70 to 95 % of
  the time); no real sensor on real glass. F55 (the range hover on glass) is a unit test
  only. The envelope allows glass and water since 1.16 on those assumed numbers: a
  partner's first holds near glass should log the forward rangefinder at full rate so the
  numbers can be checked. Water below a downward rangefinder used as the height reference is not modelled.
- F36 and F37 (dust, fog, low light) are one `degrade` setting on 8 seeds, on a hold, in gusts
  and on a pass; a harsher degrade and a longer cloud are next.
- F46 (VIO runaway) is one setting on 8 seeds in Gazebo, and five recorded runaways of a real
  VIO (Basalt on rendered dust). After the trip the drone coasts
  along the wall with nothing on board to stop it; a slow runaway (under about 0.3 m/s^2)
  or a slow drift is not caught; `SH_WD_EV_CUT` writes `EKF2_EV_CTRL` in flight (restored on
  the VIO restart, disarm or module stop).
- F47 (VIO running on the ground) is one setting on two seeds in Gazebo and one SIH case,
  with a scripted VIO; the limit has not been checked against a real VIO's start-up, and
  the check blocks arming in every mode, so a false block keeps the drone on the ground.
- The surface pass (F48 to F53) is tested in unit tests and in PX4 SIH with a simulated
  rangefinder and lidar; its Gazebo flights have the forward rangefinder at most, no lidar,
  so they score the pass and the wall guard, not the keep-out. F50 and F52 have no test. A pass has not
  been flown faster than 0.5 m/s outside the mock, and v24 was not trained on a moving hold
  point; it flies passes in Gazebo with the rangefinder (`docs/surface-passes.md`), five field
  faults in the middle of one (`docs/combined-faults.md`) and whole jobs of five legs
  (`docs/whole-job.md`).
- The GPS faults (F27, F38 to F40) are one seed on one scenario except the jump; a jump
  along the wall is untested and uncaught.
- The keep-out (F41 to F45) is tested in unit tests and one SIH lidar case, not in Gazebo
  or with a real lidar's noise.
- The rest of the assurance pack in gap 4: an ASTM F3201 matrix, the argument for the
  learned part, a software bill of materials and a statement of origin.

## 8. Sign-off

Signing means: I have read this manual, the envelope and the failure table match what was
built and tested at the commit named at the top, and the open items in section 7 are known
and accepted for the stated use (simulation results and a partner's supervised test flights
under `docs/partner-pack.md`). It does not certify the mode for unsupervised or commercial
operation.

| Role | Name | Signature | Date |
| --- | --- | --- | --- |
| Prepared by | | | |
| Approved by (owner) | Zain | | |
| Partner reviewer (optional) | | | |

Any change to sections 2 to 6 after signing makes a new version (1.1, 1.2, ...) that is
signed again. Record each one below.

| Version | Date | Commit | What changed | Signed by |
| --- | --- | --- | --- | --- |
| 1.0 | 2026-11-02 | `868aeb4` | First signed version: checked against the module after `SH_HB_RANGE` and `SH_WD_FRZ_T` went on by default | |
| 1.1 | 2026-11-02 | `c308113` | Section 3 and 4: warnings before a watchdog trip, the engage and status lines, the live number array (`docs/pilot-status.md`) | |
| 1.2 | 2026-11-02 | `def668f` | Dust, fog and low light: visibility added to the envelope and the do-not-use list; F36 (degraded VIO) and F37 (short rangefinder returns) from the `field_degrade` flights | |
| 1.3 | 2026-11-02 | `abc8fe7` | Envelope widened to GPS on with the rangefinder required (decision row 2026-11-02); F27 flown (GPS jump, 3 seeds, with and without the rangefinder) and F38 to F40 added (RTK float, loss and hand-over, glitch); `SH_WALL_REQ` 1 required with GPS on. No module change | |
| 1.4 | 2026-11-02 | `b20dba6` | Sections 2 and 6: the barometer height reference is `EKF2_HGT_REF` 0, not 1 (PX4 v1.17 numbers 1 GPS; found by the log health check, `docs/log-health.md`); GPS added to the height sources not to use. No module change | |
| 1.5 | 2026-11-02 | `9e0324e` | Spike gate on the wall guard (F13, F37): short returns off dust no longer move the hold point; `field_degrade` re-flown | |
| 1.6 | 2026-11-02 | `cbb68ba` | The keep-out from PX4's collision-prevention data (`SH_KO_DIST`): envelope row, safety layer, three pilot messages, F41 to F45, section 6 row | |
| 1.7 | 2026-11-02 | this PR | Section 3, guarded modes: a back-off on the measured range when the vehicle itself is inside `SH_WALL_MIN`; the keep-out no longer moves the hold point by rounding at the wall floor (it used up its warning) | |
| 1.8 | 2026-11-03 | `c5003f2` | Retreat cap on the wall guard and the keep-out (`SH_SHIFT_MAX`, 3 m per hold, decision row 2026-11-03): sections 3, 4 (two critical messages) and 6, F37 and F43 | |
| 1.9 | 2026-11-09 | `023f699`, PR #168, and PR #159 for F8 | VIO runaway in heavy dust (decision row 2026-11-09): section 2 visibility row, section 3 watchdog and entry checks, section 4 three messages, section 6 `SH_WD_VIO_DV` and `SH_WD_EV_CUT`, F46, section 7. Added before any signature: the pre-arm VIO check (`SH_WD_GND_V`, proposed row 2026-11-09): section 3 row, section 4 two messages, section 6, F47. F8: the Gate 2 numbers re-flown on the envelope's height reference (`EKF2_HGT_REF` 0): v22 holds about 0.3 m, 34 to 46 % below tuned PX4, where versions up to 1.8 quoted 43 to 45 % from flights on `EKF2_HGT_REF` 1 (no module change) | |
| 1.10 | 2026-11-10 | this PR | Surface pass in the module (`SH_PASS_LEN`, `SH_PASS_DIR`, `SH_PASS_SPD`, `SH_PASS_T0`, off by default; Proposed decision row 2026-11-10): section 1, section 2 envelope row and do-not-use item, section 3 layer, section 4 three messages, F48 to F53, section 6 two rows, section 7 | |
| 1.11 | 2026-11-10 | this PR | F8: the Gate 2 numbers scored like for like (decision row 2026-11-10: the height offset on the ground out, a fixed hold point for both controllers): v22 about 0.20 m against tuned PX4's 0.33 m, 39 to 41 % below, where 1.9 and 1.10 quoted 0.3 m and 34 to 46 % from the same flights against the setpoint as logged. No flight, no module change | |
| 1.12 | 2026-11-26 | this PR | Long readings on glass, wet or mirror-like faces and water (Proposed decision row 2026-11-26): the policy's range input takes a step to a longer distance only when the position estimate moved by as much (`RangeReference`); section 2 do-not-use item rewritten and made stronger, F15, new F54, section 7. Found in the mock by the environmental-factors work before v24 flew anywhere | |
| 1.13 | 2026-11-26 | this PR | v24 released in the module in place of v22 (decision row 2026-11-10, held until the long-step check of 1.12 was in): the policy layer, the fallback row, F8 and F28 name it; v22 stays the policy for a drone without a forward rangefinder | |
| 1.14 | 2026-11-27 | this PR | The failure table brought up to the 8-seed Gazebo flights on barometer height (`docs/fault-rates.md` "The Gazebo half", 2026-11-10, v22 and tuned PX4) and the degrade flights with v24 (2026-11-27): F1 and F2 effect and residual on barometer height (no climb, no trip; the vision-height numbers kept as such), F4 and F7 (tuned PX4 touched on 2 and 4 of 8), F6 (tuned PX4 flew off on 2 of 8; Structure Hover slid up to 1.24 m along the wall after the trip), F27 (tuned PX4 8 of 8), **F36: v24 0 of 8 touched; v22 1 of 8, so its residual is 3 for a v22 build (was 2)** | |
| 1.15 | 2026-12-10 | this PR | Glass, wet or mirror-like faces and water (Proposed decision row 2026-12-10): the policy's range input and Structure Hover on the rangefinder remember what the beam hits (`RangeReference` surface memory); section 2 do-not-use item rewritten (it stands until the owner decides the row), F54 brought up to the mock and Gazebo flights, new F55 (the range hover closing on a long reading, found and fixed), section 7 | |
| 1.16 | 2026-12-12 | this PR | Zain's decision (card, 2026-12-12, row of that date): glass, wet or mirror-like faces and standing water move from the do-not-use list to a conditional envelope row (v24 build with the surface memory, GPS off, the rangefinder's guards accepted as lost there); water spray stays on the do-not-use list. No module change | |
| 1.17 | 2026-12-24 | `ece5ad0`, PR #194 | The wall guard gives the hold point back in Structure Hold once there is room again (`SH_WALL_BACK`, 0.1 m/s, on by default; Zain's decision on a card, row of 2026-12-24): section 3 layer, section 4 one message, section 6 one row, F37, new F56. F26: PX4's Return climbs into whatever is overhead, found in the radio-loss and low-battery flights of the same day; land in place instead | Zain Ali, 2026-12-25 (his signature in the table above at commit `ee9997c`) |
| 1.18 | 2026-12-25 | `c20afff`, PRs #196, #199, #200 and #201 | Five faults of the module found by the second group of simulations, and fixed (three decision rows of 2026-12-25): the range input's reference no longer moves with the wall guard and is dropped along an uneven face (new F57 and F58, one new message); Structure Hover on the rangefinder brakes along the wall on the IMU and waits 0.5 s for its first good reading (new F59, F4, F6, F46, the "position lost" message), stays calm in dust and gives the drone back to the position estimate only when its speed agrees with the rangefinder (new F60); a silent camera and a wall measured too close hand back at once (new F61, trip `blind_close`); a camera that froze and came back is trusted again. Sections 3, 4, 5 and 7. Added on 2026-12-26, before any signature: what holds on recorded camera errors in dust showed for F37 (the hold point walks out) and F46, and section 7; and two more faults of the module they led to, both fixed: a repeated time stamp no longer blinds the runaway check (F46), and a hand-over that falls in a gap of the rangefinder still goes to Structure Hover (new F62; a fourth decision row, 2026-12-26). And the wall guard waits for a third agreeing reading before it moves the hold point (F37; decided 2026-12-26 on a card), and a slightly short return no longer makes the policy's range input take the wall for a new surface (F37; a fifth decision row, 2026-12-26). Zain confirmed all five rows on a card on 2026-12-26. The envelope and the do-not-use list are unchanged | Zain Ali, 2026-12-26 (approved in writing that day; the name and date were entered in the table above on Zain's instruction) |
| 1.19 | 2026-12-31 | `e001af9`, PR #208 | One fault of the module, found while testing a stricter `SH_WD_VIO_DV` and fixed on Zain's choice of 2026-12-31 (card: "Keep 0.8, fix the backup hover"): a burst of short returns at the alarm could swing Structure Hover on the rangefinder into the wall (new F63). The hover now follows the wall from the engage on and asks four agreeing readings before it believes in another surface: section 3 (guarded modes), F37, F46, F55, F59, section 7. The same flights found that the height walks when a frozen picture never comes back (F6, section 7; fixed in 1.20). No parameter, trip, message, envelope or do-not-use change; `SH_WD_VIO_DV` stays 0.8 | |
| 1.20 | 2026-12-31 | `856427c`, PR #209 | **Covers 1.19 as well, which was never signed: one signature here is for both fixes.** A camera picture that freezes for good: EKF2 went on fusing it, so the height walked by up to 3 m and Position mode crashed. The module now takes the frozen fix out of EKF2 under the existing `SH_WD_EV_CUT`: its height and velocity at once, its position once anything but Structure Hover on the rangefinder flies, and gives it back when it has moved for 1 s. Section 3 (watchdog), section 4 (the two EKF2 messages, and what to do after the handover), section 6 (`SH_WD_EV_CUT`), F6 rewritten (its severity is 4, was 3: Position mode on a frozen picture crashes), new F64, section 7. No new parameter, trip or mode, no envelope or do-not-use change | Zain Ali, 2026-12-31 (approved in writing that day, "I approve safety manual 1.20"; the name and date were entered in the table above on that approval) |
| 1.21 | 2026-12-31 | this PR | Two changes of the module. **A slow camera runaway** (Zain, 2026-12-31: "then improve the software"): a second check, `SH_WD_SLOW_DV` (0.8 m/s, on by default), against the raw gyro and accelerometer, and after any runaway alarm Structure Hover brakes along the wall on them: section 2 (visibility), section 3 (watchdog, guarded modes), section 4 (the runaway message names its parameter), section 6 (new parameter), F46 rewritten (residual still 3), section 7. `SH_WD_VIO_DV` stays 0.8. **A fault of 1.20 fixed**: Structure Hold selected on the ground no longer takes a camera that is perfectly still out of EKF2 (F6). No new trip or mode, no do-not-use change | |

## Change control

Change a row when its evidence changes, in the same PR as the code or result, keep the test
reference current, and add a line to the version table in section 8. A change to the
handback order or a watchdog default is a decision row first (`docs/decisions.md`).
