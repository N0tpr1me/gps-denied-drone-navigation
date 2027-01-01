/**
 * Structure Hold parameters. All under SH_ (build plan, PX4 integration section).
 */

/**
 * Start the Structure Hold module at boot
 *
 * The mode registers with commander at start and is idle until engaged.
 *
 * @boolean
 * @reboot_required true
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_EN, 1);

/**
 * Watchdog: position fix timeout
 *
 * No fresh position fix (see SH_FIX_SRC) or no vehicle_local_position update for longer
 * than this trips the watchdog. Sits above the dropouts the brake-and-hover fallback is
 * meant to fly through (up to 3 s in the mock) and at EKF2's own no-aiding limit
 * (EKF2_NOAID_TOUT, 5 s): an estimate EKF2 marks invalid trips the watchdog at once
 * regardless of this value (docs/fallback.md, docs/decisions.md).
 *
 * @unit s
 * @min 0.05
 * @max 10.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_EST_TO, 5.0f);

/**
 * Watchdog: maximum hold error
 *
 * Distance between the held setpoint and the estimate beyond which the watchdog trips.
 *
 * @unit m
 * @min 0.2
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_POS_ERR, 2.0f);

/**
 * Watchdog: maximum tilt
 *
 * @unit deg
 * @min 10
 * @max 80
 * @decimal 0
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_TILT, 45.0f);

/**
 * Watchdog: frozen position fix
 *
 * Trips the watchdog when the position fix (the VIO odometry, SH_FIX_SRC) keeps arriving on
 * time but has not moved by more than 0.1 mm for this long while flying, and refuses an
 * engage while it is so. A stuck camera pipeline or VIO process can republish its last pose
 * forever: the stale trip never sees it and EKF2 keeps it valid. A real VIO on a flying
 * vehicle is never that still for long. After the trip the decided handback order applies;
 * with SH_HB_RANGE 1 Structure Hover treats a frozen fix as no estimate and holds the wall
 * distance on the rangefinder. Needs the odometry fix (no effect when the fix is EKF2's
 * local position). Default 1 s (Decided 2026-11-02, docs/decisions.md); 0 = off.
 *
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_FRZ_T, 1.0f);

/**
 * Watchdog: VIO runaway, velocity disagreement with the IMU
 *
 * Trips the watchdog when the VIO's velocity (the odometry fix, SH_FIX_SRC) has changed by
 * more than this much more than the IMU says the vehicle's velocity changed, over 3 s, for
 * 0.5 s in a row; and refuses an engage while it is so. A VIO that locks onto moving dust
 * runs away with its position and velocity agreeing with each other, on time, with no
 * tracking loss reported (docs/field-faults.md, "Heavy dust"): only the IMU disagrees. The
 * VIO is then not trusted until it reports a restart (ODOMETRY reset_counter) or the
 * vehicle disarms: the handback takes the horizontal estimate as gone (Altitude mode, never
 * Position mode), and with SH_HB_RANGE 1 Structure Hover holds the wall distance on the
 * rangefinder. Needs the odometry fix with a velocity in NED or the body frame. 0 = off.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_VIO_DV, 0.8f);

/**
 * Watchdog: slow VIO runaway, velocity disagreement with the gyro and accelerometer alone
 *
 * SH_WD_VIO_DV holds the VIO against EKF2's acceleration, and EKF2 turns its own level to agree
 * with a VIO it fuses: a runaway of less than about 0.35 m/s^2 is explained away before it shows
 * (docs/slow-drift.md). This one carries EKF2's attitude of 6 s ago on with the raw gyro and
 * accelerometer, which nothing corrects, and trips when the VIO's velocity runs off from theirs
 * by more than this over those 6 s, for 0.5 s in a row, not counting what it did before and
 * usually does. It speaks only while one of the module's modes flies, and from 19 s after a VIO
 * restart or an EKF2 heading reset on. What follows is the same as for SH_WD_VIO_DV. 0 = off.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_SLOW_DV, 0.8f);

/**
 * Watchdog: the height walking off from the barometer's
 *
 * Water running down a wall makes a VIO believe that it climbs, at a steady few cm/s that no
 * accelerometer can contradict. EKF2 follows the VIO's height and takes the barometer for the
 * one that is off, so the vehicle sinks, to the ground if nothing stops it
 * (docs/falling-water.md). The module adds up how far the barometer falls behind EKF2's
 * height over the last 40 s, and leaves out the largest moves of five seconds, one for every
 * 20 s, because those are doors. Past this limit it trips, and with SH_WD_EV_CUT 1 EKF2 stops
 * fusing the VIO's height and velocity until the VIO restarts or the vehicle disarms.
 * Structure Hover holds the vehicle where it is then, on the barometer. It speaks only while one
 * of the module's modes flies and EKF2_EV_CTRL has the VIO's height or velocity in it. 0 = off.
 *
 * @unit m
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_BARO_DZ, 0.45f);

/**
 * Stop EKF2 fusing a VIO that ran away or froze
 *
 * EKF2 keeps fusing a runaway VIO (SH_WD_VIO_DV) and turns its own attitude estimate to
 * agree with it, so the drone physically accelerates with the runaway even in a mode that
 * flies no position: in Gazebo, Structure Hover on the rangefinder slid 84 to 88 m along
 * the wall (docs/field-faults.md, "Heavy dust"). With 1, once the runaway is caught while
 * one of the module's modes flies or hands back, the module clears EKF2_EV_CTRL's position
 * and velocity bits (yaw kept) so EKF2 stops fusing the VIO, and puts the old value back
 * when the VIO reports a restart (ODOMETRY reset_counter) or the vehicle disarms. Not while
 * another mode flies with the module on standby, nor in Structure Land.
 *
 * The same for a VIO that has frozen (SH_WD_FRZ_T): it repeats its last height and no speed,
 * which outvotes the barometer, and the true height walks by metres while EKF2 reports a
 * steady one (docs/frozen-camera.md). Its height and velocity go at once, in Structure Land
 * too; its horizontal position stays while Structure Hover flies on the rangefinder, where
 * it only steadies EKF2's tilt, and goes half a second after anything else flies. The old
 * value comes back once the VIO has been moving for a second, or on disarm. 0: EKF2
 * untouched.
 *
 * @boolean
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_WD_EV_CUT, 1);

/**
 * Pre-arm: VIO speed with the vehicle at rest that blocks arming
 *
 * A VIO started in drifting dust can take the grains for motion and run away while the
 * vehicle sits on the ground (docs/vio-render.md: up to 2.8 m/s before take-off). EKF2 fuses
 * it, and a take-off in any position mode then follows it. While the vehicle is disarmed
 * and the land detector has it at rest (IMU only), the module adds up the VIO's velocity:
 * once the VIO says it went further than this speed covers in 1 s (0.3 m), fast or slowly
 * but within 10 s, it tells commander to refuse arming, in every mode, and tells the pilot.
 * Standing still does not lift that, only a restart of the VIO does: silent for 5 s, or its
 * reset counter moved and then 10 s at rest without going that far. A runaway caught by
 * SH_WD_VIO_DV while disarmed and moved about blocks and clears the same way. Never acts
 * once armed. 0 = off.
 *
 * @unit m/s
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WD_GND_V, 0.3f);

/**
 * Watchdog: entry hold-off after an estimator reset
 *
 * Structure Hold refuses to engage (commander keeps the current mode, or the module hands
 * straight back if it was already switched in) for this long after EKF2 reset its
 * horizontal position (vehicle_local_position.xy_reset_counter), because a hold point
 * captured while the estimate settles after a reset is not where the vehicle is. Not
 * latched: the mode becomes available again when the time has passed. A reset during a
 * hold never trips the watchdog; the policy is trained on them. Off by default (0):
 * stock PX4 captures the same settling estimate, so in the mock replay of the v11 seed 3
 * sequence a 10 s hold-off moved the crashes into the stock phase without preventing
 * them (docs/baseline.md, v11 section). An operator choice, not a fix.
 *
 * @unit s
 * @min 0.0
 * @max 60.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_RST_HOLD, 0.0f);

/**
 * Test hook: force a watchdog trip
 *
 * Set to 1 to trip the watchdog on the next tick (hands back to stock PX4). Clears
 * itself. For SITL and flight tests of the handback path only.
 *
 * @boolean
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_TEST_FAULT, 0);

/**
 * Bench test only: allow engaging on the ground
 *
 * Structure Hold refuses to engage while the land detector says the vehicle is on the
 * ground (a hold point on the ground is no hold, and the policy never learned a take-off),
 * and hands back at idle thrust. The props-off bench test (docs/bench-test.md) needs the
 * mode engaged on the ground, so this lifts that refusal. Props off only; never fly with
 * it set. The mode still cannot be armed into.
 *
 * @boolean
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_BENCH, 0);

/**
 * Placeholder hold controller: position gain
 *
 * @unit 1/s
 * @min 0.1
 * @max 3.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_P_POS, 0.95f);

/**
 * Placeholder hold controller: velocity gain
 *
 * @unit 1/s
 * @min 0.1
 * @max 6.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_P_VEL, 1.8f);

/**
 * Placeholder hold controller: attitude gain
 *
 * @unit 1/s
 * @min 1.0
 * @max 12.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_P_ATT, 6.5f);

/**
 * Placeholder hold controller: maximum velocity setpoint
 *
 * @unit m/s
 * @min 0.2
 * @max 5.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_V_MAX, 1.0f);

/**
 * Velocity source for the controllers
 *
 * 0: velocity from the local position estimate (normal). 1: velocity differentiated from
 * the estimated position inside the module and low-pass filtered, for simulators whose
 * velocity estimate is unusable (PX4 v1.17.0 SIH, see sim2real/px4/README.md).
 *
 * @value 0 Estimator velocity
 * @value 1 Differentiated estimator position
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_VEL_SRC, 0);

/**
 * Controller flying the hold
 *
 * 1: policy v2 (PolicyWeights.hpp, generated from training/policies) with the classical
 * brake-and-hover fallback. 0: the skeleton's placeholder P cascade (SH_P_*).
 *
 * @value 0 Placeholder cascade
 * @value 1 Policy with fallback
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_CTRL, 1);

/**
 * Brake-and-hover fallback enable
 *
 * While the estimate has had no fresh position fix for SH_FB_T or longer, the fallback
 * brakes on the dead-reckoned velocity and hovers level until the next fix
 * (docs/fallback.md). -1: the compiled-in policy's own default (policy.json
 * output.fallback: on for v2, off for v3, which handles dropouts itself). 0: the policy
 * flies through every dropout. 2: test hook, the fallback flies every tick (checks the
 * rule and the frame conversions on their own).
 *
 * @value -1 Policy default
 * @value 0 Off
 * @value 1 On
 * @value 2 Forced (test)
 * @min -1
 * @max 2
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_FB_EN, -1);

/**
 * Brake-and-hover fallback: take-over time
 *
 * Time without a fresh position fix after which the fallback takes over from the policy.
 * 0.5 s in the mock sweep (docs/fallback.md); keep below SH_WD_EST_TO.
 *
 * @unit s
 * @min 0.05
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_FB_T, 0.5f);

/**
 * What counts as a fresh position fix
 *
 * 0: vehicle_visual_odometry samples (VIO / the estimate bridge) once any has arrived since
 * boot, otherwise vehicle_local_position updates. 1: visual odometry only. 2: local
 * position updates only (every EKF2 output counts, so the estimate is never stale; for
 * GPS or SIH flights).
 *
 * @value 0 Auto
 * @value 1 Visual odometry
 * @value 2 Local position
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_FIX_SRC, 0);

/**
 * Fix interval beyond which the estimate is flagged stale to the policy
 *
 * The policy's stale observation is 1 once the last fix is older than this; the fallback
 * uses the stale time itself (SH_FB_T). Set to about twice the fix source's period.
 *
 * @unit s
 * @min 0.01
 * @max 1.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_FIX_GAP, 0.1f);

/**
 * Yaw guard: hold the heading with the module's own loop
 *
 * 1: the module holds the wall-facing heading captured at engage with a P loop (SH_YAW_P)
 * and ignores the policy's yaw output. 0: the policy's yaw output flies. -1: the
 * compiled-in policy's own default (policy.json output.yaw): on for v2, which has no
 * heading term and yaws freely; off for v3, which holds heading itself and hits the wall
 * when the guard replaces its yaw.
 *
 * @value -1 Policy default
 * @value 0 Off
 * @value 1 On
 * @min -1
 * @max 1
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_YAW_GUARD, -1);

/**
 * Yaw guard gain
 *
 * Yaw rate per radian of heading error, as the mock's PD yardstick and the fallback.
 *
 * @unit 1/s
 * @min 0.5
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_YAW_P, 3.0f);

/**
 * Body rate setpoint limit for the policy and the fallback
 *
 * Applies to the commanded roll, pitch and yaw rates after the action scaling. 0: the
 * compiled-in policy's own action scale (policy.json output.max_rate_rad_s: 6 rad/s for
 * v2, 2 rad/s for v3). A real airframe's rate loop may need a lower clamp (v2 flew SIH
 * only at 1 to 2 rad/s).
 *
 * @unit rad/s
 * @min 0.0
 * @max 6.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_RATE_MAX, 0.0f);

/**
 * Brake-and-hover fallback: braking gain
 *
 * Acceleration setpoint per m/s of dead-reckoned velocity (K_BRAKE in docs/fallback.md,
 * retuned 2.5 to 1.5 for the lagged rate loop with policy v3).
 *
 * @unit 1/s
 * @min 0.2
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_FB_K, 1.5f);

/**
 * Brake-and-hover fallback: attitude gain
 *
 * Body rate per radian of tilt error of the fallback's attitude loop (K_TILT in
 * docs/fallback.md, retuned 8 to 4 for the lagged rate loop with policy v3); scale with
 * the airframe's rate loop.
 *
 * @unit 1/s
 * @min 1.0
 * @max 12.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_FB_TILT, 4.0f);

/**
 * Wall guard: minimum standoff from the measured wall
 *
 * With a forward-facing rangefinder (distance_sensor, orientation forward), the hold point
 * is kept at least this far from the wall it measures, along the heading at engage: when
 * the range says the hold point is closer, the point moves straight back by the shortfall
 * at once, and comes back only as SH_WALL_BACK allows (WallGuard.hpp). This is the floor for the
 * Gazebo seed 3 strike, where a hold point captured on a jumped estimate lay on the wall
 * face (docs/real-flight-gap.md). Without a usable range sample (stale over 0.2 s, out of
 * the sensor's range, bad signal, or the vehicle yawed more than 35 deg off the wall
 * normal) the guard does nothing. Set it above the prop reach plus margin (x500: 0.36 m
 * reach). 0 turns the guard off; distances are still reported in structure_hold_status.
 *
 * @unit m
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WALL_MIN, 0.7f);

/**
 * Wall guard: speed at which the hold point goes back toward the wall
 *
 * A jump of the position estimate can make the guard move the hold point back although the
 * drone never came close to the wall, and the jump fades in 10 to 15 s. In Structure Hold,
 * once the forward range has shown at least SH_WALL_MIN + 0.1 m for the vehicle and for the
 * hold point for 5 s without a break, the point goes back toward the wall at this speed, never
 * past where the guard first took it from and never closer than SH_WALL_MIN + 0.1 m
 * (WallGuard::giveBack). A missing or stale reading, another surface under the beam (glass), a
 * stale position fix or a keep-out that has moved the point stops it. 0 keeps the point back
 * for the rest of the hold, as it was before this parameter.
 *
 * @unit m/s
 * @min 0.0
 * @max 0.3
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_WALL_BACK, 0.1f);

/**
 * Keep-out: minimum distance from obstacles that PX4's collision prevention sees
 *
 * The hold point of Structure Hold, Structure Hover and Structure Land is kept at least this
 * far from every obstacle in PX4's collision-prevention data: obstacle_distance (a 360 deg
 * lidar, or OBSTACLE_DISTANCE from a companion computer) and distance sensors facing a
 * horizontal direction other than forward (KeepOut.hpp). PX4's own collision prevention
 * only bends the sticks in Position mode, so without this the hold ignored them. A point
 * too close moves the hold point straight away from it by the shortfall, never back toward
 * it. The structure ahead is not an obstacle: points on the wall face (within 0.3 m of the
 * wall the forward rangefinder or the lidar's forward 10 deg measures) keep SH_WALL_MIN
 * instead. Not obstacle avoidance: nothing is planned and an obstacle moving in keeps
 * pushing the hold point away. Readings older than 0.5 s are ignored, and Structure Hover
 * on the rangefinder alone (SH_HB_RANGE) does not use it.
 * -1 (default) follows PX4's CP_DIST, which is -1 (off) unless the drone maker set up
 * collision prevention; 0 turns it off; above 0 is the distance in metres.
 *
 * @unit m
 * @min -1.0
 * @max 5.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_KO_DIST, -1.0f);

/**
 * Guards: how far the hold point may retreat in one hold
 *
 * The wall guard and the keep-out only ever move the hold point away (a ratchet). Each of
 * them moves it at most this far, summed over a hold, so a rangefinder stuck reading short
 * or an obstacle that keeps coming (a person walking up) cannot walk the vehicle backwards
 * without limit, possibly toward something no sensor sees. At the cap the point stops and
 * the pilot is told once (critical). Keep it well above the biggest estimate jump the drone
 * can meet: with GPS on the wall guard has to answer a 1.5 m jump in full. 0 removes the
 * cap. The count restarts at every engage.
 *
 * @unit m
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_SHIFT_MAX, 3.0f);

/**
 * Wall guard: require a forward range to engage
 *
 * When set, the mode reports itself unavailable to commander while no usable forward
 * range sample is coming in, so it cannot be engaged without the floor of SH_WALL_MIN.
 * A range lost during a hold does not trip the watchdog: the hold point keeps the shift
 * it already has. Off by default so vehicles without a forward rangefinder (the Gazebo
 * benchmark x500) fly as before.
 *
 * @boolean
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_WALL_REQ, 0);

/**
 * Structure Land: register the guarded landing mode
 *
 * Registers a second external mode, "Structure Land" (after Structure Hold, so ext2), that
 * lands next to the structure: PX4's own position controller descends at MPC_LAND_SPEED
 * with its land detector and touchdown, and the module owns only the xy setpoint, which the
 * wall guard keeps at least SH_WALL_MIN from the measured wall the whole way down. Stock
 * Land holds xy on the estimate alone, so after a handback on a jumped estimate it walks
 * the vehicle into the wall as the estimate recovers (docs/baseline.md, wall guard on
 * Gazebo seed 3). Available in flight only, and also after a latched watchdog trip. Its
 * own watchdog trips (stale or invalid estimate, tilt, xy error) hand back to stock Land
 * first, since the landing was already asked for, then to Position mode, Hold and Land
 * as Structure Hold's do. Without a usable forward range it is a plain position-holding landing.
 *
 * @boolean
 * @reboot_required true
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_LAND_EN, 1);

/**
 * Handback: guarded hover first when a wall is measured
 *
 * Registers a third external mode, "Structure Hover" (ext3): the Structure Land setpoint
 * without the descent, so PX4's own position controller hovers on a point the wall guard
 * keeps at least SH_WALL_MIN from the measured wall. A watchdog trip in Structure Hold
 * hands back into it first when a usable forward range sees the wall within 5 m, then
 * falls through to Position mode as before if commander refuses it. Stock Position mode
 * holds the estimate alone, and after a trip on a jumped estimate it creeps toward the
 * wall as the estimate recovers (Gazebo seed 3: 0.59 to 0.31 m clearance before the
 * landing). The pilot leaves it for Position mode as usual. Available in flight only, also
 * after a latched trip. 0: hand back to Position mode directly.
 *
 * @boolean
 * @reboot_required true
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_HB_GUARD, 1);

/**
 * Structure Hover: hold the wall distance on the rangefinder when the position is lost
 *
 * On by default (Decided 2026-11-02, docs/decisions.md, docs/field-faults.md). With the
 * horizontal position estimate gone, the decided handback goes to Altitude mode, which holds
 * the height and keeps the vehicle level: a wind blowing into the wall then pushes it onto
 * the face (the 8 s link-loss field fault in Gazebo). With 1, a trip in Structure Hold next
 * to a measured wall (as SH_HB_GUARD) goes to Structure Hover even without a horizontal
 * estimate, and Structure Hover, whenever the estimate is invalid or stale, holds the
 * measured wall distance on the forward rangefinder alone (never under SH_WALL_MIN), leans
 * into the wind it was holding against before the estimate went, and keeps the height on
 * PX4's own altitude control. Once the estimate is back and fresh for 1 s it holds the
 * point on the estimate again. A lost range hands back as before (Altitude mode, Hold,
 * Land). Structure Hover then no longer needs a local position to be selected. Needs
 * SH_HB_GUARD 1 and SH_WALL_MIN > 0. 0: Altitude mode, the earlier decided order.
 *
 * @boolean
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_HB_RANGE, 1);

/**
 * Surface pass: length (0 = no pass)
 *
 * With a length set, every engage of Structure Hold flies one pass: the hold point waits
 * SH_PASS_T0 after the engage, then slides this far along the wall at the same standoff,
 * at SH_PASS_SPD, and holds where it stopped (PassPath.hpp, docs/surface-passes.md).
 * Positive is to the right as the drone faces the structure, negative to the left; with
 * SH_PASS_DIR 1 positive is up and negative down. The wall guard and the keep-out keep
 * acting on the moving point, a keep-out move ends the pass where it is, and the pass waits
 * once the position estimate has been stale for 2 s (from SH_FB_T with the fallback on).
 * A change takes effect at the next engage. Off by default: 0 is the plain hold.
 *
 * @unit m
 * @min -10.0
 * @max 10.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_PASS_LEN, 0.0f);

/**
 * Surface pass: direction
 *
 * 0: along the wall, level. 1: up or down the wall (a pier, a column); a pass down stops
 * 1 m above the ground when PX4 has a valid distance to it, and otherwise the pilot has to
 * leave it the room.
 *
 * @value 0 Along the wall
 * @value 1 Up or down the wall
 * @group Structure Hold
 */
PARAM_DEFINE_INT32(SH_PASS_DIR, 0);

/**
 * Surface pass: cruise speed
 *
 * The hold point speeds up at 0.5 m/s^2 to this, and slows down at the same rate to stop
 * at the end. Released policies are scored on passes from 0.2 to 1 m/s
 * (docs/surface-passes.md).
 *
 * @unit m/s
 * @min 0.1
 * @max 1.0
 * @decimal 2
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_PASS_SPD, 0.5f);

/**
 * Surface pass: settle time before it starts
 *
 * Seconds of plain hold after the engage before the hold point starts to move, counted
 * only while the position estimate is fresh.
 *
 * @unit s
 * @min 0.0
 * @max 60.0
 * @decimal 1
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_PASS_T0, 3.0f);

/**
 * Ground station: period of the one-line status while a mode flies
 *
 * While Structure Hold, Structure Hover or Structure Land flies, the pilot gets one line of
 * text this often: how far the vehicle is from its hold point, how far from the wall, and
 * how old the position fix is (docs/pilot-status.md). The engage line and the warnings
 * near a watchdog limit are sent whatever this is set to, and so is the live number array
 * (DEBUG_FLOAT_ARRAY "SH_STATUS"). 0 turns the periodic line off.
 *
 * @unit s
 * @min 0.0
 * @max 60.0
 * @decimal 0
 * @group Structure Hold
 */
PARAM_DEFINE_FLOAT(SH_GCS_PER, 10.0f);
