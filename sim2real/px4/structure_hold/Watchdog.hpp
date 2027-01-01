/**
 * Structure Hold watchdog (stub, v0).
 *
 * The one part of the module a customer's safety engineer reads line by line, so it is
 * plain C++ with fixed thresholds: no learning, no heap, no PX4 headers, one logged
 * reason per trip. It decides two things:
 *
 *   - mayEnter(): whether the mode may be entered this tick, and
 *   - check():    whether the policy may keep flying this tick (Trip::None) or must stop,
 *                 and why.
 *
 * A trip latches until clearLatch() (the module clears it on disarm), so a mode that
 * handed back cannot be re-engaged in the same flight without the pilot noticing.
 *
 * Entry is also refused, without latching, on the ground (Trip::Landed: a hold point on
 * the ground is no hold, and the policy was never trained on a take-off; the module checks
 * the land detector), and for reset_holdoff_us after the estimator reset its horizontal
 * position (vehicle_local_position.xy_reset_counter changed; noteReset()). A hold point
 * captured while the estimate is still settling after a reset is not where the vehicle
 * is: policy v11 re-engaged 0.1 to 0.4 s after a 1.1 m vision reset, captured a point
 * on the wall face and struck it (docs/baseline.md, v11 section). Off by default (reset_holdoff_us 0, PX4 param SH_RST_HOLD): stock PX4 captures the same
 * settling estimate, so refusing the engage does not prevent that strike, it only chooses
 * who flies into it. Once the mode is flying, a reset is the policy's to handle (it is
 * trained on them), so check() ignores it.
 *
 * A frozen fix (PX4 param SH_WD_FRZ_T, 1 s by default since 2026-11-02; this struct's
 * max_fix_frozen_s stays 0 = off so the plain watchdog tests start without it): a
 * stuck camera pipeline or VIO process can keep republishing its last pose on time, so the
 * stale trip never sees it and EKF2 keeps it valid (docs/field-faults.md, the freeze fault).
 * A real VIO on a flying vehicle never repeats its position to a tenth of a millimetre for a
 * second: noise and the vehicle's own motion move it. FrozenFix measures how long the fix
 * has stayed inside that tolerance, timed by the fixes' own sample times, so a fix that
 * stops arriving is the stale trip's, not this one's.
 *
 * A runaway fix (PX4 param SH_WD_VIO_DV, docs/field-faults.md "Heavy dust"): a VIO that locks
 * onto something moving (rotor-blown dust: Basalt in heavy dust tracked the drifting grains
 * and ran away by kilometres without reporting a tracking loss, docs/vio-render.md) reports a
 * position and a velocity that agree with each other and keep arriving on time, so neither
 * the stale nor the frozen check sees it. What it cannot fake is the IMU: RunawayFix compares
 * how much the VIO's velocity changed over the last 3 s with how much the IMU says the
 * vehicle's velocity changed over the same time. The vehicle's own motion cancels out (it is
 * in both), so what is left is the change in the VIO's velocity error. A relocalisation jump
 * moves the position, not the velocity, so it does not count. A VIO that ran away is not
 * trusted again until it reports a restart (its reset counter) or the vehicle disarms: one
 * that stopped accelerating can still be metres per second off, and a fresh comparison
 * would not see that.
 *
 * Before take-off (PX4 param SH_WD_GND_V): Basalt started in drifting dust took the grains
 * for motion while the drone sat on the floor and ran off at up to 2.8 m/s before take-off
 * (docs/vio-render.md). On the ground there is a plainer witness than the comparison above:
 * the land detector's at-rest flag (the IMU alone has seen no movement for a second). A VIO
 * that reports a speed while the vehicle is at rest is wrong, whatever frame its velocity is
 * in. StillFix adds up how far the VIO says it went, in 1 s slots: more than the limit times 1 s
 * (0.3 m) within ten slots, and the module blocks arming in every mode (its arming-check reply
 * to commander). Slots in which the vehicle was not at rest (carried, bumped) prove nothing
 * either way and are dropped.
 *
 * Standing still again does not lift the block: a VIO that moved on a vehicle at rest is lost
 * inside, and one that then stood still was trusted again, took off and was in the wall 4 s later
 * (Basalt in front of running water, docs/camera-live.md). Only a restart does: silent for 5 s
 * (EKF2 then no longer fuses it, and what comes back is a new start), or its own reset counter
 * moving, and then ten slots at rest. Distance, not speed, because a start can go wrong fast
 * (that one: 0.9 m in 2 s) or slowly (0.5 and 0.8 m at under 0.21 m/s, docs/wrong-start.md), and
 * a healthy VIO on the ground said at most 0.08 m in 1,900 Gazebo flights.
 *
 * Blind and close (BlindClose): with no fix EKF2 flies on the IMU alone and stays "valid" for
 * about 4.5 s, and SH_WD_EST_TO waits 5 s, because a short loss is the policy's to ride out.
 * But when the camera dies in dust the speed it last reported can be 0.3 m/s wrong, and the
 * policy then holds that wrong speed at zero: in Gazebo v24 drifted from 0.8 to 0.3 m from the
 * wall on it, touching, with the rangefinder reading every step of it right
 * (docs/combined-faults.md). So a fix gone for a second and a wall measured clearly nearer
 * than SH_WALL_MIN on three readings in a row is a trip of its own: Structure Hover then holds
 * the distance on the rangefinder.
 *
 * The wall guard's retreat used up (GuardSpent): the guard moves the hold point back at most
 * SH_SHIFT_MAX (3 m) in one hold. A camera that walks off past that, with the vehicle itself
 * standing still in front of the wall, takes the point with it toward the wall and into it, and
 * the policy is pulled after it: on one recorded VIO 9 of 13 Gazebo flights touched the wall 24 to
 * 42 s later (docs/guard-cap.md). Either the camera or the rangefinder is 3 m wrong then, and a hold on
 * the two is over. So a point the guard may not move any more, more than 0.1 m inside
 * SH_WALL_MIN on three readings in a row, is a trip: Structure Hover holds where the vehicle is,
 * with a guard that has its whole retreat again.
 *
 * This header is deliberately free of PX4 dependencies so it compiles and runs in a plain
 * g++ unit test (tests/test_watchdog.cpp) without a PX4 tree.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace structure_hold
{

enum class Trip : uint8_t {
	None = 0,
	TestFault = 1,        // SH_TEST_FAULT set by a test or the pilot
	EstimateInvalid = 2,  // local position / velocity flagged invalid
	EstimateStale = 3,    // no local position update within the timeout
	Tilt = 4,             // vehicle tilt beyond the limit
	PositionError = 5,    // hold error beyond the limit
	EstimateReset = 6,    // entry refused: estimator reset its position too recently
	Landed = 7,           // entry refused: the land detector says the vehicle is on the ground
	RangeLost = 8,        // Structure Hover on the range alone (SH_HB_RANGE) lost its range
	EstimateFrozen = 9,   // the position fix arrives on time but has not moved (SH_WD_FRZ_T)
	EstimateRunaway = 10, // the fix's velocity ran away from the IMU's (SH_WD_VIO_DV, SH_WD_SLOW_DV)
	BlindClose = 11,      // no fix for a second and the wall measured inside SH_WALL_MIN
	GuardCap = 12,        // the wall guard used up SH_SHIFT_MAX and the hold point is still too close
	HeightWalk = 13,      // EKF2's height walked from the barometer's with the VIO's (SH_WD_BARO_DZ)
};

struct WatchdogLimits {
	uint64_t estimate_timeout_us{500000};  // 0.5 s
	float max_tilt_rad{0.785f};            // 45 deg
	float max_position_error_m{2.0f};
	uint64_t reset_holdoff_us{0};          // entry hold-off after an estimator reset; 0 = off
	float max_fix_frozen_s{0.f};           // frozen-fix trip after this long; 0 = off
};

struct WatchdogInputs {
	uint64_t now_us{0};
	uint64_t estimate_timestamp_us{0};
	bool xy_valid{false};
	bool z_valid{false};
	bool v_xy_valid{false};
	float tilt_rad{0.f};
	float position_error_m{0.f};
	bool test_fault{false};
	float fix_frozen_s{0.f};  // how long the fix has not moved (FrozenFix)
	bool fix_runaway{false};  // the fix's velocity ran away from the IMU's (RunawayFix)
	bool blind_close{false};  // no fix, and too close to the wall by the range (BlindClose)
	bool guard_spent{false};  // the wall guard's retreat used up, the hold point too close (GuardSpent)
	bool height_walk{false};  // the height walked from the barometer's (HeightWalk)
};

/** No position fix, and the rangefinder says the wall is too close: see the header comment. */
class BlindClose
{
public:
	static constexpr float STALE_S = 1.f;    // a shorter loss is the policy's to ride out
	static constexpr float INSIDE_M = 0.1f;  // this far inside the standoff: more than a gust
	static constexpr int READINGS = 3;       // in a row, so a few short ones off dust do not count

	/** Every tick: the fix's age, and the latest accepted range reading as a perpendicular
	 * wall distance with its sample time (NaN: none this tick, which decides nothing). */
	bool update(float stale_s, uint64_t sample_us, float wall_m, float min_standoff_m)
	{
		if (!(stale_s > STALE_S) || !(min_standoff_m > 0.f)) {
			_count = 0;

		} else if (std::isfinite(wall_m) && sample_us != _sample_us) {
			_count = wall_m < min_standoff_m - INSIDE_M ? _count + 1 : 0;
		}

		_sample_us = sample_us;
		return _count >= READINGS;
	}

	void reset() { _count = 0; }

private:
	uint64_t _sample_us{0};
	int _count{0};
};

/** The wall guard may not move the hold point any more and it is too close to the wall: see
 * the header comment. */
class GuardSpent
{
public:
	static constexpr float INSIDE_M = BlindClose::INSIDE_M;
	static constexpr int READINGS = BlindClose::READINGS;

	/** Every tick: the latest reading's sample time, whether the retreat cap held the point
	 * short on it, and the hold point's clearance to the wall (NaN: no reading the guard may
	 * act on this tick, which decides nothing). */
	bool update(uint64_t sample_us, bool capped, float clearance_m, float min_standoff_m)
	{
		if (!(min_standoff_m > 0.f)) {
			_count = 0;

		} else if (std::isfinite(clearance_m) && sample_us != _sample_us) {
			_count = capped && clearance_m < min_standoff_m - INSIDE_M ? _count + 1 : 0;
		}

		_sample_us = sample_us;
		return _count >= READINGS;
	}

	void reset() { _count = 0; }

private:
	uint64_t _sample_us{0};
	int _count{0};
};

/** How long the position fix has stayed put: see the header comment. */
class FrozenFix
{
public:
	static constexpr float TOLERANCE_M = 1e-4f;

	/** Every fix sample: its own sample time and position. */
	void update(uint64_t sample_us, float x, float y, float z)
	{
		const bool moved = !_have || !(std::fabs(x - _ref[0]) <= TOLERANCE_M)
				   || !(std::fabs(y - _ref[1]) <= TOLERANCE_M) || !(std::fabs(z - _ref[2]) <= TOLERANCE_M)
				   || sample_us < _last_us;

		if (moved) {
			_ref[0] = x;
			_ref[1] = y;
			_ref[2] = z;
			_since_us = sample_us;
			_have = true;
		}

		_last_us = sample_us;
	}

	/** Seconds between the first and the latest fix at the same position. */
	float frozenSeconds() const
	{
		return _have && _last_us >= _since_us ? static_cast<float>(_last_us - _since_us) * 1e-6f : 0.f;
	}

	void reset() { _have = false; _since_us = _last_us = 0; }

private:
	float _ref[3] {0.f, 0.f, 0.f};
	uint64_t _since_us{0};
	uint64_t _last_us{0};
	bool _have{false};
};

/** Whether the fix's velocity has run away from the IMU's: see the header comment. */
class RunawayFix
{
public:
	static constexpr uint64_t SLOT_US = 250000;    // the difference is averaged over 0.25 s slots
	static constexpr int SLOTS = 12;               // compared 12 slots apart: 3 s, more with gaps
	static constexpr uint64_t WINDOW_US = 3000000;
	static constexpr uint64_t IMU_GAP_US = 500000;  // a longer IMU gap starts over
	static constexpr uint64_t FIX_GAP_US = 2000000; // so does a longer fix gap (the VIO lost)
	static constexpr int TRIP_SLOTS = 2;           // over the limit this many slots in a row

	/** The limit in m/s over the window; 0 = off (never runaway). */
	void setLimit(float limit_mps) { _limit = limit_mps; }
	float limit() const { return _limit; }

	/** Every local position sample: its sample time and the mean earth-frame acceleration,
	 * gravity removed, since the previous one (vehicle_local_position ax, ay, az: the IMU
	 * alone, EKF2's bias estimate subtracted). */
	void inertial(uint64_t t_us, float ax, float ay, float az)
	{
		if (!(std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az))) {
			return;
		}

		if (_imu_t > 0 && t_us > _imu_t && t_us - _imu_t < IMU_GAP_US) {
			const float dt = static_cast<float>(t_us - _imu_t) * 1e-6f;
			_v_imu[0] += ax * dt;
			_v_imu[1] += ay * dt;
			_v_imu[2] += az * dt;

		} else if (_imu_t > 0) {
			restart();  // a hole in the IMU integral: the window would span it
		}

		_imu_t = t_us;
	}

	/** Every fix sample: its sample time, its velocity in NED (NaN: none) and the VIO's
	 * reset counter. Short tracking losses (dust) leave gaps between fixes; the IMU integral
	 * runs on through them, so the comparison spans them, scaled back to the window. */
	void fix(uint64_t t_us, float vn, float ve, float vd, uint8_t reset_counter)
	{
		if (_counter_seen && reset_counter != _counter) {
			restart();
			_runaway = false;  // the VIO says it restarted
		}

		_counter = reset_counter;
		_counter_seen = true;

		if (!(std::isfinite(vn) && std::isfinite(ve) && std::isfinite(vd)) || _imu_t == 0) {
			return;
		}

		if (_fix_t > 0 && t_us <= _fix_t && _fix_t - t_us < SLOT_US) {
			return;  // a repeat of the last sample time, or one out of order: left out, the window stays
		}

		if (_fix_t > 0 && (t_us <= _fix_t || t_us - _fix_t >= FIX_GAP_US)) {
			restart();  // the VIO was lost, or a clock step
		}

		_fix_t = t_us;

		if (_slot_n > 0 && t_us - _slot_t >= SLOT_US) {
			closeSlot();  // this sample starts the next slot
		}

		if (_slot_n == 0) {
			_slot_t = t_us;
		}

		_slot[0] += vn - _v_imu[0];
		_slot[1] += ve - _v_imu[1];
		_slot[2] += vd - _v_imu[2];
		++_slot_n;
	}

	bool runaway() const { return _runaway; }

	/** The latest change in the VIO's velocity error over the window, m/s (0 until a
	 * window is full). */
	float disagreement() const { return _disagreement; }

	void reset()
	{
		restart();
		_runaway = false;
		_counter_seen = false;
		_imu_t = 0;
		_v_imu[0] = _v_imu[1] = _v_imu[2] = 0.f;
	}

private:
	void restart()
	{
		_count = 0;
		_over = 0;
		_slot_n = 0;
		_slot[0] = _slot[1] = _slot[2] = 0.f;
		_fix_t = 0;
		_disagreement = 0.f;
	}

	void closeSlot()
	{
		float *e = _ring[_head];

		for (int i = 0; i < 3; i++) {
			e[i] = _slot[i] / static_cast<float>(_slot_n);
			_slot[i] = 0.f;
		}

		_ring_t[_head] = _slot_t;
		_slot_n = 0;
		const int oldest = (_head + 1) % (SLOTS + 1);
		const uint64_t t_new = _ring_t[_head];
		_head = oldest;

		if (_count < SLOTS + 1) {
			++_count;
		}

		if (_count <= SLOTS) {
			return;  // the window is not full yet
		}

		const float *o = _ring[oldest];
		const uint64_t span = t_new - _ring_t[oldest];
		// Across tracking losses the slots span more than the window: scale the change back
		// to it, so the limit means the same thing with and without gaps.
		const float scale = span > WINDOW_US ? static_cast<float>(WINDOW_US) / static_cast<float>(span) : 1.f;
		_disagreement = scale * std::sqrt((e[0] - o[0]) * (e[0] - o[0]) + (e[1] - o[1]) * (e[1] - o[1])
						  + (e[2] - o[2]) * (e[2] - o[2]));
		_over = (_limit > 0.f && _disagreement > _limit) ? _over + 1 : 0;

		if (_over >= TRIP_SLOTS) {
			_runaway = true;
		}
	}

	float _limit{0.f};
	float _v_imu[3] {0.f, 0.f, 0.f};  // the IMU's velocity integral, arbitrary start
	uint64_t _imu_t{0};
	uint64_t _fix_t{0};
	float _slot[3] {0.f, 0.f, 0.f};   // running sum of (fix velocity - IMU integral)
	int _slot_n{0};
	uint64_t _slot_t{0};
	float _ring[SLOTS + 1][3] {};     // slot means, the newest at _head - 1
	uint64_t _ring_t[SLOTS + 1] {};   // and when each slot started
	int _head{0};
	int _count{0};
	int _over{0};
	float _disagreement{0.f};
	bool _runaway{false};
	uint8_t _counter{0};
	bool _counter_seen{false};
};

/** Before take-off: a vehicle at rest whose VIO says it is moving. See the header comment. */
class StillFix
{
public:
	static constexpr uint64_t SLOT_US = 1000000;    // the VIO's velocity is averaged over 1 s
	static constexpr int MIN_SAMPLES = 5;           // a slot with fewer fixes says nothing
	static constexpr int WALK_SLOTS = 10;           // the distance is added up over this many
	static constexpr int STILL_SLOTS = 10;          // under it this many to be trusted after a restart
	static constexpr uint64_t SILENT_US = 5000000;  // no fix this long: it has stopped

	/** The VIO speed at rest that counts as moving, m/s, kept for one slot, or the same distance
	 * over ten; 0 = off (never moving). */
	void setLimit(float limit_mps) { _limit = limit_mps; }

	/** Every fix sample while disarmed: when it arrived, its velocity (any frame; NaN: the
	 * VIO sends none), whether the land detector has the vehicle at rest, and the VIO's own
	 * reset counter. */
	void fix(uint64_t t_us, float vx, float vy, float vz, bool at_rest, uint8_t reset_counter)
	{
		_last_t = t_us;

		if (_counter_seen && reset_counter != _counter) {
			clearSlot();  // it started over: seen still once more, it is trusted again
			clearWalk();
			_needs_restart = false;
			_still = 0;
		}

		_counter = reset_counter;
		_counter_seen = true;

		if (!(std::isfinite(vx) && std::isfinite(vy) && std::isfinite(vz))) {
			return;
		}

		if (_n > 0 && (t_us < _slot_t || t_us - _slot_t >= SLOT_US)) {
			closeSlot();  // this sample starts the next slot
		}

		if (_n == 0) {
			_slot_t = t_us;
			_rest = true;
		}

		_sum[0] += vx;
		_sum[1] += vy;
		_sum[2] += vz;
		_rest = _rest && at_rest;
		++_n;
	}

	/** Every tick: a VIO that went silent is no longer fused, so it no longer blocks; what comes
	 * back is a new start. */
	void tick(uint64_t now_us)
	{
		if (now_us > _last_t && now_us - _last_t > SILENT_US) {
			reset();
		}
	}

	/** Not trusted from now until it restarts (a runaway caught another way). */
	void distrust()
	{
		_moving = _needs_restart = true;
		_still = 0;
	}

	/** Arming is blocked. */
	bool moving() const { return _moving; }

	/** ... and standing still will not lift it: the VIO has to restart. */
	bool needsRestart() const { return _needs_restart; }

	/** The VIO's mean speed over the last slot at rest, m/s. */
	float speed() const { return _speed; }

	void reset()
	{
		_moving = _needs_restart = _counter_seen = false;
		_still = 0;
		_speed = 0.f;
		clearSlot();
		clearWalk();
	}

private:
	void closeSlot()
	{
		if (_rest && _n >= MIN_SAMPLES) {  // else moved by hand or too few fixes: no proof either way
			float walk[3] {0.f, 0.f, 0.f};

			for (int i = 0; i < 3; i++) {
				_walk[_head][i] = _sum[i] / static_cast<float>(_n);

				for (int k = 0; k < WALK_SLOTS; k++) {
					walk[i] += _walk[k][i];
				}
			}

			_speed = norm(_walk[_head]);
			_head = (_head + 1) % WALK_SLOTS;

			if (_limit > 0.f && (_speed > _limit || norm(walk) > _limit)) {
				distrust();

			} else if (_moving && !_needs_restart && ++_still >= STILL_SLOTS) {
				_moving = false;
				_still = 0;
			}
		}

		clearSlot();
	}

	static float norm(const float (&v)[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

	void clearSlot()
	{
		_n = 0;
		_sum[0] = _sum[1] = _sum[2] = 0.f;
	}

	void clearWalk()
	{
		for (auto &slot : _walk) {
			slot[0] = slot[1] = slot[2] = 0.f;
		}
	}

	float _limit{0.f};
	float _sum[3] {0.f, 0.f, 0.f};  // the slot's velocity sum: noise averages out, a runaway does not
	float _walk[WALK_SLOTS][3] {};  // the last slots' means, m/s over 1 s and so metres
	int _head{0};
	int _n{0};
	bool _rest{true};               // at rest through the whole slot so far
	uint64_t _slot_t{0};
	uint64_t _last_t{0};
	int _still{0};
	float _speed{0.f};
	bool _moving{false};
	bool _needs_restart{false};
	uint8_t _counter{0};
	bool _counter_seen{false};
};

class Watchdog
{
public:
	Watchdog() = default;
	explicit Watchdog(const WatchdogLimits &limits) : _limits(limits) {}

	void setLimits(const WatchdogLimits &limits) { _limits = limits; }
	const WatchdogLimits &limits() const { return _limits; }

	/** First reason the policy must stop this tick, in fixed priority order. */
	Trip check(const WatchdogInputs &in) const
	{
		if (in.test_fault) {
			return Trip::TestFault;
		}

		if (!in.xy_valid || !in.z_valid || !in.v_xy_valid) {
			return Trip::EstimateInvalid;
		}

		if (in.now_us < in.estimate_timestamp_us
		    || in.now_us - in.estimate_timestamp_us > _limits.estimate_timeout_us) {
			return Trip::EstimateStale;
		}

		if (_limits.max_fix_frozen_s > 0.f && !(in.fix_frozen_s < _limits.max_fix_frozen_s)) {
			return Trip::EstimateFrozen;
		}

		if (in.fix_runaway) {
			return Trip::EstimateRunaway;
		}

		if (in.blind_close) {
			return Trip::BlindClose;
		}

		if (in.guard_spent) {
			return Trip::GuardCap;
		}

		if (in.height_walk) {
			return Trip::HeightWalk;
		}

		if (!(in.tilt_rad <= _limits.max_tilt_rad)) {  // also catches NaN
			return Trip::Tilt;
		}

		if (!(in.position_error_m <= _limits.max_position_error_m)) {
			return Trip::PositionError;
		}

		return Trip::None;
	}

	/** Feed every local-position sample: a changed xy reset counter starts the hold-off. */
	void noteReset(uint8_t xy_reset_counter, uint64_t now_us)
	{
		if (_reset_counter_seen && xy_reset_counter != _reset_counter) {
			_last_reset_us = now_us;
			_reset_seen = true;
		}

		_reset_counter = xy_reset_counter;
		_reset_counter_seen = true;
	}

	/** True while entry is refused because of a recent estimator reset. */
	bool inResetHoldoff(uint64_t now_us) const
	{
		return _reset_seen && _limits.reset_holdoff_us > 0 && now_us >= _last_reset_us
		       && now_us - _last_reset_us < _limits.reset_holdoff_us;
	}

	/** Seconds since the last estimator reset, or a negative value when none was seen. */
	float resetAge(uint64_t now_us) const
	{
		if (!_reset_seen || now_us < _last_reset_us) {
			return -1.f;
		}

		return static_cast<float>(now_us - _last_reset_us) * 1e-6f;
	}

	/** Entry is allowed when nothing is latched, no reset hold-off is running, and the same
	 * checks pass with zero hold error. */
	bool mayEnter(WatchdogInputs in) const
	{
		if (_latched != Trip::None || inResetHoldoff(in.now_us)) {
			return false;
		}

		in.position_error_m = 0.f;
		return check(in) == Trip::None;
	}

	void latch(Trip trip) { if (trip != Trip::None) { _latched = trip; } }
	void clearLatch() { _latched = Trip::None; }
	Trip latched() const { return _latched; }

	static const char *name(Trip trip)
	{
		switch (trip) {
		case Trip::None: return "none";

		case Trip::TestFault: return "test_fault";

		case Trip::EstimateInvalid: return "estimate_invalid";

		case Trip::EstimateStale: return "estimate_stale";

		case Trip::Tilt: return "tilt";

		case Trip::PositionError: return "position_error";

		case Trip::EstimateReset: return "estimate_reset";

		case Trip::Landed: return "landed";

		case Trip::RangeLost: return "range_lost";

		case Trip::EstimateFrozen: return "estimate_frozen";

		case Trip::EstimateRunaway: return "estimate_runaway";

		case Trip::BlindClose: return "blind_close";

		case Trip::GuardCap: return "guard_cap";

		case Trip::HeightWalk: return "height_walk";
		}

		return "unknown";
	}

	/** The same reason in plain words for the pilot, with the parameter that sets the limit.
	 * The ground-station message puts it after the code ("watchdog trip: tilt (tilted past
	 * SH_WD_TILT)"), so scripts that match the code keep working. PX4 caps a mavlink_log text
	 * at 126 characters; test_watchdog.cpp keeps every message inside that. */
	static const char *reason(Trip trip)
	{
		switch (trip) {
		case Trip::None: return "no trip";

		case Trip::TestFault: return "test fault set by SH_TEST_FAULT";

		case Trip::EstimateInvalid: return "PX4 marked the position estimate invalid";

		case Trip::EstimateStale: return "no position estimate for SH_WD_EST_TO";

		case Trip::Tilt: return "tilted past SH_WD_TILT";

		case Trip::PositionError: return "drifted past SH_WD_POS_ERR from the hold point";

		case Trip::EstimateReset: return "position estimate just reset, see SH_RST_HOLD";

		case Trip::Landed: return "on the ground";

		case Trip::RangeLost: return "rangefinder lost while holding on it alone";

		case Trip::EstimateFrozen: return "position fix stopped moving for SH_WD_FRZ_T";

		case Trip::EstimateRunaway: return "VIO velocity ran off from the IMU's (SH_WD_VIO_DV or _SLOW_DV)";

		case Trip::BlindClose: return "no position fix, and closer to the wall than SH_WALL_MIN";

		case Trip::GuardCap: return "camera and rangefinder disagree by more than SH_SHIFT_MAX";

		case Trip::HeightWalk: return "VIO height walked off from the barometer's, past SH_WD_BARO_DZ";
		}

		return "unknown";
	}

private:
	WatchdogLimits _limits{};
	Trip _latched{Trip::None};
	uint8_t _reset_counter{0};
	bool _reset_counter_seen{false};
	bool _reset_seen{false};
	uint64_t _last_reset_us{0};
};

} // namespace structure_hold
