/**
 * Structure Hover on the rangefinder alone (SH_HB_RANGE): what keeps the vehicle off the
 * wall once the horizontal position estimate is gone.
 *
 * The decided handback order (Handback.hpp) goes to Altitude mode when EKF2 has no
 * horizontal position: height held, attitude level, nothing holding the vehicle off the
 * wall. On the 8 s link-loss field fault next to a wall in a 4 m/s wind blowing into it
 * (docs/field-faults.md) the wind then pushed the vehicle into the wall. Two things still
 * work when the position is gone: the forward rangefinder measures the wall, and the tilt
 * the vehicle needed to hold station while it still had an estimate is the wind it was
 * leaning into. This controller turns both into a horizontal acceleration setpoint for
 * PX4's own position controller, which holds the height as it does in Altitude mode and
 * needs no horizontal estimate for an acceleration-only xy setpoint:
 *
 *     along the wall normal n:  a_n = ff_n + clamp(kp e + kd de/dt + I)
 *     along the wall:           a_t = ff_t - clamp(kv v_t)
 *
 * where e = wall - ref is positive when the vehicle is farther from the wall than the
 * reference (so a positive a_n accelerates it toward the wall), I is the integral of
 * ki e, and ref is the distance when the range hover began, never under the minimum standoff
 * (SH_WALL_MIN). The distance and its rate come from the readings and the IMU together: the
 * acceleration along the normal carries both from one reading to the next, and each reading
 * corrects them. Until 2026-12-25 the rate was the difference of successive readings, and in dust
 * (5 cm of noise, one reading in three missing or thrown out) that shook the vehicle at 0.3 to
 * 0.8 m/s, which PX4's position loop then inherited (docs/combined-faults.md).
 *
 * Nothing measures drift along the wall, but the IMU still says how the speed changes: v_t is
 * the last speed the estimate knew plus the IMU's accelerations since (InertialVelocity). That
 * is worth a few seconds, which is what it takes to stop. Until 2026-12-25 this axis had the
 * wind feed-forward alone, and a camera that froze in the middle of a pass left the vehicle
 * sliding on along the wall, faster and faster: 35 to 56 m in 20 s (docs/combined-faults.md).
 * It still drifts along the wall as the IMU's own error grows, slowly. After a VIO that ran
 * away, whose doing is in EKF2's accelerations, the speed is CleanInertial's (docs/slow-drift.md).
 *
 * The feed-forward (WindFeedForward) is the horizontal specific force of the thrust,
 * -g (R02, R12) / R22 in NED, low-passed while the estimate is good and frozen once it is
 * not, so the lean of a vehicle braking on a dead-reckoned estimate does not count as wind.
 *
 * Plain C++, no PX4 headers, so tests/test_range_hover.cpp runs it in a bare g++ build.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace structure_hold
{

/** Low-passed horizontal specific force of the thrust, NED, m/s^2: the wind the vehicle
 * leans into while it holds station. */
class WindFeedForward
{
public:
	static constexpr float GRAVITY = 9.80665f;
	static constexpr float TAU_S = 2.f;  // long against a gust, short against a wind shift
	static constexpr float MAX_ACCEL = 5.f;  // about 27 deg of lean; more is not wind
	static constexpr int LAG_S = 8;  // a runaway is caught 2 to 8 s in; 8 s is before it

	/**
	 * One tick. ``body_z_ned`` is the third column of the body-to-NED rotation, ``good``
	 * whether the position estimate is valid and fresh (frozen otherwise).
	 */
	void update(const float body_z_ned[3], float dt, bool good)
	{
		// Once a second, what the lean was: the range hover after a VIO runaway starts from
		// the lean of LAG_S ago, before the vehicle chased the runaway (and EKF2 tilted to
		// follow it), not the lean it learned while doing so. From the alarm on nothing is added:
		// a hover that asks ten seconds later must not get the chase either.
		if (dt > 0.f && _have && good) {
			_since_push += dt;

			if (_since_push >= 1.f) {
				_since_push = 0.f;
				_hist[_hist_head][0] = _a[0];
				_hist[_hist_head][1] = _a[1];
				_hist_head = (_hist_head + 1) % (LAG_S + 1);
				_hist_n = _hist_n < LAG_S + 1 ? _hist_n + 1 : _hist_n;
			}
		}

		if (!good || !(dt > 0.f) || !(body_z_ned[2] > 0.5f)) {  // frozen, or tilted past 60 deg
			return;
		}

		const float ax = clamp(-GRAVITY * body_z_ned[0] / body_z_ned[2], MAX_ACCEL);
		const float ay = clamp(-GRAVITY * body_z_ned[1] / body_z_ned[2], MAX_ACCEL);

		if (!std::isfinite(ax) || !std::isfinite(ay)) {
			return;
		}

		if (!_have) {
			_a[0] = ax;
			_a[1] = ay;
			_have = true;
			return;
		}

		const float k = dt / (TAU_S + dt);
		_a[0] += (ax - _a[0]) * k;
		_a[1] += (ay - _a[1]) * k;
	}

	void reset() { _a[0] = _a[1] = 0.f; _have = false; _hist_n = 0; _hist_head = 0; _since_push = 0.f; }

	/** The lean of LAG_S seconds before the estimate was last good (the oldest one kept while fewer have been):
	 * ``a[0]`` north, ``a[1]`` east. False while there is none. */
	bool lagged(float a[2]) const
	{
		if (!_have) {
			return false;
		}

		if (_hist_n == 0) {
			a[0] = _a[0];
			a[1] = _a[1];
			return true;
		}

		const int oldest = _hist_n < LAG_S + 1 ? 0 : _hist_head;
		a[0] = _hist[oldest][0];
		a[1] = _hist[oldest][1];
		return true;
	}
	bool valid() const { return _have; }
	float x() const { return _a[0]; }
	float y() const { return _a[1]; }

private:
	static float clamp(float v, float lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

	float _a[2] {0.f, 0.f};
	bool _have{false};
	float _hist[LAG_S + 1][2] {};
	int _hist_head{0};
	int _hist_n{0};
	float _since_push{0.f};
};

/** Horizontal velocity that outlives the position estimate, NED, m/s: the IMU's accelerations
 * added up, drawn slowly to the estimate's velocity while that is good and to zero once it is
 * not (an accelerometer's error must not grow for ever). */
class InertialVelocity
{
public:
	// Slow against a frozen fix or a VIO running away, which spoil the estimate's velocity for
	// one to three seconds before they are caught; fast against the IMU's own drift.
	static constexpr float TAU_GOOD_S = 5.f;
	static constexpr float TAU_ALONE_S = 6.f;

	/**
	 * One tick: the earth-frame acceleration without gravity, and the estimate's velocity.
	 * ``runaway``: a VIO that ran away has turned EKF2's tilt, and gravity shows up in that
	 * acceleration (0.2 to 1 m/s^2 in Gazebo). Braking on it pushed the wrong way and fed the
	 * error, up to 18 m/s along the wall, so there is no velocity then. CleanInertial has one.
	 */
	void update(const float a_ned[2], const float v_ned[2], float dt, bool good, bool runaway = false)
	{
		if (runaway) {
			reset();
			return;
		}

		if (!(dt > 0.f)) {
			return;
		}

		for (int i = 0; i < 2; i++) {
			const bool pull = good && std::isfinite(v_ned[i]);

			if (!_have && pull) {
				_v[i] = v_ned[i];

			} else {
				const float a = std::isfinite(a_ned[i]) ? a_ned[i] : 0.f;
				const float tau = pull ? TAU_GOOD_S : TAU_ALONE_S;
				_v[i] += a * dt + ((pull ? v_ned[i] : 0.f) - _v[i]) * (dt / (tau + dt));
			}
		}

		_have = _have || good;
	}

	void reset() { _v[0] = _v[1] = 0.f; _have = false; }
	float x() const { return _v[0]; }
	float y() const { return _v[1]; }

private:
	float _v[2] {0.f, 0.f};
	bool _have{false};
};

/**
 * The wall in front, kept up all the time a module mode flies: its distance and how fast that
 * changes, from the forward rangefinder and the IMU together. The IMU's acceleration along the
 * wall normal carries both from one reading to the next, and each reading of the wall corrects
 * them.
 *
 * What a reading is of is judged against that distance, not against the reading before it:
 *
 * - within TRACK_GATE_M of where the wall should be now: the wall. It counts for obs_max_m at
 *   most, so a return off dust that is only a little short does little.
 * - anything else is dust until TRACK_VOTES readings speak for the same other distance with
 *   none of the wall between them. Then the beam is on another surface (glass it now goes
 *   through, a column): the distance goes on as it was, and only where the surface lies is
 *   new. The wall itself, seen again, always takes over at once.
 *
 * Until 2026-12-31 the range hover began at whatever reading it met first and took two that
 * agreed for a new surface. A burst of dust gave it both, and it chased the wall it then saw
 * "moving away" until it hit it (docs/range-hover-dust.md). It runs before the alarm too, so
 * the hover starts from the distance and speed of a second's readings, not of one.
 *
 * With no wall reading for TRACK_LOST_US the distance is forgotten and found again by votes.
 */
class WallTrack
{
public:
	static constexpr float TRACK_GATE_M = 0.3f;  // six times a rangefinder's noise in dust
	static constexpr float TRACK_AGREE_M = 0.15f;
	static constexpr int TRACK_VOTES = 4;
	static constexpr uint64_t TRACK_SEEING_US = 200000;  // the wall guard's own freshness
	static constexpr uint64_t TRACK_LOST_US = 1000000;
	// How fast the readings correct the distance (1/s) and its rate (1/s^2): both poles at
	// 5 rad/s. Slower poles pass less of the dust and more of an accelerometer's error: 0.3
	// m/s^2 of it costs 0.12 m/s of rate here.
	static constexpr float OBS_DIST = 10.f;
	static constexpr float OBS_RATE = 25.f;
	static constexpr float OBS_MAX_M = 0.1f;
	// The same again, both poles at 0.5 rad/s: slow enough that it is the IMU's word for some
	// seconds, and it learns an IMU that is a little off (0.05 m/s^2 is 0.2 m). On a stuck
	// rangefinder the hover soon pushes with more than 0.5 m/s^2. 268 range hovers in Gazebo on a
	// healthy one came to 0.3 m (0.6 m after the worst runaways of older builds).
	static constexpr float SLOW_POLE = 0.5f;
	static constexpr float STUCK_M = 0.6f;
	// Sooner when the sensor says the very same thing all the while: a hover that leans on an
	// error that never goes is at the wall before the 0.6 m are up.
	static constexpr float SAME_M = 0.005f;
	static constexpr uint64_t SAME_US = 500000;
	static constexpr float SAME_STUCK_M = 0.15f;
	static constexpr uint64_t UNMOVED_US = 2000000;

	void reset() { *this = WallTrack{}; }

	/**
	 * One tick of ``dt`` seconds at ``now_us``. ``wall_m`` is the newest measured perpendicular
	 * distance, or NaN without a usable reading; ``sample_us`` the reading's own timestamp (each
	 * counts once); ``accel_n`` the IMU's acceleration toward the wall, without gravity; ``raw_m``
	 * the reading as the sensor gave it, before the lean was taken out (default: ``wall_m``).
	 */
	void update(float wall_m, uint64_t sample_us, uint64_t now_us, float dt, float accel_n, float raw_m = NAN)
	{
		if (_valid && dt > 0.f) {
			_rate -= std::isfinite(accel_n) ? accel_n * dt : 0.f;
			_dist_m += _rate * dt;
			_slow_rate -= std::isfinite(accel_n) ? accel_n * dt : 0.f;
			_slow_m += _slow_rate * dt;
			const float off = apart();
			_slow_m -= 2.f * SLOW_POLE * off * dt;
			_slow_rate -= SLOW_POLE * SLOW_POLE * off * dt;
		}

		if (_valid && now_us > _seen_us + TRACK_LOST_US) {
			_valid = false;
			_votes = 0;
		}

		if (!std::isfinite(wall_m) || sample_us == _sample_us) {
			return;
		}

		_sample_us = sample_us;
		const float raw = std::isfinite(raw_m) ? raw_m : wall_m;

		if (!(std::fabs(raw - _same_m) <= SAME_M)) {
			_same_m = raw;
			_same_apart_m = apart();
			_same_us = sample_us;
		}

		if (_valid) {
			// The surface seen last, or the first one again, whichever is nearer.
			const float off_last = wall_m - _dist_m - _surface_m, off_first = wall_m - _dist_m;
			const bool first = std::fabs(off_first) < std::fabs(off_last);
			const float off = first ? off_first : off_last;

			if (std::fabs(off) <= TRACK_GATE_M) {
				if (first) { _surface_m = 0.f; }

				const float gap_s = sample_us > _seen_us ? static_cast<float>(sample_us - _seen_us) * 1e-6f : 0.f;
				const float k = gap_s / (1.f + OBS_DIST * gap_s);
				const float used = off < -OBS_MAX_M ? -OBS_MAX_M : (off > OBS_MAX_M ? OBS_MAX_M : off);
				_dist_m += OBS_DIST * k * used;
				_rate += OBS_RATE * k * used;
				_seen_us = sample_us;
				_votes = 0;
				return;
			}
		}

		if (_votes > 0 && std::fabs(wall_m - _other_m) <= TRACK_AGREE_M) {
			++_votes;

		} else if (_votes <= 1) {
			_votes = 1;

		} else {
			--_votes;  // one stray reading does not undo the others
			return;
		}

		_other_m = wall_m;

		if (_votes >= TRACK_VOTES) {
			if (_valid) {
				_surface_m = wall_m - _dist_m;

			} else {
				_dist_m = wall_m;
				_rate = _surface_m = 0.f;
				_valid = true;
				hold();
			}

			_seen_us = sample_us;
			_votes = 0;
		}
	}

	/** The surface seen now is the one to keep the distance to from here on. */
	void hold()
	{
		_dist_m += _surface_m;
		_surface_m = 0.f;
		_slow_m = _dist_m;
		_slow_rate = _rate;
		_same_apart_m = 0.f;
		_same_us = _sample_us;
	}

	bool valid() const { return _valid; }
	/** A reading of the wall (or of the surface in front) backs the distance now. */
	bool seeing(uint64_t now_us) const { return _valid && now_us <= _seen_us + TRACK_SEEING_US; }
	/** When the last such reading was taken. */
	uint64_t seenAt() const { return _seen_us; }
	/** The distance to the surface seen at hold(), carried through whatever the beam met since. */
	float distance() const { return _dist_m; }
	/** The distance to the surface the beam is on now. */
	float nearest() const { return _dist_m + _surface_m; }
	float rate() const { return _rate; }
	/** How far the vehicle has gone away from the wall, by the IMU, without the distance growing
	 * with it (toward it: negative), m: near 0 on a wall that is really measured. Since hold(). */
	float apart() const { return _slow_m - _dist_m; }
	/** The readings do not go with the vehicle: a rangefinder stuck on one distance. Only as good
	 * as the acceleration given to update(). */
	bool stuck() const
	{
		return (_valid && std::fabs(apart()) > STUCK_M)
		       || (same(SAME_US) && std::fabs(apart() - _same_apart_m) > SAME_STUCK_M);
	}
	/** The reading has stood still for two seconds: a very calm hover, or a stuck rangefinder on
	 * which nothing pushes. Moving a little tells. */
	bool unmoved() const { return same(UNMOVED_US); }

private:
	bool same(uint64_t us) const { return _valid && _sample_us >= _same_us + us; }

	bool _valid{false};
	float _dist_m{0.f};
	float _rate{0.f};       // of the distance, away from the wall positive
	float _surface_m{0.f};  // the surface the beam is on, behind the one the distance is to
	float _slow_m{0.f};     // the distance and its rate by the IMU, led by _dist_m only slowly
	float _slow_rate{0.f};
	float _same_m{0.f};     // the reading has been this since _same_us
	float _same_apart_m{0.f};
	uint64_t _same_us{0};
	uint64_t _sample_us{0};
	uint64_t _seen_us{0};
	float _other_m{0.f};    // the other distance the readings speak for
	int _votes{0};
};

struct RangeHoverGains {
	// Sized on tests/test_range_hover.cpp's point mass (0.15 s tilt lag, 20 Hz range): a
	// 4 m/s wind into the wall with no feed-forward at all comes no closer than 0.58 m from
	// a 1 m reference, and 3 cm of range noise moves the vehicle about 3 cm.
	float kp{2.5f};              // m/s^2 per m of distance error
	float kd{3.0f};              // m/s^2 per m/s of range rate
	float ki{1.0f};              // m/s^2 per m s
	float max_correction{3.f};   // m/s^2, on top of the feed-forward
	float max_integral{1.5f};    // m/s^2
	float kv{2.0f};              // m/s^2 per m/s along the wall
	float max_brake{1.5f};       // m/s^2, along the wall
	float test_push{0.5f};       // m/s^2, back from the wall, and none toward it, while the reading stands still
};

class RangeHover
{
public:
	void setGains(const RangeHoverGains &gains) { _gains = gains; }
	const RangeHoverGains &gains() const { return _gains; }

	/**
	 * Begin at the distance of ``track``, which holds on to the surface it sees now; the
	 * reference is that distance, but never under ``min_standoff_m``. ``ff_n`` / ``ff_t`` are
	 * the wind feed-forward along the wall normal (toward the wall) and along the wall.
	 */
	void start(WallTrack &track, float min_standoff_m, float ff_n, float ff_t)
	{
		track.hold();
		_min_m = min_standoff_m;
		_ref_m = track.distance() > min_standoff_m ? track.distance() : min_standoff_m;
		_error_m = track.distance() - _ref_m;
		_ff_n = std::isfinite(ff_n) ? ff_n : 0.f;
		_ff_t = std::isfinite(ff_t) ? ff_t : 0.f;
		_integral = 0.f;
		_active = true;
	}

	void stop() { _active = false; }
	bool active() const { return _active; }

	/**
	 * One control tick of ``dt`` seconds. Without a reading (``seeing`` false) the integral does
	 * not move. Returns the acceleration along the wall normal, toward the wall positive.
	 */
	float step(const WallTrack &track, bool seeing, float dt)
	{
		if (!_active) {
			return 0.f;
		}

		// The distance to keep is to the surface it started from; one that stands nearer (a
		// column, a door left open) is kept at the minimum standoff all the same.
		const float kept = track.distance() - _ref_m, room = track.nearest() - _min_m;
		_error_m = kept < room ? kept : room;

		if (seeing && dt > 0.f) {
			_integral = clamp(_integral + _gains.ki * _error_m * dt, _gains.max_integral);
		}

		const float a = clamp(_gains.kp * _error_m + _gains.kd * track.rate() + _integral, _gains.max_correction);
		return _ff_n + (track.unmoved() ? (a < 0.f ? a : 0.f) - _gains.test_push : a);
	}

	float reference() const { return _ref_m; }
	float error() const { return _error_m; }
	float integral() const { return _integral; }
	/** The acceleration along the wall for the speed along it (m/s, InertialVelocity's, or
	 * CleanInertial's after a runaway) and how far that speed is trusted, 1 to 0. */
	float alongWall(float v_t, float trust = 1.f) const
	{
		return _ff_t - (std::isfinite(v_t) ? trust * clamp(_gains.kv * v_t, _gains.max_brake) : 0.f);
	}

private:
	static float clamp(float v, float lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

	RangeHoverGains _gains{};
	bool _active{false};
	float _min_m{0.f};
	float _ref_m{0.f};
	float _error_m{0.f};
	float _ff_n{0.f};
	float _ff_t{0.f};
	float _integral{0.f};
};

} // namespace structure_hold
