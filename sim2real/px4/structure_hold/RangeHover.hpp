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
 * It still drifts along the wall as the IMU's own error grows, slowly.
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
	static constexpr int LAG_S = 8;  // a runaway is caught 2 to 6 s in; 8 s is before it

	/**
	 * One tick. ``body_z_ned`` is the third column of the body-to-NED rotation, ``good``
	 * whether the position estimate is valid and fresh (frozen otherwise).
	 */
	void update(const float body_z_ned[3], float dt, bool good)
	{
		// Once a second, what the lean was: the range hover after a VIO runaway starts from
		// the lean of LAG_S ago, before the vehicle chased the runaway (and EKF2 tilted to
		// follow it), not the lean it learned while doing so.
		if (dt > 0.f && _have) {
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

	/** The lean of about LAG_S seconds ago (the oldest one kept while fewer have been):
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
	 * error, up to 18 m/s along the wall, so there is no velocity then: the lean alone.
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

struct RangeHoverGains {
	// Sized on tests/test_range_hover.cpp's point mass (0.15 s tilt lag, 20 Hz range): a
	// 4 m/s wind into the wall with no feed-forward at all comes no closer than 0.58 m from
	// a 1 m reference, and 3 cm of range noise moves the vehicle about 3 cm.
	float kp{2.5f};              // m/s^2 per m of distance error
	float kd{3.0f};              // m/s^2 per m/s of range rate
	float ki{1.0f};              // m/s^2 per m s
	float max_correction{3.f};   // m/s^2, on top of the feed-forward
	float max_integral{1.5f};    // m/s^2
	// How fast the readings correct the distance (1/s) and its rate (1/s^2): both poles at
	// 5 rad/s. Slower poles pass less of the dust and more of an accelerometer's error: 0.3
	// m/s^2 of it costs 0.12 m/s of rate here. One reading counts for ``obs_max_m`` at most, so
	// a return off dust that got through the spike gate is not a wall that jumped.
	float obs_dist{10.f};
	float obs_rate{25.f};
	float obs_max_m{0.1f};
	float max_sample_gap_s{0.5f};  // after a longer gap the reading is taken as it is
	float kv{2.0f};              // m/s^2 per m/s along the wall
	float max_brake{1.5f};       // m/s^2, along the wall
};

class RangeHover
{
public:
	void setGains(const RangeHoverGains &gains) { _gains = gains; }
	const RangeHoverGains &gains() const { return _gains; }

	/**
	 * Begin at the measured perpendicular distance ``wall_m``; the reference is that, but
	 * never under ``min_standoff_m``. ``ff_n`` / ``ff_t`` are the wind feed-forward along
	 * the wall normal (toward the wall) and along the wall, ``v_n`` the speed toward the wall
	 * (InertialVelocity's).
	 */
	void start(float wall_m, float min_standoff_m, float ff_n, float ff_t, float v_n = 0.f)
	{
		_ref_m = wall_m > min_standoff_m ? wall_m : min_standoff_m;
		_ff_n = std::isfinite(ff_n) ? ff_n : 0.f;
		_ff_t = std::isfinite(ff_t) ? ff_t : 0.f;
		_integral = 0.f;
		_rate = std::isfinite(v_n) ? -v_n : 0.f;
		_dist_m = wall_m;
		_last_sample_us = 0;
		_active = true;
	}

	void stop() { _active = false; }
	bool active() const { return _active; }

	/**
	 * One control tick of ``dt`` seconds. ``wall_m`` is this tick's measured perpendicular
	 * distance, or NaN without a usable reading; ``sample_us`` the reading's own timestamp
	 * (each reading counts once); ``accel_n`` the IMU's acceleration toward the wall, without
	 * gravity. Without a reading the integral does not move. Returns the acceleration along the
	 * wall normal, toward the wall positive.
	 */
	float step(float wall_m, uint64_t sample_us, float dt, float accel_n = 0.f)
	{
		if (!_active) {
			return 0.f;
		}

		if (dt > 0.f) {
			_rate -= std::isfinite(accel_n) ? accel_n * dt : 0.f;
			_dist_m += _rate * dt;
		}

		const bool reading = std::isfinite(wall_m);

		if (reading && sample_us != _last_sample_us) {
			const float gap_s = _last_sample_us == 0 || sample_us < _last_sample_us ? -1.f
					    : static_cast<float>(sample_us - _last_sample_us) * 1e-6f;

			if (gap_s > 0.f && gap_s <= _gains.max_sample_gap_s) {
				const float off = clamp(wall_m - _dist_m, _gains.obs_max_m);
				const float k = gap_s / (1.f + _gains.obs_dist * gap_s);
				_dist_m += _gains.obs_dist * k * off;
				_rate += _gains.obs_rate * k * off;

			} else {
				_dist_m = wall_m;
			}

			_last_sample_us = sample_us;
		}

		if (reading && dt > 0.f) {
			_integral = clamp(_integral + _gains.ki * error() * dt, _gains.max_integral);
		}

		const float correction = clamp(_gains.kp * error() + _gains.kd * _rate + _integral, _gains.max_correction);
		return _ff_n + correction;
	}

	float reference() const { return _ref_m; }
	float error() const { return _dist_m - _ref_m; }
	/** The distance to the wall now, from the readings and the IMU between them. */
	float distance() const { return _dist_m; }
	float rate() const { return _rate; }
	float integral() const { return _integral; }
	/** The acceleration along the wall for the speed along it (m/s, InertialVelocity's). */
	float alongWall(float v_t) const
	{
		return _ff_t - (std::isfinite(v_t) ? clamp(_gains.kv * v_t, _gains.max_brake) : 0.f);
	}

private:
	static float clamp(float v, float lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

	RangeHoverGains _gains{};
	bool _active{false};
	float _ref_m{0.f};
	float _ff_n{0.f};
	float _ff_t{0.f};
	float _integral{0.f};
	float _rate{0.f};    // of the distance, away from the wall positive
	float _dist_m{0.f};
	uint64_t _last_sample_us{0};
};

} // namespace structure_hold
