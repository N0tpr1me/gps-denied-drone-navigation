// Unit tests for Structure Hover on the rangefinder alone (RangeHover.hpp). No PX4 tree:
//   g++ -std=c++14 -O2 -Wall -Wextra -Werror -I../structure_hold test_range_hover.cpp && ./a.out
// (CI adds PX4's stricter warnings: -Wshadow -Wdouble-promotion -Wfloat-equal.)
//
// The closed-loop cases fly a 1D point mass along the wall normal: the commanded
// acceleration reaches the vehicle through a 0.15 s lag (PX4's tilt response), air drag
// pulls it toward the wind speed, and the range comes at 20 Hz. They check the property the
// controller exists for: the vehicle stays off the wall and settles back to the reference.

#include "RangeHover.hpp"
#include "WallGuard.hpp"

#include <cmath>
#include <cstdio>

using namespace structure_hold;

static int failures = 0;

#define CHECK(cond)                                                                 \
	do {                                                                        \
		if (!(cond)) {                                                      \
			std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
			++failures;                                                 \
		}                                                                   \
	} while (0)

static bool near(float a, float b, float tol = 1e-4f) { return std::fabs(a - b) <= tol; }

struct FlightResult {
	float min_wall_m;
	float max_wall_m;
	float final_wall_m;
};

/**
 * Fly ``seconds`` at 100 Hz from ``wall0_m`` with velocity ``v0`` (toward the wall
 * positive). ``wind_toward_mps`` is the wind speed along the normal; drag ``drag`` 1/s pulls
 * the vehicle's velocity toward it, so holding station takes an acceleration of
 * -drag * wind away from the wall. ``ff_n`` is the feed-forward the controller is given,
 * ``imu_bias`` the accelerometer's error toward the wall. ``speed_seen``: the controller is
 * told the speed at the start.
 */
static FlightResult fly(float wall0_m, float v0, float wind_toward_mps, float ff_n, float seconds,
			float min_standoff_m = 0.7f, float drag = 0.35f, float imu_bias = 0.f,
			bool speed_seen = true)
{
	RangeHover h;
	h.start(wall0_m, min_standoff_m, ff_n, 0.f, speed_seen ? v0 : 0.f);
	const float dt = 0.01f;
	float wall = wall0_m, v = v0, a_lag = ff_n, acc = 0.f;
	uint64_t t_us = 1000000, last_reading_us = 0;
	FlightResult r{wall, wall, wall};

	for (int i = 0; i < static_cast<int>(seconds / dt); i++) {
		t_us += 10000;

		if (t_us - last_reading_us >= 50000) {  // 20 Hz rangefinder
			last_reading_us = t_us;
		}

		const float a_cmd = h.step(wall, last_reading_us, dt, acc + imu_bias);
		a_lag += (a_cmd - a_lag) * (dt / (0.15f + dt));
		acc = a_lag + drag * (wind_toward_mps - v);
		v += acc * dt;
		wall -= v * dt;  // moving toward the wall shortens the distance
		r.min_wall_m = std::fmin(r.min_wall_m, wall);
		r.max_wall_m = std::fmax(r.max_wall_m, wall);
	}

	r.final_wall_m = wall;
	return r;
}

/** Uniform in (0, 1) and standard normal numbers from an explicit seed. */
struct Noise {
	uint32_t s;
	float uniform()
	{
		s = s * 1664525u + 1013904223u;
		return (static_cast<float>(s >> 8) + 0.5f) / 16777216.f;
	}
	float normal()
	{
		const float u = uniform();
		return std::sqrt(-2.f * std::log(u)) * std::cos(6.2831853f * uniform());
	}
};

/**
 * A minute in the dust of the Gazebo profiles (5 cm of noise on every reading, two in ten
 * missing, one in ten a short return off the dust), through the module's spike gate, with
 * the drone as Gazebo flies it: it follows a commanded tilt after 70 ms with an 80 ms lag,
 * and the rangefinder sits 0.24 m below the centre, so every tilt moves the reading too.
 * 4 m/s of wind with gusts of 1 m/s. ``speed_rms`` is the vehicle's own, from 5 s on.
 */
static FlightResult flyDust(uint32_t seed, float imu_bias, float &speed_rms)
{
	RangeHover h;
	WallGuard gate;
	WallGuardLimits limits{};
	limits.spike_gate_m = 0.25f;
	gate.setLimits(limits);
	Noise n{seed};
	const float dt = 0.012f, drag = 0.25f, ff = -drag * 4.f;
	h.start(1.f, 0.7f, ff, 0.f);
	float x = 1.f, v = 0.f, tilt = ff, acc = 0.f, gust = 0.f, held = 1.f, sum = 0.f;
	float queue[6] = {ff, ff, ff, ff, ff, ff};
	uint64_t t_us = 1000000, last_reading_us = t_us, next_us = t_us;
	gate.acceptWall(t_us, x);
	FlightResult r{x, x, x};
	int count = 0;

	for (int i = 0; i < 5000; i++) {
		t_us += 12000;
		const float seen = x + 0.24f * tilt / 9.81f;

		if (t_us >= next_us) {  // 20 Hz rangefinder
			next_us += 50000;
			const float u = n.uniform();

			if (u > 0.2f) {
				last_reading_us = t_us;
				held = u < 0.3f ? 0.1f + n.uniform() * (seen - 0.1f) : seen + 0.05f * n.normal();
			}
		}

		const bool usable = t_us - last_reading_us < 200000 && gate.acceptWall(last_reading_us, held);
		gust += -gust * dt / 2.f + std::sqrt(2.f * dt / 2.f) * n.normal();
		const float a_cmd = h.step(usable ? held : NAN, last_reading_us, dt, acc + imu_bias);
		const float delayed = queue[i % 6];
		queue[i % 6] = a_cmd;
		tilt += (delayed - tilt) * (dt / (0.08f + dt));
		acc = tilt + drag * (4.f + gust - v);
		v += acc * dt;
		x -= v * dt;
		r.min_wall_m = std::fmin(r.min_wall_m, seen);
		r.max_wall_m = std::fmax(r.max_wall_m, seen);

		if (i > 400) {
			sum += v * v;
			++count;
		}
	}

	r.final_wall_m = x;
	speed_rms = std::sqrt(sum / static_cast<float>(count));
	return r;
}

/**
 * The same point mass, calm, with the beam through glass for half of every second (2 m too
 * far, ``through_from_s`` on). ``tracked``: the readings go through RangeReference with no
 * estimate, as the module's range hover does since 2026-12-10; otherwise raw.
 */
static FlightResult flyGlass(bool tracked, float through_from_s)
{
	RangeHover h;
	RangeReference surface{};
	surface.setSpikeGate(0.25f);
	const float dt = 0.01f;
	float wall = 1.f, v = 0.f, a_lag = 0.f, held = NAN, acc = 0.f;
	uint64_t t_us = 1000000, last_reading_us = 0;
	FlightResult r{wall, wall, wall};

	for (int i = 0; i < 3000; i++) {  // 30 s
		const float t = static_cast<float>(i) * dt;
		t_us += 10000;

		if (t_us - last_reading_us >= 50000) {  // 20 Hz rangefinder
			last_reading_us = t_us;
			const bool through = t >= through_from_s && std::fmod(t - through_from_s, 1.f) < 0.5f;
			held = wall + (through ? 2.f : 0.f);

			if (tracked) {
				WallGuardOutput w{};
				w.range_ok = true;
				w.wall_m = held;
				w.clearance_m = held;
				surface.update(w, last_reading_us, NAN);
				float unused = 0.f;
				held = surface.error(w, unused) ? held - surface.surfaceOffset() : NAN;
			}

			if (i == 0) { h.start(held, 0.7f, 0.f, 0.f); }
		}

		const float a_cmd = h.step(held, last_reading_us, dt, acc);
		a_lag += (a_cmd - a_lag) * (dt / (0.15f + dt));
		acc = a_lag - 0.35f * v;
		v += acc * dt;
		wall -= v * dt;
		r.min_wall_m = std::fmin(r.min_wall_m, wall);
		r.max_wall_m = std::fmax(r.max_wall_m, wall);
	}

	r.final_wall_m = wall;
	return r;
}

int main()
{
	// Glass (a wet face, water): the beam reads 2 m too far half of the time. Raw, the range
	// hover closes the gap into the wall; through the surface memory it holds its 1 m, from
	// the face or from what is behind it at the start.
	{
		const FlightResult raw = flyGlass(false, 1.f);
		CHECK(raw.min_wall_m < 0.4f);  // the hazard: it reached the wall (prop radius 0.4 m)
		const FlightResult face = flyGlass(true, 1.f);
		CHECK(face.min_wall_m > 0.9f && face.max_wall_m < 1.1f);
		const FlightResult behind = flyGlass(true, 0.f);  // started with the beam through
		CHECK(behind.min_wall_m > 0.9f && behind.max_wall_m < 1.1f);
		std::printf("glass: raw closest %.2f m; tracked %.2f to %.2f m, started behind %.2f to %.2f m\n",
			    (double)raw.min_wall_m, (double)face.min_wall_m, (double)face.max_wall_m,
			    (double)behind.min_wall_m, (double)behind.max_wall_m);
	}

	// Reference: the distance at the start, never under the minimum standoff.
	{
		RangeHover h;
		h.start(1.2f, 0.7f, 0.f, 0.f);
		CHECK(h.active() && near(h.reference(), 1.2f));
		h.start(0.5f, 0.7f, 0.f, 0.f);
		CHECK(near(h.reference(), 0.7f) && near(h.error(), -0.2f));
		h.stop();
		CHECK(!h.active() && near(h.step(1.f, 1, 0.01f), 0.f));
	}

	// At the reference and still: the output is the feed-forward alone.
	{
		RangeHover h;
		h.start(1.f, 0.7f, -1.2f, 0.4f);
		CHECK(near(h.step(1.f, 1000, 0.01f), -1.2f) && near(h.alongWall(0.f), 0.4f));
		CHECK(near(h.step(1.f, 51000, 0.01f), -1.2f));
	}

	// Too close: accelerate away (negative); too far: toward (positive); clamped.
	{
		RangeHover h;
		h.start(1.f, 0.7f, 0.f, 0.f);
		CHECK(h.step(0.8f, 1000, 0.01f) < 0.f);
		h.start(1.f, 0.7f, 0.f, 0.f);
		CHECK(h.step(1.3f, 1000, 0.01f) > 0.f);
		h.start(1.f, 0.7f, 0.f, 0.f);
		CHECK(near(h.step(9.f, 1000, 0.01f), h.gains().max_correction));
	}

	// The rate: from the IMU between readings, corrected by the readings, each of them once.
	{
		RangeHover h;
		h.start(1.f, 0.7f, 0.f, 0.f, 0.3f);
		CHECK(near(h.rate(), -0.3f));  // the speed toward the wall at the start
		CHECK(h.step(1.f, 1000, 0.01f) < 0.f);  // closing in: away, at zero error

		h.start(1.f, 0.7f, 0.f, 0.f);
		h.step(1.f, 1000, 0.01f);

		for (int k = 0; k < 10; k++) { h.step(NAN, 1000, 0.01f, 1.f); }  // 0.1 s at 1 m/s^2

		CHECK(near(h.rate(), -0.1f, 1e-3f) && h.error() < 0.f);
		const float rate = h.rate();
		h.step(0.9f, 101000, 0.f);
		CHECK(h.rate() < rate);  // closer than carried: faster than thought
		const float corrected = h.rate();
		h.step(0.9f, 101000, 0.f);
		CHECK(near(h.rate(), corrected));  // the same reading again: nothing
		// After a long gap the reading is taken as it is, and the rate stays the IMU's.
		h.step(1.2f, 101000 + 2000000, 0.f);
		CHECK(near(h.error(), 0.2f) && near(h.rate(), corrected));
		// A NaN acceleration does no harm.
		h.step(NAN, 101000 + 2000000, 0.01f, NAN);
		CHECK(near(h.rate(), corrected));
	}

	// Without a reading the integral does not move, and it is clamped.
	{
		RangeHover h;
		h.start(1.f, 0.7f, 0.f, 0.f);
		h.step(1.2f, 1000, 0.1f);
		const float i0 = h.integral();
		CHECK(i0 > 0.f);
		h.step(NAN, 1000, 0.1f);
		CHECK(near(h.integral(), i0) && near(h.error(), 0.2f));

		for (int k = 0; k < 10000; k++) { h.step(5.f, 1000, 0.1f); }

		CHECK(near(h.integral(), h.gains().max_integral));
	}

	// Dust (docs/combined-faults.md): ten minutes of it, the accelerometer right, then 0.3
	// m/s^2 off either way. The vehicle keeps clear of the wall and stays calm; with the rate
	// taken from successive readings it came to 0.32 m here and shook at 0.39 m/s.
	const float biases[3] = {0.f, 0.3f, -0.3f};

	for (const float bias : biases) {
		float closest = 9.f, furthest = 0.f, calm = 0.f;

		for (uint32_t seed = 1; seed <= 10; seed++) {
			float rms = 0.f;
			const FlightResult r = flyDust(seed, bias, rms);
			closest = std::fmin(closest, r.min_wall_m);
			furthest = std::fmax(furthest, r.max_wall_m);
			calm = std::fmax(calm, rms);
		}

		std::printf("dust, accelerometer %+.1f m/s^2 off: %.2f to %.2f m, speed rms %.2f m/s\n",
			    static_cast<double>(bias), static_cast<double>(closest),
			    static_cast<double>(furthest), static_cast<double>(calm));
		CHECK(closest > (bias < 0.f ? 0.4f : 0.5f) && furthest < 1.5f && calm < 0.15f);
	}

	// Closed loop, the feed-forward right: a 4 m/s wind into the wall, held in place.
	{
		const float wind = 4.f, drag = 0.35f;
		const FlightResult r = fly(1.f, 0.f, wind, -drag * wind, 30.f);
		CHECK(r.min_wall_m > 0.9f && r.max_wall_m < 1.1f && near(r.final_wall_m, 1.f, 0.05f));
	}

	// Closed loop, no feed-forward (none was learned): the wind pushes it in, the range
	// and the integral bring it back; it never gets near prop contact (0.40 m).
	{
		const FlightResult r = fly(1.f, 0.f, 4.f, 0.f, 40.f);
		std::printf("no feed-forward: closest %.2f m, end %.2f m\n", static_cast<double>(r.min_wall_m),
			    static_cast<double>(r.final_wall_m));
		CHECK(r.min_wall_m > 0.5f && near(r.final_wall_m, 1.f, 0.05f));
	}

	// Closed loop, entering while drifting toward the wall at 0.5 m/s (the vehicle had
	// been braking on a dead-reckoned estimate) with half the right feed-forward.
	{
		const float wind = 4.f, drag = 0.35f;
		const FlightResult r = fly(0.9f, 0.5f, wind, -0.5f * drag * wind, 40.f);
		std::printf("drifting entry: closest %.2f m, end %.2f m\n", static_cast<double>(r.min_wall_m),
			    static_cast<double>(r.final_wall_m));
		CHECK(r.min_wall_m > 0.6f && near(r.final_wall_m, 0.9f, 0.05f));
	}

	// The same with the speed unknown, and with an accelerometer 1 m/s^2 off.
	{
		const float wind = 4.f, drag = 0.35f;
		const FlightResult r = fly(0.9f, 0.5f, wind, -0.5f * drag * wind, 40.f, 0.7f, drag, 0.f, false);
		CHECK(r.min_wall_m > 0.45f && near(r.final_wall_m, 0.9f, 0.05f));
		const FlightResult b = fly(1.f, 0.f, wind, -drag * wind, 40.f, 0.7f, drag, -1.f);
		const FlightResult c = fly(1.f, 0.f, wind, -drag * wind, 40.f, 0.7f, drag, 1.f);
		std::printf("speed unknown: closest %.2f m; accelerometer 1 m/s^2 off: closest %.2f and %.2f m\n",
			    static_cast<double>(r.min_wall_m), static_cast<double>(b.min_wall_m),
			    static_cast<double>(c.min_wall_m));
		CHECK(b.min_wall_m > 0.55f && c.min_wall_m > 0.55f);
	}

	// Entered already inside the standoff: it backs out to SH_WALL_MIN.
	{
		const FlightResult r = fly(0.5f, 0.f, 0.f, 0.f, 30.f);
		CHECK(r.min_wall_m > 0.45f && near(r.final_wall_m, 0.7f, 0.05f));
	}

	// Wind feed-forward: the thrust's horizontal specific force, low-passed, frozen when
	// the estimate is not good, ignoring a vehicle tilted past 60 deg.
	{
		WindFeedForward w;
		CHECK(!w.valid());
		const float tilt = 0.1f;  // leaning north: body z tips south
		const float bz[3] = {-std::sin(tilt), 0.f, std::cos(tilt)};
		w.update(bz, 0.01f, true);
		CHECK(w.valid() && near(w.x(), WindFeedForward::GRAVITY * std::tan(tilt), 1e-3f) && near(w.y(), 0.f));
		const float level[3] = {0.f, 0.f, 1.f};
		const float before = w.x();
		w.update(level, 0.01f, false);  // estimate bad: frozen
		CHECK(near(w.x(), before));
		w.update(level, 0.01f, true);  // good: moves toward level slowly
		CHECK(w.x() < before && w.x() > 0.99f * before);
		const float flipped[3] = {0.9f, 0.f, 0.4f};
		const float x = w.x();
		w.update(flipped, 0.01f, true);
		CHECK(near(w.x(), x));
		w.reset();
		CHECK(!w.valid() && near(w.x(), 0.f));
	}

	// The lagged lean: what it was LAG_S seconds ago, not what it learned since.
	{
		WindFeedForward w;
		float a[2] {9.f, 9.f};
		CHECK(!w.lagged(a));
		const float level[3] = {0.f, 0.f, 1.f};
		w.update(level, 0.01f, true);
		CHECK(w.lagged(a) && near(a[0], 0.f) && near(a[1], 0.f));

		for (int i = 0; i < 2000; i++) {  // 20 s level
			w.update(level, 0.01f, true);
		}

		const float tilt = 0.1f;
		const float bz[3] = {-std::sin(tilt), 0.f, std::cos(tilt)};

		for (int i = 0; i < 300; i++) {  // 3 s leaning north: chasing a runaway
			w.update(bz, 0.01f, true);
		}

		CHECK(w.x() > 0.5f);  // the current lean has learned it
		CHECK(w.lagged(a) && near(a[0], 0.f, 1e-3f) && near(a[1], 0.f, 1e-3f));  // 8 s ago: level

		for (int i = 0; i < 1200; i++) {  // 12 s more of it: the lagged lean catches up
			w.update(bz, 0.01f, true);
		}

		CHECK(w.lagged(a) && a[0] > 0.5f);
		w.reset();
		CHECK(!w.lagged(a));
	}

	// Along the wall, a camera frozen in the middle of a pass (docs/combined-faults.md): 0.6 m/s
	// along it, the wind learned 0.12 m/s^2 wrong, an accelerometer 0.03 m/s^2 off, and the
	// estimate's velocity on its way to zero for the second before the trip. The vehicle stops
	// within 2 m; on the feed-forward alone it goes on, faster and faster.
	{
		const auto slide = [](bool brake, float &speed) {
			RangeHover h;
			InertialVelocity coast;
			const float dt = 0.01f, drag = 0.05f, bias = 0.03f;
			float v = 0.6f, y = 0.f, a = 0.f, a_lag = 0.f, v_est = 0.6f;

			for (int i = 0; i < 2300; i++) {
				const float t = static_cast<float>(i) * dt - 3.f;  // the trip at 0
				const bool good = t < 0.f;

				if (t > -1.f) { v_est -= v_est * dt; }  // the fix has stopped

				else { v_est = v; }

				const float accel[2] = {a + bias, 0.f};
				const float vel[2] = {v_est, 0.f};
				coast.update(accel, vel, dt, good);

				if (good) {
					a = 0.f;
					a_lag = drag * 0.6f;  // the pass at a steady speed

				} else {
					if (!h.active()) { h.start(1.f, 0.7f, 0.f, drag * 0.6f + 0.12f); }

					const float cmd = h.alongWall(brake ? coast.x() : 0.f);
					a_lag += (cmd - a_lag) * (dt / (0.15f + dt));
					a = a_lag - drag * v;
					v += a * dt;
					y += v * dt;
				}
			}

			speed = v;
			return y;
		};
		float v = 0.f;
		CHECK(slide(false, v) > 20.f && v > 1.5f);
		const float y = slide(true, v);
		std::printf("slide after a frozen camera: %.2f m, ends at %.2f m/s\n", (double)y, (double)v);
		CHECK(std::fabs(y) < 2.f && std::fabs(v) < 0.3f);
	}

	// The coasting velocity: the estimate's while it is good, the IMU's changes after, gone in
	// the end; NaN and a dead estimate do no harm.
	{
		InertialVelocity c;
		const float still[2] = {0.f, 0.f}, push[2] = {0.5f, 0.f}, v[2] = {0.4f, -0.2f};
		const float nan[2] = {NAN, NAN};
		c.update(still, v, 0.01f, true);
		CHECK(near(c.x(), 0.4f) && near(c.y(), -0.2f));

		for (int i = 0; i < 100; i++) { c.update(push, nan, 0.01f, false); }  // 1 s at 0.5 m/s^2

		CHECK(c.x() > 0.75f && c.x() < 0.9f && c.y() < 0.f);

		for (int i = 0; i < 4000; i++) { c.update(nan, nan, 0.01f, false); }

		CHECK(near(c.x(), 0.f, 1e-2f) && near(c.y(), 0.f, 1e-2f));
		c.reset();
		CHECK(near(c.x(), 0.f));

		// A VIO that ran away took EKF2's tilt with it, and with that the IMU's acceleration: in
		// Gazebo the brake then pushed the wrong way, up to 18 m/s (docs/field-faults.md). There is no
		// velocity to brake on until the VIO is trusted again.
		c.update(still, v, 0.01f, true);
		c.update(push, v, 0.01f, false, true);
		CHECK(near(c.x(), 0.f) && near(c.y(), 0.f));

		for (int i = 0; i < 500; i++) { c.update(push, v, 0.01f, true, true); }

		CHECK(near(c.x(), 0.f) && near(c.y(), 0.f));
		c.update(still, v, 0.01f, true);
		CHECK(near(c.x(), 0.4f) && near(c.y(), -0.2f));
	}

	if (failures == 0) {
		std::printf("test_range_hover: all checks passed\n");
		return 0;
	}

	std::printf("test_range_hover: %d failure(s)\n", failures);
	return 1;
}
