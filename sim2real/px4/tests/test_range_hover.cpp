// Unit tests for Structure Hover on the rangefinder alone (RangeHover.hpp). No PX4 tree:
//   g++ -std=c++14 -O2 -Wall -Wextra -Werror -I../structure_hold test_range_hover.cpp && ./a.out
// (CI adds PX4's stricter warnings: -Wshadow -Wdouble-promotion -Wfloat-equal.)
//
// The closed-loop cases fly a 1D point mass along the wall normal: the commanded
// acceleration reaches the vehicle through a 0.15 s lag (PX4's tilt response), air drag
// pulls it toward the wind speed, and the range comes at 20 Hz. They check the property the
// controller exists for: the vehicle stays off the wall and settles back to the reference.

#include "RangeHover.hpp"

#include <cmath>
#include <cstdio>
#include <initializer_list>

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

/** A second of 20 Hz readings up to ``now_us``, the wall coming closer at ``v`` until it is
 * ``wall_m`` away: what the module's track has when an alarm hands over to the range hover. */
static WallTrack seen(float wall_m, float v = 0.f, uint64_t now_us = 1000000)
{
	WallTrack track;

	for (int i = 20; i >= 0; i--) {
		const uint64_t t_us = now_us - static_cast<uint64_t>(i) * 50000;
		track.update(wall_m + v * 0.05f * static_cast<float>(i), t_us, t_us, 0.05f, 0.f);
	}

	return track;
}

struct FlightResult {
	float min_wall_m;
	float max_wall_m;
	float final_wall_m;
	bool stuck{false};  // the track called the rangefinder stuck at some point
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
	WallTrack track = seen(wall0_m, speed_seen ? v0 : 0.f);
	h.start(track, min_standoff_m, ff_n, 0.f);
	const float dt = 0.01f;
	float wall = wall0_m, v = v0, a_lag = ff_n, acc = 0.f;
	uint64_t t_us = 1000000, last_reading_us = 0;
	FlightResult r{wall, wall, wall, false};

	for (int i = 0; i < static_cast<int>(seconds / dt); i++) {
		t_us += 10000;

		if (t_us - last_reading_us >= 50000) {  // 20 Hz rangefinder
			last_reading_us = t_us;
		}

		track.update(wall, last_reading_us, t_us, dt, acc + imu_bias);
		const float a_cmd = h.step(track, track.seeing(t_us), dt);
		r.stuck = r.stuck || track.stuck();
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
 * missing, one in ten a short return off the dust), through the module's own track, with
 * the drone as Gazebo flies it: it follows a commanded tilt after 70 ms with an 80 ms lag,
 * and the rangefinder sits 0.24 m below the centre, so every tilt moves the reading too.
 * 4 m/s of wind with gusts of 1 m/s. ``speed_rms`` is the vehicle's own, from 5 s on.
 */
static FlightResult flyDust(uint32_t seed, float imu_bias, float &speed_rms)
{
	RangeHover h;
	WallTrack track = seen(1.f);
	Noise n{seed};
	const float dt = 0.012f, drag = 0.25f, ff = -drag * 4.f;
	h.start(track, 0.7f, ff, 0.f);
	float x = 1.f, v = 0.f, tilt = ff, acc = 0.f, gust = 0.f, held = 1.f, sum = 0.f;
	float queue[6] = {ff, ff, ff, ff, ff, ff};
	uint64_t t_us = 1000000, last_reading_us = t_us, next_us = t_us;
	FlightResult r{x, x, x, false};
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

		const bool usable = t_us - last_reading_us < 200000;
		gust += -gust * dt / 2.f + std::sqrt(2.f * dt / 2.f) * n.normal();
		track.update(usable ? held : NAN, last_reading_us, t_us, dt, acc + imu_bias);
		const float a_cmd = h.step(track, track.seeing(t_us), dt);
		r.stuck = r.stuck || track.stuck();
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
 * far, ``through_from_s`` on; the second before the start is all of the face or all behind).
 * ``beyond_m`` under 0 and ``share_s`` over 1: something nearer that stays in the beam.
 */
static FlightResult flyGlass(float through_from_s, float beyond_m = 2.f, float share_s = 0.5f)
{
	RangeHover h;
	const float dt = 0.01f;
	float wall = 1.f, v = 0.f, a_lag = 0.f, held = NAN, acc = 0.f;
	WallTrack track = seen(through_from_s > 0.f ? 1.f : 3.f);
	h.start(track, 0.7f, 0.f, 0.f);
	uint64_t t_us = 1000000, last_reading_us = t_us;
	FlightResult r{wall, wall, wall, false};

	for (int i = 0; i < 3000; i++) {  // 30 s
		const float t = static_cast<float>(i) * dt;
		t_us += 10000;

		if (t_us - last_reading_us >= 50000) {  // 20 Hz rangefinder
			last_reading_us = t_us;
			const bool through = t >= through_from_s && std::fmod(t - through_from_s, 1.f) < share_s;
			held = wall + (through ? beyond_m : 0.f);
		}

		track.update(held, last_reading_us, t_us, dt, acc);
		const float a_cmd = h.step(track, track.seeing(t_us), dt);
		r.stuck = r.stuck || track.stuck();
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

/**
 * The burst of dust that put the range hover into the wall on three Gazebo flights
 * (docs/range-hover-dust.md): the readings of seed 7 from 2 s before it, as their error against
 * the distance then, on flyDust's point mass closing in at ``v0``. ``alarm`` is the reading the
 * hover starts at.
 */
static float flyBurst(int alarm, float v0)
{
	static const float t_s[] = {
		0.00f, 0.06f, 0.12f, 0.18f, 0.24f, 0.30f, 0.36f, 0.48f, 0.54f, 0.60f, 0.66f, 0.72f, 0.78f,
		0.90f, 0.96f, 1.02f, 1.08f, 1.14f, 1.26f, 1.32f, 1.44f, 1.49f, 1.55f, 1.61f, 1.67f, 1.79f,
		1.85f, 1.91f, 1.97f, 2.03f, 2.09f, 2.15f, 2.21f, 2.27f, 2.33f, 2.39f, 2.45f, 2.51f, 2.57f,
		2.63f, 2.81f, 2.87f, 2.93f, 2.99f, 3.05f, 3.11f, 3.17f, 3.23f, 3.29f, 3.35f, 3.53f, 3.59f,
		3.64f, 3.82f, 3.88f, 4.00f, 4.12f, 4.18f, 4.24f, 4.42f, 4.48f, 4.54f
	};
	static const float read_m[] = {
		0.94f, 1.04f, 1.02f, 0.93f, 0.98f, 0.96f, 0.99f, 1.02f, 0.23f, 0.82f, 0.97f, 0.99f, 0.98f,
		1.02f, 0.93f, 1.00f, 0.13f, 0.96f, 1.10f, 1.04f, 1.02f, 0.96f, 0.95f, 0.99f, 0.96f, 1.05f,
		1.02f, 0.97f, 0.98f, 0.62f, 0.46f, 0.84f, 0.57f, 0.91f, 0.18f, 0.81f, 0.93f, 0.93f, 0.82f,
		0.95f, 0.82f, 0.33f, 0.82f, 0.88f, 0.83f, 0.89f, 0.81f, 0.92f, 0.82f, 0.68f, 0.91f, 0.97f,
		1.00f, 1.08f, 1.05f, 1.16f, 1.08f, 1.22f, 1.25f, 1.15f, 1.24f, 1.20f
	};
	static const float wall_m[] = {
		0.97f, 0.97f, 0.97f, 0.97f, 0.97f, 0.97f, 0.97f, 0.97f, 0.98f, 0.98f, 0.98f, 0.98f, 0.98f,
		0.99f, 0.99f, 1.00f, 1.00f, 1.01f, 1.01f, 1.02f, 1.02f, 1.02f, 1.02f, 1.02f, 1.02f, 1.01f,
		1.00f, 1.00f, 0.99f, 0.98f, 0.97f, 0.96f, 0.95f, 0.94f, 0.93f, 0.92f, 0.90f, 0.89f, 0.88f,
		0.87f, 0.84f, 0.84f, 0.83f, 0.84f, 0.84f, 0.84f, 0.85f, 0.86f, 0.87f, 0.89f, 0.93f, 0.95f,
		0.97f, 1.03f, 1.05f, 1.09f, 1.12f, 1.14f, 1.15f, 1.18f, 1.19f, 1.19f
	};
	const int n = sizeof(t_s) / sizeof(t_s[0]);
	RangeHover h;
	WallTrack track;
	const float dt = 0.012f, t_alarm = t_s[alarm];
	float x = 1.f + v0 * t_alarm, v = v0, tilt = 0.f, acc = 0.f, held = NAN, closest = 9.f;
	float queue[6] = {0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
	uint64_t last_reading_us = 0;
	int next = 0;

	for (int i = 0; next < n; i++) {
		const float t = static_cast<float>(i) * dt;
		const uint64_t t_us = 1000000 + static_cast<uint64_t>(i) * 12000;
		const float now_m = x + 0.24f * tilt / 9.81f;

		if (t >= t_s[next]) {
			const float off = read_m[next] - wall_m[next];
			held = off < -0.15f ? now_m * read_m[next] / wall_m[next] : now_m + off;
			last_reading_us = t_us;
			++next;
		}

		track.update(t_us - last_reading_us < 200000 ? held : NAN, last_reading_us, t_us, dt, acc);

		if (t >= t_alarm) {
			if (!h.active()) { h.start(track, 0.7f, 0.f, 0.f); }

			const float a_cmd = h.step(track, track.seeing(t_us), dt);
			const float delayed = queue[i % 6];
			queue[i % 6] = a_cmd;
			tilt += (delayed - tilt) * (dt / (0.08f + dt));
			acc = tilt - 0.25f * v;
			v += acc * dt;
			closest = std::fmin(closest, x - v * dt);
		}

		x -= v * dt;
	}

	return closest;
}

/** Still air, and a rangefinder that only knows whole centimetres: for seconds on end it says the
 * same, and it is right. The IMU's error creeps up to ``imu_bias`` over the minute. */
static bool calmLooksStuck(float imu_bias)
{
	RangeHover h;
	WallTrack track = seen(1.f);
	h.start(track, 0.7f, 0.f, 0.f);
	const float dt = 0.01f;
	float wall = 1.003f, v = 0.f, a_lag = 0.f;
	uint64_t t_us = 1000000, last_reading_us = t_us;

	for (int i = 0; i < 6000; i++) {
		t_us += 10000;

		if (t_us - last_reading_us >= 50000) { last_reading_us = t_us; }

		track.update(0.01f * std::round(wall * 100.f), last_reading_us, t_us, dt,
			     a_lag - 0.35f * v + imu_bias * static_cast<float>(i) / 6000.f);

		if (track.stuck()) { return true; }

		a_lag += (h.step(track, track.seeing(t_us), dt) - a_lag) * (dt / (0.15f + dt));
		v += (a_lag - 0.35f * v) * dt;
		wall -= v * dt;
		CHECK(wall > 0.97f && wall < 1.05f);  // the little moves back are little
	}

	return false;
}

/** A rangefinder that sticks on ``reading_m`` (NaN: on its last reading) ``from_s`` into the
 * range hover, in flyDust's wind and gusts with a healthy 2 cm of noise until then. Flown until
 * the track calls it stuck. */
struct StuckResult {
	float after_s;      // from the moment it stuck, -1 when not called within 40 s
	float moved_m;      // away from the wall by then, from where it stuck
	float min_wall_m;
};

static StuckResult flyStuck(float from_s, float reading_m, uint32_t seed, float imu_bias = 0.f)
{
	RangeHover h;
	WallTrack track = seen(from_s > 0.f ? 1.f : reading_m);
	Noise n{seed};
	const float dt = 0.012f, drag = 0.25f, ff = -drag * 4.f;
	h.start(track, 0.7f, ff, 0.f);
	float x = 1.f, x0 = 1.f, v = 0.f, tilt = ff, acc = 0.f, gust = 0.f, held = 1.f, closest = 1.f;
	float queue[6] = {ff, ff, ff, ff, ff, ff};
	uint64_t t_us = 1000000, last_reading_us = t_us, next_us = t_us;
	bool stuck = false;

	for (int i = 0; static_cast<float>(i) * dt < from_s + 40.f; i++) {
		t_us += 12000;
		const float t = static_cast<float>(i) * dt;

		if (!stuck && t >= from_s) {
			stuck = true;
			x0 = x;

			if (std::isfinite(reading_m)) { held = reading_m; }
		}

		if (t_us >= next_us) {
			next_us += 50000;
			last_reading_us = t_us;

			if (!stuck) { held = x + 0.24f * tilt / 9.81f + 0.02f * n.normal(); }
		}

		gust += -gust * dt / 2.f + std::sqrt(2.f * dt / 2.f) * n.normal();
		track.update(held, last_reading_us, t_us, dt, acc + imu_bias);

		if (track.stuck()) { return {stuck ? t - from_s : -2.f, x - x0, closest}; }

		const float a_cmd = h.step(track, track.seeing(t_us), dt);
		const float delayed = queue[i % 6];
		queue[i % 6] = a_cmd;
		tilt += (delayed - tilt) * (dt / (0.08f + dt));
		acc = tilt + drag * (4.f + gust - v);
		v += acc * dt;
		x -= v * dt;
		closest = std::fmin(closest, x);
	}

	return {-1.f, x - x0, closest};
}

int main()
{
	// A rangefinder stuck on a short distance, with the camera lost: the hover backs away from a
	// wall that never recedes. In Gazebo it flew 250 to 630 m in a minute (docs/both-sensors-lost.md). The
	// IMU feels the vehicle go and the reading does not change.
	for (const float from_s : {0.f, 4.f, 15.f}) {
		for (const float bias : {-0.1f, 0.f, 0.1f}) {
			for (uint32_t seed = 1; seed <= 20; seed++) {
				const StuckResult r = flyStuck(from_s, 0.4f, seed, bias);
				CHECK(r.after_s > 0.f && r.after_s < 2.5f);
				CHECK(r.moved_m < 0.8f);
			}
		}
	}

	{
		// Stuck on its last reading, whatever that was: the hover leans on an error that never
		// goes, to one side or the other, and without the check 93 of these 200 end in the wall.
		// Where the error is next to nothing it drifts instead, and the reading is never put to the
		// test: so a hover whose reading stands still for two seconds moves back a little.
		int touched = 0, missed = 0;
		float latest = 0.f, farthest = 0.f;

		for (uint32_t seed = 1; seed <= 200; seed++) {
			const StuckResult r = flyStuck(4.f + 0.01f * static_cast<float>(seed), NAN, seed);
			touched += r.min_wall_m < 0.35f ? 1 : 0;
			missed += r.after_s < 0.f ? 1 : 0;
			latest = std::fmax(latest, r.after_s);
			farthest = std::fmax(farthest, std::fabs(r.moved_m));
		}

		std::printf("stuck on the last reading: %d of 200 reached the wall first, %d not called in 40 s, the last after %.1f s and %.2f m\n",
			    touched, missed, static_cast<double>(latest), static_cast<double>(farthest));
		CHECK(touched == 0 && missed == 0 && latest < 8.f && farthest < 0.7f);
	}

	// Glass (a wet face, water): the beam reads 2 m too far half of the time. Followed, the range
	// hover would close the gap into the wall; the track keeps the two surfaces apart and it holds
	// its 1 m, from the face or from what is behind it at the start.
	{
		const FlightResult face = flyGlass(1.f);
		CHECK(face.min_wall_m > 0.9f && face.max_wall_m < 1.1f);
		const FlightResult behind = flyGlass(0.f);  // started with the beam through
		CHECK(behind.min_wall_m > 0.9f && behind.max_wall_m < 1.1f);
		std::printf("glass: %.2f to %.2f m, started behind %.2f to %.2f m\n",
			    (double)face.min_wall_m, (double)face.max_wall_m,
			    (double)behind.min_wall_m, (double)behind.max_wall_m);

		// A column 0.5 m nearer comes into the beam and stays: 0.7 m from that, and no closer
		// than the first readings of it left the hover.
		const FlightResult column = flyGlass(1.f, -0.5f, 2.f);
		CHECK(near(column.final_wall_m - 0.5f, 0.7f, 0.05f) && column.min_wall_m > 0.95f);
		std::printf("a column 0.5 m nearer: settled %.2f m from it\n",
			    static_cast<double>(column.final_wall_m) - 0.5);
	}

	// The burst: whichever of its readings the alarm comes on, and closing in as those flights did.
	{
		float closest = 9.f;

		for (int alarm = 25; alarm < 42; alarm++) {
			for (const float v0 : {0.f, 0.15f, 0.3f}) { closest = std::fmin(closest, flyBurst(alarm, v0)); }
		}

		std::printf("burst of short returns at the alarm: closest %.2f m\n", static_cast<double>(closest));
		CHECK(closest > 0.6f);
	}

	// Reference: the distance at the start, never under the minimum standoff.
	{
		RangeHover h;
		WallTrack far = seen(1.2f), close = seen(0.5f);
		h.start(far, 0.7f, 0.f, 0.f);
		CHECK(h.active() && near(h.reference(), 1.2f) && near(h.error(), 0.f));
		h.start(close, 0.7f, 0.f, 0.f);
		CHECK(near(h.reference(), 0.7f) && near(h.error(), -0.2f));
		h.stop();
		CHECK(!h.active() && near(h.step(far, true, 0.01f), 0.f));
	}

	// At the reference and still: the output is the feed-forward alone.
	{
		RangeHover h;
		WallTrack track = seen(1.f);
		h.start(track, 0.7f, -1.2f, 0.4f);
		CHECK(near(h.step(track, true, 0.01f), -1.2f) && near(h.alongWall(0.f), 0.4f));
	}

	// The brake along the wall counts for as much as the speed is trusted: all of it, clamp and all.
	{
		RangeHover h;
		WallTrack track = seen(1.f);
		h.start(track, 0.7f, 0.f, 0.4f);
		CHECK(near(h.alongWall(0.5f, 1.f), 0.4f - 1.0f) && near(h.alongWall(0.5f, 0.5f), 0.4f - 0.5f));
		CHECK(near(h.alongWall(-9.f, 0.2f), 0.4f + 0.3f) && near(h.alongWall(-9.f, 0.f), 0.4f));
	}

	// Too close: accelerate away (negative); too far: toward (positive); closing in: away; clamped.
	// Without a reading the integral does not move, and it is clamped.
	{
		RangeHover h;
		WallTrack at = seen(1.f), near_by = seen(0.8f), far = seen(1.3f), closing = seen(1.f, 0.3f), away = seen(9.f);
		h.start(at, 0.7f, 0.f, 0.f);
		CHECK(h.step(near_by, false, 0.01f) < 0.f && h.step(far, false, 0.01f) > 0.f);
		CHECK(near(h.integral(), 0.f));
		CHECK(near(closing.rate(), -0.3f, 0.03f) && h.step(closing, false, 0.01f) < 0.f);
		CHECK(near(h.step(away, false, 0.01f), h.gains().max_correction));
		h.step(far, true, 0.1f);
		CHECK(near(h.integral(), 0.03f, 1e-3f));

		for (int k = 0; k < 10000; k++) { h.step(away, true, 0.1f); }

		CHECK(near(h.integral(), h.gains().max_integral));
	}

	// The track: carried by the IMU between readings, corrected by them, each of them once.
	{
		WallTrack track = seen(1.f);
		uint64_t t = 1000000;

		for (int k = 0; k < 10; k++) { track.update(NAN, t, t, 0.01f, 1.f); }  // 0.1 s at 1 m/s^2

		t += 100000;

		CHECK(near(track.rate(), -0.1f, 1e-3f) && track.distance() < 1.f);
		const float rate = track.rate();
		track.update(0.9f, t, t, 0.f, 0.f);
		CHECK(track.rate() < rate);  // closer than carried: faster than thought
		const float corrected = track.rate();
		track.update(0.9f, t, t, 0.f, 0.f);
		CHECK(near(track.rate(), corrected));  // the same reading again: nothing
		track.update(NAN, t, t + 10000, 0.01f, NAN);  // a NaN acceleration does no harm
		CHECK(near(track.rate(), corrected));
		CHECK(track.seeing(t + 200000) && !track.seeing(t + 200001));
		track.update(NAN, t, t + 1000001, 0.f, 0.f);  // a second without the wall: forgotten
		CHECK(!track.valid());
	}

	// It begins, and changes surface, on readings that agree; one or two short ones are dust, and
	// the first surface seen again takes over at once.
	{
		WallTrack track;
		uint64_t t = 1000000;
		const auto read = [&](float m) {
			t += 50000;
			track.update(m, t, t, 0.05f, 0.f);
		};
		read(1.f);
		read(0.4f);
		read(0.4f);
		CHECK(!track.valid());
		read(1.f);

		for (int k = 0; k < 8; k++) { read(1.f); }

		CHECK(track.valid() && near(track.distance(), 1.f));

		for (const float m : {0.46f, 0.57f, 0.5f, 1.f}) { read(m); }  // three that agree, then the wall

		CHECK(near(track.nearest(), 1.f, 0.01f) && near(track.distance(), 1.f, 0.01f));

		for (int k = 0; k < WallTrack::TRACK_VOTES; k++) { read(0.5f); }  // a column

		CHECK(near(track.nearest(), 0.5f, 0.01f) && near(track.distance(), 1.f, 0.01f));
		// The hover keeps its place to the first surface, and the standoff to the nearer one.
		RangeHover h;
		WallTrack wall = seen(1.f);
		h.start(wall, 0.7f, 0.f, 0.f);
		CHECK(h.step(track, true, 0.01f) < 0.f && near(h.error(), -0.2f, 0.01f));
		read(1.f);
		CHECK(near(track.nearest(), 1.f, 0.01f));

		for (int k = 0; k < WallTrack::TRACK_VOTES; k++) { read(0.5f); }

		track.hold();  // the hover begins at the column: that is the surface to keep from
		CHECK(near(track.distance(), 0.5f, 0.01f) && near(track.nearest(), 0.5f, 0.01f));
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

	// None of that looks like a stuck rangefinder, with the IMU as good as CleanInertial's (0.02 to
	// 0.08 m/s^2 off in Gazebo): a minute in dust, glass, a column in the beam.
	for (const float bias : {-0.1f, 0.f, 0.1f}) {
		for (uint32_t seed = 1; seed <= 20; seed++) {
			float rms = 0.f;
			CHECK(!flyDust(seed, bias, rms).stuck);
		}
	}

	CHECK(!calmLooksStuck(-0.1f) && !calmLooksStuck(0.f) && !calmLooksStuck(0.1f));
	CHECK(!flyGlass(1.f).stuck && !flyGlass(0.f).stuck && !flyGlass(1.f, -0.5f, 2.f).stuck);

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

		// The alarm: no good estimate any more. A hover that asks later gets the lean of before the
		// runaway as well, not the one learned in it (docs/both-sensors-lost.md: 30 m along the wall).
		WindFeedForward alarmed = w;

		for (int i = 0; i < 2000; i++) {
			alarmed.update(bz, 0.01f, false);
		}

		CHECK(alarmed.lagged(a) && near(a[0], 0.f, 1e-3f) && near(a[1], 0.f, 1e-3f));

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
			WallTrack track = seen(1.f);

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
					if (!h.active()) { h.start(track, 0.7f, 0.f, drag * 0.6f + 0.12f); }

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
