// Unit tests for the Structure Hold wall guard. No PX4 tree needed:
//   g++ -std=c++14 -Wall -Wextra -Werror -I../structure_hold test_wall_guard.cpp && ./a.out
// (CI adds PX4's stricter warnings: -Wshadow -Wdouble-promotion -Wfloat-equal.)

#include "WallGuard.hpp"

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

static const uint64_t NOW = 10000000;

static RangeSample range(float d)
{
	RangeSample r{};
	r.timestamp_us = NOW - 20000;  // 20 ms old
	r.distance_m = d;
	r.min_distance_m = 0.1f;
	r.max_distance_m = 12.f;
	r.signal_quality = -1;
	return r;
}

static WallGuard guard(float min_standoff)
{
	WallGuardLimits l{};
	l.min_standoff_m = min_standoff;
	WallGuard g{};
	g.setLimits(l);
	return g;
}

/** What the guard, a camera and a rangefinder make of each other (docs/guard-cap.md). The wall is
 * north; the vehicle follows the hold point on the camera's position with a lag of 0.5 s. */
struct Loop {
	WallGuard g{};
	float wall_m{0.75f};     // true distance to the wall
	float camera_m{0.f};     // the camera's north
	float hold[3] {0.f, 0.f, -2.5f};
	float moved_m{0.f};      // truly, away from the wall
	float nearest_m{0.75f};
	float v_mps{0.f};        // toward the wall
	float fastest_mps{0.f};
	uint64_t t{NOW};
	int reading{0};

	/** ``walk_mps``: the camera walks away from the wall while the vehicle does not;
	 * ``stuck_m`` > 0: the rangefinder answers that, whatever the wall does; ``noise_m`` on it. */
	void fly(float seconds, float walk_mps, float stuck_m, float noise_m = 0.f, float flicker_m = 0.f)
	{
		const float n[2] = {1.f, 0.f}, bx[3] = {1.f, 0.f, 0.f};

		for (int i = 0; i < static_cast<int>(seconds * 100.f); i++) {
			t += 10000;
			// PX4's position loop on the estimate, with the guard's feed-forwards (controlStep's guarded modes)
			const float ask = 0.95f * (hold[0] - camera_m) - away;
			const float acc = (ask - (v_mps - walk_mps)) / 0.4f;
			v_mps += (acc > 5.f ? 5.f : (acc < -5.f ? -5.f : acc)) * 0.01f;
			camera_m += (v_mps - walk_mps) * 0.01f;
			wall_m -= v_mps * 0.01f;
			moved_m -= v_mps * 0.01f;
			nearest_m = std::fmin(nearest_m, wall_m);
			fastest_mps = std::fmax(fastest_mps, std::fabs(v_mps));

			if (i % 5 == 0) { ++reading; }

			RangeSample r = range(stuck_m > 0.f ? stuck_m : wall_m);

			if (flicker_m > 0.f && (reading / 10) % 2 == 1) { r.distance_m = flicker_m; }

			r.distance_m += noise_m * std::sin(12.9898f * static_cast<float>(reading));
			r.timestamp_us = t - t % 50000;
			const float pos[3] = {camera_m, 0.f, -2.5f};
			const WallGuardOutput o = g.apply(r, t, pos, n, bx, hold);
			away = guarded ? g.pushSpeed(o, 0.01f) + g.backOffSpeed(o) : 0.f;
		}
	}

	bool guarded{true};      // Structure Hover and Land; Structure Hold's policy has no feed-forward
	float away{0.f};
};

static void testDoubtedGuard()
{
	WallGuardLimits l{};
	l.min_standoff_m = 0.7f;
	l.max_total_shift_m = 3.f;
	l.spike_gate_m = 0.25f;

	// A camera that walks on at 0.2 m/s: an ordinary hold has its 3 m used up after 15 s, and the
	// vehicle follows the point into the wall.
	{
		Loop a{};
		a.guarded = false;
		a.g.setLimits(l);
		a.g.engage();
		a.fly(40.f, 0.2f, 0.f);
		CHECK(a.g.capped() && !a.g.answered());
		CHECK(a.nearest_m < 0.1f);
		CHECK(a.g.trusted());
	}

	// After a guard_cap trip the hover steps back, sees the range follow, and then keeps its
	// distance for as long as the camera walks.
	{
		Loop a{};
		a.g.setLimits(l);
		a.g.engage(true);
		CHECK(!a.g.trusted());  // nobody knows yet which of the two is wrong
		a.fly(5.f, 0.2f, 0.f, 0.05f);
		CHECK(a.g.answered() && a.g.trusted());
		CHECK(a.wall_m > 1.15f && a.wall_m < 1.5f);
		a.fly(300.f, 0.2f, 0.f, 0.05f);
		CHECK(!a.g.capped());
		CHECK(a.g.totalShift() > 50.f);  // the camera's metres, not the vehicle's
		CHECK(a.nearest_m > 0.7f && a.wall_m < 1.5f && std::fabs(a.moved_m) < 1.f);
	}

	// A rangefinder stuck at 0.40 m does not follow: the vehicle, whose camera is right, stops after
	// the hover's 3 m. Noise on the stuck reading is no answer either.
	for (float noise : {0.f, 0.05f}) {
		Loop a{};
		a.g.setLimits(l);
		a.g.engage(true);
		a.fly(120.f, 0.f, 0.4f, noise);
		CHECK(!a.g.answered() && a.g.capped() && !a.g.trusted());
		CHECK(a.moved_m > 2.f && a.moved_m < 3.7f);
	}

	// Something swinging in and out of the beam steps from one distance to another; that is no
	// answer, or the vehicle would back away from it for ever.
	{
		Loop a{};
		a.g.setLimits(l);
		a.g.engage(true);
		a.fly(120.f, 0.f, 0.4f, 0.f, 2.f);
		CHECK(!a.g.answered());
		CHECK(a.moved_m < 3.7f);
	}

	// The feed-forward must not chase the vehicle: with a stuck rangefinder the point goes back exactly as
	// fast as the vehicle does, and a push rate fed forward without a limit had it at 4.5 m/s within
	// 1.5 s (Gazebo, field_range_stuck, 4 of 4). In any hover, doubted or not.
	for (bool doubted : {false, true}) {
		Loop a{};
		a.g.setLimits(l);
		a.g.engage(doubted);
		a.fly(60.f, 0.f, 0.4f);
		CHECK(a.fastest_mps < 1.6f);
		CHECK(a.moved_m < 4.2f);
	}

	// The next hold starts as every hold does.
	{
		Loop a{};
		a.g.setLimits(l);
		a.g.engage(true);
		a.fly(5.f, 0.2f, 0.f);
		a.g.engage();
		CHECK(!a.g.answered() && !a.g.doubted());
	}
}

int main()
{
	// Wall to the north (heading 0): normal = +N, body x = +N.
	const float n_north[2] = {1.f, 0.f};
	const float bx_north[3] = {1.f, 0.f, 0.f};
	const float origin[3] = {0.f, 0.f, -2.5f};

	// Hold point at the vehicle, wall 1 m ahead: clearance 1 m, no shift.
	{
		WallGuard g = guard(0.7f);
		float hold[3] = {0.f, 0.f, -2.5f};
		const WallGuardOutput o = g.apply(range(1.0f), NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok);
		CHECK(near(o.wall_m, 1.0f));
		CHECK(near(o.clearance_m, 1.0f));
		CHECK(near(o.shift_m, 0.f));
		CHECK(near(hold[0], 0.f) && near(hold[1], 0.f) && near(hold[2], -2.5f));
	}

	// The seed 3 case: the vehicle is 0.55 m off the wall and the hold point lies 0.5 m
	// ahead of it (on the wall face in the real world). The point moves back to 0.7 m
	// clearance, i.e. 0.15 m behind the vehicle; altitude is untouched.
	{
		WallGuard g = guard(0.7f);
		float hold[3] = {0.5f, 0.f, -2.5f};
		const WallGuardOutput o = g.apply(range(0.55f), NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok);
		CHECK(near(o.shift_m, 0.65f));
		CHECK(near(o.clearance_m, 0.7f));
		CHECK(near(hold[0], -0.15f));
		CHECK(near(hold[2], -2.5f));
		CHECK(near(g.totalShift(), 0.65f));
	}

	// An estimate offset cancels: the same physical situation seen through an estimate
	// that sits 1.4 m toward the wall (pos and hold both shifted) gives the same shift.
	{
		WallGuard g = guard(0.7f);
		const float pos[3] = {1.4f, 0.f, -2.5f};
		float hold[3] = {1.9f, 0.f, -2.5f};
		const WallGuardOutput o = g.apply(range(0.55f), NOW, pos, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.65f));
		CHECK(near(hold[0], 1.25f));
	}

	// Ratchet: a longer reading afterwards never pulls the point back toward the wall.
	{
		WallGuard g = guard(0.7f);
		float hold[3] = {0.5f, 0.f, -2.5f};
		g.apply(range(0.55f), NOW, origin, n_north, bx_north, hold);
		const float after = hold[0];
		const WallGuardOutput o = g.apply(range(3.0f), NOW, origin, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.f));
		CHECK(near(hold[0], after));
		g.engage();
		CHECK(near(g.totalShift(), 0.f));
	}

	// Wall to the east (heading 90 deg), vehicle yawed 20 deg off the normal: the range is
	// projected onto the normal and the point moves west only.
	{
		WallGuard g = guard(0.7f);
		const float n_east[2] = {0.f, 1.f};
		const float a = 20.f * 3.14159265f / 180.f;
		const float bx[3] = {std::sin(a), std::cos(a), 0.f};
		float hold[3] = {0.3f, 0.2f, -2.5f};
		const WallGuardOutput o = g.apply(range(0.8f), NOW, origin, n_east, bx, hold);
		CHECK(o.range_ok);
		CHECK(near(o.wall_m, 0.8f * std::cos(a)));
		CHECK(near(o.clearance_m, 0.7f));
		CHECK(near(hold[0], 0.3f));  // along the wall: untouched
		CHECK(near(hold[1], 0.2f - (0.7f - (0.8f * std::cos(a) - 0.2f))));
	}

	// Too far off axis (40 deg > 35 deg): the beam may miss the wall, no action.
	{
		WallGuard g = guard(0.7f);
		const float a = 40.f * 3.14159265f / 180.f;
		const float bx[3] = {std::cos(a), std::sin(a), 0.f};
		float hold[3] = {0.5f, 0.f, -2.5f};
		const WallGuardOutput o = g.apply(range(0.3f), NOW, origin, n_north, bx, hold);
		CHECK(!o.range_ok);
		CHECK(near(hold[0], 0.5f));
		CHECK(o.wall_m < 0.f);
	}

	// Rejected samples: stale, from the future, bad quality, NaN, outside the sensor range.
	{
		WallGuard g = guard(0.7f);
		RangeSample stale = range(0.3f);
		stale.timestamp_us = NOW - 300000;
		RangeSample future = range(0.3f);
		future.timestamp_us = NOW + 1000;
		RangeSample bad = range(0.3f);
		bad.signal_quality = 0;
		RangeSample nan = range(NAN);
		RangeSample below = range(0.05f);
		RangeSample above = range(13.f);
		RangeSample never{};
		const RangeSample rejected[] = {stale, future, bad, nan, below, above, never};

		for (const RangeSample &r : rejected) {
			float hold[3] = {0.5f, 0.f, -2.5f};
			const WallGuardOutput o = g.apply(r, NOW, origin, n_north, bx_north, hold);
			CHECK(!o.range_ok);
			CHECK(near(hold[0], 0.5f));
			CHECK(near(o.shift_m, 0.f));
		}
	}

	// More of what real drivers and links send (MAVLink DISTANCE_SENSOR is centimetres in a
	// uint16, so 0 and 65535 are common "no reading" values): infinities, zero, negative,
	// a sensor that left its own min/max unset (0) or NaN, 0 cm. None may move the point.
	{
		WallGuard g = guard(0.7f);
		RangeSample pinf = range(INFINITY);
		RangeSample ninf = range(-INFINITY);
		RangeSample zero = range(0.f);
		RangeSample negative = range(-0.4f);
		RangeSample max655 = range(655.35f);
		RangeSample unset_limits = range(0.3f);
		unset_limits.min_distance_m = 0.f;
		unset_limits.max_distance_m = 0.f;
		RangeSample nan_max = range(0.3f);
		nan_max.max_distance_m = NAN;
		RangeSample nan_min = range(0.3f);
		nan_min.min_distance_m = NAN;
		const RangeSample rejected[] = {pinf, ninf, zero, negative, max655, unset_limits, nan_max, nan_min};

		for (const RangeSample &r : rejected) {
			float hold[3] = {0.5f, 0.f, -2.5f};
			const WallGuardOutput o = g.apply(r, NOW, origin, n_north, bx_north, hold);
			CHECK(!o.range_ok);
			CHECK(near(hold[0], 0.5f) && near(hold[1], 0.f));
			CHECK(near(g.totalShift(), 0.f));
		}

		// Signal quality: -1 (unknown) and 1..100 are used, only 0 (bad) is refused.
		const int8_t qualities[] = {-1, 1, 50, 100};

		for (int8_t q : qualities) {
			RangeSample r = range(1.0f);
			r.signal_quality = q;
			CHECK(g.usable(r, NOW));
		}

		// Exactly at the sensor's limits counts (inclusive), just outside does not.
		CHECK(g.usable(range(0.1f), NOW) && g.usable(range(12.f), NOW));
		CHECK(!g.usable(range(0.099f), NOW) && !g.usable(range(12.01f), NOW));
		// Exactly max_age old counts, one microsecond more does not.
		RangeSample edge = range(1.f);
		edge.timestamp_us = NOW - 200000;
		CHECK(g.usable(edge, NOW));
		edge.timestamp_us -= 1;
		CHECK(!g.usable(edge, NOW));
	}

	// A broken estimate or attitude with a good range: no shift, and no NaN written into the
	// hold point (the watchdog trips on the estimate itself).
	{
		const float nan_pos[3] = {NAN, 0.f, -2.5f};
		const float nan_bx[3] = {NAN, 0.f, 0.f};
		const float nan_n[2] = {NAN, 0.f};

		for (int which = 0; which < 3; which++) {
			WallGuard g = guard(0.7f);
			float hold[3] = {0.5f, 0.f, -2.5f};
			const WallGuardOutput o = g.apply(range(0.4f), NOW, which == 0 ? nan_pos : origin,
							  which == 2 ? nan_n : n_north, which == 1 ? nan_bx : bx_north, hold);
			CHECK(near(o.shift_m, 0.f));
			CHECK(std::isfinite(hold[0]) && std::isfinite(hold[1]) && near(hold[0], 0.5f));
			CHECK(near(g.totalShift(), 0.f));
		}
	}

	// A burst of short glitches (a bird, spray) after a real back-off: the ratchet keeps the
	// worst one only, it does not add them up while the vehicle stays where it is.
	{
		WallGuard g = guard(0.7f);
		float hold[3] = {0.f, 0.f, -2.5f};
		g.apply(range(0.4f), NOW, origin, n_north, bx_north, hold);  // 0.3 m back
		const float after_first = hold[0];

		for (int i = 0; i < 20; i++) {
			g.apply(range(0.4f), NOW, origin, n_north, bx_north, hold);
		}

		CHECK(near(hold[0], after_first));
		CHECK(near(g.totalShift(), 0.3f));
	}

	// Guard off (min standoff 0): distances are still reported, the point never moves.
	{
		WallGuard g = guard(0.f);
		CHECK(!g.enabled());
		float hold[3] = {0.5f, 0.f, -2.5f};
		const WallGuardOutput o = g.apply(range(0.55f), NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok);
		CHECK(near(o.clearance_m, 0.05f));
		CHECK(near(hold[0], 0.5f));
	}

	// Wall-range input reference: latched at the first usable range after engage, moved by
	// the guard's shifts, and the error is measured on the wall, not on the estimate.
	{
		WallGuard g = guard(0.7f);
		RangeReference ref{};
		float err = 99.f;
		CHECK(!ref.error(WallGuardOutput{}, err) && near(err, 0.f));  // nothing latched yet

		// Engage at the vehicle, wall 1.5 m ahead: reference 1.5 m, error 0.
		float hold[3] = {0.f, 0.f, -2.5f};
		WallGuardOutput o = g.apply(range(1.5f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 1u, 0.f);
		CHECK(ref.valid() && near(ref.reference(), 1.5f));
		CHECK(ref.error(o, err) && near(err, 0.f));

		// The estimate jumps 0.4 m toward the wall (the vehicle has not moved): the guard's
		// clearance follows the estimate, the reference and the error do not.
		const float jumped[3] = {0.4f, 0.f, -2.5f};
		o = g.apply(range(1.5f), NOW, jumped, n_north, bx_north, hold);
		ref.update(o, 2u, 0.4f);
		CHECK(near(o.clearance_m, 1.9f));
		CHECK(near(ref.reference(), 1.5f));
		CHECK(ref.error(o, err) && near(err, 0.f));

		// The vehicle really moves 0.3 m toward the wall: error +0.3 m.
		o = g.apply(range(1.2f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 3u, 0.f);
		CHECK(ref.error(o, err) && near(err, 0.3f));

		// The guard shifts the hold point back 0.4 m, to its 0.7 m: the distance to keep,
		// measured on the wall, stays 1.5 m.
		float near_hold[3] = {1.f, 0.f, -2.5f};  // hold point 1 m ahead, wall 1.3 m ahead
		o = g.apply(range(1.3f), NOW, origin, n_north, bx_north, near_hold);
		ref.update(o, 4u, 0.f);
		CHECK(near(o.shift_m, 0.4f));
		CHECK(near(ref.reference(), 1.5f));

		// No usable range: no input; a new engage forgets the reference.
		RangeSample stale = range(1.5f);
		stale.timestamp_us = NOW - 500000;
		o = g.apply(stale, NOW, origin, n_north, bx_north, hold);
		ref.update(o, 5u, 0.f);
		CHECK(!ref.error(o, err) && near(err, 0.f));
		ref.engage();
		CHECK(!ref.valid());

		// Pitched 20 deg: the perpendicular distance is range x cos, as in the env.
		const float a = 0.349066f;
		const float bx_pitch[3] = {std::cos(a), 0.f, -std::sin(a)};
		float hold2[3] = {0.f, 0.f, -2.5f};
		o = g.apply(range(2.f), NOW, origin, n_north, bx_pitch, hold2);
		ref.update(o, 6u, 0.f);
		CHECK(near(ref.reference(), 2.f * std::cos(a)));
	}

	// Spike rejection: one outlier is not used and does not move the reference; a real step
	// is accepted at its second reading; repeats of the same reading are decided once.
	{
		WallGuard g = guard(0.f);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		WallGuardOutput o = g.apply(range(1.5f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 1u, 0.f);
		CHECK(ref.error(o, err) && near(err, 0.f));

		o = g.apply(range(6.0f), NOW, origin, n_north, bx_north, hold);  // an outlier
		ref.update(o, 2u, 0.f);
		CHECK(!ref.error(o, err));
		ref.update(o, 2u, 0.f);  // the same reading on the next tick: still rejected
		CHECK(!ref.error(o, err));

		o = g.apply(range(1.52f), NOW, origin, n_north, bx_north, hold);  // back to normal
		ref.update(o, 3u, 0.f);
		CHECK(ref.error(o, err) && near(err, -0.02f));

		// A real 0.5 m step after a dropout, the estimate moved with it (a step it did not
		// see is a surface change: see below).
		o = g.apply(range(1.0f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 400000u, 0.5f);
		CHECK(!ref.error(o, err));
		o = g.apply(range(1.01f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 450000u, 0.5f);
		CHECK(ref.error(o, err) && near(err, 0.49f));
		CHECK(near(ref.reference(), 1.5f));

		// A latch is never taken on a rejected reading.
		ref.engage();
		o = g.apply(range(8.0f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 500000u, 0.f);
		CHECK(!ref.valid());
		o = g.apply(range(1.02f), NOW, origin, n_north, bx_north, hold);
		ref.update(o, 550000u, 0.f);
		CHECK(ref.valid() && near(ref.reference(), 1.02f));
	}

	// Steps (glass, a mirror-like or wet face, water: the beam reads what is behind, 0.5 to
	// 3 m too far, for stretches). A step whose first reading follows the last accepted one
	// closely is a surface change: the input stays usable and continuous. A step after a gap
	// is a move: shorter on the sensor's word, longer only with the estimate's.
	{
		WallGuard g = guard(0.f);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		uint64_t t = 1000000;  // readings 50 ms apart (20 Hz)
		const auto read = [&](float range_m, float along_m, uint64_t gap_us = 0) {
			const float pos[3] = {std::isfinite(along_m) ? along_m : 0.f, 0.f, -2.5f};
			t += 50000 + gap_us;
			RangeSample r = range(range_m);
			r.timestamp_us = t;
			const WallGuardOutput o = g.apply(r, t, pos, n_north, bx_north, hold);
			ref.update(o, r.timestamp_us, along_m);
			return ref.error(o, err);
		};

		CHECK(read(1.5f, 0.f) && near(ref.reference(), 1.5f) && near(err, 0.f));

		// Through the glass: 2 m too long, the estimate still. The first reading waits, then
		// the input goes on as if nothing happened (the vehicle did not move).
		CHECK(!read(3.5f, 0.f));
		CHECK(read(3.5f, 0.f) && near(err, 0.f, 1e-3f) && near(ref.surfaceOffset(), 2.f));
		// The vehicle really moves 0.1 m toward the wall while the beam is through: followed.
		CHECK(read(3.4f, 0.1f) && near(err, 0.1f, 1e-3f));

		// The face again, and through again, 30 times: each flip lands on the surface
		// remembered, so nothing adds up however long it flickers.
		for (int i = 0; i < 30; i++) {
			CHECK(!read(1.41f, 0.1f));
			CHECK(read(1.41f, 0.1f) && near(err, 0.09f, 1e-3f) && near(ref.surfaceOffset(), 0.f));
			CHECK(!read(3.43f, 0.1f));
			CHECK(read(3.43f, 0.1f) && near(err, 0.07f, 1e-3f) && near(ref.surfaceOffset(), 2.f));
		}

		CHECK(!read(1.5f, 0.f));
		CHECK(read(1.5f, 0.f) && near(err, 0.f, 1e-3f));

		// Dust: two short returns that agree are a surface change too. The input holds (it
		// used to back off by the gap) and the wall behind is the surface remembered.
		CHECK(!read(0.4f, 0.f));
		CHECK(read(0.42f, 0.f) && near(err, 0.f, 0.03f) && near(ref.surfaceOffset(), -1.1f, 0.03f));
		CHECK(!read(1.5f, 0.f));
		CHECK(read(1.5f, 0.f) && near(err, 0.f, 1e-3f) && near(ref.surfaceOffset(), 0.f));

		// A quick step is a surface change whatever the estimate says: it jumped 0.3 m at
		// that moment, and the vehicle cannot have gone 0.3 m between two readings.
		CHECK(!read(1.2f, 0.3f));
		CHECK(read(1.2f, 0.3f) && near(err, 0.f, 1e-3f) && near(ref.surfaceOffset(), -0.3f, 1e-3f));
		CHECK(!read(1.5f, 0.f) && read(1.5f, 0.f) && near(ref.surfaceOffset(), 0.f));

		// After a dropout (1 s without readings): the vehicle backed off 0.6 m and the
		// estimate saw it: a move.
		CHECK(!read(2.1f, -0.6f, 1000000));
		CHECK(read(2.1f, -0.6f) && near(err, -0.6f, 1e-3f) && near(ref.surfaceOffset(), 0.f));
		// The estimate jumps 0.5 m (the vehicle has not moved, nor the reading): used.
		CHECK(read(2.1f, -0.1f) && near(err, -0.6f, 1e-3f));
		// After a gap, a step the estimate did not see is a surface change, either way.
		// Closer: the face, or a move toward the wall the estimate missed while the sensor
		// was out; the input does not correct the latter (as v22), the guard still keeps
		// SH_WALL_MIN.
		CHECK(!read(1.4f, -0.1f, 1000000));
		CHECK(read(1.4f, -0.1f) && near(err, -0.6f, 1e-3f) && near(ref.surfaceOffset(), -0.7f, 1e-3f));
		// Longer: used at once, continuous.
		CHECK(!read(2.6f, -0.1f, 1000000));
		CHECK(read(2.6f, -0.1f) && near(err, -0.6f, 1e-3f) && near(ref.surfaceOffset(), 0.5f, 1e-3f));
		// What the estimate says the vehicle moved in the gap is motion, not surface: it
		// went 0.3 m toward the wall and the beam came back to the surface remembered
		// (-0.7 m): a switch to it, and the error shows the 0.3 m.
		CHECK(!read(1.1f, 0.2f, 1000000));
		CHECK(read(1.1f, 0.2f) && near(ref.surfaceOffset(), -0.7f, 1e-3f) && near(err, -0.3f, 1e-3f));

		ref.engage();  // start clean for the next part
		CHECK(read(1.1f, 0.f) && near(ref.reference(), 1.1f) && near(ref.surfaceOffset(), 0.f));

		// No estimate (not finite): a quick step is a surface change; after a gap shorter
		// steps still pass as moves, longer ones never.
		CHECK(!read(3.1f, NAN));
		CHECK(read(3.1f, NAN) && near(err, 0.f, 1e-3f));
		CHECK(!read(1.1f, NAN));
		CHECK(read(1.1f, NAN) && near(err, 0.f, 1e-3f));
		CHECK(!read(0.6f, NAN, 1000000));
		CHECK(read(0.6f, NAN) && near(err, 0.5f, 1e-3f));
		for (int i = 0; i < 5; i++) { CHECK(!read(1.3f, NAN, i == 0 ? 1000000 : 0)); }

		// Gate off: every reading is used, as before.
		RangeReference open{};
		float hold2[3] = {0.f, 0.f, -2.5f};
		WallGuardOutput o = g.apply(range(1.5f), NOW, origin, n_north, bx_north, hold2);
		open.update(o, 1u, 0.f);
		o = g.apply(range(4.f), NOW, origin, n_north, bx_north, hold2);
		open.update(o, 2u, 0.f);
		CHECK(open.error(o, err) && near(err, -2.5f));
	}

	// An engage starts afresh. The distance accepted in the hold before may be metres off, so
	// the first step after an engage passes at its second reading whichever way it goes, and
	// the reference is latched there. A beam through the glass at the engage is latched on
	// what is behind; when the face shows, the vehicle stays where it is.
	{
		WallGuard g = guard(0.f);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		uint64_t t = 1000000;
		const auto read = [&](float range_m) {
			t += 50000;
			RangeSample r = range(range_m);
			r.timestamp_us = t;
			const WallGuardOutput o = g.apply(r, t, origin, n_north, bx_north, hold);
			ref.update(o, r.timestamp_us, 0.f);
			return ref.error(o, err);
		};

		// First hold at 1.5 m; the next engage is at 2.6 m and the estimate was reset in
		// between (it reads the same place): the longer distance is latched all the same.
		ref.engage();
		CHECK(read(1.5f) && near(ref.reference(), 1.5f));
		ref.engage();
		CHECK(!read(2.6f) && !ref.valid());
		CHECK(read(2.6f) && near(ref.reference(), 2.6f) && near(err, 0.f));
		CHECK(!read(4.f) && read(4.f) && near(err, 0.f));  // glass after the latch: continuous
		CHECK(!read(2.6f) && read(2.6f) && near(err, 0.f));

		// Engaged through the glass (3.5 m latched). When the real wall shows at 1.5 m it is
		// a surface change: the error stays 0 (before 2026-12-10 it read 2 m too close and
		// the vehicle backed off by that), and back through the glass it is 0 again.
		ref.engage();
		CHECK(!read(3.5f));
		CHECK(read(3.5f) && near(ref.reference(), 3.5f));
		CHECK(!read(1.5f));
		CHECK(read(1.5f) && near(err, 0.f) && near(ref.surfaceOffset(), -2.f));
		CHECK(!read(3.5f));
		CHECK(read(3.5f) && near(err, 0.f) && near(ref.surfaceOffset(), 0.f));

		// An engage forgets the surface remembered: the hold before may be elsewhere.
		ref.engage();
		CHECK(read(3.5f) && near(ref.reference(), 3.5f));
		CHECK(!read(1.5f) && read(1.5f) && near(ref.surfaceOffset(), -2.f));
	}
	// The same behind the guard's own gate, as the module runs them. The guard holds the
	// first reading of each step back, so the input sees a step one reading late: at a 10 Hz
	// sensor its first reading is still within RANGE_SURFACE_GAP_US of the last accepted one,
	// and the step is a surface change. Long readings cost the guard nothing (it only ever
	// moves the point away from the wall); the input stays continuous through them.
	{
		WallGuardLimits l{};
		l.min_standoff_m = 0.7f;
		l.spike_gate_m = 0.25f;
		WallGuard g{};
		g.setLimits(l);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		uint64_t t = 1000000;
		const auto read = [&](float range_m) {
			t += 100000;  // 10 Hz
			RangeSample r = range(range_m);
			r.timestamp_us = t;
			const WallGuardOutput o = g.apply(r, t, origin, n_north, bx_north, hold);
			ref.update(o, r.timestamp_us, 0.f);
			return ref.error(o, err);
		};

		CHECK(read(1.5f) && near(err, 0.f));

		CHECK(!read(4.2f));  // the guard's gate holds the first one back
		CHECK(!read(4.2f));  // the input's gate the second
		for (int i = 0; i < 20; i++) { CHECK(read(4.2f) && near(err, 0.f)); }

		CHECK(!read(1.5f));
		CHECK(!read(1.5f));
		CHECK(read(1.5f) && near(err, 0.f));
		CHECK(near(hold[0], 0.f) && near(ref.reference(), 1.5f));  // nothing moved
	}

	// The guard's own spike gate (dust, fog: short returns off the particles). A lone short
	// reading is held back and moves nothing; a short reading the next one agrees with is
	// used, and moves the point at the third; a repeat of the same reading is decided once; long
	// outliers are held back too; the gate is off by default.
	{
		WallGuardLimits l{};
		l.min_standoff_m = 0.7f;
		l.spike_gate_m = 0.25f;
		WallGuard g{};
		g.setLimits(l);
		float hold[3] = {0.f, 0.f, -2.5f};
		RangeSample r = range(1.0f);
		r.timestamp_us = NOW - 20000;
		WallGuardOutput o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok && !o.spike && near(o.shift_m, 0.f));

		r = range(0.15f);  // a short return off the dust
		r.timestamp_us = NOW - 15000;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(!o.range_ok && o.spike && near(o.wall_m, 0.15f) && near(o.shift_m, 0.f));
		CHECK(near(hold[0], 0.f) && near(g.totalShift(), 0.f));
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);  // the same reading, next tick
		CHECK(!o.range_ok && o.spike && near(hold[0], 0.f));

		r = range(0.98f);  // the wall again: used at once
		r.timestamp_us = NOW - 10000;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok && !o.spike && near(o.shift_m, 0.f));

		r = range(0.4f);  // a real step toward the wall: held once...
		r.timestamp_us = NOW - 5000;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(!o.range_ok && o.spike && near(hold[0], 0.f));
		r = range(0.41f);  // ...used when the next reading agrees...
		r.timestamp_us = NOW - 3000;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok && !o.confirmed && near(o.shift_m, 0.f) && near(g.backOffSpeed(o), 0.f));
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);  // (the same reading is not a third)
		CHECK(!o.confirmed && near(hold[0], 0.f));
		r = range(0.42f);  // ...and acted on at the third
		r.timestamp_us = NOW - 1000;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(o.range_ok && o.confirmed && near(o.shift_m, 0.28f) && near(hold[0], -0.28f));
		CHECK(near(g.backOffSpeed(o), 0.5f));

		r = range(6.0f);  // a long outlier: held back as well
		r.timestamp_us = NOW - 500;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(!o.range_ok && o.spike);
		CHECK(!g.acceptWall(NOW - 500, 6.0f) && g.acceptWall(NOW - 400, 0.45f));

		// A new engage keeps the gate's memory (it belongs to the sensor): the first reading
		// after it is judged against the last accepted one.
		g.engage();
		r = range(0.1f);
		r.timestamp_us = NOW - 100;
		o = g.apply(r, NOW, origin, n_north, bx_north, hold);
		CHECK(!o.range_ok && o.spike);

		// Gate 0 (the default): every usable reading is used.
		WallGuard off = guard(0.7f);
		float hold2[3] = {0.f, 0.f, -2.5f};
		off.apply(range(1.0f), NOW, origin, n_north, bx_north, hold2);
		o = off.apply(range(0.15f), NOW, origin, n_north, bx_north, hold2);
		CHECK(o.range_ok && near(o.shift_m, 0.55f));
	}

	// Three readings in a row before the guard acts on a step (dust, 2026-12-26). The readings of
	// a Gazebo flight at 20 Hz (field_dust_silence, seed 3): the wall 0.79 m away and two short
	// returns with a lost one between them. On two readings the hold point jumped 0.48 m back
	// and PX4 swung the drone out and in again to 0.39 m from the wall.
	{
		WallGuardLimits l{};
		l.min_standoff_m = 0.7f;
		l.spike_gate_m = 0.25f;
		WallGuard g{};
		g.setLimits(l);
		float hold[3] = {0.f, 0.f, -2.5f};
		float pos[3] = {0.f, 0.f, -2.5f};
		uint64_t t = 1000000;
		const auto read = [&](float range_m) {
			t += 60000;
			RangeSample r = range(range_m);
			r.timestamp_us = t;
			return g.apply(r, t, pos, n_north, bx_north, hold);
		};

		for (const float d : {0.83f, 0.79f, 0.87f, 0.75f, 0.24f, 0.22f, 0.86f, 0.78f, 0.79f, 0.76f, 0.77f}) {
			const WallGuardOutput o = read(d);
			CHECK(near(o.shift_m, 0.f) && near(g.backOffSpeed(o), 0.f));
		}

		CHECK(near(hold[0], 0.f) && near(g.totalShift(), 0.f));

		// In a row: a reading of the wall between short ones starts the count again.
		for (const float d : {0.24f, 0.22f, 0.78f, 0.23f, 0.24f, 0.78f, 0.77f}) { CHECK(near(read(d).shift_m, 0.f)); }

		CHECK(near(hold[0], 0.f));

		// A wall already read three times keeps its standing through a lone short return, and
		// an estimate that jumps away from it (the hold point now 0.3 m further ahead) is
		// answered at the first reading.
		read(0.78f);
		read(0.2f);
		pos[0] = -0.3f;
		const WallGuardOutput jump = read(0.79f);
		CHECK(jump.confirmed && near(jump.shift_m, 0.21f) && near(hold[0], -0.21f));

		// A real surface that comes closer: the third reading, 0.12 s after the first.
		CHECK(near(read(0.5f).shift_m, 0.f));
		CHECK(near(read(0.5f).shift_m, 0.f));
		CHECK(near(read(0.5f).shift_m, 0.29f));
	}

	// Back-off on the vehicle's own measured distance (Structure Hover and Land): nothing
	// outside the standoff, gain x shortfall inside it, capped; nothing without a usable
	// reading or with the guard off.
	{
		WallGuard g = guard(0.7f);
		WallGuardOutput o{};
		o.range_ok = true;
		o.confirmed = true;
		o.wall_m = 0.9f;
		CHECK(near(g.backOffSpeed(o), 0.f));
		o.wall_m = 0.7f;
		CHECK(near(g.backOffSpeed(o), 0.f));
		o.wall_m = 0.6f;
		CHECK(near(g.backOffSpeed(o), 0.2f));
		o.wall_m = 0.2f;
		CHECK(near(g.backOffSpeed(o), 0.5f));
		o.range_ok = false;
		CHECK(near(g.backOffSpeed(o), 0.f));
		WallGuard off = guard(0.f);
		o.range_ok = true;
		CHECK(near(off.backOffSpeed(o), 0.f));
	}

	// Retreat cap (SH_SHIFT_MAX): a sensor stuck reading 0.3 m while the vehicle follows the
	// hold point back would ratchet it away for ever; with a 1 m cap it moves 1 m and stops,
	// telling the module once per tick that it is capped. Cap 0 is no cap.
	{
		WallGuardLimits l{};
		l.min_standoff_m = 0.7f;
		l.max_total_shift_m = 1.0f;
		WallGuard g{};
		g.setLimits(l);
		float pos[3] = {0.f, 0.f, -2.5f};
		float hold[3] = {0.f, 0.f, -2.5f};
		WallGuardOutput o = g.apply(range(0.3f), NOW, pos, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.4f) && !o.capped && !g.capped());
		pos[0] = hold[0];  // the vehicle reaches the point; the reading is still 0.3 m
		o = g.apply(range(0.3f), NOW, pos, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.4f) && !o.capped && near(g.totalShift(), 0.8f));
		pos[0] = hold[0];
		o = g.apply(range(0.3f), NOW, pos, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.2f) && o.capped && g.capped());
		CHECK(near(o.clearance_m, 0.5f));  // short of the standoff: the cap held it
		CHECK(near(g.totalShift(), 1.0f) && near(hold[0], -1.0f));
		pos[0] = hold[0];
		o = g.apply(range(0.3f), NOW, pos, n_north, bx_north, hold);
		CHECK(near(o.shift_m, 0.f) && o.capped && o.range_ok && near(hold[0], -1.0f));
		g.engage();
		CHECK(!g.capped());  // a new hold starts the count again

		WallGuard free = guard(0.7f);
		float pos2[3] = {0.f, 0.f, -2.5f};
		float hold2[3] = {0.f, 0.f, -2.5f};

		for (int i = 0; i < 10; i++) {
			const WallGuardOutput f = free.apply(range(0.3f), NOW, pos2, n_north, bx_north, hold2);
			CHECK(near(f.shift_m, 0.4f) && !f.capped);
			pos2[0] = hold2[0];
		}

		CHECK(near(free.totalShift(), 4.0f) && !free.capped());
	}

	// Giving the hold point back (SH_WALL_BACK): after a jump the guard answered has faded, the
	// point eases back to where it was, once the range has shown room for give_back_after_us.
	{
		WallGuardLimits l{};
		l.min_standoff_m = 0.7f;
		l.give_back_mps = 0.1f;

		// One hold: the vehicle is really still at `wall` m; the estimate is off by `off` (minus
		// is away from the wall, as in docs/long-holds.md seed 2).
		struct Hold {
			WallGuard g{};
			uint64_t t{NOW};
			float hold[3] = {0.f, 0.f, -2.5f};
			float back{0.f};
			WallGuardOutput tick(float wall, float off, float surface = 0.f, bool allowed = true, bool blind = false)
			{
				const float n[2] = {1.f, 0.f};
				const float bx[3] = {1.f, 0.f, 0.f};
				const float pos[3] = {off, 0.f, -2.5f};
				t += 20000;
				RangeSample r = range(wall);
				r.timestamp_us = blind ? t - 500000 : t;
				const WallGuardOutput o = g.apply(r, t, pos, n, bx, hold);
				back = g.giveBack(o, t, allowed, surface, n, hold);
				return o;
			}
			void run(int ticks, float wall, float off, float surface = 0.f, bool allowed = true)
			{
				for (int i = 0; i < ticks; i++) { tick(wall, off, surface, allowed); }
			}
		};

		// A 1.1 m jump away from the wall: 0.8 m back at once, and no return while it lasts.
		Hold h{};
		h.g.setLimits(l);
		h.run(10, 1.0f, 0.f);
		CHECK(near(h.hold[0], 0.f));
		h.run(500, 1.0f, -1.1f);
		CHECK(near(h.g.totalShift(), 0.8f) && near(h.hold[0], -0.8f));
		const Hold jumped = h;

		// Faded: nothing for the first 5 s, then 0.1 m/s, then it stops at the engage point.
		h.run(249, 1.0f, 0.f);
		CHECK(near(h.g.totalShift(), 0.8f));
		h.run(101, 1.0f, 0.f);  // 2 s of return
		CHECK(near(h.g.totalShift(), 0.6f, 0.005f) && near(h.hold[0], -0.6f, 0.005f));
		CHECK(near(h.back, 0.002f, 1e-4f));
		h.run(1000, 1.0f, 0.f);
		CHECK(near(h.g.totalShift(), 0.f) && near(h.hold[0], 0.f, 1e-3f) && near(h.back, 0.f));

		// Off (0, the default): the point stays where it is, as before.
		h = jumped;
		WallGuardLimits never = l;
		never.give_back_mps = 0.f;
		h.g.setLimits(never);
		h.run(2000, 1.0f, 0.f);
		CHECK(near(h.hold[0], -0.8f));

		// The jump only half faded: it stops give_back_margin_m clear of the standoff, never at it.
		h = jumped;
		h.run(3000, 1.0f, -0.6f);
		CHECK(near(h.hold[0], -0.4f, 0.003f));  // 1.0 - (hold + 0.6) = 0.8 m of clearance
		CHECK(near(h.g.totalShift(), 0.4f, 0.003f));

		// The vehicle itself still close to the wall: not yet, wherever the point is.
		h = jumped;
		h.run(2000, 0.75f, 0.f);
		CHECK(near(h.hold[0], -0.8f));

		// A break in the range (stale), or a tick the module does not allow (a stale fix, a
		// guarded mode, the keep-out in use), starts the 5 s again.
		for (int which = 0; which < 2; which++) {
			h = jumped;

			for (int i = 0; i < 20; i++) {
				h.run(200, 1.0f, 0.f);
				h.tick(1.0f, 0.f, 0.f, which == 0, which == 0);
				h.tick(1.0f, 0.f, 0.f, which != 1);
			}

			CHECK(near(h.hold[0], -0.8f));
		}

		// Another surface (glass: the beam reads what is behind, 2 m too far): never on it; back
		// on the one the shift was measured on, after 5 s.
		h = jumped;
		h.run(2000, 3.0f, 0.f, 2.f);
		CHECK(near(h.hold[0], -0.8f));
		h.run(240, 1.0f, 0.f, 0.f);
		CHECK(near(h.hold[0], -0.8f));
		h.run(1200, 1.0f, 0.f, 0.f);
		CHECK(near(h.hold[0], 0.f, 1e-3f));

		// Part of the way back the wall comes closer: the ratchet answers at once and in full.
		h = jumped;
		h.run(550, 1.0f, 0.f);
		CHECK(near(h.hold[0], -0.2f, 0.005f));
		h.tick(0.3f, 0.f);
		CHECK(near(h.hold[0], -0.4f, 1e-3f) && near(h.back, 0.f));
		h.run(240, 1.0f, 0.f);
		CHECK(h.hold[0] <= -0.4f + 1e-3f);  // and the wait starts again

		// A long gap between ticks does not turn into a big step.
		h = jumped;
		h.run(300, 1.0f, 0.f);
		const float before = h.hold[0];
		h.t += 100000;
		h.tick(1.0f, 0.f);
		CHECK(h.hold[0] - before < 0.006f);

		// Guard off, or a NaN normal: nothing moves.
		h = jumped;
		WallGuardLimits off = l;
		off.min_standoff_m = 0.f;
		h.g.setLimits(off);
		h.run(2000, 1.0f, 0.f);
		CHECK(near(h.hold[0], -0.8f));

		// The estimate jumps and the guard moves the point back, then gives it back: the
		// wall-range input says the vehicle is where it should be, all along.
		Hold k{};
		k.g.setLimits(l);
		RangeReference ref{};
		float err = 0.f;
		const auto both = [&](int ticks, float off_m) {
			for (int i = 0; i < ticks; i++) {
				const WallGuardOutput o = k.tick(1.0f, off_m, ref.surfaceOffset());
				ref.update(o, k.t, off_m);
				CHECK(ref.error(o, err) && near(err, 0.f));
			}
		};
		both(10, 0.f);
		both(10, -1.1f);
		CHECK(near(k.hold[0], -0.8f, 1e-3f));
		both(1500, 0.f);
		CHECK(near(k.hold[0], 0.f, 3e-3f));
	}

	// A pass whose line leans into the wall (docs/whole-job.md): the moving point runs up to the
	// guard and is held at 0.7 m, tick after tick, while the vehicle keeps its 1.0 m. The
	// distance to keep stays 1.0 m.
	{
		WallGuard g = guard(0.7f);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		uint64_t t = NOW;

		for (int i = 0; i < 1000; i++) {  // 10 s at 100 Hz, 0.09 m/s toward the wall
			t += 10000;
			RangeSample s = range(1.0f);
			s.timestamp_us = t;
			const WallGuardOutput o = g.apply(s, t, origin, n_north, bx_north, hold);
			ref.update(o, t, 0.f);
			CHECK(ref.error(o, err) && near(err, 0.f));
			hold[0] += 0.0009f;
		}

		CHECK(near(g.totalShift(), 0.6f, 1e-2f));
		CHECK(near(ref.reference(), 1.0f));

		// A column 0.5 m away beside the pass, inside the standoff: the input asks for the
		// guard's 0.7 m from it, and for the 1.0 m again once the wall is back.
		const auto see = [&](float wall_m) {
			for (int i = 0; i < 3; i++) {
				t += 50000;
				RangeSample s = range(wall_m);
				s.timestamp_us = t;
				const WallGuardOutput o = g.apply(s, t, origin, n_north, bx_north, hold);
				ref.update(o, t, 0.f);
				ref.error(o, err);
			}
		};
		see(0.5f);
		CHECK(near(ref.surfaceOffset(), -0.5f));
		CHECK(near(err, 0.2f));
		see(1.0f);
		CHECK(near(ref.surfaceOffset(), 0.f));
		CHECK(near(err, 0.f));
	}

	// Dust, readings of a Gazebo flight (docs/vio-render.md), the vehicle standing 1.0 m off: 0.69 m
	// after 0.91 is short but inside the gate, so it is accepted. The wall behind it is then a step
	// from it, and was taken for a new surface 0.4 m farther away: the vehicle went out to it. It is
	// where the readings before had it, so nothing changed.
	{
		const float dust[][2] = {{4.33f, 1.05f}, {4.45f, 0.92f}, {4.57f, 0.43f}, {4.63f, 1.03f}, {4.69f, 0.91f},
			{4.75f, 0.69f}, {4.81f, 0.95f}, {5.05f, 0.95f}, {5.16f, 1.11f}, {5.35f, 0.21f}, {5.52f, 1.03f}
		};
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		WallGuardOutput o{};
		o.range_ok = true;
		const auto see = [&](float at_s, float wall_m) {
			o.wall_m = wall_m;
			o.clearance_m = ref.valid() ? o.clearance_m : wall_m;
			ref.update(o, NOW + static_cast<uint64_t>(at_s * 1e6f), 0.f, 0.f);
		};
		see(4.20f, 1.0f);

		for (const auto &d : dust) {
			see(d[0], d[1]);
			CHECK(near(ref.surfaceOffset(), 0.f));
		}

		// A wall that really is somewhere else still is: 0.4 m farther, at its second reading.
		see(5.58f, 1.42f);
		CHECK(near(ref.surfaceOffset(), 0.f));
		see(5.64f, 1.43f);
		CHECK(near(ref.surfaceOffset(), 0.4f, 0.05f));
	}

	// Without an estimate, a longer distance after a gap is not used, however often it is read:
	// nothing says whether the vehicle or the surface moved.
	{
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		uint64_t t = NOW;
		float err = 0.f;
		const auto see = [&](float m) {
			t += 60000;
			WallGuardOutput o{};
			o.range_ok = true;
			o.wall_m = m;
			o.clearance_m = m;
			ref.update(o, t, NAN);
			return ref.error(o, err);
		};
		CHECK(see(0.9f) && see(0.88f));
		t += 250000;  // lost, or thrown out
		CHECK(!see(1.9f) && !see(1.9f) && see(0.9f) && near(err, 0.f));
	}

	// Racking (docs/racking.md): the third new surface within 10 s says the front is uneven, and
	// it stays so until the next engage. Two (glass and its frame, dust) do not.
	{
		WallGuard g = guard(0.f);
		RangeReference ref{};
		ref.setSpikeGate(0.25f);
		float err = 0.f;
		float hold[3] = {0.f, 0.f, -2.5f};
		uint64_t t = NOW;
		const auto see = [&](float wall_m, float seconds) {
			for (int i = 0; i < static_cast<int>(seconds * 20.f + 0.5f); i++) {
				t += 50000;
				RangeSample s = range(wall_m);
				s.timestamp_us = t;
				const WallGuardOutput o = g.apply(s, t, origin, n_north, bx_north, hold);
				ref.update(o, t, 0.f);
				CHECK(i == 0 || ref.error(o, err));  // a step's first reading waits
			}
		};
		see(1.0f, 1.f);
		see(1.6f, 1.f);  // an empty bay
		see(2.2f, 1.f);  // the back of it
		CHECK(!ref.uneven());
		see(1.6f, 1.f);  // known: not counted
		CHECK(!ref.uneven());
		see(1.0f, 1.f);  // known no more: the third
		CHECK(ref.uneven());
		see(1.0f, 30.f);  // a flat stretch does not bring the distance back
		CHECK(ref.uneven());

		// An engage forgets them, and latches the distance afresh on the point as it is now.
		hold[0] = 0.1f;
		ref.engage();
		see(1.0f, 0.2f);
		CHECK(!ref.uneven());
		CHECK(near(ref.reference(), 0.9f) && near(ref.surfaceOffset(), 0.f) && near(err, -0.1f));

		// Slower than three in 10 s: never.
		see(1.0f, 6.f);
		see(1.6f, 6.f);
		see(2.2f, 6.f);
		see(3.0f, 6.f);
		CHECK(!ref.uneven());
	}

	// The beam slides along the side of a box, 0.15 m deeper at each reading: every one is inside
	// the gate, and with the vehicle's speed known none of it is the vehicle (docs/racking.md).
	// Without a speed it reads as motion, as before. A vehicle that really moves away that fast
	// is followed to the centimetre, and so is one whose speed the estimate has 0.3 m/s wrong.
	{
		const auto fly = [&](float deeper_mps, float moves_mps, float speed_mps, bool &uneven) {
			WallGuard g = guard(0.f);
			RangeReference ref{};
			ref.setSpikeGate(0.25f);
			float hold[3] = {0.f, 0.f, -2.5f};
			float err = 0.f, wall = 1.f, off = 0.f;
			uint64_t t = NOW;

			for (int i = 0; i < 60; i++) {
				t += 50000;

				if (i >= 20 && i < 40) {  // a second of it
					wall += (deeper_mps + moves_mps) * 0.05f;
					off += moves_mps * 0.05f;
				}

				RangeSample s = range(wall);
				s.timestamp_us = t;
				const float pos[3] = {-off, 0.f, -2.5f};
				const WallGuardOutput o = g.apply(s, t, pos, n_north, bx_north, hold);
				ref.update(o, t, -off, i >= 20 && i < 40 ? -speed_mps : 0.f);
				(void)ref.error(o, err);
			}

			uneven = ref.uneven();
			return err + off;  // what the input has wrong
		};
		bool uneven = false;
		CHECK(std::fabs(fly(3.f, 0.f, 0.f, uneven)) < 0.25f && uneven);
		CHECK(near(fly(3.f, 0.f, NAN, uneven), -3.f, 1e-3f) && !uneven);
		CHECK(near(fly(0.f, 1.5f, 1.5f, uneven), 0.f, 1e-3f) && !uneven);
		CHECK(near(fly(0.f, 0.6f, 0.3f, uneven), 0.f, 1e-3f) && !uneven);
	}

	testDoubtedGuard();

	if (failures == 0) {
		std::printf("wall guard tests: all passed\n");
		return 0;
	}

	std::printf("wall guard tests: %d failure(s)\n", failures);
	return 1;
}
