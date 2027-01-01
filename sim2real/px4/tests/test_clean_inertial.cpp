/**
 * CleanInertial: a VIO that runs away slowly against the gyro and the accelerometer alone, and
 * what those two know once the alarm has come. Plain g++, as CI runs it (sim2real/px4/README.md
 * "Unit tests").
 */

#include "CleanInertial.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using structure_hold::CleanInertial;

#define CHECK(cond) \
	do { if (!(cond)) { std::printf("FAILED %s:%d  %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

namespace
{
constexpr double G = 9.80665;

struct Quat { double w, x, y, z; };

Quat mul(const Quat &a, const Quat &b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat about(double x, double y, double z)  // a rotation vector, rad
{
	const double n = std::sqrt(x * x + y * y + z * z);
	const double s = n > 1e-12 ? std::sin(0.5 * n) / n : 0.5;
	return {std::cos(0.5 * n), x * s, y * s, z * s};
}

void turned(const Quat &q, const double a[3], double out[3])
{
	const Quat r = mul(mul(q, {0.0, a[0], a[1], a[2]}), {q.w, -q.x, -q.y, -q.z});
	out[0] = r.x;
	out[1] = r.y;
	out[2] = r.z;
}

/** A vehicle that sways and leans, its IMU at 250 Hz, an EKF2 whose level and velocity can be
 * wrong, and a VIO at 30 Hz whose velocity can run off north and which reports 40 ms late. */
struct Flight {
	CleanInertial c{};
	double t{1.0};             // s
	double v[3] {0, 0, 0};     // true velocity, NED
	Quat q{1, 0, 0, 0};        // true attitude, body to NED
	double gyro_bias[3] {0.002, -0.003, 0.001}, accel_bias[3] {0.1, -0.05, 0.08};
	double known_gyro_bias[3] {0.002, -0.003, 0.001}, known_accel_bias[3] {0.1, -0.05, 0.08};
	double run_accel{0}, run_v{0};   // the VIO's false velocity north
	double tilt{0}, tilt_rate{0};    // EKF2's level, wrong about east, rad
	double shake{0};                 // and its level shaken by a noisy VIO, rad
	double yaw{0};                   // EKF2's north turned from ours
	double v_ekf_error{0};
	uint8_t q_counter{0}, fix_counter{0};
	bool fixes{true}, imu{true};
	int step{0};

	struct Late { uint64_t t; double v[3]; };
	Late late[16] {};
	int fix_n{0};

	void run(double seconds)
	{
		const double dt = 0.004;

		for (int n = static_cast<int>(seconds / dt + 0.5); n > 0; n--) {
			const double w[3] = {0.12 * std::cos(1.1 * t), 0.15 * std::cos(0.8 * t + 1.0), 0.1 * std::sin(0.3 * t)};
			const double a[3] = {0.8 * std::cos(0.9 * t), 0.6 * std::sin(1.3 * t), 0.3 * std::sin(0.7 * t)};
			const Quat mid = mul(q, about(0.5 * w[0] * dt, 0.5 * w[1] * dt, 0.5 * w[2] * dt));
			const double f[3] = {a[0], a[1], a[2] - G};
			double fb[3];
			turned({mid.w, -mid.x, -mid.y, -mid.z}, f, fb);
			q = mul(q, about(w[0] * dt, w[1] * dt, w[2] * dt));
			float gyro[3], accel[3];

			for (int i = 0; i < 3; i++) {
				v[i] += a[i] * dt;
				gyro[i] = static_cast<float>(w[i] + gyro_bias[i]);
				accel[i] = static_cast<float>(fb[i] + accel_bias[i]);
			}

			t += dt;
			step++;
			tilt += tilt_rate * dt;
			run_v += run_accel * dt;
			const uint64_t us = static_cast<uint64_t>(t * 1e6 + 0.5);

			if (imu) { c.imu(us, gyro, accel); }

			if (step % 50 == 0) {
				float bg[3], ba[3];

				for (int i = 0; i < 3; i++) {
					bg[i] = static_cast<float>(known_gyro_bias[i]);
					ba[i] = static_cast<float>(known_accel_bias[i]);
				}

				c.bias(bg, ba);
			}

			const Quat e = estimated();
			const float qe[4] = {static_cast<float>(e.w), static_cast<float>(e.x), static_cast<float>(e.y), static_cast<float>(e.z)};
			double ve[3];
			turned(about(0, 0, yaw), v, ve);
			const float vf[3] = {static_cast<float>(ve[0] + v_ekf_error), static_cast<float>(ve[1]), static_cast<float>(ve[2])};
			c.ekf(us, qe, q_counter, vf);

			if (fixes && step % 8 == 0) {
				double vo[3] = {v[0] + run_v, v[1], v[2]};
				Late &l = late[fix_n % 16];
				l.t = us;
				turned(about(0, 0, yaw), vo, l.v);
				++fix_n;
				const Late &o = late[(fix_n + 15 - 1) % 16];  // one fix behind: 32 ms

				if (fix_n > 1) {
					c.fix(o.t, static_cast<float>(o.v[0]), static_cast<float>(o.v[1]), static_cast<float>(o.v[2]), fix_counter);
				}
			}
		}
	}

	/** EKF2's attitude: the true one, its level off by ``tilt`` and its north by ``yaw``. */
	Quat estimated() const
	{
		const double s = shake * (std::sin(1.7 * t) + std::sin(2.9 * t + 1.0));
		return mul(mul(about(0, 0, yaw), about(0, tilt + s, 0)), q);
	}

	/** Until the check speaks, or -1 after ``most`` seconds. */
	double until(double most)
	{
		for (double s = 0; s < most; s += 0.05) {
			run(0.05);

			if (c.runaway()) { return s; }
		}

		return -1.0;
	}

	double velocityError() const
	{
		float now[3];
		c.velocity(now);
		return std::sqrt(std::pow(static_cast<double>(now[0]) - v[0], 2) + std::pow(static_cast<double>(now[1]) - v[1], 2)
				 + std::pow(static_cast<double>(now[2]) - v[2], 2));
	}

	/** A slow runaway as EKF2 meets it: a second in, its level turns until gravity explains the VIO. */
	void runaway(double a)
	{
		run_accel = a;
		run(1.0);
		tilt_rate = -a / G / 2.0;
		run(2.0);
		tilt_rate = 0;
	}
};

void testFlyingAboutIsNotARunaway()
{
	Flight f;
	f.c.setLimit(0.3f);
	float worst = 0.f;

	for (int i = 0; i < 600; i++) {
		f.run(0.1);
		worst = std::fmax(worst, f.c.disagreement());
	}

	CHECK(!f.c.runaway());
	CHECK(worst > 0.f && worst < 0.15f);  // the VIO's 32 ms of delay is in it
}

void testSlowRunawayThatEkf2TiltsAfter()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.run_accel = 0.2;
	const double s = f.until(1.0);
	CHECK(s < 0);
	f.tilt_rate = -0.2 / G / 2.0;
	CHECK(f.until(2.0) < 0);
	f.tilt_rate = 0;
	const double more = f.until(8.0);
	CHECK(more > 1.0 && more < 4.0);
}

void testSpeaksAboutTheRunawayTimesTheWindow()
{
	Flight f;
	f.run(21.0);
	f.runaway(0.15);
	f.run(3.2);
	CHECK(!f.c.runaway());  // no limit set
	CHECK(std::fabs(f.c.disagreement() - 0.15f * 6.f) < 0.12f);
	// Only while the window begins before the runaway did: then EKF2's level hides it here too.
	f.run(30.0);
	CHECK(f.c.disagreement() < 0.2f);
}

void testALevelShakenByDustIsNotARunaway()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.shake = 0.012;  // 0.24 m/s^2 at the worst, 1.4 m/s if one moment's level were carried on
	float worst = 0.f;

	for (int i = 0; i < 600; i++) {
		f.run(0.1);
		worst = std::fmax(worst, f.c.disagreement());
	}

	CHECK(!f.c.runaway() && worst < 0.7f);
	f.run_accel = 0.2;  // and one is still seen through it
	CHECK(f.until(9.0) > 3.0);
}

void testWhatIsWrongAllAlongDoesNotCount()
{
	Flight f;
	f.c.setLimit(0.5f);
	f.tilt = 0.015;  // EKF2's level: 0.9 m/s over the window, in every window
	f.run(21.0);
	float worst = 0.f;

	for (int i = 0; i < 400; i++) {
		f.run(0.1);
		worst = std::fmax(worst, f.c.disagreement());
	}

	CHECK(!f.c.runaway() && worst > 0.f && worst < 0.22f);
	f.tilt_rate = -0.0005;  // and slowly another one
	f.run(40.0);
	CHECK(!f.c.runaway());
	f.tilt_rate = 0;
	f.run(20.0);
	f.run_accel = 0.2;  // a runaway on top still does
	CHECK(f.until(9.0) > 1.0);
}

void testNothingIsSaidBeforeThereIsAWindowToCompareWith()
{
	Flight f;
	f.c.setLimit(0.8f);
	f.known_gyro_bias[1] += 0.002;  // EKF2 has not settled yet: over the limit by itself
	f.run(12.0);
	CHECK(!f.c.runaway() && !(f.c.disagreement() > 0.f));
	f.known_gyro_bias[1] -= 0.002;
	f.run(9.0);
	CHECK(!f.c.runaway() && f.c.disagreement() > 0.f);
}

void testRestartOfTheVioClearsIt()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.run_accel = 0.4;
	CHECK(f.until(8.0) > 0);
	f.c.hold();
	CHECK(f.c.holding());
	f.run_accel = 0;
	f.run_v = 0;  // three metres a second at once, but it says so
	f.fix_counter = 1;
	f.run(0.2);
	CHECK(!f.c.runaway() && !f.c.holding());
	f.run(20.0);
	CHECK(!f.c.runaway());
}

void testAStepWithoutARestartIsARunaway()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.run_v = 1.5;
	CHECK(f.until(1.5) >= 0);
}

void testEkf2TurningNorthIsNotARunaway()
{
	Flight f;
	f.c.setLimit(0.5f);
	f.run(21.0);
	f.yaw = 1.5;
	f.q_counter = 1;
	f.run(21.0);
	CHECK(!f.c.runaway());
	CHECK(f.c.disagreement() > 0.f);  // and it is watching again
}

void testSilenceStartsTheWindowOver()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.fixes = false;
	f.run(1.0);
	f.fixes = true;
	f.run(1.0);
	CHECK(f.c.disagreement() > 0.f);  // a second of silence: the slots are kept
	f.fixes = false;
	f.run(3.0);
	f.run_v = 2.0;  // found itself again at another speed
	f.fixes = true;
	f.run(5.0);
	CHECK(!f.c.runaway());
	CHECK(!(f.c.disagreement() > 0.f));
	f.run(10.0);
	CHECK(!f.c.runaway());
}

void testAHoleInTheImuStartsOver()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.imu = false;
	f.run(0.3);
	f.imu = true;
	f.run(3.0);
	CHECK(!(f.c.disagreement() > 0.f));
	f.run(18.0);
	CHECK(f.c.disagreement() > 0.f && !f.c.runaway());
}

void testAnotherGyroStartsOver()
{
	Flight f;
	f.run(21.0);
	CHECK(f.c.disagreement() > 0.f);
	f.c.sensorChanged();
	f.run(3.0);
	CHECK(!(f.c.disagreement() > 0.f));
	f.run(14.0);  // two windows, but no reading before to compare with
	CHECK(!(f.c.disagreement() > 0.f));
	f.run(4.0);
	CHECK(f.c.disagreement() > 0.f);
}

void testBadNumbersAreLeftOut()
{
	Flight f;
	f.c.setLimit(0.5f);
	f.run(21.0);
	const float bad[3] = {NAN, 0.f, 0.f}, zero[3] = {0.f, 0.f, 0.f};
	const uint64_t us = static_cast<uint64_t>(f.t * 1e6) + 1000;
	f.c.imu(us, bad, zero);
	f.c.bias(bad, zero);
	f.c.fix(us, NAN, NAN, NAN, 0);
	f.run(21.0);
	CHECK(std::isfinite(f.c.disagreement()) && f.c.disagreement() > 0.f && !f.c.runaway());
}

void testAfterTheAlarmItKnowsTheTrueVelocity()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.runaway(0.3);
	CHECK(f.until(4.0) >= 0);
	// EKF2 blames its sensors as well, just before the alarm.
	f.known_gyro_bias[1] += 0.001;
	f.known_accel_bias[0] += 0.1;
	f.run(0.3);
	f.c.hold();
	CHECK(f.c.holding());
	CHECK(f.velocityError() < 0.05);
	// And goes on being wrong, in everything it says.
	f.v_ekf_error = 3.0;
	f.tilt_rate = 0.003;
	f.q_counter = 1;
	f.run(10.0);
	CHECK(f.c.holding());
	CHECK(f.velocityError() < 0.1);
	f.run(45.0);
	CHECK(f.c.holding() && f.velocityError() < 0.4);
}

void testNothingToHoldOnToRightAfterTheStart()
{
	Flight f;
	f.run(1.5);
	f.c.hold();
	CHECK(!f.c.holding());
}

void testLeanInEkf2sLevel()
{
	Flight f;
	f.run(21.0);
	f.c.hold();
	f.tilt = 0.04;
	f.q_counter = 1;
	f.run(0.1);
	const float want[2] = {0.5f, -0.3f};
	float give[2] {};
	f.c.lean(want, give);
	// PX4 points the thrust along (give, -g) in EKF2's level: turned back it is (want, -g).
	const double thrust[3] = {static_cast<double>(give[0]), static_cast<double>(give[1]), -G};
	double real[3];
	turned(about(0, -0.04, 0), thrust, real);
	CHECK(std::fabs(real[0] * -G / real[2] - 0.5) < 0.01);
	CHECK(std::fabs(real[1] * -G / real[2] + 0.3) < 0.01);
	CHECK(std::fabs(give[0] - 0.5f) > 0.3f);  // and it was not nothing

	// With nothing to hold on to it passes through.
	CleanInertial none;
	none.lean(want, give);
	CHECK(std::fabs(give[0] - 0.5f) < 1e-6f && std::fabs(give[1] + 0.3f) < 1e-6f);
}

void testItsWordCountsForLessWithTime()
{
	Flight f;
	f.run(21.0);
	CHECK(!(f.c.trust() > 0.f));  // not holding
	f.c.hold();
	CHECK(f.c.trust() > 0.99f);
	f.run(2.9);
	CHECK(f.c.trust() > 0.99f);
	f.run(5.1);
	CHECK(std::fabs(f.c.trust() - 0.37f) < 0.02f);
	f.run(20.0);
	CHECK(f.c.trust() < 0.01f);

	// EKF2's level is put right for half a minute, and no more after a minute.
	f.tilt = 0.04;
	const float want[2] = {0.f, 0.f};
	float give[2] {};
	f.run(0.1);
	f.c.lean(want, give);
	CHECK(std::fabs(std::fabs(give[0]) - 0.392f) < 0.01f);
	f.run(16.9);
	f.c.lean(want, give);
	CHECK(std::fabs(std::fabs(give[0]) - 0.196f) < 0.02f);
	CHECK(f.c.holding());
	f.run(20.0);
	f.c.lean(want, give);
	CHECK(std::fabs(give[0]) < 1e-6f);
	CHECK(!f.c.holding());  // a gyro's drift must not count for ever
}

void testLetGoWhenThePositionIsBack()
{
	// The camera fell silent and came back by itself: no alarm stands, so the check goes on. The
	// window starts over, since nothing was noted while it held on.
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.c.hold();
	f.run(5.0);
	CHECK(f.c.holding());
	f.c.release();
	CHECK(!f.c.holding() && !(f.c.trust() > 0.f));
	f.run(1.0);
	f.c.hold();
	CHECK(!f.c.holding());  // the slots of before are gone: nothing to hold on to yet
	f.run(20.0);
	f.run_accel = 0.4;
	CHECK(f.until(8.0) > 0);
	f.c.hold();
	f.c.release();  // an alarm of its own stands until the VIO restarts
	CHECK(f.c.holding());
}

void testDisarmStartsOver()
{
	Flight f;
	f.c.setLimit(1.f);
	f.run(21.0);
	f.run_accel = 0.4;
	CHECK(f.until(8.0) > 0);
	f.c.hold();
	f.c.reset();
	CHECK(!f.c.runaway() && !f.c.holding() && !(f.c.disagreement() > 0.f));
	f.run_accel = 0;
	f.run(21.0);
	CHECK(!f.c.runaway());
	f.run_accel = 0.4;
	CHECK(f.until(8.0) > 0);  // the limit is still set
}

} // namespace

int main()
{
	testFlyingAboutIsNotARunaway();
	testSlowRunawayThatEkf2TiltsAfter();
	testSpeaksAboutTheRunawayTimesTheWindow();
	testALevelShakenByDustIsNotARunaway();
	testWhatIsWrongAllAlongDoesNotCount();
	testNothingIsSaidBeforeThereIsAWindowToCompareWith();
	testRestartOfTheVioClearsIt();
	testAStepWithoutARestartIsARunaway();
	testEkf2TurningNorthIsNotARunaway();
	testSilenceStartsTheWindowOver();
	testAHoleInTheImuStartsOver();
	testAnotherGyroStartsOver();
	testBadNumbersAreLeftOut();
	testAfterTheAlarmItKnowsTheTrueVelocity();
	testNothingToHoldOnToRightAfterTheStart();
	testLeanInEkf2sLevel();
	testItsWordCountsForLessWithTime();
	testLetGoWhenThePositionIsBack();
	testDisarmStartsOver();
	std::printf("clean inertial: all tests passed\n");
	return 0;
}
