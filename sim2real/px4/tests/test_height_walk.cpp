// The camera's height against the barometer's (HeightWalk.hpp, SH_WD_BARO_DZ).
//   g++ -std=c++14 -O2 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-equal
//       -I../structure_hold test_height_walk.cpp -o test_height_walk && ./test_height_walk

#include <cmath>
#include <cstdio>
#include <functional>
#include <random>

#include "HeightWalk.hpp"

using structure_hold::HeightSlide;
using structure_hold::HeightWalk;

static int failures = 0;

static void expect(bool ok, const char *what)
{
	printf("%s %s\n", ok ? "ok  " : "FAIL", what);
	failures += ok ? 0 : 1;
}

/** Flies ``seconds`` at 50 Hz with the barometer reading ``gap(t)`` above EKF2's height (and
 * 5 cm of noise); returns when it tripped, or -1. */
static float fly(HeightWalk &w, float seconds, const std::function<float(float)> &gap, uint64_t &now_us,
		 float noise = 0.05f, unsigned seed = 1)
{
	std::mt19937 gen(seed);
	std::normal_distribution<float> n(0.f, 1.f);
	const int steps = static_cast<int>(seconds * 50.f);

	for (int i = 0; i < steps; i++) {
		const float t = static_cast<float>(i) * 0.02f;
		now_us += 20000;
		w.update(now_us, 120.f + gap(t) + noise * n(gen), 0.f);

		if (w.walked()) { return t; }
	}

	return -1.f;
}

int main()
{
	const float LIMIT = 0.45f;
	uint64_t now = 1000000;

	{
		// Water running down the wall: the camera climbs at 0.045 m/s, EKF2 with it, the drone sinks.
		HeightWalk w;
		w.setLimit(LIMIT);
		const float t = fly(w, 60.f, [](float s) { return -0.045f * s; }, now);
		expect(t > 14.f && t < 32.f, "a height that walks at 0.045 m/s trips inside half a minute");
		expect(w.walk() < -LIMIT, "and says which way: the barometer saw the drone sink");
	}
	{
		// The same after minutes of a good hold, with the whole window full of it.
		HeightWalk w;
		w.setLimit(LIMIT);
		const float t = fly(w, 180.f, [](float s) { return s < 120.f ? 0.f : -0.045f * (s - 120.f); }, now);
		expect(t > 130.f && t < 160.f, "water that starts later trips within 40 s");
	}
	{
		HeightWalk w;
		w.setLimit(LIMIT);
		const float t = fly(w, 120.f, [](float s) { return -0.02f * s; }, now);
		expect(t > 15.f, "a slow one (1.2 m in a minute) trips too");
	}
	{
		HeightWalk w;
		w.setLimit(LIMIT);
		expect(fly(w, 60.f, [](float s) { return 0.045f * s; }, now) < 0.f && w.walk() > LIMIT,
		       "the other way, a drone that climbs, is counted but does not trip");
	}
	{
		HeightWalk w;
		w.setLimit(LIMIT);
		expect(fly(w, 600.f, [](float) { return 0.f; }, now) < 0.f, "ten minutes of a good estimate do not");
		expect(std::fabs(w.walk()) < 0.2f, "and the noise does not add up");
	}
	{
		// A barometer that cools down: 0.3 m a minute for ten minutes, 3 m in all.
		HeightWalk w;
		w.setLimit(LIMIT);
		expect(fly(w, 600.f, [](float s) { return -0.005f * s; }, now) < 0.f, "a barometer that cools down does not");
	}
	{
		// Doors, as the barometer shows them: a metre within a second or two, and then it stays.
		const auto door = [](float s, float at) { return s < at ? 0.f : 1.f - std::exp(-(s - at)); };
		HeightWalk w;
		w.setLimit(LIMIT);
		expect(fly(w, 180.f, [&door](float s) {
			float sum = 0.f;
			for (int i = 0; i < 9; i++) { sum -= door(s, 10.f + 20.f * static_cast<float>(i)); }
			return sum;
		}, now) < 0.f, "a door every 20 s, each another metre the same way, does not");

		// Open and shut again.
		w.reset();
		expect(fly(w, 180.f, [&door](float s) {
			float sum = 0.f;
			for (int i = 0; i < 9; i++) { sum += (i % 2 ? 1.f : -1.f) * door(s, 10.f + 20.f * static_cast<float>(i)); }
			return sum;
		}, now) < 0.f, "nor one that opens and shuts");

		// Water with a door in it: the door hides nothing for long.
		w.reset();
		const float t = fly(w, 60.f, [&door](float s) { return -0.045f * s + door(s, 12.f); }, now);
		expect(t > 14.f && t < 40.f, "water still trips when a door opens in the middle of it");
	}
	{
		HeightWalk w;
		w.setLimit(0.f);
		expect(fly(w, 60.f, [](float s) { return -0.1f * s; }, now) < 0.f, "a limit of 0 switches it off");
		w.setLimit(NAN);
		expect(fly(w, 60.f, [](float s) { return -0.1f * s; }, now) < 0.f, "and so does a limit that is not a number");
	}
	{
		// Latched until the VIO restarts or the vehicle is disarmed.
		HeightWalk w;
		w.setLimit(LIMIT);
		fly(w, 60.f, [](float s) { return -0.05f * s; }, now);
		expect(w.walked(), "tripped");
		fly(w, 30.f, [](float) { return 0.f; }, now);
		expect(w.walked(), "a height that stands still again does not clear it");
		w.pause();
		expect(w.walked(), "nor does a pause");
		w.fix(7);
		w.fix(7);
		expect(w.walked(), "nor a fix with the same restart count");
		w.fix(8);
		expect(!w.walked(), "a VIO that says it restarted does");
		expect(fly(w, 30.f, [](float) { return 0.f; }, now) < 0.f, "and it starts from zero");
		fly(w, 60.f, [](float s) { return -0.05f * s; }, now);
		w.reset();
		expect(!w.walked() && std::fabs(w.walk()) < 1e-6f, "and so does a disarm");
	}
	{
		// The walk of before a pause (another mode, a landing) is not held against the next one.
		HeightWalk w;
		w.setLimit(LIMIT);
		fly(w, 10.f, [](float s) { return -0.05f * s; }, now);
		w.pause();
		now += 5000000;
		expect(fly(w, 10.f, [](float s) { return -3.f - 0.05f * s; }, now) < 0.f, "a pause starts it over");
	}
	{
		// A barometer that stops for a while: the gap is not a walk, and nor is what follows it.
		HeightWalk w;
		w.setLimit(LIMIT);
		fly(w, 20.f, [](float) { return 0.f; }, now);
		now += 20000000;
		expect(fly(w, 20.f, [](float) { return 5.f; }, now) < 0.f, "a gap in the barometer starts it over");
		now += 20000;
		w.update(now, NAN, 0.f);
		w.update(now + 1, 120.f, NAN);
		expect(!w.walked() && std::isfinite(w.walk()), "a reading that is not a number is left out");
		w.update(now - 5000000, 120.f, 0.f);
		expect(!w.walked(), "and so is one from the past");
	}

	{
		// The VIO's height is out, and EKF2 goes back to the barometer by all the VIO had walked (1 m,
		// a time constant of 4 s, 5 cm of noise). The drone stands still: the setpoint goes with EKF2.
		HeightSlide slide;
		std::mt19937 gen(3);
		std::normal_distribution<float> n(0.f, 0.05f);
		float setpoint = 3.f;
		float worst = 0.f;
		const auto ekf = [](float s) { return s < 0.f ? 3.f : 2.f + std::exp(-s / 4.f); };

		for (float s = -5.f; s < 30.f; s += 0.02f) {
			if (std::fabs(s) < 0.01f) { slide.follow(now); }

			now += 20000;
			setpoint += slide.update(now, 102.f + n(gen), ekf(s));

			if (s > 0.f) { worst = std::fmax(worst, std::fabs(setpoint - ekf(s))); }

			if (s < -0.02f && std::fabs(setpoint - 3.f) > 1e-6f) { worst = 9.f; }
		}

		expect(std::fabs(setpoint - 2.f) < 0.1f, "the setpoint ends up where EKF2 says the drone is, a metre lower");
		expect(worst < 0.3f, "and was never far from it on the way, nor moved before");
	}
	{
		// As flown: EKF2 falls 0.3 m past the barometer and needs half a minute to come back.
		HeightSlide slide;
		float setpoint = 3.f;
		const auto ekf = [](float s) { return 2.f + std::exp(-s / 4.f) - 0.3f * std::exp(-(s - 16.f) * (s - 16.f) / 60.f); };
		slide.update(now, 102.f, 3.f);
		slide.follow(now);

		for (float s = 0.f; s < 45.f; s += 0.02f) {
			now += 20000;
			setpoint += slide.update(now, 102.f, ekf(s));
		}

		expect(std::fabs(setpoint - 2.f) < 0.05f, "nor is it left below when EKF2 falls too far first");
		expect(std::isnan(slide.speed(now)), "and after that the height's speed is PX4's own business");
	}
	{
		// EKF2 falls at 0.2 m/s: PX4 has to know that the setpoint does.
		HeightSlide slide;
		slide.update(now, 102.f, 3.f);
		expect(std::isnan(slide.speed(now)), "no speed before there is anything to follow");
		slide.follow(now);

		for (int i = 1; i <= 500; i++) {
			now += 20000;
			slide.update(now, 102.f, 3.f - 0.004f * static_cast<float>(i));
		}

		expect(std::fabs(slide.speed(now) + 0.2f) < 0.01f, "the setpoint's speed goes with it");
		now += 5000000;
		slide.update(now, 102.f, 9.f);
		expect(std::fabs(slide.speed(now)) < 1e-6f, "a gap in the barometer is no speed");
	}
	{
		// A drone that really climbs is pulled back: the barometer and EKF2 move together.
		HeightSlide slide;
		float moved = 0.f;
		slide.follow(now);

		for (int i = 0; i < 500; i++) {
			now += 20000;
			const float up = 0.002f * static_cast<float>(i);
			moved += i ? slide.update(now, 102.f + up, 3.f + up) : slide.update(now, 102.f, 3.f) * 0.f;
		}

		expect(std::fabs(moved) < 1e-3f, "a climb the barometer sees as well does not move the setpoint");
		slide.stop();
		now += 20000;
		expect(std::fabs(slide.update(now, 90.f, 3.f)) < 1e-6f, "nothing moves it once stopped");
		slide.follow(now);
		now += 20000;
		expect(std::fabs(slide.update(now, NAN, 3.f)) < 1e-6f, "a reading that is not a number does not either");
		expect(std::fabs(slide.update(now - 40000, 80.f, 3.f)) < 1e-6f, "nor one from the past");
	}

	printf("%s\n", failures ? "FAILED" : "all height walk tests passed");
	return failures ? 1 : 0;
}
