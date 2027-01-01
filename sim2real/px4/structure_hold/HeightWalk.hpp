/**
 * A camera that climbs while the drone sinks (PX4 param SH_WD_BARO_DZ, docs/falling-water.md).
 *
 * Water running down a wall looks to a VIO like a wall that stands still and a drone that
 * climbs, at the few cm/s the water runs. It is no runaway: the speed is steady, so there is
 * nothing for the accelerometer to disagree with. EKF2 follows the VIO's height, because it
 * takes a barometer that says otherwise for one with an offset, and PX4 flies the drone
 * down by as much as EKF2 believes it has climbed: to the ground, in two of eight flights.
 *
 * The barometer saw it all along. HeightWalk adds up how far it falls behind EKF2's height, second
 * by second, over the last 40 s. A door moves the barometer as well, and as far, but it is done
 * within five seconds and then nothing moves until the next one: so the largest moves of five seconds
 * are left out, one for every 20 s, and what is left is a walk. Only a drone that sinks counts, as
 * what runs down a wall runs down.
 *
 * Plain C++, no PX4 headers: tests/test_height_walk.cpp.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace structure_hold
{

class HeightWalk
{
public:
	static constexpr uint64_t SLOT_US = 1000000;  // one mean a second
	static constexpr uint64_t GAP_US = 2000000;   // no barometer for this long: start over
	static constexpr int SLOTS = 40;              // the walk is over this many of them
	static constexpr int DOOR_SLOTS = 5;          // a door is over within this many
	static constexpr int DOOR_EVERY = 20;         // and the next one comes this many later
	static constexpr float DOOR_M = 0.15f;        // less than this in DOOR_SLOTS is no door

	/** The limit in m; 0 (or not a number) = off. */
	void setLimit(float limit_m) { _limit = limit_m; }

	/** One barometer reading (m, up) and EKF2's height (m, up) at the same moment. */
	void update(uint64_t now_us, float baro_up, float ekf_up)
	{
		const float gap = baro_up - ekf_up;

		if (_walked || !std::isfinite(gap) || now_us < _last_us) {
			return;
		}

		if (_last_us == 0 || now_us - _last_us > GAP_US) {
			pause();
			_slot_us = now_us;
			_first = gap;  // against this: an altitude of hundreds of metres leaves a float no room
		}

		_last_us = now_us;

		if (now_us - _slot_us >= SLOT_US && _n > 0) {
			closeSlot();
			_slot_us = now_us;
		}

		_sum += gap - _first;
		_n++;
	}

	/** Every fix's restart count: a VIO that restarted is believed again. */
	void fix(uint8_t reset_counter)
	{
		if (_counter_seen && reset_counter != _counter) {
			reset();
		}

		_counter = reset_counter;
		_counter_seen = true;
	}

	/** Something else flies, or EKF2 does not fuse the VIO's height: start over, keep the verdict. */
	void pause()
	{
		for (float &step : _steps) { step = 0.f; }

		_n = 0;
		_sum = 0.f;
		_have_mean = false;
		_count = 0;
		_last_us = 0;

		if (!_walked) { _walk = 0.f; }
	}

	/** After a disarm. */
	void reset()
	{
		_walked = false;
		pause();
	}

	bool walked() const { return _walked; }

	/** How far the barometer moved against EKF2's height in the last 40 s, doors left out (m):
	 * negative, the drone sank without EKF2 knowing. */
	float walk() const { return _walk; }

private:
	void closeSlot()
	{
		const float mean = _sum / static_cast<float>(_n);
		_sum = 0.f;
		_n = 0;

		if (_have_mean) {
			for (int i = 1; i < SLOTS; i++) { _steps[i - 1] = _steps[i]; }

			_steps[SLOTS - 1] = mean - _mean;
			_count = _count < SLOTS ? _count + 1 : SLOTS;
			_walk = withoutDoors();
			_walked = _limit > 0.f && -_walk > _limit;
		}

		_mean = mean;
		_have_mean = true;
	}

	float withoutDoors() const
	{
		float steps[SLOTS];
		float total = 0.f;

		for (int i = 0; i < SLOTS; i++) { steps[i] = _steps[i]; total += _steps[i]; }

		for (int doors = 1 + _count / DOOR_EVERY; doors > 0; doors--) {
			float largest = 0.f;
			int at = 0;

			for (int i = 0; i + DOOR_SLOTS <= SLOTS; i++) {
				float move = 0.f;

				for (int k = i; k < i + DOOR_SLOTS; k++) { move += steps[k]; }

				if (std::fabs(move) > std::fabs(largest)) {
					largest = move;
					at = i;
				}
			}

			if (!(std::fabs(largest) > DOOR_M)) {
				break;
			}

			for (int k = at; k < at + DOOR_SLOTS; k++) { steps[k] = 0.f; }

			total -= largest;
		}

		return total;
	}

	float _limit{0.f};
	float _steps[SLOTS] {};  // oldest first
	float _sum{0.f};
	float _first{0.f};
	float _mean{0.f};
	float _walk{0.f};
	uint64_t _last_us{0};
	uint64_t _slot_us{0};
	int _n{0};
	int _count{0};
	uint8_t _counter{0};
	bool _counter_seen{false};
	bool _have_mean{false};
	bool _walked{false};
};

/**
 * With the VIO's height out, EKF2's height slides to the barometer's by all that the VIO had walked, and
 * a setpoint that stays put takes the drone along: up again if the water was real, and a metre up
 * or down for nothing if it was the barometer that moved. So for 40 s the setpoint slides with
 * EKF2's height, and the drone stays where it is either way. What slides is the barometer less
 * EKF2's height; a drone that really moves moves both.
 */
class HeightSlide
{
public:
	static constexpr uint64_t FOLLOW_US = 40000000;  // EKF2 falls 0.3 m past the barometer, and is back by then
	static constexpr float TAU_S = 1.f;              // the barometer's noise, smoothed

	/** Every barometer reading (m, up) with EKF2's height (m, up), whoever flies.
	 * @return how far to move the setpoint up; 0 when not following */
	float update(uint64_t now_us, float baro_up, float ekf_up)
	{
		const float gap = baro_up - ekf_up;

		if (!std::isfinite(gap) || now_us <= _last_us) {
			return 0.f;
		}

		const float dt = (now_us - _last_us) * 1e-6f;
		const bool first = _last_us == 0 || dt > TAU_S;
		const float step = first ? gap - _gap : (gap - _gap) * dt / TAU_S;
		_rate = first ? 0.f : _rate + (step / dt - _rate) * dt / TAU_S;
		_last_us = now_us;
		_gap += step;
		return now_us < _until_us ? -step : 0.f;
	}

	/** How fast the setpoint slides (m/s, up), for PX4's velocity loop: without it that loop takes EKF2's
	 * slide for a fall and lifts the drone by half a metre. Not a number when not following. */
	float speed(uint64_t now_us) const { return now_us < _until_us ? -_rate : NAN; }

	void follow(uint64_t now_us) { _until_us = now_us + FOLLOW_US; }
	void stop() { _until_us = 0; }

private:
	float _gap{0.f};
	float _rate{0.f};
	uint64_t _last_us{0};
	uint64_t _until_us{0};
};

} // namespace structure_hold
