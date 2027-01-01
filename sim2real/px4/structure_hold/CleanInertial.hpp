/**
 * The vehicle's motion from the gyro and the accelerometer alone, over the last seconds.
 *
 * RunawayFix (Watchdog.hpp) holds the VIO's velocity against EKF2's acceleration. But EKF2 fuses
 * that VIO: to agree with one that runs away it turns its attitude until gravity makes up the
 * difference, and within a few seconds its acceleration has the runaway in it. A slow runaway
 * therefore never shows more than about 2.6 times its acceleration there, which dust reaches as
 * well, and after an alarm EKF2's velocity along the wall has the wrong sign
 * (docs/slow-drift.md).
 *
 * What EKF2 cannot change is what it held to be level seconds ago. This class runs the raw gyro and
 * accelerometer on in a frame of their own that nothing corrects. Every slot of 0.25 s it notes
 * how that frame lay in EKF2's (north, east, down) at the time, averaged over the seconds before.
 * Seen from such a slot on, the change of velocity is the inertial sensors' alone:
 *
 *     dv = R(slot) (V_now - V_slot) + g t
 *
 *   - fix() asks how steadily the VIO's velocity has run off from that over the last WINDOW: the
 *     slope of the difference (least squares, so that dust does little), as m/s over the 6 s. What
 *     EKF2 has a little wrong makes a slope as well, but not only now. Two things are taken off
 *     for that: PRIOR of the same slope over the window before, seen from the same slot (a level
 *     wrong at that slot), and USUAL of what the readings came to on average up to a window ago
 *     (a level or a gyro bias wrong all along). So for 19 s from the start or a restart there is
 *     no reading, and EKF2's biases have had time to settle. A runaway of a m/s^2 shows as a
 *     times 6 s, about six seconds after it began, and fades as the slots before it go. Past the
 *     limit for two slots in a row it is a runaway, until the VIO reports a restart or the
 *     vehicle disarms (as RunawayFix).
 *   - hold() is called when an alarm has come, from whichever check: the oldest slot kept, from
 *     before the runaway, stays the reference. velocity() then says how the vehicle really moves,
 *     and lean() puts right the level PX4 leans it by, which is EKF2's and still wrong. The error
 *     grows with the gyro's bias (0.03 deg/s makes 0.25 m/s in 10 s and 1 m/s in 20 s), so both
 *     count for less with time, and after a minute it lets go.
 *
 * What bounds it: an EKF2 whose level or gyro bias changes, as it does in dust and after a bad
 * start. A VIO that drifts off with less than about 0.15 m/s^2 stays under the limit.
 *
 * Plain C++, no PX4 headers, no heap: tests/test_clean_inertial.cpp.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace structure_hold
{

class CleanInertial
{
public:
	static constexpr float GRAVITY = 9.80665f;
	static constexpr uint64_t SLOT_US = 250000;
	static constexpr int SLOTS = 24;                // the window
	static constexpr float WINDOW_S = 6.f;
	static constexpr float PRIOR = 0.5f;
	static constexpr float USUAL = 0.7f;
	static constexpr float USUAL_TAU_S = 20.f;
	static constexpr int USUAL_SLOTS = static_cast<int>(USUAL_TAU_S * 4.f) + 1;
	static constexpr uint64_t IMU_GAP_US = 50000;   // a longer gap loses the rotation in it
	static constexpr uint64_t FIX_GAP_US = 2000000; // the VIO was lost: the window starts over
	static constexpr int TRIP_SLOTS = 2;
	static constexpr int KEEP = 2 * SLOTS + 1;      // slots kept
	static constexpr int HOLD_SLOTS = 32;           // hold() goes back this far, 8 s
	static constexpr int MIN_HOLD_SLOTS = 8;        // under 2 s of slots there is no "before"
	static constexpr uint64_t EKF_MATCH_US = 3000;  // EKF2's attitude belongs to the IMU sample this near
	// EKF2's level is shaken by a noisy VIO: in dust by up to 0.2 m/s^2, which over the window is
	// the limit. How the own frame lies in EKF2's hardly changes, so it is averaged this long.
	static constexpr float LEVEL_TAU_S = 8.f;
	// How long an alarm's reference counts, sized on a point mass with gusts and a gyro bias of
	// 0.01 to 0.06 deg/s: braking on it for longer, or learning the wind from it, slid farther.
	static constexpr float BRAKE_FULL_S = 3.f;
	static constexpr float BRAKE_TAU_S = 5.f;
	// EKF2's level stays 0.15 to 0.5 m/s^2 wrong after an alarm; a gyro bias of 0.03 deg/s gets
	// there in a minute.
	static constexpr float LEVEL_FULL_S = 30.f;
	static constexpr float LEVEL_END_S = 60.f;

	/** The limit in m/s over the window; 0 = off (never runaway). */
	void setLimit(float limit_mps) { _limit = limit_mps; }

	/** EKF2's estimate of the sensors' biases, body frame, rad/s and m/s^2. */
	void bias(const float gyro[3], const float accel[3])
	{
		if (_holding || !finite3(gyro) || !finite3(accel)) {
			return;  // after an alarm EKF2's biases have the runaway in them too
		}

		copy3(_bg, gyro);
		copy3(_ba, accel);
	}

	/** Another gyro or accelerometer from here on: its biases are not known for the slots kept. */
	void sensorChanged() { lose(); }

	/** Every IMU sample: its time, and the mean rate and specific force since the one before,
	 * body frame (forward, right, down), biases still in. */
	void imu(uint64_t t_us, const float gyro[3], const float accel[3])
	{
		if (!finite3(gyro) || !finite3(accel) || (_t > 0 && t_us == _t)) {
			return;
		}

		if (_t == 0 || t_us < _t || t_us - _t > IMU_GAP_US) {
			lose();  // the first sample, or a hole: whatever turned in it is not known
			_t = t_us;
			return;
		}

		const float dt = static_cast<float>(t_us - _t) * 1e-6f;
		float half[3], a[3];

		for (int i = 0; i < 3; i++) {
			half[i] = 0.25f * dt * (gyro[i] - _bg[i]);  // half of half the step's turn
			a[i] = (accel[i] - _ba[i]) * dt;
		}

		// Turn half the step, add the velocity gained there, turn the other half.
		turn(_q, half);
		rotate(_q, a, a);
		turn(_q, half);

		for (int i = 0; i < 3; i++) {
			_v[i] += a[i];
		}

		_t = t_us;
		_holding = _holding && heldSeconds() < LEVEL_END_S;
		_past_head = (_past_head + 1) % PAST;
		_past_t[_past_head] = t_us;
		copy4(_past_q[_past_head], _q);
	}

	/** EKF2's attitude (w, x, y, z, body to NED) at the IMU sample of ``t_us``, its reset
	 * counter, and its velocity, NED. */
	void ekf(uint64_t t_us, const float q[4], uint8_t reset_counter, const float v_ned[3])
	{
		if (_frame_seen && reset_counter != _q_counter) {
			restart();  // EKF2 turned its frame (a new heading): older slots lie in the old one
		}

		_q_counter = reset_counter;
		_frame_seen = true;
		copy3(_v_ekf, v_ned);

		for (int k = 0; k < PAST; k++) {
			const uint64_t off = _past_t[k] > t_us ? _past_t[k] - t_us : t_us - _past_t[k];

			if (off < EKF_MATCH_US) {
				multiplyConj(q, _past_q[k], _frame);
				const bool had = _frame_ok;
				_frame_ok = std::isfinite(_frame[0] + _frame[1] + _frame[2] + _frame[3]);

				if (_frame_ok) { average(had && _level_t > 0 ? static_cast<float>(t_us - _level_t) * 1e-6f : -1.f); }

				_level_t = t_us;
				return;
			}
		}
	}

	/** Every fix sample: its sample time, its velocity in NED (NaN: none) and the VIO's reset
	 * counter. */
	void fix(uint64_t t_us, float vn, float ve, float vd, uint8_t reset_counter)
	{
		if (_counter_seen && reset_counter != _counter) {
			restart();
			_runaway = false;  // the VIO says it restarted
			_holding = false;
		}

		_counter = reset_counter;
		_counter_seen = true;
		const float v[3] = {vn, ve, vd};

		if (!finite3(v) || !_frame_ok || _holding) {
			return;
		}

		if (_fix_t > 0 && t_us <= _fix_t && _fix_t - t_us < SLOT_US) {
			return;  // a repeat of the last sample time, or one out of order
		}

		if (_fix_t > 0 && (t_us <= _fix_t || t_us - _fix_t >= FIX_GAP_US)) {
			restart();  // the VIO was lost, or a clock step
		}

		_fix_t = t_us;

		if (_n > 0 && t_us - _slot_t >= SLOT_US) {
			closeSlot();  // this sample starts the next slot
		}

		if (_n == 0) {
			_slot_t = t_us;
			_slot_imu_t = _t;
		}

		for (int i = 0; i < 3; i++) {
			_fix_sum[i] += v[i];
			_v_sum[i] += _v[i];
			_ekf_sum[i] += _v_ekf[i];
		}

		// The IMU's time, not the fix's: the own velocity loses g every second, so 10 ms of a late
		// message would count for 0.1 m/s.
		_t_sum += static_cast<float>(_t - _slot_imu_t) * 1e-6f;
		++_n;
	}

	bool runaway() const { return _runaway; }
	/** How far the VIO's velocity ran off over the latest window, m/s (0 until there is one to
	 * compare it with). */
	float disagreement() const { return _disagreement; }

	/** An alarm: from here on the reference is the oldest slot, and nothing of EKF2's comes in
	 * any more. Without two seconds of slots there is no reference to hold on to. */
	void hold()
	{
		if (_holding || _count < MIN_HOLD_SLOTS) {
			return;
		}

		_ref = back(_count > HOLD_SLOTS ? HOLD_SLOTS : _count - 1);
		copy3(_bg, _ref.bg);
		copy3(_ba, _ref.ba);
		_hold_t = _t;
		_holding = true;
	}

	bool holding() const { return _holding; }

	/** The position is back without an alarm of this check's: the window starts over. */
	void release()
	{
		if (_holding && !_runaway) {
			_holding = false;
			restart();
		}
	}

	/** While holding: the vehicle's velocity, NED, m/s. */
	void velocity(float v[3]) const
	{
		change(_ref, _v, _t > _ref.t ? static_cast<float>(_t - _ref.t) * 1e-6f : 0.f, v);

		for (int i = 0; i < 3; i++) {
			v[i] += _ref.v_ekf[i];
		}
	}

	/** What a brake on velocity() should count for, 1 to 0; 0 when not holding. */
	float trust() const
	{
		const float s = heldSeconds();
		return !_holding ? 0.f : (s <= BRAKE_FULL_S ? 1.f : std::exp((BRAKE_FULL_S - s) / BRAKE_TAU_S));
	}

	/** The horizontal acceleration ``want`` (north, east) as PX4 has to be given it. PX4 leans the
	 * thrust by EKF2's level, and after an alarm that is still off: while holding, turned by how
	 * far EKF2 has moved since the reference. ``want`` itself when not holding. */
	void lean(const float want[2], float give[2]) const
	{
		give[0] = want[0];
		give[1] = want[1];

		if (!_holding || !_frame_ok) {
			return;
		}

		const float back[4] = {_ref.frame[0], -_ref.frame[1], -_ref.frame[2], -_ref.frame[3]};
		float f[3] = {want[0], want[1], -GRAVITY};
		rotate(back, f, f);
		rotate(_frame, f, f);
		const float left = (LEVEL_END_S - heldSeconds()) / (LEVEL_END_S - LEVEL_FULL_S);
		const float weight = left > 1.f ? 1.f : (left > 0.f ? left : 0.f);

		if (f[2] < -0.5f * GRAVITY && std::isfinite(f[0] + f[1])) {
			for (int i = 0; i < 2; i++) {
				give[i] += weight * (f[i] * -GRAVITY / f[2] - want[i]);
			}
		}
	}

	/** On disarm: everything starts over but the limit and the sensors' biases. In place: a copy
	 * of this class is 5 KB, more than the module's work queue has for its stack. */
	void reset()
	{
		lose();
		_t = 0;
		_frame_seen = _counter_seen = _runaway = false;
	}

private:
	static constexpr int PAST = 8;  // EKF2's attitude comes a sample or two after its IMU sample

	struct Slot {
		uint64_t t{0};                       // the mean IMU time of the slot's fixes
		float fix[3] {0.f, 0.f, 0.f};        // the VIO's mean velocity
		float v[3] {0.f, 0.f, 0.f};          // the inertial velocity, own frame
		float frame[4] {1.f, 0.f, 0.f, 0.f}; // own frame to NED, as EKF2 had it
		float v_ekf[3] {0.f, 0.f, 0.f};      // EKF2's mean velocity
		float bg[3] {0.f, 0.f, 0.f};
		float ba[3] {0.f, 0.f, 0.f};
	};

	float heldSeconds() const { return static_cast<float>(_t - _hold_t) * 1e-6f; }
	static bool finite3(const float a[3]) { return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]); }
	static void copy3(float to[3], const float from[3]) { for (int i = 0; i < 3; i++) { to[i] = from[i]; } }
	static void copy4(float to[4], const float from[4]) { for (int i = 0; i < 4; i++) { to[i] = from[i]; } }

	/** c = a b* (quaternions w, x, y, z). */
	static void multiplyConj(const float a[4], const float b[4], float c[4])
	{
		c[0] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
		c[1] = -a[0] * b[1] + a[1] * b[0] - a[2] * b[3] + a[3] * b[2];
		c[2] = -a[0] * b[2] + a[1] * b[3] + a[2] * b[0] - a[3] * b[1];
		c[3] = -a[0] * b[3] - a[1] * b[2] + a[2] * b[1] + a[3] * b[0];
	}

	/** out = R(q) a; ``out`` may be ``a``. */
	static void rotate(const float q[4], const float a[3], float out[3])
	{
		const float x = q[2] * a[2] - q[3] * a[1], y = q[3] * a[0] - q[1] * a[2], z = q[1] * a[1] - q[2] * a[0];
		const float ox = a[0] + 2.f * (q[0] * x + q[2] * z - q[3] * y);
		const float oy = a[1] + 2.f * (q[0] * y + q[3] * x - q[1] * z);
		const float oz = a[2] + 2.f * (q[0] * z + q[1] * y - q[2] * x);
		out[0] = ox;
		out[1] = oy;
		out[2] = oz;
	}

	/** Turn ``q`` by the small rotation of twice ``half`` (rad, body frame), and keep it a unit. */
	static void turn(float q[4], const float half[3])
	{
		const float back[4] = {1.f, -half[0], -half[1], -half[2]};
		float r[4];
		multiplyConj(q, back, r);
		// One Newton step: the length is off by half of |half|^2, a few millionths.
		const float n = 1.5f - 0.5f * (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);

		for (int i = 0; i < 4; i++) {
			q[i] = r[i] * n;
		}
	}

	/** The change of velocity from slot ``s`` to an own-frame velocity ``v``, ``h`` seconds on. */
	static void change(const Slot &s, const float v[3], float h, float dv[3])
	{
		const float d[3] = {v[0] - s.v[0], v[1] - s.v[1], v[2] - s.v[2]};
		rotate(s.frame, d, dv);
		dv[2] += GRAVITY * h;
	}

	/** _level follows _frame; ``dt`` under 0: starts at it. */
	void average(float dt)
	{
		const float same = _level[0] * _frame[0] + _level[1] * _frame[1] + _level[2] * _frame[2] + _level[3] * _frame[3];
		const float k = dt < 0.f ? 1.f : dt / (LEVEL_TAU_S + dt);
		float n = 0.f;

		for (int i = 0; i < 4; i++) {
			_level[i] += k * ((same < 0.f && k < 1.f ? -_frame[i] : _frame[i]) - _level[i]);
			n += _level[i] * _level[i];
		}

		for (int i = 0; i < 4; i++) { _level[i] /= std::sqrt(n); }
	}

	void restart()
	{
		_count = _head = _over = _n = _reads = 0;
		_fix_t = 0;
		_level_t = 0;
		_t_sum = 0.f;
		_disagreement = 0.f;

		for (int i = 0; i < 3; i++) {
			_fix_sum[i] = _v_sum[i] = _ekf_sum[i] = 0.f;
		}
	}

	/** The own frame starts over. */
	void lose()
	{
		restart();
		_holding = false;
		_frame_ok = false;

		for (int i = 0; i < 4; i++) {
			_q[i] = i == 0 ? 1.f : 0.f;
		}

		for (int k = 0; k < PAST; k++) {
			_past_t[k] = 0;
		}

		_v[0] = _v[1] = _v[2] = 0.f;
	}

	/** The slot kept ``n`` before the newest. */
	const Slot &back(int n) const { return _ring[(_head + 2 * KEEP - 1 - n) % KEEP]; }

	/** The slope of the VIO's velocity against the inertial one over the window that ends at
	 * back(``end``), as m/s over WINDOW_S; the level is that of the latest window's first slot. */
	void runOff(int end, float d[3]) const
	{
		const Slot &first = back(end + SLOTS);
		float t[SLOTS + 1], mean = 0.f, tt = 0.f, v[3] {0.f, 0.f, 0.f};
		d[0] = d[1] = d[2] = 0.f;

		for (int k = 0; k <= SLOTS; k++) {
			t[k] = static_cast<float>(back(end + k).t - first.t) * 1e-6f;
			mean += t[k] / static_cast<float>(SLOTS + 1);
		}

		for (int k = 0; k <= SLOTS; k++) {
			const Slot &s = back(end + k);
			const float w = t[k] - mean;
			tt += w * w;

			for (int i = 0; i < 3; i++) {
				d[i] += w * (s.fix[i] - first.fix[i]);
				v[i] += w * (s.v[i] - first.v[i]);
			}
		}

		rotate(back(SLOTS).frame, v, v);

		for (int i = 0; i < 3; i++) {
			d[i] = WINDOW_S * ((d[i] - v[i]) / tt - (i == 2 ? GRAVITY : 0.f));
		}
	}

	void closeSlot()
	{
		const float n = static_cast<float>(_n);
		Slot s;
		s.t = _slot_imu_t + static_cast<uint64_t>(_t_sum / n * 1e6f);

		for (int i = 0; i < 3; i++) {
			s.fix[i] = _fix_sum[i] / n;
			s.v[i] = _v_sum[i] / n - _v[i];
			s.v_ekf[i] = _ekf_sum[i] / n;
			_fix_sum[i] = _v_sum[i] = _ekf_sum[i] = 0.f;
		}

		_t_sum = 0.f;
		_n = 0;
		copy4(s.frame, _level);
		copy3(s.bg, _bg);
		copy3(s.ba, _ba);

		// The own velocity loses g every second; counted from the newest slot on it stays small
		// enough for a float.
		for (int k = 0; k < _count; k++) {
			for (int i = 0; i < 3; i++) {
				_ring[k].v[i] -= _v[i];
			}
		}

		_v[0] = _v[1] = _v[2] = 0.f;
		_ring[_head] = s;
		_head = (_head + 1) % KEEP;

		if (_count < KEEP) {
			++_count;
		}

		if (_count < KEEP) {
			return;  // no window yet, or none before it
		}

		float d[3], before[3];
		runOff(0, d);
		runOff(SLOTS, before);
		float (&older)[3] = _read[_reads % SLOTS];  // the reading of a window ago
		const int old = _reads - SLOTS + 1;         // how many there are that old
		float sum = 0.f;

		for (int i = 0; i < 3; i++) {
			d[i] -= PRIOR * before[i];

			if (old > 0) {  // all of them count the same until there are 20 s of them
				_usual[i] += (older[i] - _usual[i]) / static_cast<float>(old < USUAL_SLOTS ? old : USUAL_SLOTS);
				sum += (d[i] - USUAL * _usual[i]) * (d[i] - USUAL * _usual[i]);
			}
		}

		copy3(older, d);
		++_reads;
		_disagreement = std::sqrt(sum);
		_over = (_limit > 0.f && _disagreement > _limit) ? _over + 1 : 0;

		if (_over >= TRIP_SLOTS) {
			_runaway = true;
		}
	}

	float _limit{0.f};

	// The own frame: attitude and velocity from the raw sensors, uncorrected.
	uint64_t _t{0};
	float _q[4] {1.f, 0.f, 0.f, 0.f};
	float _v[3] {0.f, 0.f, 0.f};
	float _bg[3] {0.f, 0.f, 0.f};
	float _ba[3] {0.f, 0.f, 0.f};
	uint64_t _past_t[PAST] {};
	float _past_q[PAST][4] {};
	int _past_head{0};

	// How it lies in EKF2's frame.
	float _frame[4] {1.f, 0.f, 0.f, 0.f};
	float _level[4] {1.f, 0.f, 0.f, 0.f};  // the same, averaged: what the slots keep
	uint64_t _level_t{0};
	float _v_ekf[3] {0.f, 0.f, 0.f};
	bool _frame_ok{false};
	bool _frame_seen{false};
	uint8_t _q_counter{0};

	// The slot being filled, and those kept (the next to go at _head once full).
	float _fix_sum[3] {0.f, 0.f, 0.f};
	float _v_sum[3] {0.f, 0.f, 0.f};
	float _ekf_sum[3] {0.f, 0.f, 0.f};
	float _t_sum{0.f};
	int _n{0};
	uint64_t _slot_t{0};
	uint64_t _slot_imu_t{0};
	uint64_t _fix_t{0};
	Slot _ring[KEEP] {};
	int _head{0};
	int _count{0};

	// The latest window's readings, the next to go at _reads modulo SLOTS, and their average.
	float _read[SLOTS][3] {};
	int _reads{0};
	float _usual[3] {0.f, 0.f, 0.f};

	int _over{0};
	float _disagreement{0.f};
	bool _runaway{false};
	uint8_t _counter{0};
	bool _counter_seen{false};

	Slot _ref{};
	uint64_t _hold_t{0};
	bool _holding{false};
};

} // namespace structure_hold
