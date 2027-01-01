/**
 * Structure Hold wall guard: a measured floor under the hold point.
 *
 * The hold point is the engage point, captured on the position estimate. When the estimate
 * is off toward the wall at that moment (a VIO jump that EKF2 reset onto, still decaying),
 * the hold point lies on the wall face in the real world, and any controller that holds it
 * flies into the wall: v11 struck the wall that way on Gazebo seed 3 and v10 met the same
 * sequence in stock Position mode (docs/baseline.md, v11 section; docs/real-flight-gap.md).
 * The policy only sees estimate minus hold point, so no retrain can see it coming.
 *
 * A forward rangefinder (PX4 distance_sensor, orientation forward) measures the wall
 * directly. Each tick the guard turns the range into the distance from the hold point to
 * the wall along the structure x axis (the heading at engage, which points at the surface):
 *
 *     clearance = range * (body x . n) - (hold - pos) . n
 *
 * The first term is the measured perpendicular distance from the vehicle to the wall, the
 * second how far the hold point sits ahead of the vehicle along the normal n. Both are in
 * the estimate's own frame, so an offset in the estimate cancels: the clearance is where
 * the vehicle will end up once it reaches the hold point. When it is below the minimum
 * standoff, the hold point moves straight back along -n by the shortfall. apply() only ever
 * moves it away from the wall (a ratchet): a longer range later does not pull the point in,
 * so a spurious long reading or a lost sensor cannot walk the vehicle toward the surface.
 * What it moved back can be given back, slowly and on conditions: giveBack() below.
 *
 * A sample counts only when it is fresh, inside the sensor's own min/max range, not
 * flagged bad (signal_quality 0), and the body x axis points within max_off_axis_rad of
 * the wall normal (otherwise the beam may be hitting something else). With no usable
 * sample the guard does nothing and the hold flies as before; whether the mode may engage
 * without a sensor is the module's choice (SH_WALL_REQ).
 *
 * Spike gate (spike_gate_m, 0 off): a new reading whose perpendicular distance differs from
 * the last accepted one by more than the gate is not used until the next reading agrees
 * with it, so a real step passes at its second reading and a lone short return does not
 * move the point. And the guard acts on a step, by a shift or a back-off speed, only once
 * three readings in a row agree (``confirmed``): in dust two short returns agree often enough
 * to walk the hold point away, and once threw it back so far that PX4 swung the drone into the
 * wall (docs/vio-render.md). The input and the range hover still use the second reading. A
 * distance once confirmed stays so until a step replaces it, so an estimate that jumps is
 * answered at the next reading; a surface that really comes closer, one reading later than
 * before (0.05 s at 20 Hz). Without the gate, short returns off dust, fog or spray in front of the sensor
 * read as a close wall and the ratchet marched the hold point a metre back in 20 s of
 * simulated dust (docs/field-faults.md, degrade). Each reading (its timestamp) is decided
 * once; the gate belongs to the sensor, so it carries across engages. It is the same rule
 * as RangeReference's gate below (the env's RangeSensor.spike_gate_m), applied first.
 *
 * Retreat cap (max_total_shift_m, 0 off; SH_SHIFT_MAX): the ratchet never has the hold
 * point further back than this in one hold (what was given back no longer counts). A sensor stuck reading short, or anything else the
 * gate lets through tick after tick, would otherwise walk the vehicle backwards without
 * limit, possibly toward something no sensor sees. At the cap the point stops and
 * ``capped`` is set, so the module can tell the pilot once; the cap is well above the
 * biggest estimate jump in the envelope (1.5 m with GPS on), which the guard must still be
 * free to answer in full.
 *
 * A doubted hold (engage(true)): the one Structure Hover starts after the cap ended a hold (trip
 * guard_cap, docs/guard-cap.md). Either the camera walks off and the vehicle stands still, or the
 * rangefinder is stuck and the vehicle backs away; in both the estimate says it went back and the range
 * says nothing changed. So the guard asks: over the first seconds its standoff grows by STEP_M past the
 * distance it began at, and the vehicle steps back. If the range grows with it (ANSWER_M, on
 * readings smoothed over half a second, a jump from one distance to another not counted), the
 * rangefinder is alive and it is the camera that is wrong: the cap is off for this hold, and the point
 * follows the wall as far as the camera walks. If it does not, the cap stays, and a vehicle with a
 * stuck sensor comes to rest there.
 *
 * Giving it back (give_back_mps, 0 off; SH_WALL_BACK). A jump of the estimate away from the
 * wall moves the point back by up to the jump and fades in 10 to 15 s; without a way back
 * the drone stayed out there, and after ten minutes of such jumps v24 held half a metre too
 * far from the wall (docs/long-holds.md). So the point eases back toward the wall at
 * give_back_mps when, for give_back_after_us without a break,
 *
 * - every tick had a usable, accepted reading, taken on the surface the last shift was
 *   measured on (glass reads too far, and a longer reading is no proof of room);
 * - the vehicle and the hold point were both give_back_margin_m or more outside the
 *   standoff, so while the estimate is still off, or the wall really is that close, nothing
 *   moves;
 * - the module allowed it (Structure Hold only, a fresh position fix, no keep-out in use).
 *
 * It never passes the place the guard first took it from: it only undoes shifts. The first
 * tick that fails any of these stops it and starts the wait again, and apply() answers a
 * wall that comes closer at once, as before.
 *
 * Plain C++, no PX4 headers, so tests/test_wall_guard.cpp runs it in a bare g++ build.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace structure_hold
{

struct WallGuardLimits {
	float min_standoff_m{0.f};            // SH_WALL_MIN; 0 = guard off
	uint64_t max_age_us{200000};          // older range samples are ignored
	float max_off_axis_rad{0.6109f};      // 35 deg between body x and the wall normal
	float spike_gate_m{0.f};              // a reading this far from the last accepted waits for a second
	float back_off_gain{2.f};             // [1/s] back-off speed per m the vehicle is inside the standoff
	float max_back_off_mps{0.5f};         // [m/s] cap on that speed
	float max_total_shift_m{0.f};         // SH_SHIFT_MAX: the point moves back at most this per hold; 0 = no cap
	float give_back_mps{0.f};             // SH_WALL_BACK: speed of the way back; 0 = never
	uint64_t give_back_after_us{5000000}; // room for this long first
	float give_back_margin_m{0.1f};       // room means this much more than min_standoff_m
};

/** One forward rangefinder reading, as PX4's distance_sensor carries it. */
struct RangeSample {
	uint64_t timestamp_us{0};
	float distance_m{NAN};
	float min_distance_m{0.f};
	float max_distance_m{0.f};
	int8_t signal_quality{-1};  // -1 unknown, 0 bad, 1..100
};

struct WallGuardOutput {
	bool range_ok{false};      // a usable sample this tick
	bool spike{false};         // a usable sample the gate is holding back (range_ok false)
	bool confirmed{false};     // range_ok, and read often enough in a row for the guard to act on
	float wall_m{-1.f};        // perpendicular distance vehicle -> wall, -1 without a sample
	float clearance_m{-1.f};   // hold point -> wall along n, -1 without a sample
	float shift_m{0.f};        // hold point moved back this tick
	bool capped{false};        // the retreat cap held the point short of the standoff this tick
	float standoff_m{0.f};     // the minimum in force, 0 with the guard off
};

class WallGuard
{
public:
	void setLimits(const WallGuardLimits &limits) { _limits = limits; }
	const WallGuardLimits &limits() const { return _limits; }
	bool enabled() const { return _limits.min_standoff_m > 0.f; }

	/** New hold: forget the shift of the previous one. ``doubted``: the camera and the
	 * rangefinder have just parted by the whole cap; find out which one is wrong (see above). */
	void engage(bool doubted = false)
	{
		_total_shift_m = 0.f;
		_room_since_us = 0;
		_doubted = doubted;
		_answered = false;
		_asked_us = 0;
		_push_mps = 0.f;
	}

	bool doubted() const { return _doubted; }

	/** The range followed the step back: the camera is the one that is wrong, no cap. */
	bool answered() const { return _answered; }

	/** Whether the rangefinder may hold the vehicle by itself (Structure Hover without a position). A stuck one
	 * would fly it away from a wall that never recedes. */
	bool trusted() const { return !_doubted || _answered; }

	/** How far back the hold point is now: moved back since engage, less what was given back. */
	float totalShift() const { return _total_shift_m; }

	/** True when the sample may be used at now_us (freshness and the sensor's own flags). */
	bool usable(const RangeSample &r, uint64_t now_us) const
	{
		if (r.timestamp_us == 0 || now_us < r.timestamp_us || now_us - r.timestamp_us > _limits.max_age_us) {
			return false;
		}

		if (r.signal_quality == 0 || !std::isfinite(r.distance_m)) {
			return false;
		}

		return r.distance_m >= r.min_distance_m && r.distance_m <= r.max_distance_m && r.distance_m > 0.f;
	}

	/**
	 * The spike gate on one reading's perpendicular wall distance (see above). True when the
	 * reading may be used. Decided once per ``sample_us``; a repeat returns the same answer.
	 */
	bool acceptWall(uint64_t sample_us, float wall_m)
	{
		if (!(_limits.spike_gate_m > 0.f)) {
			return true;
		}

		if (sample_us != _gate_sample_us) {
			_gate_sample_us = sample_us;
			const bool first = !_have_accepted;
			const bool near_accepted = _have_accepted && std::fabs(wall_m - _accepted_m) <= _limits.spike_gate_m;
			const bool near_pending = _have_pending && std::fabs(wall_m - _pending_m) <= _limits.spike_gate_m;
			_gate_ok = first || near_accepted || near_pending;

			if (_gate_ok) {
				// The first reading ever is taken for the wall; a step starts at its second.
				_stepped = _stepped || !near_accepted;
				_in_a_row = first ? CONFIRM_READINGS : near_accepted ? _in_a_row + 1 : 2;

				if (_in_a_row > CONFIRM_READINGS) { _in_a_row = CONFIRM_READINGS; }

				_accepted_m = wall_m;
				_have_accepted = true;
				_have_pending = false;

			} else {
				if (_in_a_row < CONFIRM_READINGS) { _in_a_row = 0; }  // not in a row any more

				_pending_m = wall_m;
				_have_pending = true;
			}
		}

		return _gate_ok;
	}

	/**
	 * One tick. ``normal_ned`` is the horizontal unit wall normal (structure x, NED),
	 * ``body_x_ned`` the vehicle's body x axis in NED (first column of R). Moves
	 * ``hold_ned`` back along the normal when its clearance is below the minimum.
	 */
	WallGuardOutput apply(const RangeSample &r, uint64_t now_us, const float pos_ned[3], const float normal_ned[2],
			      const float body_x_ned[3], float hold_ned[3])
	{
		WallGuardOutput out{};

		if (!usable(r, now_us)) {
			return out;
		}

		const float cos_off = body_x_ned[0] * normal_ned[0] + body_x_ned[1] * normal_ned[1];

		if (!(cos_off >= cosf(_limits.max_off_axis_rad))) {
			return out;
		}

		out.wall_m = r.distance_m * cos_off;

		if (!acceptWall(r.timestamp_us, out.wall_m)) {
			out.spike = true;
			return out;
		}

		out.range_ok = true;
		out.confirmed = !(_limits.spike_gate_m > 0.f) || _in_a_row >= CONFIRM_READINGS;
		out.standoff_m = enabled() ? _limits.min_standoff_m : 0.f;

		if (_doubted && enabled() && out.confirmed) {
			out.standoff_m = askRange(r.timestamp_us, now_us, out.wall_m);
		}

		const float ahead = (hold_ned[0] - pos_ned[0]) * normal_ned[0] + (hold_ned[1] - pos_ned[1]) * normal_ned[1];
		out.clearance_m = out.wall_m - ahead;

		if (enabled() && out.confirmed && out.clearance_m < out.standoff_m) {
			float shift = out.standoff_m - out.clearance_m;

			if (_limits.max_total_shift_m > 0.f && !_answered) {
				const float left = _limits.max_total_shift_m - _total_shift_m;

				if (shift > left) {
					shift = left > 0.f ? left : 0.f;
					out.capped = true;
				}
			}

			out.shift_m = shift;
			hold_ned[0] -= shift * normal_ned[0];
			hold_ned[1] -= shift * normal_ned[1];
			out.clearance_m += shift;
			_total_shift_m += shift;
		}

		return out;
	}

	/**
	 * After apply() with its output: gives back some of the shift when the conditions at the
	 * top hold. ``surface_m`` names the surface the beam is on (RangeReference::surfaceOffset).
	 * Moves ``hold_ned`` toward the wall and returns by how much (m, 0 most ticks).
	 */
	float giveBack(const WallGuardOutput &out, uint64_t now_us, bool allowed, float surface_m,
		       const float normal_ned[2], float hold_ned[3])
	{
		if (out.shift_m > 0.f) { _shift_surface_m = surface_m; }

		const float room = _limits.min_standoff_m + _limits.give_back_margin_m;

		if (!(allowed && enabled() && _limits.give_back_mps > 0.f && _total_shift_m > 0.f
		      && out.range_ok && !(out.shift_m > 0.f)
		      && std::fabs(surface_m - _shift_surface_m) < SAME_SURFACE_M
		      && out.wall_m >= room && out.clearance_m >= room)) {
			_room_since_us = 0;
			return 0.f;
		}

		if (_room_since_us == 0) {
			_room_since_us = now_us;
			_give_back_us = now_us;
		}

		float dt = (now_us - _give_back_us) * 1e-6f;
		_give_back_us = now_us;

		if (now_us - _room_since_us < _limits.give_back_after_us) { return 0.f; }

		if (dt > MAX_TICK_S) { dt = MAX_TICK_S; }

		float back = _limits.give_back_mps * dt;

		if (back > out.clearance_m - room) { back = out.clearance_m - room; }

		if (back > _total_shift_m) { back = _total_shift_m; }

		hold_ned[0] += back * normal_ned[0];
		hold_ned[1] += back * normal_ned[1];
		_total_shift_m -= back;
		return back;
	}

	/** True once the retreat cap is used up for this hold. */
	bool capped() const
	{
		return _limits.max_total_shift_m > 0.f && !_answered && !(_total_shift_m < _limits.max_total_shift_m);
	}

	/**
	 * The guard keeps the hold point off the wall; PX4's own xy loop, which flies Structure
	 * Hover and Structure Land to it, can still overshoot past the point toward the wall
	 * on a noisy or biased velocity estimate (in SIH, with the hover starting right at the
	 * floor and the wall creeping in, 0.43 to 0.52 m from a 0.70 m guarded point, the
	 * guarded point itself never closer). So the vehicle's own measured
	 * distance counts too: inside the minimum standoff it gets a velocity feed-forward away
	 * from the wall, back_off_gain per m of shortfall up to max_back_off_mps, measured on
	 * the range and so immune to the estimate's errors. Returns that speed (m/s, away from
	 * the wall, 0 without a confirmed reading or outside the standoff).
	 */
	float backOffSpeed(const WallGuardOutput &out) const
	{
		if (!enabled() || !out.range_ok || !out.confirmed) {
			return 0.f;
		}

		const float keep_m = out.standoff_m > _limits.min_standoff_m ? out.standoff_m : _limits.min_standoff_m;
		const float short_m = keep_m - out.wall_m;

		if (!(short_m > 0.f)) {
			return 0.f;
		}

		const float v = _limits.back_off_gain * short_m;
		return v < _limits.max_back_off_mps ? v : _limits.max_back_off_mps;
	}

	/**
	 * How fast the guard is moving the point back, low-passed (m/s, away from the wall): the feed-forward
	 * that keeps PX4's xy loop from trailing a point that keeps moving. One call per tick, after apply().
	 * At most MAX_PUSH_MPS: with a stuck rangefinder the point goes back just as fast as the vehicle does, so
	 * without a limit the vehicle chases itself (4.5 m/s after 1.5 s in Gazebo, docs/guard-cap.md); an
	 * estimate that walks or settles after a jump needs less (over 0.5 for 0.2 s on 2 of 520 flights).
	 */
	float pushSpeed(const WallGuardOutput &out, float dt)
	{
		_push_mps += (out.shift_m / dt - _push_mps) * (dt / (PUSH_TAU_S + dt));

		if (_push_mps > MAX_PUSH_MPS) { _push_mps = MAX_PUSH_MPS; }

		return _push_mps;
	}

private:
	static constexpr float PUSH_TAU_S = 0.3f;       // low-pass on the push rate
	static constexpr float MAX_PUSH_MPS = 0.5f;     // and its limit
	static constexpr float SAME_SURFACE_M = 0.05f;  // a remembered surface comes back exactly
	static constexpr float MAX_TICK_S = 0.05f;      // a late tick is not a big step
	static constexpr int CONFIRM_READINGS = 3;      // agreeing in a row before the guard acts
	static constexpr float STEP_M = 0.6f;           // the step back of a doubted hold
	static constexpr float STEP_MPS = 0.3f;         // and its speed
	static constexpr float ANSWER_M = 0.25f;        // the range grew this much: it follows
	static constexpr float ANSWER_TAU_S = 0.5f;     // noise and gusts are shorter

	/** One tick of a doubted hold: the standoff to keep now, and whether the range follows. */
	float askRange(uint64_t sample_us, uint64_t now_us, float wall_m)
	{
		if (_asked_us == 0) {
			_asked_us = now_us;
			_asked_wall_m = wall_m;
			_stepped = true;
		}

		if (_stepped) {  // the first reading, or a jump to another distance: count from here
			_stepped = false;
			_smooth_m = wall_m;
			_low_m = wall_m;

		} else if (sample_us != _smooth_us) {
			float dt = (sample_us - _smooth_us) * 1e-6f;

			if (dt > ANSWER_TAU_S) { dt = ANSWER_TAU_S; }

			_smooth_m += (wall_m - _smooth_m) * dt / (ANSWER_TAU_S + dt);
			_low_m = _smooth_m < _low_m ? _smooth_m : _low_m;
			_answered = _answered || _smooth_m - _low_m > ANSWER_M;
		}

		_smooth_us = sample_us;
		float step = STEP_MPS * (now_us - _asked_us) * 1e-6f;

		if (step > STEP_M) { step = STEP_M; }

		const float want = _asked_wall_m + step;
		return want > _limits.min_standoff_m ? want : _limits.min_standoff_m;
	}

	WallGuardLimits _limits{};
	float _total_shift_m{0.f};
	float _shift_surface_m{0.f};   // the beam's surface when the point was last moved back
	uint64_t _room_since_us{0};    // room without a break since then; 0 = none now
	uint64_t _give_back_us{0};     // the last tick counted
	uint64_t _gate_sample_us{0};
	bool _gate_ok{false};
	float _accepted_m{0.f};
	bool _have_accepted{false};
	float _pending_m{0.f};
	bool _have_pending{false};
	int _in_a_row{0};              // readings in a row at the accepted distance, up to CONFIRM_READINGS
	bool _doubted{false};          // this hold began on the guard_cap trip
	bool _answered{false};         // the range followed the step back
	bool _stepped{false};          // the gate has just taken a jump to another distance
	uint64_t _asked_us{0};         // when the step back began; 0 = not yet
	float _asked_wall_m{0.f};      // and from what distance
	uint64_t _smooth_us{0};
	float _smooth_m{0.f};
	float _low_m{0.f};
	float _push_mps{0.f};
};

/**
 * The wall-range policy input (policies with HAS_WALL_RANGE, v23 on; envs/structure_hold
 * env.range_input): the hold point's wall distance, latched at the first usable range after
 * engage, minus the measured perpendicular distance each tick. Positive toward the wall, like
 * the estimated x error, but measured on the wall: once latched, an estimate jump or drift
 * does not move it. At an engage on the estimate the latch is the vehicle's own measured
 * distance (the clearance with the hold point where the vehicle is).
 *
 * The guard's shifts do not move the reference. A shift means the point, carried by the
 * estimate, had come too close to the wall: a jump of the estimate, or a pass whose line leans
 * into the wall. The distance to keep, measured on the wall itself, is as right as it was. What
 * the guard does set is the least of it: on a surface nearer than the one latched (a column
 * beside a pass, dust) the input asks for the guard's standoff, for as long as the beam is on
 * it. Until 2026-12-25 the reference went back by every shift, and a 5 m pass leaning 10 deg
 * into the wall ended 0.5 m too far out (docs/whole-job.md).
 *
 * Spike rejection (the env's RangeSensor.spike_gate_m): a new reading whose perpendicular
 * distance is more than the gate from the last accepted one is not used, and the input goes
 * unusable until the next accepted reading, unless the reading before it, also rejected,
 * agrees with it within the gate (a real step is accepted at its second reading). The filter
 * belongs to the sensor, so it carries across engages. Gate 0 turns it off.
 *
 * Steps: what the beam now hits, or how far the vehicle went. On glass, a mirror-like or
 * wet face, or over water the beam goes through or bounces off for stretches and reads
 * whatever is behind: readings 0.5 to 3 m too long that agree with each other, then the face
 * again (docs/wall-range.md "Readings that are too long"). The input must not take either
 * jump as the vehicle moving: a longer one flew v24 at the wall in 59 % of mock episodes
 * with such a sensor, and a shorter one, after a reference latched through the glass, backed
 * it off by the whole extra distance. A vehicle that moves changes the reading a little at a
 * time, inside the gate (0.25 m) from one reading to the next, and that is always followed.
 * A step bigger than the gate, confirmed by a second reading, is sorted so:
 *
 * - A **surface change** when its first reading came within RANGE_SURFACE_GAP_US of the
 *   last accepted one: nothing that holds covers the gate between two readings that close
 *   (the guard's own gate holds each step's first reading back, so this is the step's
 *   second, and the limit leaves room for a 10 Hz sensor). The estimate is not asked: a jump
 *   of its own at that moment would read as motion.
 * - After a gap (a dropout), a **move** when the estimate moved along the normal by as much
 *   (within the gate) since the last accepted reading: the vehicle went there.
 * - After a gap, otherwise, a **surface change** too, less what the estimate says the
 *   vehicle moved meanwhile.
 *
 * On a surface change the input stays usable and continuous: the jump goes into the surface
 * offset (``_off_m``), so the error is still the vehicle's motion against the surface
 * latched at engage. The offset of the surface left behind is remembered
 *   (``_alt_m``), and a jump that lands back on it within the gate switches to it exactly,
 *   so flicker between the glass and what is behind it, however long it goes on, adds no
 *   error. A third distance replaces the one remembered. Short returns off dust are surface
 *   changes too: the vehicle holds, rather than backing off as it did before 2026-12-10
 *   (the wall guard still takes them on its own gate, and moves the point back).
 * - With no estimate (``along_m`` not finite), after a gap: a shorter step is a move, on the
 *   sensor's word (away from the wall), and a longer one is not used until the readings come
 *   back to within the gate of the last accepted distance. (Structure Hover on the rangefinder
 *   alone has a memory of its own, WallTrack in RangeHover.hpp.)
 *
 * What this gives up: a move during a range dropout that the estimate did not see (its
 * error grew while the sensor was out), or a move faster than the gate between two quick
 * readings, is taken for a change of surface, so the input does not correct it; the policy then holds where the estimate says, as v22 (no range input)
 * does, and the wall guard still keeps SH_WALL_MIN. An error that grows while the sensor
 * reads, which is how a jump shows (the vehicle follows the jumped estimate reading by
 * reading), is followed as before. Before 2026-12-10 such a step was a move when shorter
 * and not used when longer: in the mock, where the rangefinder drops out about once a hold,
 * the face showing after a dropout with the reference latched through the glass backed
 * v24 off by the extra distance.
 *
 * An engage starts afresh: the last accepted distance is from the hold before, perhaps
 * minutes and metres away, so the first step after it passes at its second reading
 * whichever way it goes, as a move, and no other surface is remembered. The reference is
 * latched on the next accepted reading, on whatever surface the beam is on then, which
 * becomes offset 0. A beam that is through the glass at the engage is latched on what is
 * behind, and when the face shows the step is a surface change: the vehicle stays where it
 * is (before 2026-12-10 it backed off by the extra).
 *
 * Steps under the gate, and slides. A beam that runs along the side of a box reaches deeper
 * reading by reading, 0.1 to 0.2 m each, and the gate lets every one through as motion: that
 * flew v24 into a rack (docs/racking.md). The vehicle's own speed tells the two apart. The
 * distance is followed with it (``_track_m``), and once two readings in a row are more than
 * RANGE_SLIP_M from what the speed explains, the beam moved over the surface and not the vehicle:
 * a surface change, as above. The speed is EKF2's, which a position jump of the VIO leaves alone.
 * A reading within the gate of the distance followed is motion too, whatever the last reading
 * was: in dust a return a little short (0.69 m after 0.91) passes the gate, and the wall behind it
 * was then a new surface 0.4 m farther away, which v24 flew out to (docs/vio-render.md).
 *
 * Uneven surfaces (warehouse racking: boxes pushed in differently, empty bays). One change of
 * surface can be told from motion; a row of them adds a small error each, and v24 strayed up to
 * 1.9 m along a rack. The third surface not seen before within RANGE_UNEVEN_US says the beam runs
 * over such a front: uneven() is then true until the next engage, and the module flies on the
 * estimate alone, as without a sensor. Taking the distance up again when the surface looked
 * even was tried and flew into the rack: an estimate that had jumped set it. On racks there were 4
 * to 7 new surfaces in 10 s, in dust 3 on one flight of 24, on a plain wall none. The wall guard
 * works on.
 */
constexpr uint64_t RANGE_SURFACE_GAP_US = 250000;  // a 10 Hz sensor behind the guard's gate, with room
constexpr uint64_t RANGE_UNEVEN_US = 10000000;     // three new surfaces within this long: uneven
constexpr float RANGE_SLIP_M = 0.2f;       // this far from what the vehicle's speed explains: a slide
constexpr float RANGE_SLIP_TAU_S = 0.5f;   // how long a smaller difference is remembered

class RangeReference
{
public:
	void setSpikeGate(float gate_m) { _gate_m = gate_m; }

	void engage()
	{
		_valid = false;
		_fresh = true;
		_have_alt = false;
		_uneven = false;
		_new_us[0] = _new_us[1] = 0;
	}

	/** Forget every reading, as for a new sensor: the next one is accepted and latched. */
	void reset()
	{
		const float gate = _gate_m;
		*this = RangeReference{};
		_gate_m = gate;
	}

	/**
	 * One tick, after WallGuard::apply; ``sample_us`` is the reading's own timestamp and
	 * ``along_m`` the estimated position along the wall normal (pos . n), ``speed_mps`` the
	 * estimated speed toward the wall. NaN: no estimate.
	 */
	void update(const WallGuardOutput &w, uint64_t sample_us, float along_m, float speed_mps = NAN)
	{
		if (!w.range_ok) { return; }

		if (sample_us != _sample_us) {  // a new reading: through the gate once
			_sample_us = sample_us;
			step(w.wall_m, sample_us, along_m, speed_mps);
		}

		if (!_valid && _sample_ok) {
			_ref_m = w.clearance_m;  // after this tick's shift, if any
			_alt_m -= _off_m;        // the surface seen now is offset 0
			_off_m = 0.f;
			_valid = true;
		}
	}

	/** True with ``err_m`` set when an accepted, usable reading backs the input this tick. */
	bool error(const WallGuardOutput &w, float &err_m) const
	{
		err_m = 0.f;

		if (!_valid || !w.range_ok || !_sample_ok) { return false; }

		const float keep_m = _ref_m + _off_m;  // the distance to keep from the surface seen now
		err_m = (keep_m > w.standoff_m ? keep_m : w.standoff_m) - w.wall_m;
		return true;
	}

	/** The hold point was moved ``m`` farther from the wall (negative: nearer) by the
	 *  keep-out, away from an obstacle that is not the wall: the reference goes with it. */
	void moveBack(float m)
	{
		if (_valid) { _ref_m += m; }
	}

	bool valid() const { return _valid; }
	/** The beam runs over many surfaces: its steps cannot be told from motion (see the top). */
	bool uneven() const { return _uneven; }
	float reference() const { return _ref_m; }
	/** How much farther than the latched surface the beam's surface is now (m). */
	float surfaceOffset() const { return _off_m; }

private:
	void step(float wall_m, uint64_t sample_us, float along_m, float speed_mps)
	{
		// A return a little short passes the gate as motion; the wall behind it is a step from that
		// one, but not from the distance followed with the vehicle's speed, which it did not move.
		const bool followed = !_fresh && std::fabs(wall_m - _track_m) <= _gate_m;

		if (!(_gate_m > 0.f) || !_have_accepted || std::fabs(wall_m - _accepted_m) <= _gate_m
		    || followed) {
			const float track = slide(wall_m, sample_us, speed_mps);
			accept(wall_m, sample_us, along_m);  // first, gate off, or inside the gate
			_track_m = track;
			return;
		}

		if (!(_have_pending && std::fabs(wall_m - _pending_m) <= _gate_m)) {
			_pending_m = wall_m;  // the first reading of a step waits for a second
			_pending_us = sample_us;
			_have_pending = true;
			_sample_ok = false;
			return;
		}

		if (_fresh) {  // the last accepted distance is from the hold before: a step is a move
			accept(wall_m, sample_us, along_m);
			return;
		}

		// The second reading of a step: a move the estimate saw, or a surface change.
		const float jump = wall_m - _accepted_m;
		const float moved = along_m - _accepted_along_m;  // toward the wall; NaN without an estimate
		const bool estimate = std::isfinite(moved);
		const bool seen = std::fabs(jump + moved) <= _gate_m;  // the estimate went as far: false on NaN
		const bool quick = _pending_us > _accepted_us && _pending_us - _accepted_us <= RANGE_SURFACE_GAP_US;

		if (quick || (!seen && estimate)) {  // the beam hit something else
			// After a gap, what the estimate says the vehicle moved meanwhile is motion, not
			// surface. Between two quick readings the vehicle cannot have moved the gate,
			// and the estimate is not asked: a jump of its own there would corrupt the
			// offset (in the mock it did, and flew v24 into the wall).
			surface(_off_m + jump + (quick ? 0.f : moved), _gate_m, sample_us);

		} else if (!seen && jump > 0.f) {  // longer after a gap, and no estimate to tell
			_pending_m = wall_m;
			_sample_ok = false;
			return;
		}

		accept(wall_m, sample_us, along_m);
	}

	/** A reading inside the gate: sorts a slide of the beam from motion, returns the track. */
	float slide(float wall_m, uint64_t sample_us, float speed_mps)
	{
		if (_fresh || !(_gate_m > 0.f) || !std::isfinite(speed_mps)
		    || sample_us - _accepted_us > RANGE_SURFACE_GAP_US) {
			_slips = 0;
			return wall_m;
		}

		const float dt = static_cast<float>(sample_us - _accepted_us) * 1e-6f;
		const float track = _track_m - speed_mps * dt;
		const float slip = wall_m - track;

		if (std::fabs(slip) <= RANGE_SLIP_M) {
			_slips = 0;
			return track + slip * (dt / (RANGE_SLIP_TAU_S + dt));
		}

		if (++_slips < 2) { return track; }

		_slips = 0;
		surface(_off_m + slip, 0.5f * RANGE_SLIP_M, sample_us);
		return wall_m;
	}

	/** The beam is on another surface, ``off_m`` behind the latched one: the one remembered when
	 *  that is within ``near_m`` of it. */
	void surface(float off_m, float near_m, uint64_t sample_us)
	{
		const float left = _off_m;

		if (_have_alt && std::fabs(off_m - _alt_m) <= near_m) {
			_off_m = _alt_m;  // back on the surface remembered: its offset as it was

		} else {
			_off_m = off_m;
			_have_alt = true;
			_uneven = _uneven || (_new_us[0] > 0 && sample_us - _new_us[0] <= RANGE_UNEVEN_US);  // the third
			_new_us[0] = _new_us[1];
			_new_us[1] = sample_us;
		}

		_alt_m = left;
	}

	void accept(float wall_m, uint64_t sample_us, float along_m)
	{
		_accepted_m = wall_m;
		_track_m = wall_m;
		_accepted_us = sample_us;
		_accepted_along_m = along_m;
		_have_accepted = true;
		_have_pending = false;
		_sample_ok = true;
		_fresh = false;
	}

	float _gate_m{0.f};
	float _ref_m{0.f};
	bool _valid{false};
	uint64_t _sample_us{0};
	bool _sample_ok{false};
	float _accepted_m{0.f};
	uint64_t _accepted_us{0};
	float _accepted_along_m{0.f};
	bool _have_accepted{false};
	float _pending_m{0.f};
	uint64_t _pending_us{0};
	bool _have_pending{false};
	float _off_m{0.f};   // the beam's surface now, minus the latched one (m)
	float _alt_m{0.f};   // the other surface remembered, same terms
	bool _have_alt{false};
	bool _fresh{true};  // no reading accepted since the engage
	uint64_t _new_us[2] {};    // when the last two new surfaces were met, older first; 0 = none
	bool _uneven{false};       // the third came within RANGE_UNEVEN_US of the first
	float _track_m{0.f};       // the distance, followed with the vehicle's own speed
	int _slips{0};             // readings in a row it does not explain
};

} // namespace structure_hold
