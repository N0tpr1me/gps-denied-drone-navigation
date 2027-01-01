/**
 * What EKF2 has to do without of a VIO that is known to be wrong (PX4 param SH_WD_EV_CUT).
 *
 * The watchdog stops the policy on a bad VIO, but EKF2 goes on fusing it, and every mode that
 * flies next flies on EKF2. The module takes the VIO out of EKF2_EV_CTRL and puts it back when
 * the VIO is good again:
 *
 *   - A runaway (RunawayFix): position, height and velocity out. EKF2 would otherwise turn its
 *     attitude to follow the VIO (docs/field-faults.md, "Heavy dust"). Until the VIO restarts.
 *   - A frozen picture (FrozenFix): height and velocity out. A VIO that repeats its last pose
 *     tells EKF2 that the vehicle does not climb or sink, and outvotes the barometer: the true
 *     height walked by up to 3 m in half a minute while EKF2 reported a steady one
 *     (docs/frozen-camera.md). Until the fix has been moving for a second.
 *
 *   - A height that walks (HeightWalk): height and velocity out, until the VIO restarts. Its
 *     horizontal position stays, whoever flies: nothing says that it is wrong.
 *
 * The horizontal position of a frozen picture is as false as its height, but while Structure
 * Hover flies on the rangefinder nothing is steered by it, and it keeps EKF2's tilt from
 * wandering off: with no position at all the vehicle slid along the wall five times as far. So
 * it stays in for that hover, and only for it: Position mode on a frozen position leans ever
 * harder against an error that never shrinks and crashes. As soon as anything else flies, the
 * position goes too, and PX4 itself calls the estimate invalid 5 s later (Altitude mode).
 *
 * Plain C++, no PX4 headers: tests/test_vision_cut.cpp.
 */

#pragma once

#include <cstdint>

namespace structure_hold
{

/** What EKF2 may still fuse of the VIO's position, height and velocity. */
enum class VisionUse : uint8_t {
	All = 0,       // untouched
	Position = 1,  // the horizontal position only
	None = 2,      // nothing (the yaw stays: bit 3)
};

/** EKF2_EV_CTRL for that, from the value the user set: bit 0 horizontal position, bit 1
 * height, bit 2 velocity, bit 3 yaw. */
inline int32_t visionControl(int32_t ev_ctrl, VisionUse use)
{
	switch (use) {
	case VisionUse::Position: return ev_ctrl & ~int32_t(6);

	case VisionUse::None: return ev_ctrl & ~int32_t(7);

	default: return ev_ctrl;
	}
}

class VisionCut
{
public:
	static constexpr uint64_t MOVING_US = 1000000;  // a fix that froze is trusted again after moving this long
	// The module passes through standby on the way from an alarm to Structure Hover: something
	// else flies only when it has for this long.
	static constexpr uint64_t ELSEWHERE_US = 500000;

	struct Input {
		uint64_t now_us{0};
		bool enabled{true};      // SH_WD_EV_CUT
		bool armed{false};
		bool landed{false};      // on the ground: a VIO that does not move is right there
		bool in_charge{false};   // Structure Hold, a handback or Structure Hover flies
		bool landing{false};     // Structure Land flies
		bool on_range{false};    // Structure Hover on the rangefinder, or an alarm on its way to it
		bool runaway{false};     // RunawayFix has it (clears on a restart and on disarm)
		bool frozen{false};      // the fix has not moved for SH_WD_FRZ_T
		bool moving{false};      // the newest fix is fresh and has moved
		bool walked{false};      // HeightWalk has it (clears on a restart and on disarm)
	};

	VisionUse update(const Input &in)
	{
		// Only a fault met while the module flies: with the module on standby the vehicle and
		// its parameters are PX4's. Once taken out the VIO stays out, whoever flies.
		_runaway = in.enabled && in.runaway && (_runaway || in.in_charge);

		if (!in.enabled || !in.armed) {
			_frozen = false;

		} else if (in.frozen && !in.landed && (in.in_charge || in.landing)) {
			// Not on the ground: a parked vehicle's fix is still because the vehicle is, and an
			// engage refused there would leave the take-off without a position.
			_frozen = true;
		}

		if (!in.moving) {
			_moving_since_us = 0;

		} else if (_moving_since_us == 0) {
			_moving_since_us = in.now_us;

		} else if (in.now_us - _moving_since_us >= MOVING_US) {
			_frozen = false;
		}

		if (in.on_range) {
			_elsewhere_since_us = 0;

		} else if (_elsewhere_since_us == 0) {
			_elsewhere_since_us = in.now_us;
		}

		const bool elsewhere = _elsewhere_since_us != 0 && in.now_us - _elsewhere_since_us >= ELSEWHERE_US;

		if (_runaway) {
			_use = VisionUse::None;

		} else if (_frozen) {
			// Not back from None to the position alone: EKF2 would start fusing it afresh.
			_use = (elsewhere || _use == VisionUse::None) ? VisionUse::None : VisionUse::Position;

		} else {
			_use = (in.enabled && in.armed && in.walked) ? VisionUse::Position : VisionUse::All;
		}

		return _use;
	}

	VisionUse use() const { return _use; }
	bool frozen() const { return _frozen; }  // the fix froze: its horizontal position is false too

private:
	VisionUse _use{VisionUse::All};
	bool _runaway{false};
	bool _frozen{false};
	uint64_t _moving_since_us{0};
	uint64_t _elsewhere_since_us{0};
};

} // namespace structure_hold
