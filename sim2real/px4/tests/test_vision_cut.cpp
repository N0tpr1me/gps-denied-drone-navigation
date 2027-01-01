/**
 * VisionCut: what EKF2 may still fuse of a VIO that ran away or froze, and when it gets it
 * back. Plain g++, as CI runs it (sim2real/px4/README.md "Unit tests").
 */

#include "VisionCut.hpp"

#include <cstdio>
#include <cstdlib>

using structure_hold::VisionCut;
using structure_hold::VisionUse;
using structure_hold::visionControl;

#define CHECK(cond) \
	do { if (!(cond)) { std::printf("FAILED %s:%d  %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

namespace
{

/** The module's loop at 100 Hz: hold one input for a while, return the last answer. */
struct Loop {
	VisionCut cut{};
	uint64_t now{1000000};

	VisionUse run(VisionCut::Input in, float seconds)
	{
		VisionUse use = cut.use();

		for (int i = 0; i < static_cast<int>(seconds * 100.f + 0.5f); i++) {
			now += 10000;
			in.now_us = now;
			use = cut.update(in);
		}

		return use;
	}
};

VisionCut::Input holding()
{
	VisionCut::Input in{};
	in.armed = true;
	in.in_charge = true;
	in.on_range = true;  // Structure Hold: an alarm would be on its way to the hover
	in.moving = true;
	return in;
}

VisionCut::Input frozen(VisionCut::Input in)
{
	in.moving = false;
	in.frozen = true;
	return in;
}

VisionCut::Input standby(VisionCut::Input in)
{
	in.in_charge = false;
	in.on_range = false;
	return in;
}

void testBits()
{
	CHECK(visionControl(7, VisionUse::All) == 7);
	CHECK(visionControl(7, VisionUse::Position) == 1);
	CHECK(visionControl(7, VisionUse::None) == 0);
	CHECK(visionControl(15, VisionUse::Position) == 9);  // the yaw stays
	CHECK(visionControl(15, VisionUse::None) == 8);
	CHECK(visionControl(4, VisionUse::Position) == 0);
	CHECK(visionControl(0, VisionUse::None) == 0);
}

void testFrozenBesideTheWall()
{
	Loop l;
	CHECK(l.run(holding(), 20.f) == VisionUse::All);
	// The alarm: Structure Hold, one step of standby on the way, Structure Hover on the range.
	CHECK(l.run(frozen(holding()), 0.05f) == VisionUse::Position);
	CHECK(l.run(frozen(standby(holding())), 0.05f) == VisionUse::Position);
	CHECK(l.run(frozen(holding()), 60.f) == VisionUse::Position);
	// The pilot takes over in Position mode: nothing of the frozen fix is left half a second later.
	CHECK(l.run(frozen(standby(holding())), 0.4f) == VisionUse::Position);
	CHECK(l.run(frozen(standby(holding())), 0.2f) == VisionUse::None);
	CHECK(l.run(frozen(standby(holding())), 30.f) == VisionUse::None);
	// Back in the hover: not fused afresh.
	CHECK(l.run(frozen(holding()), 5.f) == VisionUse::None);
	// Landed and disarmed: EKF2 as the user set it.
	VisionCut::Input down = frozen(standby(holding()));
	down.armed = false;
	CHECK(l.run(down, 0.01f) == VisionUse::All);
}

void testPictureComesBack()
{
	Loop l;
	l.run(holding(), 5.f);
	CHECK(l.run(frozen(holding()), 5.f) == VisionUse::Position);
	// A second of movement in one piece, not a flicker of new pictures.
	for (int i = 0; i < 10; i++) {
		CHECK(l.run(holding(), 0.8f) == VisionUse::Position);
		VisionCut::Input stuck = holding();
		stuck.moving = false;  // not frozen for long enough to say so again
		CHECK(l.run(stuck, 0.3f) == VisionUse::Position);
	}

	CHECK(l.run(holding(), 0.9f) == VisionUse::Position);
	CHECK(l.run(holding(), 0.2f) == VisionUse::All);
	// And again when it freezes again.
	CHECK(l.run(frozen(holding()), 0.01f) == VisionUse::Position);

	// A camera that goes silent after the freeze has not moved.
	VisionCut::Input silent = holding();
	silent.moving = false;
	CHECK(l.run(silent, 20.f) == VisionUse::Position);
}

void testFrozenWithoutTheHover()
{
	// No wall measured: the alarm hands to Position mode.
	Loop l;
	l.run(holding(), 5.f);
	CHECK(l.run(frozen(holding()), 0.05f) == VisionUse::Position);
	CHECK(l.run(frozen(standby(holding())), 0.6f) == VisionUse::None);

	// Structure Hover on the estimate (SH_HB_RANGE 0).
	Loop h;
	VisionCut::Input hover = holding();
	hover.on_range = false;
	CHECK(h.run(hover, 5.f) == VisionUse::All);
	CHECK(h.run(frozen(hover), 0.05f) == VisionUse::None);

	// Structure Land steers by the estimate too.
	Loop d;
	VisionCut::Input land = standby(holding());
	land.landing = true;
	CHECK(d.run(land, 2.f) == VisionUse::All);
	CHECK(d.run(frozen(land), 0.05f) == VisionUse::None);
}

void testStillOnTheGround()
{
	// The mode switch on Structure Hold before the take-off: refused, and the module is in
	// charge for one step. A VIO that is still to a tenth of a millimetre is what a parked
	// vehicle should show; taken out here, the vehicle takes off with no position at all.
	Loop l;
	VisionCut::Input parked = frozen(holding());
	parked.landed = true;
	CHECK(l.run(parked, 0.05f) == VisionUse::All);
	VisionCut::Input waiting = frozen(standby(holding()));
	waiting.landed = true;
	CHECK(l.run(waiting, 10.f) == VisionUse::All);
	CHECK(l.run(standby(holding()), 5.f) == VisionUse::All);  // the take-off
	CHECK(l.run(holding(), 5.f) == VisionUse::All);
	CHECK(l.run(frozen(holding()), 0.05f) == VisionUse::Position);  // and it still works in the air

	// Taken out in the air, it is not handed back frozen at the touchdown.
	CHECK(l.run(frozen(standby(holding())), 0.6f) == VisionUse::None);
	CHECK(l.run(waiting, 2.f) == VisionUse::None);
}

void testNotTheModulesFlight()
{
	// On standby from the start: PX4's vehicle, PX4's parameters.
	Loop l;
	CHECK(l.run(frozen(standby(holding())), 30.f) == VisionUse::All);
	VisionCut::Input run = standby(holding());
	run.runaway = true;
	CHECK(l.run(run, 30.f) == VisionUse::All);
	// A runaway while landing carries on down, as before.
	run.landing = true;
	CHECK(l.run(run, 5.f) == VisionUse::All);

	// Switched off.
	Loop off;
	VisionCut::Input in = frozen(holding());
	in.enabled = false;
	CHECK(off.run(in, 10.f) == VisionUse::All);
	in.runaway = true;
	CHECK(off.run(in, 10.f) == VisionUse::All);
}

void testRunaway()
{
	Loop l;
	l.run(holding(), 5.f);
	VisionCut::Input run = holding();
	run.runaway = true;
	CHECK(l.run(run, 0.01f) == VisionUse::None);
	CHECK(l.run(standby(run), 30.f) == VisionUse::None);  // whoever flies
	CHECK(l.run(holding(), 0.01f) == VisionUse::All);     // the VIO restarted

	// A frozen fix that then runs away: all of it goes, and the restart gives it back only
	// once it has moved for a second.
	CHECK(l.run(frozen(holding()), 2.f) == VisionUse::Position);
	CHECK(l.run(run, 0.01f) == VisionUse::None);
	CHECK(l.run(holding(), 0.5f) == VisionUse::None);
	CHECK(l.run(holding(), 0.6f) == VisionUse::All);
}

void testHeightWalk()
{
	// A height that walked off from the barometer's: height and velocity out, the horizontal
	// position stays in whoever flies, until the VIO restarts or the vehicle disarms.
	Loop l;
	l.run(holding(), 5.f);
	VisionCut::Input walk = holding();
	walk.walked = true;
	CHECK(l.run(walk, 0.01f) == VisionUse::Position);
	CHECK(!l.cut.frozen());
	CHECK(l.run(standby(walk), 30.f) == VisionUse::Position);
	CHECK(l.run(holding(), 0.01f) == VisionUse::All);

	// A worse fault on top of it still takes everything.
	VisionCut::Input run = walk;
	run.runaway = true;
	l.run(walk, 1.f);
	CHECK(l.run(run, 0.01f) == VisionUse::None);

	Loop off;
	walk.enabled = false;
	CHECK(off.run(walk, 1.f) == VisionUse::All);
}

} // namespace

int main()
{
	testBits();
	testFrozenBesideTheWall();
	testPictureComesBack();
	testFrozenWithoutTheHover();
	testStillOnTheGround();
	testNotTheModulesFlight();
	testRunaway();
	testHeightWalk();
	std::printf("vision cut tests: all passed\n");
	return 0;
}
