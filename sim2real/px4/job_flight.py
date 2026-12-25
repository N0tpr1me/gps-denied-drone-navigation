"""A whole inspection job in one flight: several passes at different heights, photos, landing.

Every other flight script here flies one thing: a hold, a pass, a failsafe. A real visit to a
wall is all of them joined up, and the joins are what this flies (docs/whole-job.md): take off,
engage, fly a row, keep still for the photos, let go, engage again for the step up, let go,
engage for the next row, and at the end land beside the wall. Runs inside the SITL image next to
PX4 (entrypoint.sh ``with-sitl``); the host side, which scores the true position, is
``run_job.py``.

``--controller hold``
    Structure Hold, as an operator would use it with nothing but its parameters: each leg is a
    new engage with ``SH_PASS_LEN`` and ``SH_PASS_DIR`` set before it, so each leg starts from
    wherever the drone is. Between legs the drone is in PX4's Position mode with the sticks
    centred. The landing is Structure Land. A watchdog trip locks the mode out until disarm, so it
    ends the job: the drone lands from there and the job counts as not finished.
``--controller stock``
    The same legs on trajectory setpoints in Offboard, as an integrator would script them
    without us (``pass_flight.py``): one path through the whole job, latched at the first
    engage, that follows EKF2's own position resets. The landing is PX4's Land from Position mode.

Both fly to PX4's clock from ``--engage-at-boot-s``, so they meet the same wind and the same
estimate faults at the same point of the job. The module's leg ends when its pass is done and the
photo time is up, so a pass that waited for the estimate makes the rest of its job that much later.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pass_flight import (  # noqa: E402
    MAIN_OFFBOARD,
    PRESTREAM_S,
    SETPOINT_HZ,
    PassVehicle,
    in_offboard,
    send,
    setpoint,
)
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402
from sitl_test import (  # noqa: E402
    MAIN_AUTO,
    MAIN_POSCTL,
    MAVLINK_URL,
    REENGAGE_RETRY_S,
    SUB_EXTERNAL1,
    SUB_EXTERNAL2,
    RtfSampler,
    Vehicle,
    in_structure_hold,
    in_structure_land,
    mode_name,
    pass_direction,
    pass_duration,
)

UP = {"right": False, "left": False, "up": True, "down": True}
SIGN = {"right": 1.0, "left": -1.0, "up": 1.0, "down": -1.0}
# How much longer than planned a leg may take (a pass waits while the estimate is stale).
LEG_SLACK_S = 20.0


@dataclass(frozen=True)
class PlannedLeg:
    """One leg on the job's clock, seconds after the first engage."""

    direction: str
    length_m: float
    engage_s: float  # Structure Hold engages (the stock path just waits here)
    start_s: float   # the point starts to move
    stop_s: float    # it has arrived; the photos start
    end_s: float     # let go

    @property
    def up(self) -> bool:
        return UP[self.direction]

    @property
    def signed_m(self) -> float:
        return SIGN[self.direction] * self.length_m


def plan(legs: list[str], speed: float, settle_s: float, photo_s: float, pause_s: float,
         release_s: float) -> list[PlannedLeg]:
    """``legs`` as ``direction:metres`` laid out on the job's clock."""
    out: list[PlannedLeg] = []
    t = 0.0
    for text in legs:
        direction, _, metres = text.partition(":")
        if direction not in UP or not float(metres) > 0:
            raise ValueError(f"bad leg {text!r}: want right, left, up or down, and metres")
        start = t + settle_s
        stop = start + pass_duration(float(metres), speed)
        end = stop + (pause_s if UP[direction] else photo_s)
        out.append(PlannedLeg(direction, float(metres), t, start, stop, end))
        t = end + release_s
    return out


def path_setpoint(t: float, legs: list[PlannedLeg], p0: tuple[float, float, float], yaw: float,
                  speed: float) -> tuple[list[float], list[float], list[float]]:
    """Where the stock path is ``t`` seconds after the first engage: position, velocity and
    acceleration, NED. Each leg starts where the one before it ended."""
    at = list(p0)
    for leg in legs:
        d = pass_direction(yaw, leg.up, leg.signed_m)
        if t < leg.stop_s:
            return setpoint(t - leg.start_s, tuple(at), d, leg.length_m, speed)
        at = [a + leg.length_m * b for a, b in zip(at, d, strict=True)]
    return at, [0.0] * 3, [0.0] * 3


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--out", type=Path, required=True, help="summary JSON path")
    p.add_argument("--controller", choices=("hold", "stock"), required=True)
    p.add_argument("--altitude", type=float, default=1.5, help="takeoff altitude, m")
    p.add_argument("--legs", nargs="+", required=True, metavar="DIR:M",
                   help="right, left, up or down, and metres: right:5 up:1 left:5")
    p.add_argument("--speed", type=float, default=0.5, help="cruise speed of every leg, m/s")
    p.add_argument("--settle-s", type=float, default=3.0, help="still before each leg moves, s")
    p.add_argument("--photo-s", type=float, default=8.0, help="still after a pass, s")
    p.add_argument("--pause-s", type=float, default=2.0, help="still after a step up or down, s")
    p.add_argument("--release-s", type=float, default=3.0, help="let go between two legs, s")
    p.add_argument("--engage-at-boot-s", type=float, default=60.0,
                   help="first engage when PX4's time since boot reaches this, s")
    p.add_argument("--ready-timeout-s", type=float, default=300.0)
    return p.parse_args(argv)


def boot_now(v: Vehicle) -> float:
    return v.boot_at(time.monotonic())


def wait_boot(v: Vehicle, boot_s: float) -> None:
    while boot_now(v) < boot_s:
        v.pump(0.02)


def text_time(v: Vehicle, since: float, pattern: str) -> float | None:
    """When (PX4's clock) the first ground-station text after ``since`` matched."""
    for when, _severity, text in v.statustext:
        if when >= since and re.search(pattern, text):
            return v.boot_at(when)
    return None


def fly_hold(v: Vehicle, legs: list[PlannedLeg], args: argparse.Namespace,
             result: dict) -> list[dict]:
    """The job on Structure Hold. Returns the legs as flown; a leg that lost the mode is last."""
    v.set_param("SH_PASS_SPD", float(args.speed))
    v.set_param("SH_PASS_T0", float(args.settle_s))
    flown: list[dict] = []
    clock = args.engage_at_boot_s  # PX4's time at which the plan's clock reads 0
    result["engage_late_s"] = round(max(boot_now(v) - clock, 0.0), 2)
    for leg in legs:
        v.set_param("SH_PASS_LEN", float(leg.signed_m))
        v.set_param("SH_PASS_DIR", int(leg.up))
        wait_boot(v, clock + leg.engage_s)
        asked = time.monotonic()
        # Commander refuses the mode for a moment after an EKF2 position reset.
        while not in_structure_hold(v):
            v.set_mode(MAIN_AUTO, SUB_EXTERNAL1)
            again = time.monotonic() + 1.2
            while time.monotonic() < again and not in_structure_hold(v):
                v.pump(0.05)
            if time.monotonic() - asked > REENGAGE_RETRY_S:
                break
        row = {"direction": leg.direction, "length_m": leg.length_m,
               "engage_boot_s": round(v.boot_at(asked), 3), "done": False}
        flown.append(row)
        if not in_structure_hold(v):
            row.update(end_boot_s=round(boot_now(v), 3), lost="engage refused")
            return flown
        # The heartbeat that shows the mode is 1 Hz; the "pass" line is the module's own start.
        planned_end = clock + leg.end_s
        still = leg.end_s - leg.stop_s
        while True:
            v.pump(0.05)
            now = boot_now(v)
            done = text_time(v, asked, r"Structure Hold: pass done")
            if not in_structure_hold(v):
                row["lost"] = mode_name(v)
                break
            if done is not None and now >= max(planned_end, done + still):
                break
            if now > planned_end + LEG_SLACK_S:
                row["lost"] = "the pass did not finish"
                break
        started = text_time(v, asked, r"Structure Hold: pass -?[\d.]+ m at")
        row.update(start_boot_s=None if started is None else round(started, 3),
                   stop_boot_s=None if done is None else round(done, 3),
                   end_boot_s=round(boot_now(v), 3), done=done is not None and "lost" not in row)
        if "lost" in row:
            return flown
        v.set_mode(MAIN_POSCTL)
        clock += max(boot_now(v) - planned_end, 0.0)  # a late leg makes the rest late
    return flown


def fly_stock(v: PassVehicle, legs: list[PlannedLeg], args: argparse.Namespace,
              result: dict) -> list[dict]:
    """The same job on trajectory setpoints in Offboard."""
    period = 1.0 / SETPOINT_HZ
    result["engage_late_s"] = round(max(
        boot_now(v) + PRESTREAM_S - args.engage_at_boot_s, 0.0), 2)
    t_pre = v.tel.boot_s
    while boot_now(v) < max(args.engage_at_boot_s, t_pre + PRESTREAM_S):
        send(v, [v.tel.north, v.tel.east, v.tel.down], [0.0] * 3, [0.0] * 3, v.tel.yaw)
        v.pump(period)
    p0 = (v.tel.north, v.tel.east, v.tel.down)
    shift0 = list(v.follower.shift)
    yaw0 = v.tel.yaw
    boot0 = boot_now(v)
    send(v, list(p0), [0.0] * 3, [0.0] * 3, yaw0)
    result["checks"]["offboard_accepted"] = \
        v.set_mode(MAIN_OFFBOARD) == mavlink.MAV_RESULT_ACCEPTED
    flown = [{"direction": leg.direction, "length_m": leg.length_m,
              "engage_boot_s": round(boot0 + leg.engage_s, 3),
              "start_boot_s": round(boot0 + leg.start_s, 3),
              "stop_boot_s": round(boot0 + leg.stop_s, 3),
              "end_boot_s": round(boot0 + leg.end_s, 3), "done": False} for leg in legs]
    seen = False
    while (t := boot_now(v) - boot0) < legs[-1].end_s:
        pos, vel, acc = path_setpoint(t, legs, p0, yaw0, args.speed)
        pos = [a + b - c for a, b, c in zip(pos, v.follower.shift, shift0, strict=True)]
        send(v, pos, vel, acc, yaw0)
        v.pump(period)
        seen = seen or in_offboard(v)
        if seen and not in_offboard(v):
            for row, leg in zip(flown, legs, strict=True):
                row["done"] = leg.end_s <= t
            left = next(i for i, leg in enumerate(legs) if t < leg.end_s)
            flown[left].update(end_boot_s=round(boot0 + t, 3), lost=mode_name(v))
            return flown[:left + 1]
    for row in flown:
        row["done"] = seen
    result["resets_followed"] = v.follower.resets
    return flown


def fly(args: argparse.Namespace, result: dict) -> None:
    """Fly the job and fill ``result`` on the way, so a flight that ends in a crash still says
    how far it got."""
    checks = result["checks"]
    legs = plan(args.legs, args.speed, args.settle_s, args.photo_s, args.pause_s, args.release_s)
    result["planned_s"] = round(legs[-1].end_s, 1)
    v = PassVehicle(MAVLINK_URL, joystick=True)
    start = time.monotonic()
    v.m.wait_heartbeat(timeout=args.ready_timeout_s)
    v.wait_for(lambda: not math.isnan(v.tel.down), 60, "local position")

    def try_arm() -> bool:
        return v.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) == mavlink.MAV_RESULT_ACCEPTED

    v.set_param("MIS_TAKEOFF_ALT", args.altitude)
    v.wait_for(try_arm, args.ready_timeout_s, "arming")
    ground_down = v.tel.down
    nan = float("nan")
    assert v.command(mavlink.MAV_CMD_NAV_TAKEOFF, nan, 0, 0, nan, nan, nan, nan) \
        == mavlink.MAV_RESULT_ACCEPTED, "takeoff rejected"
    result["takeoff_boot_s"] = round(boot_now(v), 3)
    v.wait_for(lambda: ground_down - v.tel.down >= args.altitude - 0.3, 60, "takeoff altitude")
    v.pump(3.0)

    t_job = time.monotonic()
    fly_legs = fly_hold if args.controller == "hold" else fly_stock
    result["legs"] = fly_legs(v, legs, args, result)
    checks["every_leg_done"] = len(result["legs"]) == len(legs) \
        and all(row["done"] for row in result["legs"])

    # Let go and land. After a trip the drone is in a handback mode already: leave it there.
    if checks["every_leg_done"]:
        v.set_mode(MAIN_POSCTL)
    v.pump(args.release_s)
    result["land_boot_s"] = round(boot_now(v), 3)
    result["land_mode"] = "Land"
    if args.controller == "hold":
        v.set_mode(MAIN_AUTO, SUB_EXTERNAL2)
        try:
            v.wait_for(lambda: in_structure_land(v), 3, "Structure Land in heartbeat")
            result["land_mode"] = "Structure Land"
        except TimeoutError:
            v.command(mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, nan, nan, nan, nan)
        checks["structure_land_engaged"] = result["land_mode"] == "Structure Land"
    else:
        v.command(mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, nan, nan, nan, nan)
    try:
        v.wait_for(lambda: v.tel.landed, 90, "touchdown")
        result["touchdown_boot_s"] = round(boot_now(v), 3)
        v.wait_for(lambda: not v.tel.armed, 30, "auto-disarm")
        checks["landed_and_disarmed"] = True
    finally:
        result["warnings"] = v.texts_since(t_job, mavlink.MAV_SEVERITY_WARNING)[:40]
        result["wall_s"] = round(time.monotonic() - start, 1)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    rtf = RtfSampler()
    summary: dict = {"px4_tag": os.environ.get("PX4_TAG", "unknown"), "checks": {},
                     "controller": args.controller}
    try:
        with rtf:
            fly(args, summary)
    except Exception as exc:  # report every failure in the summary, then fail the run
        summary["error"] = f"{type(exc).__name__}: {exc}"
    if rtf.summary() is not None:
        summary["real_time_factor"] = rtf.summary()
    summary["passed"] = bool(summary["checks"]) and all(summary["checks"].values()) \
        and "error" not in summary
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
