"""Radio loss and low battery beside a wall: what PX4's own failsafe does with the drone.

PX4's failsafes outrank every flight mode, ours included (docs/safety-manual.md, F26): when
the pilot's radio goes or the battery reaches its critical level, commander leaves the mode,
waits ``COM_FAIL_ACT_T`` seconds in its own Hold, then returns home or lands. This script flies
that next to a structure, for the module (``--controller hold``) and for stock PX4 in Hold
(``--controller stock``), so the two are the same flight up to the moment PX4 takes over. Runs
inside the SITL image next to PX4 (entrypoint.sh ``with-sitl``); the host side, which scores the
true position, is ``run_failsafe.py``.

Sequence: take off, settle in stock Hold, engage Structure Hold (or stay in Hold), and
``--event-at-s`` seconds later one event:

``radio``
    the sticks and the ground station's heartbeat stop together, as when the one radio that
    carries both drops out, and do not come back;
``battery``
    PX4's simulated battery, resting at 50 %, runs down to ``BATTERY_CRITICAL_PCT`` (under
    PX4's critical level) and, ``BATTERY_LAST_S`` after PX4 first reacts, to empty.

Then nobody touches the controls until the drone is down and disarmed, or ``--watch-s`` runs out.
``--home-back-m`` moves PX4's home that far behind the drone first (GPS on only): a pilot
rarely takes off right at the spot he inspects, and Return flies differently from further away.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pymavlink.dialects.v20 import common as mavlink  # noqa: E402
from sitl_test import (  # noqa: E402
    MAIN_AUTO,
    MAVLINK_URL,
    SUB_AUTO_LOITER,
    SUB_EXTERNAL1,
    RtfSampler,
    Vehicle,
    in_structure_hold,
    mode_name,
)

EVENTS = ("radio", "battery")
BATTERY_CRITICAL_PCT = 6.0  # under BAT_CRIT_THR (7 %), above BAT_EMERGEN_THR (5 %)
# From critical to emergency is 2 % of the battery: about this long on a 20 minute flight.
BATTERY_LAST_S = 24.0
EARTH_M_PER_DEG = 111_319.5  # along a meridian; close enough for a home some metres away


class RadioVehicle(Vehicle):
    """sitl_test's vehicle with a ground station that can go silent, and PX4's position."""

    def __init__(self, url: str) -> None:
        super().__init__(url, joystick=True)
        self.link_up = True
        self.lat = self.lon = self.alt = math.nan  # degrees, degrees, m above sea level
        self.battery_pct = math.nan

    def _send_heartbeat(self) -> None:
        if self.link_up:
            super()._send_heartbeat()

    def drop_radio(self) -> None:
        self.link_up = False
        self.joystick = False

    def _handle(self, msg) -> None:
        super()._handle(msg)
        kind = msg.get_type()
        if kind == "GLOBAL_POSITION_INT":
            self.lat, self.lon, self.alt = msg.lat * 1e-7, msg.lon * 1e-7, msg.alt * 1e-3
        elif kind == "SYS_STATUS":
            self.battery_pct = float(msg.battery_remaining)


def behind(lat: float, lon: float, yaw: float, back_m: float) -> tuple[float, float]:
    """Latitude and longitude ``back_m`` behind a vehicle heading ``yaw`` (NED, rad)."""
    north, east = -back_m * math.cos(yaw), -back_m * math.sin(yaw)
    return (lat + north / EARTH_M_PER_DEG,
            lon + east / (EARTH_M_PER_DEG * math.cos(math.radians(lat))))


def set_home(v: RadioVehicle, lat: float, lon: float, alt: float) -> int:
    """MAV_CMD_DO_SET_HOME as COMMAND_INT: a COMMAND_LONG's float latitude is a metre off."""
    v.m.mav.command_int_send(v.m.target_system, v.m.target_component, mavlink.MAV_FRAME_GLOBAL,
                             mavlink.MAV_CMD_DO_SET_HOME, 0, 0, 0, 0, 0, 0,
                             int(round(lat * 1e7)), int(round(lon * 1e7)), alt)
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        msg = v.m.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        v._handle(msg)
        if msg.get_type() == "COMMAND_ACK" and msg.command == mavlink.MAV_CMD_DO_SET_HOME:
            return msg.result
    raise TimeoutError("no ack for the home position")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--out", type=Path, required=True, help="summary JSON path")
    p.add_argument("--controller", choices=("hold", "stock"), required=True)
    p.add_argument("--event", choices=EVENTS, required=True)
    p.add_argument("--altitude", type=float, default=2.5, help="takeoff altitude, m")
    p.add_argument("--settle-s", type=float, default=5.0, help="stock Hold before the engage, s")
    p.add_argument("--event-at-s", type=float, default=20.0, help="after the engage, s")
    p.add_argument("--watch-s", type=float, default=120.0, help="longest wait after the event, s")
    p.add_argument("--home-back-m", type=float, default=0.0,
                   help="put PX4's home this far behind the drone (needs GPS on)")
    p.add_argument("--ready-timeout-s", type=float, default=300.0)
    return p.parse_args(argv)


def fly(args: argparse.Namespace) -> dict:
    result: dict = {"px4_tag": os.environ.get("PX4_TAG", "unknown"), "checks": {},
                    "controller": args.controller, "event": args.event}
    checks = result["checks"]
    v = RadioVehicle(MAVLINK_URL)
    start = time.monotonic()
    v.m.wait_heartbeat(timeout=args.ready_timeout_s)
    v.wait_for(lambda: not math.isnan(v.tel.down), 60, "local position")

    def try_arm() -> bool:
        return v.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) == mavlink.MAV_RESULT_ACCEPTED

    v.set_param("MIS_TAKEOFF_ALT", args.altitude)
    v.wait_for(try_arm, args.ready_timeout_s, "arming")
    ground_down, ground_alt = v.tel.down, v.alt
    nan = float("nan")
    assert v.command(mavlink.MAV_CMD_NAV_TAKEOFF, nan, 0, 0, nan, nan, nan, nan) \
        == mavlink.MAV_RESULT_ACCEPTED, "takeoff rejected"
    v.wait_for(lambda: ground_down - v.tel.down >= args.altitude - 0.3, 60, "takeoff altitude")
    v.pump(args.settle_s)
    if args.home_back_m > 0:
        assert not math.isnan(v.lat), "no global position: --home-back-m needs GPS on"
        home = behind(v.lat, v.lon, v.tel.yaw, args.home_back_m)
        checks["home_set"] = set_home(v, *home, ground_alt) == mavlink.MAV_RESULT_ACCEPTED

    if args.controller == "hold":
        ack = v.set_mode(MAIN_AUTO, SUB_EXTERNAL1)
        checks["engage_accepted"] = ack == mavlink.MAV_RESULT_ACCEPTED
        v.wait_for(lambda: in_structure_hold(v), 5, "Structure Hold in heartbeat")
    else:
        ack = v.set_mode(MAIN_AUTO, SUB_AUTO_LOITER)
        checks["engage_accepted"] = ack == mavlink.MAV_RESULT_ACCEPTED
    v.pump(args.event_at_s)
    before = (v.tel.main_mode, v.tel.sub_mode)
    result["mode_before"] = mode_name(v)
    checks["held_until_event"] = in_structure_hold(v) if args.controller == "hold" else \
        before == (MAIN_AUTO, SUB_AUTO_LOITER)

    result["event_boot_s"] = round(v.boot_at(time.monotonic()), 3)
    t_event = time.monotonic()
    if args.event == "radio":
        v.drop_radio()
    else:
        v.set_param("SIM_BAT_MIN_PCT", BATTERY_CRITICAL_PCT)
    seen: list[dict] = []
    last = result["mode_before"]
    first_change = None
    emptied = False
    while time.monotonic() - t_event < args.watch_s:
        v.pump(0.1)
        now = time.monotonic() - t_event
        name = mode_name(v)
        if name != last:
            seen.append({"after_s": round(now, 1), "mode": name})
            last = name
            first_change = now if first_change is None else first_change
        if args.event == "battery" and first_change is not None and not emptied \
                and now - first_change >= BATTERY_LAST_S:
            v.set_param("SIM_BAT_MIN_PCT", 0.0)
            emptied = True
        if not v.tel.armed:
            break
    result["modes_after"] = seen
    result["first_change_s"] = None if first_change is None else round(first_change, 1)
    result["battery_pct_end"] = v.battery_pct
    result["ended_disarmed"] = not v.tel.armed
    result["watched_s"] = round(time.monotonic() - t_event, 1)
    result["texts"] = v.texts_since(t_event, mavlink.MAV_SEVERITY_WARNING)[:20]
    # PX4 reacting is the premise of the flight. Where the drone ends up is the result, not a
    # check, and the host scores it on the true position.
    checks["px4_took_over"] = first_change is not None or result["ended_disarmed"]
    result["wall_s"] = round(time.monotonic() - start, 1)
    return result


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    rtf = RtfSampler()
    try:
        with rtf:
            summary = fly(args)
    except Exception as exc:  # report every failure in the summary, then fail the run
        summary = {"checks": {}, "error": f"{type(exc).__name__}: {exc}"}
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
