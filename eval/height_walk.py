"""How far EKF2's height and the barometer's move apart in a flight log, as the module's check on
the VIO's height adds it up (``HeightWalk.hpp``, ``SH_WD_BARO_DZ``, docs/falling-water.md).

    python -m eval.height_walk <flight.ulg> [<flight.ulg> ...]

For each log: the largest walk while one of the module's modes flew (the whole time in the air
when none did), and when limits from 0.35 to 0.6 m would have been passed. This is how to check
the limit on a drone maker's own logs before flying with it: a healthy flight should stay under
half of it.
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np

SLOT_S, SLOTS, GAP_S = 1.0, 40, 2.0
DOOR_SLOTS, DOOR_EVERY, DOOR_M = 5, 20, 0.15
LIMITS = (0.35, 0.4, 0.45, 0.5, 0.6)
ENGAGED = re.compile(r"Structure (Hold|Hover|Land): engaged,")


def without_doors(steps: list[float]) -> float:
    """The sum of the last ``SLOTS`` steps of a second less the largest moves of ``DOOR_SLOTS``
    seconds, one for every ``DOOR_EVERY`` seconds of them: those are doors."""
    left = np.r_[np.zeros(SLOTS - len(steps)), steps]
    for _ in range(1 + len(steps) // DOOR_EVERY):
        ends = np.r_[0.0, np.cumsum(left)]
        moves = ends[DOOR_SLOTS:] - ends[:-DOOR_SLOTS]
        at = int(np.argmax(np.abs(moves)))
        if not abs(moves[at]) > DOOR_M:
            break
        left[at:at + DOOR_SLOTS] = 0.0
    return float(left.sum())


def height_walk(t: np.ndarray, baro_up: np.ndarray, ekf_up: np.ndarray
                ) -> tuple[np.ndarray, np.ndarray]:
    """The module's sum at the end of every second: times (s) and the walk over the last
    40 s (m; negative: the drone sank without EKF2 knowing, which is what trips). Numbers match
    HeightWalk.hpp."""
    gap = np.asarray(baro_up, float) - np.asarray(ekf_up, float)
    times: list[float] = []
    walks: list[float] = []
    steps: list[float] = []
    mean: float | None = None
    slot: list[float] = []
    start = last = None
    for ti, g in zip(np.asarray(t, float), gap, strict=True):
        if not np.isfinite(g) or (last is not None and ti < last):
            continue
        if last is None or ti - last > GAP_S:
            start, mean, slot, steps = ti, None, [], []
        last = ti
        if ti - start >= SLOT_S and slot:
            new = float(np.mean(slot))
            if mean is not None:
                steps = (steps + [new - mean])[-SLOTS:]
                times.append(ti)
                walks.append(without_doors(steps))
            mean, slot, start = new, [], ti
        slot.append(g)
    return np.array(times), np.array(walks)


def from_log(path: Path) -> tuple[np.ndarray, np.ndarray, str]:
    """Walk times (s from the start of the window), walks, and what the window is."""
    from pyulog import ULog

    log = ULog(str(path), ["vehicle_air_data", "vehicle_local_position", "vehicle_land_detected"])
    data = {d.name: d.data for d in log.data_list}
    air, pos = data["vehicle_air_data"], data["vehicle_local_position"]
    t, tp = air["timestamp"] / 1e6, pos["timestamp"] / 1e6
    engaged = [m.timestamp / 1e6 for m in log.logged_messages if ENGAGED.search(m.message)]
    land = data.get("vehicle_land_detected")
    flying = np.ones_like(t, bool)
    if land is not None:
        k = np.searchsorted(land["timestamp"] / 1e6, t, side="right") - 1
        flying = (k >= 0) & (np.asarray(land["landed"])[np.maximum(k, 0)] == 0)
    begin = engaged[0] if engaged else t[flying][0] if flying.any() else t[0]
    k = flying & (t >= begin)
    up = np.interp(t[k], tp, -np.asarray(pos["z"], float))
    times, walks = height_walk(t[k], np.asarray(air["baro_alt_meter"], float)[k], up)
    return times - begin, walks, "from the engage" if engaged else "the whole flight"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("logs", nargs="+", type=Path)
    args = ap.parse_args(argv)
    for path in args.logs:
        times, walks, window = from_log(path)
        if not len(walks):
            print(f"{path}: under two seconds of barometer and EKF2 height in the air")
            continue
        worst = int(np.argmin(walks))
        past = ", ".join(f"{m} m " + (f"at {times[np.argmax(-walks > m)]:.0f} s"
                                      if (-walks > m).any() else "never") for m in LIMITS)
        print(f"{path}: walked {walks[worst]:+.2f} m at most "
              f"({window}, {times[worst]:.0f} s); {past}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
