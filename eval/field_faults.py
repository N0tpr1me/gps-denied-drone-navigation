"""Score Gazebo flights flown on a field-fault profile (``docs/field-faults.md``).

A field fault (``sim2real/estimate_bridge/field_faults.py``) is a blunt, scripted estimate
failure: a VIO reset to its origin, a restart, a long silence, a frozen estimate, a slow
drift; with GPS on, a scripted GPS fault (``gps.py``: RTK float, a jump, a glitch, a loss
and the hand-over back) counts the same way. The benchmark's p95 and its "the hold must
run to the end" crash rule do not fit them: when the estimate snaps by metres, handing
back is the right answer, not a failure. What matters is what the vehicle physically did,
so this reads the TRUE position from each run's bridge trace over the window after the
fault and reports:

- ``clearance_before_m``: closest to the wall in the 5 s before the fault;
- ``min_clearance_m``: closest to the wall in the window (the x500's props touch at
  ``CONTACT_M``, 0.40 m, as ``eval/gazebo_check.py`` scores it), ``contact`` if under it (the
  wall is 20 m long, and past its ends there is none to touch, ``wall_clearance``);
- ``max_horizontal_m`` / ``max_drop_m`` / ``max_climb_m``: the largest move away from where
  the vehicle was when the fault began;
- ``min_height_m``: lowest point above the takeoff height in the window;
- ``airborne_end``: still more than 0.5 m up at the end of the window;
- ``trip``: the module's first watchdog trip (hold runner only, from px4.log); "none" when the
  only one is the test sequence's scripted ``test_fault`` after the hold.

On a surface pass (a scenario with a ``pass`` block; ``docs/combined-faults.md``) moving is the
job, so the largest move says little there. Two more numbers take its place, against the line
the inspector asked for: from where the vehicle truly was at the engage, the pass length along
the wall (or up it):

- ``max_off_path_m``: furthest from that line, its two ends included, so running past the end
  counts;
- ``path_end_m``: how far along it the vehicle was at the end of the window.

Works for both runners' folders (``run_gazebo`` for the module, ``run_estimate`` for stock
PX4), so the two can be read side by side, as every result here must be.

    python -m eval.field_faults runs/<flight 1> runs/<flight 2> ... [--window-s 25]

On the ``field_random_*`` profiles the first fault comes 5 to 45 s in: ``--window-s 60 --until-s
58`` scores from there to just before the end of the 60 s hold (docs/surprises.md).
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from sim2real.estimate_bridge.bridge import read_trace
from sim2real.estimate_bridge.config import EstimateProfile
from sim2real.gazebo.scenario import DEFAULT_WORLD, Scenario, load_scenario

CONTACT_M = 0.40  # x500 centre to wall when the props touch (eval/gazebo_check.py)
WINDOW_S = 25.0
SLAB_M = (0.5, 20.0, 6.0)  # the wall in wall_slab.sdf: thick, long, high; its middle at y = 0
_TRIP = re.compile(r"watchdog trip: (\w+)")


def wall_clearance(scenario: Scenario, pos_enu: np.ndarray) -> np.ndarray:
    """Distance from each position to the wall plane along its normal, m (positive: in front).

    The wall of the ``wall_slab`` world ends (``SLAB_M``): past its ends, over it or behind it this
    is the distance to the wall itself, so a drone that ran away along the plane of a wall it has
    left behind is not scored as touching it. In front of the wall and in it nothing changes."""
    n = np.asarray(scenario.wall_normal_toward, dtype=np.float64)
    ahead = (np.asarray(scenario.wall_point, dtype=np.float64) - pos_enu) @ n
    if scenario.world != DEFAULT_WORLD:
        return ahead
    rel = pos_enu - np.asarray(scenario.wall_point, dtype=np.float64)
    beside = np.abs(rel @ np.array([-n[1], n[0], 0.0])) - SLAB_M[1] / 2.0
    over = pos_enu[:, 2] - SLAB_M[2]
    behind = -ahead - SLAB_M[0]
    off = np.sqrt(np.maximum(np.maximum(ahead, behind), 0.0) ** 2 + np.maximum(beside, 0.0) ** 2
                  + np.maximum(over, 0.0) ** 2)
    in_front = (beside <= 0.0) & (over <= 0.0) & (behind <= 0.0)
    return np.where(in_front, ahead, off)


def path_line(scenario: Scenario, start: np.ndarray) -> tuple[np.ndarray, float]:
    """(unit direction, length) of the scenario's pass from ``start``: to the right of a drone
    that faces the wall for a positive length, or up the wall."""
    sp = scenario.surface_pass
    n = np.asarray(scenario.wall_normal_toward, dtype=np.float64)
    d = np.array([0.0, 0.0, 1.0]) if sp.up else np.array([n[1], -n[0], 0.0])
    return np.sign(sp.length_m) * d / np.linalg.norm(d), abs(float(sp.length_m))


def off_path(scenario: Scenario, start: np.ndarray, pos: np.ndarray
             ) -> tuple[np.ndarray, np.ndarray]:
    """(distance from the pass's line, how far along it) for each position."""
    d, length = path_line(scenario, start)
    along = (pos - start) @ d
    nearest = start + np.outer(np.clip(along, 0.0, length), d)
    return np.linalg.norm(pos - nearest, axis=1), along


def first_trip(px4_log: Path) -> str | None:
    """The module's first watchdog trip reason in the PX4 console log, or "none" when the
    only trip is the test sequence's own scripted one after the hold (``test_fault``):
    refusals and that trip are not the fault's doing."""
    if not px4_log.exists():
        return None
    for line in px4_log.read_text(errors="replace").splitlines():
        m = _TRIP.search(line)
        if m:
            return "none" if m.group(1) == "test_fault" else m.group(1)
    return "none"


def score_run(run: Path, window_s: float = WINDOW_S, until_s: float | None = None
              ) -> dict[str, Any]:
    run = Path(run)
    cfg = yaml.safe_load((run / "config.yaml").read_text())
    profile = EstimateProfile.from_dict(cfg["profile"])
    faults = [*profile.field_faults, *profile.gps_faults]
    if not faults:
        raise ValueError(f"{run}: profile {profile.name} has no field or GPS faults")
    scenario = load_scenario(cfg.get("scenario", cfg.get("name")))
    verify = json.loads((run / "estimate_verify.json").read_text())
    # run_gazebo names its folders *_sitl_hold_*; run_estimate (stock PX4) *_sitl_estimate_*.
    runner = "hold" if "_sitl_hold_" in run.name or (run / "hold_summary.json").exists() \
        else "stock"
    row: dict[str, Any] = {"run": run.name, "runner": runner, "profile": profile.name,
                           "faults": [f.kind for f in faults],
                           "gps_on": profile.gps is not None and profile.gps.fused,
                           "seed": profile.seed, "scenario": scenario.name}
    anchor_t = verify.get("anchor_t")
    if anchor_t is None:
        return {**row, "error": "the fault anchor never fired"}
    tr = read_trace(run / "estimate_trace.csv")
    t = tr["t"]
    truth = np.stack([tr["tx"], tr["ty"], tr["tz"]], 1)
    t_fault = float(anchor_t) + min(f.at_s for f in faults)
    i0 = int(np.searchsorted(t, t_fault))
    if i0 >= t.size:
        return {**row, "error": "the trace ends before the fault"}
    before = (t >= t_fault - 5.0) & (t < t_fault)
    end = t_fault + window_s
    if until_s is not None:  # after the anchor
        end = min(end, float(anchor_t) + until_s)
    win = (t >= t_fault) & (t <= end)
    if not win.any():
        return {**row, "error": f"no trace samples within {window_s:g} s after the fault"}
    ground = float(truth[0, 2])
    clear = wall_clearance(scenario, truth)
    d = truth[win] - truth[i0]
    min_clear = float(clear[win].min())
    end_i = int(np.flatnonzero(win)[-1])
    row.update({
        "t_fault_s": round(t_fault, 2),
        "window_s": round(float(t[end_i] - t_fault), 2),
        "clearance_before_m": round(float(clear[before].min()), 3) if before.any() else None,
        "min_clearance_m": round(min_clear, 3),
        "contact": bool(min_clear < CONTACT_M),
        "max_horizontal_m": round(float(np.hypot(d[:, 0], d[:, 1]).max()), 3),
        "max_drop_m": round(float(max(0.0, -d[:, 2].min())), 3),
        "max_climb_m": round(float(max(0.0, d[:, 2].max())), 3),
        "min_height_m": round(float(truth[win, 2].min() - ground), 3),
        "airborne_end": bool(truth[end_i, 2] - ground > 0.5),
        "trip": first_trip(run / "px4.log") if runner == "hold" else None,
    })
    if scenario.surface_pass is not None:
        start = truth[min(int(np.searchsorted(t, float(anchor_t))), t.size - 1)]
        off, along = off_path(scenario, start, truth[win])
        row["max_off_path_m"] = round(float(off.max()), 3)
        row["path_end_m"] = round(float(along[-1]), 3)
    return row


def table(rows: list[dict[str, Any]]) -> str:
    cols = ["profile", "runner", "seed", "clearance_before_m", "min_clearance_m", "contact",
            "max_horizontal_m", "max_drop_m", "max_climb_m", "min_height_m", "airborne_end",
            "trip"]
    if any("max_off_path_m" in r for r in rows):
        cols[-1:-1] = ["max_off_path_m", "path_end_m"]
    out = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        if "error" in r:
            out.append(f"| {r['profile']} | {r['runner']} | {r['seed']} | error: {r['error']} |")
            continue
        out.append("| " + " | ".join("n/a" if r.get(c) is None else str(r[c]) for c in cols)
                   + " |")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", type=Path, help="run folders flown on a field profile")
    ap.add_argument("--window-s", type=float, default=WINDOW_S)
    ap.add_argument("--until-s", type=float, help="end the window at most this long after the "
                    "anchor (the end of the hold)")
    ap.add_argument("--json", type=Path, help="also write the rows here")
    args = ap.parse_args(argv)
    rows = [score_run(r, args.window_s, args.until_s) for r in args.runs]
    print(table(rows))
    if args.json:
        args.json.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
