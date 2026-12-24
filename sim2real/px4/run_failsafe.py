"""Fly PX4's own failsafes next to a structure in Gazebo, and score where the drone went.

``failsafe_flight.py`` (inside the SITL image) cuts the radio or runs the battery down during a
hold; this starts it on the wall worlds with the wind and the corrupted estimate of the
benchmark, once with Structure Hold and once with tuned PX4 in Hold, and scores the TRUE
position from the moment of the event until the drone is down (docs/failsafes-near-a-wall.md):

- ``min_clearance_m``: closest to the wall (``contact`` under ``eval.field_faults.CONTACT_M``),
  and under a deck or slab ``min_clearance_deck_m`` (``deck_contact`` under ``DECK_CONTACT_M``);
- ``max_climb_m``, ``max_horizontal_m``: the largest move from where the drone was;
- ``modes``: every PX4 mode after the event, from the log, seconds after it;
- ``landed``: down at the end of the log, and how long that took.

    python -m sim2real.px4.run_failsafe --label radio --event radio \\
        --params eval/baselines/px4_tuned_v2.params --seeds 1 2 3 4 5 6 7 8

PX4's failsafe settings are its hardware defaults (``DEFAULT_FAILSAFES``), not the ones its
simulator lays over them, except the battery action, whose default is to only warn: it is set to
the usual "return, then land". ``--set NAME=VALUE`` changes one. ``--gps`` flies with the scripted
GPS on (``gps_on_*`` profiles). Return works without GPS too: the VIO companion tells PX4 where
its origin is on the globe (as ours does), and that is all PX4 needs for a home position.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from eval.field_faults import CONTACT_M
from eval.metrics import Surface, Trace
from eval.ulog import load_topics as load_trace_topics
from eval.ulog import trace_from_topics
from sim2real.estimate_bridge.bridge import Rangefinder
from sim2real.estimate_bridge.config import load_profile
from sim2real.estimate_bridge.params import to_environment
from sim2real.estimate_bridge.run_estimate import px4_params_for
from sim2real.estimate_bridge.ulog_checks import STATUS, load_topics, modes
from sim2real.estimate_bridge.verify_trace import verify as verify_estimate
from sim2real.gazebo.params_io import write_params
from sim2real.gazebo.run_scenario import (
    DEFAULT_IMAGE,
    git_commit,
    isolation_options,
    make_run_dir,
    params_summary,
)
from sim2real.gazebo.scenario import load_scenario, sample_scenario
from sim2real.gazebo.verify_trace import verify as verify_wind

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS = ("hold", "stock")
# PX4 v1.17 defaults (src/modules/commander): return on a lost radio after half a second, a lost
# ground station alone does nothing, 5 s of Hold before a failsafe acts. The simulator's start-up
# sets NAV_DLL_ACT 2 and COM_RC_LOSS_T 1, a real drone does not. COM_LOW_BAT_ACT is 0 (warn) by
# default; 3 is return at critical, land at emergency. SIM_BAT_DRAIN 60 is the simulator's own.
DEFAULT_FAILSAFES = {"NAV_RCL_ACT": 2, "NAV_DLL_ACT": 0, "COM_RC_LOSS_T": 0.5,
                     "COM_FAIL_ACT_T": 5.0, "COM_LOW_BAT_ACT": 3, "SIM_BAT_DRAIN": 60.0}
ARMED = 2  # vehicle_status.arming_state
DECK_CONTACT_M = 0.32  # PX4 logs the x500 at its feet; its rotors are 0.30 m above that
# The wall world has a slab overhead that its scenarios leave out of the wind model; a drone
# that climbs home meets it all the same.
SLABS = {"wall_slab": Surface([0.0, 0.0, 5.0], [0.0, 0.0, 1.0])}
BATTERY_LOW = 0.07  # PX4's critical level, BAT_CRIT_THR
DOWN_M = 0.3  # lower than this above the take-off height counts as on the ground


def score(trace: Trace, t_event: float, wall: Surface, deck: Surface | None,
          sequence: list[dict[str, Any]]) -> dict[str, Any]:
    """The numbers of the module docstring, from the true position and PX4's mode changes."""
    after = trace.t >= t_event
    if after.sum() < 2:
        raise ValueError("the log ends before the event")
    t, pos = trace.t[after], trace.pos[after]
    move = pos - pos[0]
    ground = float(trace.pos[0, 2])
    clear = wall.distance(pos)
    down = pos[:, 2] - ground < DOWN_M
    # Contact is judged in the air: on the ground the wall no longer matters.
    air = ~down
    row: dict[str, Any] = {
        "clearance_at_event_m": round(float(clear[0]), 3),
        "min_clearance_m": round(float(clear[air].min()), 3) if air.any() else None,
        "max_climb_m": round(float(max(move[:, 2].max(), 0.0)), 3),
        "max_horizontal_m": round(float(np.hypot(move[:, 0], move[:, 1]).max()), 3),
        "landed": bool(down[-1]),
        # Down for good: a drone thrown off a deck can touch the ground and climb again.
        "down_after_s": (round(float(t[len(t) - np.argmax(air[::-1])] - t[0]), 1)
                         if down[-1] and air.any() else None),
        "landed_clearance_m": round(float(clear[-1]), 3),
        "modes": [{"after_s": round(m["t"] - t_event, 1), "mode": m["mode"]}
                  for m in sequence if m["t"] >= t_event],
    }
    row["contact"] = row["min_clearance_m"] is not None and row["min_clearance_m"] < CONTACT_M
    if deck is not None:
        gap = float(deck.distance(pos).min())
        row["min_clearance_deck_m"] = round(gap, 3)
        row["deck_contact"] = gap < DECK_CONTACT_M
    return row


def lowest_battery(ulog: Path) -> float:
    """The lowest battery level PX4 saw, 0 to 1."""
    from pyulog import ULog  # optional dependency, as in sim2real.estimate_bridge.ulog_checks

    logged = ULog(str(ulog), message_name_filter_list=["battery_status"]).data_list
    return float(min((np.min(d.data["remaining"]) for d in logged), default=1.0))


def score_run(out: Path) -> dict[str, Any]:
    """Score one flown folder from its log."""
    config = yaml.safe_load((out / "config.yaml").read_text())
    flight = json.loads((out / "summary.json").read_text())
    sc = load_scenario(config["scenario"])
    row = {"scenario": sc.name, "controller": config["controller"], "event": config["event"],
           "seed": config["scenario_seed"], "gps_on": config["gps"],
           "home_back_m": config["home_back_m"], "run": out.name}
    if "event_boot_s" not in flight:
        return {**row, "error": flight.get("error", "no event in the flight")}
    if config["event"] == "battery" and lowest_battery(out / "flight.ulg") > BATTERY_LOW:
        # PX4's battery simulator now and then stops publishing before take-off; nothing ran
        # down, so there was no event to score. Fly the seed again.
        return {**row, "error": "void: the simulated battery never ran down"}
    topics, start_us = load_trace_topics(out / "flight.ulg")
    trace = trace_from_topics(topics, start_us, hold_point=np.zeros(3))
    status, start_us2 = load_topics(out / "flight.ulg")
    # Once disarmed PX4 goes back to the mode the pilot last asked for; that is not a flight.
    armed = np.asarray(status[STATUS]["arming_state"]) == ARMED
    disarmed = (int(status[STATUS]["timestamp"][armed][-1]) - start_us2) * 1e-6
    deck = (Surface(sc.surface2_point, sc.surface2_normal_toward)
            if sc.surface2_normal_toward is not None else SLABS.get(sc.world))
    row.update(score(trace, flight["event_boot_s"] - start_us * 1e-6,
                     Surface(sc.wall_point, sc.wall_normal_toward), deck,
                     [m for m in modes(status, start_us2)["sequence"] if m["t"] <= disarmed]))
    row["mode_before"] = flight["mode_before"]
    row["checks_ok"] = bool(flight.get("passed"))
    row["rtf_min"] = (flight.get("real_time_factor") or {}).get("min")
    return row


def fly(args: argparse.Namespace, controller: str, seed: int, failsafes: dict[str, Any]) -> Path:
    sc = dataclasses.replace(load_scenario(args.scenario), seed=seed)
    anchor = "engage" if controller == "hold" else "hover"
    prof = load_profile(f"{'gps_on' if args.gps else 'vio'}_at_{anchor}").with_seed(seed)
    prof = prof.with_anchor_altitude(sc.hover.altitude)
    if controller == "hold":
        prof = dataclasses.replace(prof, rangefinder=Rangefinder(sc.wall_point,
                                                                 sc.wall_normal_toward))
    commit = git_commit()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    out = make_run_dir(args.runs_dir, f"{stamp}_failsafe_{args.event}_{controller}_{sc.name}"
                                      f"_{prof.name}_{commit}")
    wind = sample_scenario(sc)
    write_params(out / "wind_params.txt", wind)
    (out / "estimate_config.yaml").write_text(yaml.safe_dump(prof.to_dict(), sort_keys=False))
    params = px4_params_for(prof, args.params)
    env = {**to_environment(params), **{f"PX4_PARAM_{k}": str(v) for k, v in failsafes.items()}}
    (out / "config.yaml").write_text(yaml.safe_dump({
        "scenario": args.scenario, "scenario_seed": seed, "controller": controller,
        "event": args.event, "gps": args.gps, "home_back_m": args.home_back_m,
        "failsafes": failsafes, "px4_params": str(args.params), "profile": prof.to_dict(),
        "commit": commit, "image": args.image, "world": sc.world,
        "disturbance": params_summary(wind)}, sort_keys=False))
    name = "px4-sitl-failsafe"
    cmd = ["docker", "run", "--rm", "--name", name, *isolation_options(name, None),
           "-v", f"{out}:/out", "-v", f"{REPO_ROOT}:/repo:ro",
           "-e", f"PX4_GZ_WORLD={sc.world}", "-e", f"PX4_GZ_MODEL_POSE={sc.spawn.px4_pose()}",
           "-e", "STRUCTURE_HOLD_WIND_PARAMS=/out/wind_params.txt",
           "-e", "STRUCTURE_HOLD_WIND_TRACE=/out/wind_trace.csv",
           "-e", "ESTIMATE_BRIDGE_PROFILE=/out/estimate_config.yaml"]
    for k, val in env.items():
        cmd += ["-e", f"{k}={val}"]
    cmd += [args.image, "with-sitl", "python3", "/repo/sim2real/px4/failsafe_flight.py",
            "--out", "/out/summary.json", "--controller", controller, "--event", args.event,
            "--altitude", str(sc.hover.altitude), "--home-back-m", str(args.home_back_m)]
    done = subprocess.run(cmd, capture_output=True, text=True)
    (out / "runner.log").write_text(done.stdout + done.stderr)
    return out


def checked_row(out: Path) -> dict[str, Any]:
    """The score of one flight, with the wind and estimate traces verified as in every batch."""
    try:
        row = score_run(out)
    except Exception as exc:  # the flight already happened; say why it was not scored
        return {"run": out.name, "error": f"{type(exc).__name__}: {exc}"}
    prof = load_profile(out / "estimate_config.yaml")
    row["traces_ok"] = bool(verify_estimate(prof, out / "estimate_trace.csv")["ok"]
                            and verify_wind(out / "wind_params.txt", out / "wind_trace.csv")["ok"])
    (out / "failsafe.json").write_text(json.dumps(row, indent=2) + "\n")
    return row


def rescore(folder: Path, runs_dir: Path) -> None:
    """Score a flown batch again from its logs."""
    batch = json.loads((folder / "batch.json").read_text())
    batch["rows"] = [checked_row(runs_dir / r["run"]) for r in batch["rows"]]
    (folder / "batch.json").write_text(json.dumps(batch, indent=2) + "\n")
    (folder / "table.md").write_text(table(batch["rows"]))
    print(table(batch["rows"]))


def table(rows: list[dict[str, Any]]) -> str:
    cols = ["scenario", "controller", "event", "seed", "clearance_at_event_m", "min_clearance_m",
            "contact", "min_clearance_deck_m", "max_climb_m", "max_horizontal_m",
            "down_after_s", "landed_clearance_m"]
    out = ["| " + " | ".join([*cols, "modes after the event"]) + " |",
           "|" + "---|" * (len(cols) + 1)]
    for r in rows:
        if "error" in r:
            out.append(f"| {r['run']}: not scored, {r['error']} |")
            continue
        seq = ", ".join(f"{m['mode']} {m['after_s']:g} s" for m in r["modes"])
        out.append("| " + " | ".join("" if r.get(c) is None else str(r[c]) for c in cols)
                   + f" | {seq} |")
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rescore", nargs="+", type=Path, metavar="BATCH",
                    help="score flown batch folders again from their logs, and stop")
    ap.add_argument("--label")
    ap.add_argument("--event", choices=("radio", "battery"))
    ap.add_argument("--scenario", default="wall1m_wind_4ms")
    ap.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=list(CONTROLLERS))
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3, 4, 5, 6, 7, 8])
    ap.add_argument("--params", type=Path, help="PX4 .params file")
    ap.add_argument("--gps", action="store_true", help="GPS on (gps_on_* profiles)")
    ap.add_argument("--home-back-m", type=float, default=0.0,
                    help="put PX4's home this far behind the drone")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="change one failsafe parameter")
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--runs-dir", type=Path, default=REPO_ROOT / "runs")
    args = ap.parse_args(argv)
    if args.rescore:
        for folder in args.rescore:
            rescore(folder, args.runs_dir)
        return 0
    if not (args.label and args.event and args.params):
        ap.error("a flight needs --label, --event and --params")
    failsafes = dict(DEFAULT_FAILSAFES)
    for item in args.set:
        name, _, value = item.partition("=")
        failsafes[name] = float(value) if "." in value else int(value)
    commit = git_commit()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    folder = args.runs_dir / f"{stamp}_failsafes_{args.label}_{commit}"
    folder.mkdir(parents=True)
    rows: list[dict[str, Any]] = []
    for controller in args.controllers:
        for seed in args.seeds:
            row = checked_row(fly(args, controller, seed, failsafes))
            rows.append(row)
            print(f"{controller} seed {seed}: " + (row.get("error") or
                  f"closest {row['min_clearance_m']} m, contact {row['contact']}, climbed "
                  f"{row['max_climb_m']} m, down after {row['down_after_s']} s"), flush=True)
            (folder / "batch.json").write_text(json.dumps(
                {"label": args.label, "commit": commit, "params": str(args.params),
                 "failsafes": failsafes, "rows": rows}, indent=2) + "\n")
    (folder / "table.md").write_text(table(rows))
    print("batch folder:", folder)
    print(table(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
