"""Fly a whole inspection job in Gazebo, and score all of it on the true position.

``job_flight.py`` (inside the SITL image) takes off, flies the scenario's ``job`` block (several
passes at different heights with photo stops, docs/whole-job.md) and lands beside the wall, on
Structure Hold or on tuned PX4 in Offboard. This starts it on the wall world with the wind and the
corrupted estimate of the benchmark and scores the flight against the job that was asked for: the
same legs drawn parallel to the real wall from where the drone truly was at the first engage.

- ``legs_done``, ``job_done``: every leg flown to its end by the script and on truth (at least
  ``DONE_SHARE`` of its length), landed, no wall touched;
- ``closest_m``: closest to the wall in the air, first engage to touchdown (``contact`` under
  ``eval.field_faults.CONTACT_M``), and ``land_closest_m`` for the landing alone;
- ``wall_p95_m``: how far the true distance to the wall strays from the one at the first engage,
  over all the legs, and for each pass along the wall (``wall_p95_by_pass_m``), so a drone
  that ends up further off with every new engage shows;
- ``height_p95_m``: the same for the height of the row, over the passes along the wall;
- ``photo_miss_max_m``: the furthest a photo stop was from where it was asked for, and
  ``photo_move_p95_m``: how much the drone moved about while it stood there;
- ``join_move_max_m``: the furthest the drone went in the seconds between two legs. The module is
  let go there and PX4's Position mode has the drone; stock PX4 just waits in Offboard.

    python -m sim2real.px4.run_job --label calm_vio --params eval/baselines/px4_tuned_v2.params \\
        --seeds 1 2 3 4 5 6 7 8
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
from sim2real.estimate_bridge.verify_trace import verify as verify_estimate
from sim2real.gazebo.params_io import write_params
from sim2real.gazebo.run_scenario import (
    DEFAULT_IMAGE,
    git_commit,
    isolation_options,
    make_run_dir,
    params_summary,
)
from sim2real.gazebo.scenario import Job, load_scenario, sample_scenario
from sim2real.gazebo.verify_trace import verify as verify_wind

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS = ("hold", "stock")
DONE_SHARE = 0.9  # of a leg's length, flown on truth
DOWN_M = 0.3  # lower than this above the take-off height counts as on the ground


def leg_vector(direction: str, normal_toward: np.ndarray) -> np.ndarray:
    """Unit vector of a leg in ENU, parallel to the real wall: right is the drone's right as it
    faces the wall."""
    n = np.asarray(normal_toward, dtype=float)
    right = np.cross(n / np.linalg.norm(n), [0.0, 0.0, 1.0])
    up = np.array([0.0, 0.0, 1.0])
    return {"right": right, "left": -right, "up": up, "down": -up}[direction]


def p95(x: np.ndarray) -> float:
    return round(float(np.percentile(x, 95)), 3)


def score(trace: Trace, job: Job, legs: list[dict[str, Any]], t_land: float, t_down: float,
          wall: Surface) -> dict[str, Any]:
    """The numbers of the module docstring. ``legs`` as the flight script wrote them, with their
    times (``engage_s``, ``start_s``, ``stop_s``, ``end_s``; a leg cut short lacks some) in the
    log's seconds, as ``t_land`` (the landing was asked for) and ``t_down`` (touchdown) are."""
    t, pos = trace.t, trace.pos
    n = wall.normal

    def at(when: float) -> np.ndarray:
        return np.array([np.interp(when, t, pos[:, k]) for k in range(3)])

    def window(a: float, b: float) -> np.ndarray:
        inside = pos[(t >= a) & (t <= b)]
        if len(inside) < 2:
            raise ValueError(f"no truth between {a:.1f} and {b:.1f} s")
        return inside

    p0 = at(legs[0]["engage_s"])
    standoff = float(wall.distance(p0[None])[0])
    corner = p0.copy()  # where the job asks the drone to be at the end of each leg
    by_pass, strays, heights, misses, moves, joins, done = [], [], [], [], [], [], 0
    for i, (leg, asked) in enumerate(zip(legs, job.legs, strict=False)):
        u = leg_vector(asked.direction, n)
        began = at(leg["engage_s"])
        flown = window(leg["engage_s"], leg["end_s"])
        stray = np.abs(wall.distance(flown) - standoff)
        strays.append(stray)
        if not asked.up:
            by_pass.append(p95(stray))
            heights.append(np.abs(flown[:, 2] - corner[2]))
        corner = corner + asked.length_m * u
        if leg["done"]:
            photo = window(leg["stop_s"], leg["end_s"])
            spot = photo.mean(axis=0)
            done += float((spot - began) @ u) >= DONE_SHARE * asked.length_m
            if not asked.up:
                misses.append(float(np.linalg.norm(spot - corner)))
                moves.append(np.linalg.norm(photo - spot, axis=1))
        if i + 1 < len(legs):
            gone = window(leg["end_s"], legs[i + 1]["engage_s"])
            joins.append(float(np.linalg.norm(gone - gone[0], axis=1).max()))
    ground = float(pos[0, 2])
    whole = window(legs[0]["engage_s"], t_down)
    landing = window(t_land, t_down)
    airborne = whole[whole[:, 2] - ground > DOWN_M]
    land_air = landing[landing[:, 2] - ground > DOWN_M]
    closest = float(wall.distance(airborne).min())
    return {
        "legs_done": int(done),
        "standoff_at_engage_m": round(standoff, 3),
        "closest_m": round(closest, 3),
        "contact": closest < CONTACT_M,
        "wall_p95_m": p95(np.concatenate(strays)),
        "wall_p95_by_pass_m": by_pass,
        "height_p95_m": p95(np.concatenate(heights)) if heights else None,
        "photo_miss_max_m": round(max(misses), 3) if misses else None,
        "photo_move_p95_m": p95(np.concatenate(moves)) if moves else None,
        "join_move_max_m": round(max(joins), 3) if joins else None,
        "land_closest_m": round(float(wall.distance(land_air).min()), 3) if len(land_air) else None,
        "job_s": round(t_down - legs[0]["engage_s"], 1),
    }


def closest_after(trace: Trace, t_engage: float, wall: Surface) -> dict[str, Any]:
    """How close a flight that ended in a crash came to the wall, from the first engage on; 0 for
    one that tumbled past it."""
    pos = trace.pos[trace.t >= t_engage]
    airborne = pos[pos[:, 2] - float(trace.pos[0, 2]) > DOWN_M]
    closest = max(float(wall.distance(airborne).min()), 0.0)
    return {"closest_m": round(closest, 3), "contact": closest < CONTACT_M}


def score_run(out: Path) -> dict[str, Any]:
    """Score one flown folder from its log."""
    config = yaml.safe_load((out / "config.yaml").read_text())
    flight = json.loads((out / "summary.json").read_text())
    sc = load_scenario(config["scenario"])
    row = {"scenario": sc.name, "controller": config["controller"],
           "profile": config["profile_name"], "seed": config["scenario_seed"], "run": out.name}
    topics, start_us = load_trace_topics(out / "flight.ulg")
    trace = trace_from_topics(topics, start_us, hold_point=np.zeros(3))
    shift = start_us * 1e-6
    if not {"touchdown_boot_s", "land_boot_s"} <= set(flight):  # it never came down in order
        return {**row, "legs_asked": len(sc.job.legs), "job_done": False,
                "error": flight.get("error", "the flight did not land"),
                **closest_after(trace, sc.job.engage_at_s - shift,
                                Surface(sc.wall_point, sc.wall_normal_toward))}
    legs = [{**{k: leg[k] for k in ("direction", "done")},
             **{k.replace("_boot_s", "_s"): leg[k] - shift for k in leg
                if k.endswith("_boot_s") and leg[k] is not None}} for leg in flight["legs"]]
    row.update(score(trace, sc.job, legs, flight["land_boot_s"] - shift,
                     flight["touchdown_boot_s"] - shift,
                     Surface(sc.wall_point, sc.wall_normal_toward)))
    row["legs_asked"] = len(sc.job.legs)
    row["job_done"] = row["legs_done"] == len(sc.job.legs) and not row["contact"] \
        and bool(flight["checks"].get("landed_and_disarmed"))
    lost = next((leg["lost"] for leg in flight["legs"] if "lost" in leg), None)
    row["stopped_by"] = lost
    row["trip"] = next((w for w in flight.get("warnings", []) if "watchdog trip:" in w), None)
    row["land_mode"] = flight["land_mode"]
    row["rtf_min"] = (flight.get("real_time_factor") or {}).get("min")
    return row


def fly(args: argparse.Namespace, controller: str, seed: int) -> Path:
    sc = dataclasses.replace(load_scenario(args.scenario), seed=seed)
    if sc.job is None:
        raise ValueError(f"scenario {sc.name} has no job block")
    # Both controllers key the faults to the first engage: Offboard counts as one.
    prof = load_profile(args.profile).with_seed(seed).with_anchor_altitude(sc.hover.altitude)
    if controller == "hold":
        prof = dataclasses.replace(prof, rangefinder=Rangefinder(sc.wall_point,
                                                                 sc.wall_normal_toward))
    commit = git_commit()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    out = make_run_dir(args.runs_dir, f"{stamp}_job_{controller}_{sc.name}_{prof.name}_{commit}")
    wind = sample_scenario(sc)
    write_params(out / "wind_params.txt", wind)
    (out / "estimate_config.yaml").write_text(yaml.safe_dump(prof.to_dict(), sort_keys=False))
    env = to_environment(px4_params_for(prof, args.params))
    (out / "config.yaml").write_text(yaml.safe_dump({
        "scenario": args.scenario, "scenario_seed": seed, "controller": controller,
        "profile_name": prof.name, "px4_params": str(args.params), "profile": prof.to_dict(),
        "commit": commit, "image": args.image, "world": sc.world,
        "disturbance": params_summary(wind)}, sort_keys=False))
    # Two lanes can fly side by side: the container is named after its flight.
    name = f"px4-sitl-job-{args.lane}"
    cmd = ["docker", "run", "--rm", "--name", name, *isolation_options(name, None),
           "-v", f"{out}:/out", "-v", f"{REPO_ROOT}:/repo:ro",
           "-e", f"PX4_GZ_WORLD={sc.world}", "-e", f"PX4_GZ_MODEL_POSE={sc.spawn.px4_pose()}",
           "-e", "STRUCTURE_HOLD_WIND_PARAMS=/out/wind_params.txt",
           "-e", "STRUCTURE_HOLD_WIND_TRACE=/out/wind_trace.csv",
           "-e", "ESTIMATE_BRIDGE_PROFILE=/out/estimate_config.yaml"]
    for k, val in env.items():
        cmd += ["-e", f"{k}={val}"]
    cmd += [args.image, "with-sitl", "python3", "/repo/sim2real/px4/job_flight.py",
            "--out", "/out/summary.json", "--controller", controller,
            "--altitude", str(sc.hover.altitude), *sc.job.flight_args()]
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
    (out / "job.json").write_text(json.dumps(row, indent=2) + "\n")
    return row


def rescore(folder: Path, runs_dir: Path) -> None:
    """Score a flown batch again from its logs."""
    batch = json.loads((folder / "batch.json").read_text())
    batch["rows"] = [checked_row(runs_dir / r["run"]) for r in batch["rows"]]
    (folder / "batch.json").write_text(json.dumps(batch, indent=2) + "\n")
    (folder / "table.md").write_text(table(batch["rows"]))
    print(table(batch["rows"]))


def table(rows: list[dict[str, Any]]) -> str:
    cols = ["controller", "seed", "legs_done", "job_done", "closest_m", "contact", "wall_p95_m",
            "wall_p95_by_pass_m", "height_p95_m", "photo_miss_max_m", "photo_move_p95_m",
            "join_move_max_m", "land_closest_m", "job_s", "stopped_by"]
    out = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        if "error" in r:
            where = "" if "closest_m" not in r else f"closest {r['closest_m']} m, "
            out.append(f"| {r['run']} (seed {r.get('seed')}): not finished, {where}"
                       f"{r['error']} |")
            continue
        cells = [", ".join(map(str, r[c])) if isinstance(r.get(c), list)
                 else "" if r.get(c) is None else str(r[c]) for c in cols]
        out.append("| " + " | ".join(cells) + " |")
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rescore", nargs="+", type=Path, metavar="BATCH",
                    help="score flown batch folders again from their logs, and stop")
    ap.add_argument("--label")
    ap.add_argument("--scenario", default="wall1m_job_wind_4ms")
    ap.add_argument("--profile", default="vio_at_engage", help="estimate profile, both controllers")
    ap.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=list(CONTROLLERS))
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3, 4, 5, 6, 7, 8])
    ap.add_argument("--params", type=Path, help="PX4 .params file")
    ap.add_argument("--image", default=DEFAULT_IMAGE)
    ap.add_argument("--lane", default="1", help="a name per batch flown at the same time")
    ap.add_argument("--runs-dir", type=Path, default=REPO_ROOT / "runs")
    args = ap.parse_args(argv)
    if args.rescore:
        for folder in args.rescore:
            rescore(folder, args.runs_dir)
        return 0
    if not (args.label and args.params):
        ap.error("a flight needs --label and --params")
    commit = git_commit()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    folder = args.runs_dir / f"{stamp}_jobs_{args.label}_{commit}"
    folder.mkdir(parents=True)
    rows: list[dict[str, Any]] = []
    for controller in args.controllers:
        for seed in args.seeds:
            row = checked_row(fly(args, controller, seed))
            rows.append(row)
            print(f"{controller} seed {seed}: " + (row.get("error") or
                  f"{row['legs_done']} of {row['legs_asked']} legs, closest {row['closest_m']} m, "
                  f"wall p95 {row['wall_p95_m']} m, stopped by {row['stopped_by']}"), flush=True)
            (folder / "batch.json").write_text(json.dumps(
                {"label": args.label, "commit": commit, "params": str(args.params),
                 "scenario": args.scenario, "profile": args.profile, "rows": rows},
                indent=2) + "\n")
    (folder / "table.md").write_text(table(rows))
    print("batch folder:", folder)
    print(table(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
