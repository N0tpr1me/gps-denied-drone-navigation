"""Start a live camera tracker on a drone that stands still, again and again (docs/wrong-start.md).

    eval/vio_live/build.sh runs/basalt_live
    python -m training.launch --config eval/configs/ground_start.yaml --device cpu

How often does it start wrong, would the module's check before take-off (``StillFix`` in
``Watchdog.hpp``) stop that start, and does a restart put it right? No simulator: a level drone at
rest 1 m from the wall, its IMU and pictures through the same ``Tracker`` a Gazebo flight has.
Each job is one scene and seed (its own water or dust, and its own IMU errors): a start, ``watch_s``
later a stop, and a second start ``silent_s`` after the last fix.
"""

from __future__ import annotations

import multiprocessing as mp
import os
import sys
from pathlib import Path
from typing import Any

import numpy as np

from eval.gate1 import REPO_ROOT, check_not_held_out
from eval.vio_live.server import IMU_HZ, Tracker
from sim2real.estimate_bridge.camera import CameraLink
from training.runlib import RunWriter, entry_args, load_yaml

SLOT_S, MIN_FIXES, WALK_SLOTS, SILENT_S = 1.0, 5, 10, 5.0  # StillFix's
G = 9.81


def slot_means(t: np.ndarray, vel: np.ndarray) -> np.ndarray:
    """StillFix's 1 s means of the velocity at rest, slot by slot; the last, unfinished one is
    left out."""
    slot = np.floor((t - t[0]) / SLOT_S).astype(int)
    return np.array([vel[slot == k].mean(axis=0) for k in range(slot[-1])
                     if np.sum(slot == k) >= MIN_FIXES])


def walked(means: np.ndarray) -> np.ndarray:
    """How far the tracker says it went over the last ten slots, metres, slot by slot."""
    way = np.vstack([np.zeros(3), np.cumsum(means * SLOT_S, axis=0)])
    k = np.arange(1, len(way))
    return np.linalg.norm(way[k] - way[np.maximum(k - WALK_SLOTS, 0)], axis=1)


def blocks(means: np.ndarray, limit: float) -> bool:
    """Whether the check blocks such a start: one second's or ten seconds' way over the limit."""
    return bool(max(np.linalg.norm(means, axis=1).max(), walked(means).max()) > limit)


def blocked_until_2027(means: np.ndarray, limit: float) -> bool:
    """The rule before: two slots in a row over the limit."""
    over = np.linalg.norm(means, axis=1) > limit
    return bool((over[1:] & over[:-1]).any())


def starts(t: np.ndarray) -> list[slice]:
    """The fixes cut where the tracker was silent long enough to count as a new start."""
    cut = [0, *(np.flatnonzero(np.diff(t) > SILENT_S) + 1), len(t)]
    return [slice(a, b) for a, b in zip(cut[:-1], cut[1:], strict=True)]


def one(job: dict[str, Any]) -> list[dict[str, Any]]:
    params, cond, seed = job["params"], job["condition"], job["seed"]
    name = f"{cond['name']}_s{seed}"
    folder = Path(job["run_dir"]) / "starts" / name
    folder.mkdir(parents=True)
    program = Path(params["program"])
    program = program if program.is_absolute() else REPO_ROOT / program
    watch = float(params["watch_s"])
    link = CameraLink(condition=cond, restart_at_s=watch, wall_point=(0.0, 0.0, 0.0),
                      wall_normal_toward=(1.0, 0.0, 0.0))
    tr = Tracker(link, params, seed, None, folder, program,
                 f"vio-live-{Path(job['run_dir']).name}-{name}".replace("_", "-"))
    at, level = np.array([-float(params["distance_m"]), 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0])
    t0 = 5.0 + float(np.random.default_rng([seed, 0x57]).uniform(0.0, 0.05))
    fixes: list[tuple[float, ...]] = []
    try:
        for k in range(int((2 * watch + 6.0) * IMU_HZ)):
            t = t0 + k / IMU_HZ
            fixes += tr.imu(t, np.zeros(3), np.array([0.0, 0.0, G]))
            if k % 5 == 0:
                fixes += tr.pose(t, at, level)
    finally:
        tr.cam.close()
    f = np.array(fixes)
    np.savetxt(folder / "fixes.csv", f, delimiter=",", fmt="%.6f", comments="",
               header="t,ex,ey,ez,evx,evy,evz")
    return score(cond["name"], seed, f, at, float(params["limit_mps"]))


def score(name: str, seed: int, f: np.ndarray, at: np.ndarray, limit: float
          ) -> list[dict[str, Any]]:
    """One row per start in the fixes ``f`` (t, position, velocity) of a drone that stood ``at``."""
    rows = []
    for k, s in enumerate(starts(f[:, 0])):
        means = slot_means(f[s, 0], f[s, 4:])
        wrong = np.linalg.norm(f[s, 1:4] - at, axis=1)
        rows.append({"condition": name, "seed": seed, "start": k + 1, "slots": len(means),
                     "slot_max_mps": float(np.linalg.norm(means, axis=1).max()),
                     "walked_max_m": float(walked(means).max()),
                     "wrong_max_m": float(wrong.max()),
                     "blocked": blocks(means, limit),
                     "blocked_until_2027": blocked_until_2027(means, limit)})
    return rows


def table(rows: list[dict[str, Any]], wrong_m: float) -> str:
    out = [f"| Scene | Start | Starts | Wrong by over {wrong_m:g} m | of these blocked | "
           "by the rule before | right, but blocked | largest error let through |",
           "|---|---|---|---|---|---|---|---|"]
    for cond in dict.fromkeys(r["condition"] for r in rows):
        for k in (1, 2):
            r = [x for x in rows if x["condition"] == cond and x["start"] == k]
            if not r:
                continue
            bad = [x for x in r if x["wrong_max_m"] > wrong_m]
            free = [x["wrong_max_m"] for x in r if not x["blocked"]]
            out.append(f"| {cond} | {'first' if k == 1 else 'after a restart'} | {len(r)} | "
                       f"{len(bad)} | {sum(x['blocked'] for x in bad)} | "
                       f"{sum(x['blocked_until_2027'] for x in bad)} | "
                       f"{sum(x['blocked'] for x in r) - sum(x['blocked'] for x in bad)} | "
                       f"{max(free, default=float('nan')):.2f} m |")
    return "\n".join(out)


def _seeds(cond: dict[str, Any]) -> range:
    first = int(cond.pop("first_seed", 1))
    return range(first, first + int(cond.pop("starts")))


def main(argv: list[str] | None = None) -> int:
    args = entry_args(argv)
    params = load_yaml(args.config)["params"]
    writer = RunWriter(args.run_dir)
    try:
        jobs = [{"params": params, "condition": c, "seed": int(s), "run_dir": str(args.run_dir)}
                for c in params["conditions"] for s in _seeds(c)]
        check_not_held_out(*(j["seed"] for j in jobs))
        rows: list[dict[str, Any]] = []
        os.environ["OMP_NUM_THREADS"] = "1"  # NumPy's, in the jobs: one core each
        with mp.get_context("spawn").Pool(int(params.get("jobs", 1))) as pool:
            for got in pool.imap_unordered(one, jobs):
                for r in got:
                    rows.append(r)
                    writer.metric(len(rows), **r)
                    print(f"{r['condition']} s{r['seed']} start {r['start']}: fastest slot "
                          f"{r['slot_max_mps']:.2f} m/s, {r['walked_max_m']:.2f} m in ten, wrong "
                          f"by {r['wrong_max_m']:.2f} m{', BLOCKED' if r['blocked'] else ''}",
                          flush=True)
        text = table(rows, float(params["wrong_m"]))
        (Path(args.run_dir) / "report.md").write_text(text + "\n")
        print(text, flush=True)
        bad = [r for r in rows if r["wrong_max_m"] > float(params["wrong_m"])]
        writer.summary("ok", headline={
            "starts": len(rows), "wrong": len(bad),
            "wrong_blocked": int(sum(r["blocked"] for r in bad)),
            "wrong_blocked_until_2027": int(sum(r["blocked_until_2027"] for r in bad)),
            "right_but_blocked": int(sum(r["blocked"] for r in rows)
                                     - sum(r["blocked"] for r in bad))},
            vs_baseline="the same check's rule before, two seconds in a row over the limit")
        return 0
    except Exception as exc:
        writer.summary("failed", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        writer.close()


if __name__ == "__main__":
    sys.exit(main())
