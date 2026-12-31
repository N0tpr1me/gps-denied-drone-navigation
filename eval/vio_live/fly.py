"""Fly the mock on a live camera tracker (docs/camera-live.md).

    eval/vio_live/build.sh runs/basalt_live
    python -m training.launch --config eval/configs/vio_live.yaml --device cpu

One hold per scene, seed and controller, in the mock's own simulator, wind and EKF2-like fusion;
only the position fix is different: Basalt's, from pictures drawn at the true pose
(``estimator.py``). ``jobs`` flights run side by side, each with its own tracker in its own
container. Every flight leaves a trace (time, true position, the fix) and a metrics row, on the true
position as ``eval/gate1.py`` scores it; ``fix_*`` rows say how wrong the tracker was in the loop.
"""

from __future__ import annotations

import json
import multiprocessing as mp
import sys
from pathlib import Path
from typing import Any

import numpy as np
import torch

from envs.structure_hold.config import StructureHoldConfig
from envs.structure_hold.env import StructureHoldEnv
from eval.gate1 import REPO_ROOT, check_not_held_out, fly, make_factory
from eval.vio_live.estimator import LiveEstimator
from training.runlib import RunWriter, entry_args, load_yaml


def one(job: dict[str, Any]) -> dict[str, Any]:
    """One flight; returns its row."""
    torch.set_num_threads(1)
    params, cond, seed, spec = job["params"], job["condition"], job["seed"], job["controller"]
    name = f"{cond['name']}_{spec['name']}_s{seed}"
    folder = Path(job["run_dir"]) / "flights" / name
    env = StructureHoldEnv(StructureHoldConfig.from_dict(params["env"]), num_envs=1, seed=seed,
                           device="cpu")
    program = Path(params["program"])
    program = program if program.is_absolute() else REPO_ROOT / program
    live = LiveEstimator(env, params, cond, seed, folder, program,
                         f"vio-live-{Path(job['run_dir']).name}-{name}".replace("_", "-"))
    env.estimator = live
    try:
        env.reset()
        row = fly(env, make_factory(spec, "cpu")(env))[0]
    finally:
        live.cam.close()
    trace = np.array(live.log, dtype=np.float32)
    np.savez_compressed(folder / "trace.npz", trace=trace)
    late = live.delay
    err = trace[late:, 4:7] - trace[: len(trace) - late, 1:4]  # the fix against where it was
    size = np.linalg.norm(err, axis=1)
    row.update(condition=cond["name"], controller=spec["name"], seed=seed,
               fix_error_end_m=float(size[-1]), fix_error_max_m=float(size.max()),
               fix_away_from_wall_max_m=float(max(0.0, (-err[:, 0]).max())))
    (folder / "row.json").write_text(json.dumps(row, indent=2, default=str))
    return row


def table(rows: list[dict[str, Any]]) -> str:
    head = ("| Scene | Controller | Flights | Crashed | Hold error p95, mean (worst) | "
            "Toward the wall, worst | Fix wrong by, mean (worst) |\n|---|---|---|---|---|---|---|")
    out = [head]
    for cond in dict.fromkeys(r["condition"] for r in rows):
        for ctl in dict.fromkeys(r["controller"] for r in rows):
            r = [x for x in rows if x["condition"] == cond and x["controller"] == ctl]
            if not r:
                continue
            p95 = [x["p95_m"] for x in r]
            fix = [x["fix_error_max_m"] for x in r]
            out.append(
                f"| {cond} | {ctl} | {len(r)} | {sum(x['crash'] for x in r)} | "
                f"{np.mean(p95):.2f} m ({max(p95):.2f}) | "
                f"{max(x['worst_toward_surface_m'] for x in r):.2f} m | "
                f"{np.mean(fix):.2f} m ({max(fix):.2f}) |")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    args = entry_args(argv)
    cfg = load_yaml(args.config)
    params = cfg["params"]
    writer = RunWriter(args.run_dir)
    try:
        seeds = [int(s) for s in params["seeds"]]
        check_not_held_out(*seeds)
        jobs = [{"params": params, "condition": c, "seed": s, "controller": k,
                 "run_dir": str(args.run_dir)}
                for s in seeds for c in params["conditions"] for k in params["controllers"]]
        rows: list[dict[str, Any]] = []
        with mp.get_context("spawn").Pool(int(params.get("jobs", 1))) as pool:
            for row in pool.imap_unordered(one, jobs):
                rows.append(row)
                writer.metric(len(rows), **{k: v for k, v in row.items() if k != "env"})
                print(f"live: {row['condition']} {row['controller']} s{row['seed']}: "
                      f"{'CRASH ' + row['reason'] if row['crash'] else 'held'}, p95 "
                      f"{row['p95_m']:.2f} m, {row['length_s']:.0f} s, fix wrong by up to "
                      f"{row['fix_error_max_m']:.2f} m", flush=True)
        text = table(rows)
        (Path(args.run_dir) / "report.md").write_text(text + "\n")
        print(text, flush=True)
        by = {k["name"]: [r for r in rows if r["controller"] == k["name"]]
              for k in params["controllers"]}
        writer.summary("ok", headline={
            "flights": len(rows),
            **{f"{n}_crashed": int(sum(r["crash"] for r in rs)) for n, rs in by.items()},
            **{f"{n}_p95_m": round(float(np.mean([r["p95_m"] for r in rs])), 3)
               for n, rs in by.items()}},
            vs_baseline="the cascaded PD on the same scenes and seeds (mock)")
        return 0
    except Exception as exc:
        writer.summary("failed", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        writer.close()


if __name__ == "__main__":
    sys.exit(main())
