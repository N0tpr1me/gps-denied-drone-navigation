"""The error Basalt made on each rendered hold flight, as a track Gazebo can fly on.

``render.py`` leaves Basalt's trajectory and the flight's truth per seed and condition. This
turns each pair into the error a drone holding there would have been fed, second by second, and
packs the flights into one small file the estimate bridge replays
(``sim2real/estimate_bridge/field_faults.py``, kind ``replay``; docs/vio-render.md "Flown in
Gazebo"):

    python -m eval.vio_render.tracks runs/<seed 1 run> runs/<seed 2 run> ... \\
        --conditions dust_heavy dust_cloud dark_dust --out-name basalt_dust

A VIO starts in a frame of its own, so its track is first put onto the truth by the heading and
offset that fit the take-off and approach best, as an integrator lines the two up before a
flight; the error is then taken from the start of the hold, where it counts as zero (a lasting
offset only moves the point that is held). World axes are the bridge's: x into the wall, z up.
Times are seconds from the start of the hold, at Basalt's own 20 Hz.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path
from typing import Any

import numpy as np

from eval.vio_fit import Trajectory, align_pos_yaw, associate, load_euroc_csv, load_tum
from sim2real.estimate_bridge.field_faults import TRACK_DIR

# The module refuses to arm on a VIO that moves this fast on the ground (SH_WD_GND_V).
GROUND_RUN_MPS = 0.3


def error_track(est: Trajectory, truth: Trajectory, ground_s: float, hold_start_s: float
                ) -> tuple[np.ndarray, dict[str, Any]]:
    """(N, 7): seconds into the hold, ENU position error (m), ENU velocity error (m/s); and
    what it looks like in numbers."""
    if est.vel is None:
        raise ValueError("the VIO track has no velocity (eval/vio_basalt's patch writes it)")
    est, gt_pos, gt_vel = associate(est, truth)
    t = est.t - truth.t[0]
    before = t <= hold_start_s + 1.0
    if before.sum() < 20:
        raise ValueError("the VIO track does not cover the approach")
    _, yaw, _ = align_pos_yaw(est.pos[before], gt_pos[before])
    c, s = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    pos_err = est.pos @ rot.T - gt_pos
    vel_err = est.vel @ rot.T - gt_vel
    hold = t >= hold_start_s
    first = pos_err[hold][0]
    table = np.column_stack([t[hold] - t[hold][0], pos_err[hold] - first, vel_err[hold]])
    ground = t < ground_s
    speed = np.linalg.norm(est.vel[ground], axis=1) if ground.any() else np.zeros(1)
    in_minute = table[table[:, 0] <= 60.0]
    return table, {
        "seconds": round(float(table[-1, 0]), 1),
        "error_60s_m": round(float(np.linalg.norm(in_minute[-1, 1:4])), 3),
        # Toward the wall is what matters: an estimate that walks away from the wall by this
        # much takes a drone that believes it into the wall by as much.
        "away_from_wall_max_m": round(float(max(-in_minute[:, 1].min(), 0.0)), 3),
        "toward_wall_max_m": round(float(max(in_minute[:, 1].max(), 0.0)), 3),
        "vel_error_rms_mps": round(float(np.sqrt((in_minute[:, 4:7] ** 2).mean())), 3),
        "ran_on_the_ground": bool(speed.max() > GROUND_RUN_MPS),
    }


def collect(runs: list[Path], conditions: list[str], ground_s: float, hold_start_s: float
            ) -> tuple[dict[str, np.ndarray], list[dict[str, Any]]]:
    """Every flight of ``conditions`` in ``runs``, as ``<condition>_s<seed>``."""
    tracks: dict[str, np.ndarray] = {}
    rows: list[dict[str, Any]] = []
    for run in runs:
        for seed_dir in sorted((run / "data").glob("s*")):
            seed = int(re.fullmatch(r"s(\d+)", seed_dir.name).group(1))
            for cond in conditions:
                folder = seed_dir / cond
                if not (folder / "stamped_traj_estimate.txt").is_file():
                    continue
                table, row = error_track(load_tum(folder / "stamped_traj_estimate.txt"),
                                         load_euroc_csv(folder / "truth.csv"),
                                         ground_s, hold_start_s)
                tracks[f"{cond}_s{seed}"] = table.astype(np.float32)
                rows.append({"flight": f"{cond}_s{seed}", **row})
    if not tracks:
        raise FileNotFoundError("no Basalt output for those conditions in those runs")
    return tracks, rows


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", type=Path, help="vio_render run folders")
    ap.add_argument("--conditions", nargs="+", required=True)
    ap.add_argument("--out-name", required=True, help="file name in vio_tracks/, without .npz")
    ap.add_argument("--ground-s", type=float, default=3.0, help="the flights' time on the floor")
    ap.add_argument("--hold-start-s", type=float, default=9.0, help="when their hold begins")
    args = ap.parse_args(argv)
    tracks, rows = collect(args.runs, args.conditions, args.ground_s, args.hold_start_s)
    TRACK_DIR.mkdir(exist_ok=True)
    out = TRACK_DIR / f"{args.out_name}.npz"
    np.savez_compressed(out, **tracks)
    cols = list(rows[0])
    print("| " + " | ".join(cols) + " |\n|" + "---|" * len(cols))
    for r in sorted(rows, key=lambda r: r["flight"]):
        print("| " + " | ".join(str(r[c]) for c in cols) + " |")
    print(f"{out}: {len(tracks)} flights, {out.stat().st_size / 1024:.0f} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
