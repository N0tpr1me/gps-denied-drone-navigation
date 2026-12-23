"""Long holds: does the hold stay where it was, or creep, over ten minutes? (docs/long-holds.md)

Every benchmark hold is 60 s. An inspector holds a bay for 5 to 10 minutes, and over that time
the position estimate walks: a camera has nothing that takes a slow walk back. One p95 over the
whole hold hides which part of the error is wobble and which is creep, so ``minute_numbers``
cuts the scored window into minutes and gives, for each one, the p95 against the fixed hold
point and where the drone sat on average (toward the wall, along it, up), with the wobble
around that average. Both Gazebo runners add it to a flight's metrics (``minutes``) when the
window is longer than ``MIN_WINDOW_S``.

    python -m eval.long_hold runs/<tuned batch>/batch.json runs/<module batch>/batch.json
"""

from __future__ import annotations

import argparse
import json
import statistics
from pathlib import Path
from typing import Any

import numpy as np

from eval.metrics import Surface, Trace

REPO_ROOT = Path(__file__).resolve().parents[1]
CHUNK_S = 60.0
MIN_WINDOW_S = 180.0  # shorter holds keep the numbers they always had


def minute_numbers(trace: Trace, window: tuple[float, float], surface: Surface,
                   chunk_s: float = CHUNK_S) -> list[dict[str, float]]:
    """One row per ``chunk_s`` of ``window`` (a last piece under half a chunk is dropped).
    ``toward_m`` is positive toward the surface, ``along_m`` horizontal along it, ``up_m`` up;
    ``wobble_p95_m`` is the p95 distance from the chunk's own mean position."""
    n = np.asarray(surface.normal, dtype=float)
    up = np.array([0.0, 0.0, 1.0])
    along = np.cross(up, n)
    rows = []
    t0 = float(window[0])
    while t0 + 0.5 * chunk_s < window[1]:
        t1 = min(t0 + chunk_s, float(window[1]))
        inside = (trace.t >= t0) & (trace.t < t1)
        if inside.sum() >= 2:
            err = trace.pos[inside] - trace.pos_sp[inside]
            mean = err.mean(axis=0)
            rows.append({
                "t_s": t0 - float(window[0]),
                "p95_m": float(np.percentile(np.linalg.norm(err, axis=1), 95)),
                "toward_m": float(mean @ n), "along_m": float(mean @ along),
                "up_m": float(mean @ up),
                "wobble_p95_m": float(np.percentile(np.linalg.norm(err - mean, axis=1), 95)),
                "min_clearance_m": float(surface.distance(trace.pos[inside]).min()),
            })
        t0 += chunk_s
    return rows


def flight_minutes(run: Path) -> list[dict[str, float]]:
    """The minutes of one flown folder of either runner."""
    for name, key in (("hold_summary.json", "metrics"), ("metrics.json", None)):
        path = run / name
        if path.exists():
            data = json.loads(path.read_text())
            return (data.get(key) or {}).get("minutes", []) if key else data.get("minutes", [])
    return []


def table(batches: list[dict[str, Any]], root: Path = REPO_ROOT) -> str:
    """Mean over seeds, minute by minute, one block per batch and scenario."""
    lines = ["| batch | scenario | minute | flights | p95 m | wobble p95 m | sat off toward wall m "
             "| off along wall m | off in height m | closest to wall m |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for b in batches:
        for name in dict.fromkeys(r["scenario"] for r in b["rows"]):
            flights = [flight_minutes(root / r["run"]) for r in b["rows"]
                       if r["scenario"] == name]
            for k in range(max((len(f) for f in flights), default=0)):
                rows = [f[k] for f in flights if len(f) > k]

                def mean(key: str, size: bool = False, rows: list = rows) -> str:
                    return f"{statistics.fmean(abs(r[key]) if size else r[key] for r in rows):.3f}"

                lines.append(
                    f"| {b['label']} | {name} | {k + 1} | {len(rows)} | {mean('p95_m')} "
                    f"| {mean('wobble_p95_m')} | {mean('toward_m')} | {mean('along_m', True)} "
                    f"| {mean('up_m', True)} | {min(r['min_clearance_m'] for r in rows):.2f} |")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+", type=Path, help="batch.json files of long holds")
    args = ap.parse_args(argv)
    print(table([json.loads(p.read_text()) for p in args.batches]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
