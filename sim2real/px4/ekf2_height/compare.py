"""PX4 v1.17's own EKF2 against the mock's fusion on the same height scenarios
(docs/height-from-range.md "Checked against PX4's EKF2").

``test_EKF_structure_hold_height.cpp`` flies five scenarios (a door on the barometer, a box
under the drone, a 10 deg ramp at 0.9 and 0.3 m/s, the faster one with a door; 0.9 as it is
under the 1 m/s limit of conditional range aiding, exactly at which the two filters split on
rounding) under each EKF2 height set-up through PX4's EKF2 test harness and writes a CSV;
this flies the same scenarios through ``envs/estimate/ekf.py`` (``range_ctrl``,
``ev_height``) and prints both side by side: the worst height error,
its p95 and where it ends, per set-up and scenario. ``--noise`` must match the EKF2 side's
``SH_HEIGHT_NOISE`` (white noise on the barometer, a tenth of it on the range). Compare with
noise on: exact sensors keep the barometer bias estimator's innovation on one sign, which
EKF2 reads as an offset and answers by absorbing a door at once; in flight it does not.

    SH_HEIGHT_NOISE=0.05 sim2real/px4/ekf2_height/run.sh <PX4_DIR>   # the EKF2 side
    python -m sim2real.px4.ekf2_height.compare runs/ekf2_height/sh_height.csv --noise 0.05
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import torch

from envs.estimate.ekf import FusionConfig, TorchFusion

# Height reference, EKF2_RNG_CTRL and whether the vision height aids (EKF2_EV_CTRL 7, the
# "_evh" set-ups, against 5), as kSetups in the C++ file.
SETUPS = {"B0": ("baro", 0, False), "P1": ("baro", 1, False), "A2": ("baro", 2, False),
          "C1": ("range", 1, False), "R2": ("range", 2, False), "B0_evh": ("baro", 0, True),
          "C1_evh": ("range", 1, True), "R2_evh": ("range", 2, True)}
SCENARIOS = {  # speed m/s, ramp deg, box m, door m: as kScenarios in the C++ file
    "door": (0.0, 0.0, 0.0, 1.0),
    "box": (0.0, 0.0, 0.5, 0.0),
    "ramp_09ms": (0.9, 10.0, 0.0, 0.0),
    "ramp_03ms": (0.3, 10.0, 0.0, 0.0),
    "ramp_09ms_door": (0.9, 10.0, 0.0, 1.0),
}
HEIGHT, SETTLE, DURATION, ACCEL, DT = 2.0, 5.0, 40.0, 0.5, 0.004


def floor_up(sc: tuple, x: float, t: float) -> float:
    speed, ramp, box, door = sc
    up = min(max(x - 2.0, 0.0), 10.0) * math.tan(math.radians(ramp)) if ramp > 0 else 0.0
    return up + (box if box > 0 and 15.0 <= t < 18.0 else 0.0)


def door_m(sc: tuple, t: float) -> float:
    return sc[3] * min(max(t - 15.0, 0.0), 1.0)


def fly_mock(setup: str, scenario: str, noise: float = 0.0) -> list[tuple[float, float]]:
    """(time, fused height change) every 0.1 s, as the C++ file samples EKF2."""
    src, ctrl, ev_height = SETUPS[setup]
    sc = SCENARIOS[scenario]
    cfg = FusionConfig(enabled=True, height_source=src, range_ctrl=ctrl, ev_height=ev_height,
                       ev_delay_s=0.0,
                       imu_noise_mps2=0.0, baro_noise_m=noise, baro_walk_m_per_sqrt_s=0.0,
                       range_noise_m=0.1 * noise, range_max_m=20.0)
    f = TorchFusion(cfg, 1, DT, seed=0, dtype=torch.float64)
    p = torch.tensor([[0.0, 0.0, HEIGHT]], dtype=torch.float64)
    v = torch.zeros(1, 3, dtype=torch.float64)
    f.reset(torch.arange(1), p, v)
    fresh = torch.ones(1, dtype=torch.bool)

    def step(t: float, x: float, vx: float, a: float) -> float:
        pos = torch.tensor([[x, 0.0, HEIGHT]], dtype=torch.float64)
        vel = torch.tensor([[vx, 0.0, 0.0]], dtype=torch.float64)
        acc = torch.tensor([[a, 0.0, 0.0]], dtype=torch.float64)
        baro = torch.tensor([door_m(sc, t)], dtype=torch.float64)
        rng = torch.tensor([HEIGHT - floor_up(sc, x, t)], dtype=torch.float64)
        pe, _ = f.step(acc, pos, vel, fresh, true_pos=pos, baro_offset=baro, range_height=rng)
        return float(pe[0, 2])

    est0 = 0.0
    for _ in range(int(SETTLE / DT)):
        est0 = step(-1.0, 0.0, 0.0, 0.0)
    x = vx = 0.0
    out = []
    every = round(0.1 / DT)
    for k in range(int(DURATION / DT) + 1):
        t = k * DT
        a = ACCEL if vx < sc[0] else 0.0
        vx = min(vx + a * DT, sc[0])
        x += vx * DT
        z = step(t, x, vx, a)
        if k % every == 0:
            out.append((t, z - est0))
    return out


def stats(err: list[float]) -> tuple[float, float, float]:
    a = sorted(abs(e) for e in err)
    return a[-1], a[min(len(a) - 1, int(0.95 * len(a)))], err[-1]


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("csv", type=Path, help="the EKF2 side's sh_height.csv")
    p.add_argument("--out", type=Path, default=None, help="also write the table here")
    p.add_argument("--noise", type=float, default=0.0,
                   help="barometer noise sd in m, as SH_HEIGHT_NOISE on the EKF2 side")
    args = p.parse_args(argv)
    ekf: dict[tuple[str, str], list[float]] = defaultdict(list)
    with open(args.csv) as fh:
        for row in csv.DictReader(fh):
            ekf[row["setup"], row["scenario"]].append(
                float(row["est_up"]) - float(row["true_up"]))
    lines = ["| Set-up | Scenario | EKF2 worst / p95 / end (m) | mock worst / p95 / end (m) |",
             "| --- | --- | --- | --- |"]
    for (setup, scenario), err in ekf.items():
        e = "{:.2f} / {:.2f} / {:+.2f}".format(*stats(err))
        mock = [z for _, z in fly_mock(setup, scenario, args.noise)]
        m = "{:.2f} / {:.2f} / {:+.2f}".format(*stats(mock))
        lines.append(f"| {setup} | {scenario} | {e} | {m} |")
        print(lines[-1], flush=True)
    if args.out:
        args.out.write_text("\n".join(lines) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
