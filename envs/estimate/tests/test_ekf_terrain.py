"""PX4 v1.17's range fusion with a terrain state (``fusion.range_ctrl``, envs/estimate/ekf.py):
what a floor that climbs, a box under the drone and a door on the barometer do to the height
under each EKF2 set-up (docs/height-from-range.md)."""

from __future__ import annotations

import math

import pytest

torch = pytest.importorskip("torch")

from envs.estimate.ekf import FusionConfig, TorchFusion  # noqa: E402

DT = 0.01


def fly(cfg: dict, floor, speed: float = 0.0, seconds: float = 30.0, doors: bool = False,
        n: int = 16, seed: int = 1) -> torch.Tensor:
    """Fly level at 2 m over ``floor(t, x)`` at ``speed`` along x with an exact vision fix;
    returns the fused height's error, (steps, n)."""
    base = dict(enabled=True, baro_walk_m_per_sqrt_s=0.005)
    if doors:
        base.update(baro_step_rate_hz=0.1, baro_step_m=(0.5, 1.0))
    f = TorchFusion(FusionConfig(**base, **cfg), n, DT, seed=seed)
    p, v = torch.zeros(n, 3), torch.zeros(n, 3)
    p[:, 2], v[:, 0] = 2.0, speed
    f.reset(torch.arange(n), p, v)
    past = [(p.clone(), v.clone())] * (f.delay_steps + 1)
    fresh = torch.ones(n, dtype=torch.bool)
    err = []
    for k in range(int(seconds / DT)):
        p = p + v * DT
        past = past[1:] + [(p.clone(), v.clone())]
        pe, _ = f.step(torch.zeros(n, 3), *past[0], fresh, true_pos=p,
                       range_height=p[:, 2] - floor(k * DT, p[:, 0]))
        err.append(pe[:, 2] - p[:, 2])
    return torch.stack(err)


def level(t, x):
    return torch.zeros_like(x)


def ramp(t, x):  # 10 deg up for 10 m, then level
    return x.clamp(0.0, 10.0) * math.tan(math.radians(10.0))


def box(t, x):  # a 0.5 m box under the drone for 3 s of every 10
    return torch.full_like(x, 0.5 if 4.0 <= t % 10.0 < 7.0 else 0.0)


def p95(e: torch.Tensor) -> float:
    return float(e.abs().flatten().quantile(0.95))


def test_range_ctrl_is_validated():
    assert FusionConfig(range_ctrl=1, height_source="baro").range
    assert FusionConfig(range_ctrl=0, height_source="baro").terrain
    assert not FusionConfig(range_ctrl=0, height_source="baro").range
    assert not FusionConfig(height_source="range").terrain
    for bad in (dict(range_ctrl=3, height_source="baro"), dict(range_ctrl=1),
                dict(range_ctrl=0, height_source="range"),
                dict(range_ctrl=2, height_source="baro", range_k_gate=0.0),
                dict(ev_height=True)):
        with pytest.raises(ValueError):
            FusionConfig(**bad)


def test_range_reference_keeps_doors_out_and_does_not_follow_a_ramp():
    """EKF2_HGT_REF 2 with EKF2_RNG_CTRL 2: most of a door goes into the barometer's bias
    (about a tenth leaks into the height and the floor together before the bias estimator
    catches up), and on a ramp the vision's vertical velocity holds the height while the
    range is rejected and the terrain reset under it; the older model, the range glued to
    the height, follows the floor up by the ramp's 1.8 m."""
    rng = dict(height_source="range", range_ctrl=2)
    baro = p95(fly(dict(height_source="baro", range_ctrl=0), level, doors=True))
    assert baro > 0.4
    assert p95(fly(rng, level, doors=True)) < 0.6 * baro
    assert p95(fly(rng, ramp, speed=1.0)) < 0.3
    assert p95(fly(dict(height_source="range"), ramp, speed=1.0)) > 1.0
    assert p95(fly(rng, box)) < 0.2


def test_px4_default_conditional_range_follows_a_slow_ramp():
    """PX4's default (EKF2_HGT_REF 0, EKF2_RNG_CTRL 1) makes the range the height reference
    below EKF2_RNG_A_VMAX: crawling up a ramp the height follows the floor."""
    slow = p95(fly(dict(height_source="baro", range_ctrl=1), ramp, speed=0.3, seconds=40.0))
    assert slow > 0.8
    # Above EKF2_RNG_A_VMAX the range only feeds the terrain: the barometer holds it.
    assert p95(fly(dict(height_source="baro", range_ctrl=1), ramp, speed=1.5)) < 0.1


def test_barometer_reference_with_range_aid_tracks_the_terrain():
    """EKF2_HGT_REF 0 with EKF2_RNG_CTRL 2: the range goes into the terrain, the height
    stays on the barometer, doors and all."""
    aid = dict(height_source="baro", range_ctrl=2)
    assert p95(fly(aid, ramp, speed=1.0)) < 0.1
    assert p95(fly(aid, box)) < 0.1
    assert p95(fly(aid, level, doors=True)) > 0.4


def test_vision_height_aiding_keeps_doors_out():
    """EKF2_EV_CTRL 7 (the benchmark's): the vision height aids through its own bias
    estimator and holds the height through a door on either reference, as PX4's EKF2 does
    on the same scenario (sim2real/px4/ekf2_height)."""
    for ref in (dict(height_source="baro", range_ctrl=0),
                dict(height_source="range", range_ctrl=2)):
        assert p95(fly(dict(ref, ev_height=True), level, doors=True)) < 0.05
