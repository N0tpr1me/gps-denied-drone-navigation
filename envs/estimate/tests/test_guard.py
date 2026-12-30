"""The guard against a position that leaps or freezes (guard.py)."""

from __future__ import annotations

import numpy as np
import pytest

from envs.estimate import GuardConfig, PositionGuard

DT = 0.012
CFG = GuardConfig(enabled=True)


def fly(seconds: float, pos, vel=lambda t: 1.0, fix=None, stale=lambda t: False,
        acc=lambda t: 0.0, xp=np, n: int = 1, cfg: GuardConfig = CFG):
    """Along x: what EKF2 says (``pos``, ``vel``), the camera (``fix``, a fresh number each time
    unless given) and the accelerometer; returns times, positions, velocities, dead reckoned."""
    like = {} if xp is np else {"dtype": xp.float64}
    g = PositionGuard(cfg, n, DT, xp, **like)
    row = lambda x: xp.zeros((n, 3), **like) + x * xp.asarray([1.0, 0.0, 0.0], **like)  # noqa: E731
    out = []
    for k in range(int(seconds / DT)):
        t = k * DT
        p, v, alone, _ = g.step(row(pos(t)), row(vel(t)), row(fix(t) if fix else k),
                                xp.zeros(n, **like) + stale(t) > 0, row(acc(t) * DT), DT)
        out.append((t, float(p[0, 0]), float(v[0, 0]), bool(alone[0])))
    return np.array(out).T


def test_steady_flight_goes_through_untouched():
    t, p, v, alone = fly(5.0, lambda t: t)
    np.testing.assert_allclose(p, t, atol=1e-9)
    assert np.all(v == 1.0) and not alone.any()


def test_a_leap_is_taken_out_and_stays_out():
    t, p, _, _ = fly(20.0, lambda t: t + (1.3 if t > 4.0 else 0.0) + (0.6 if t > 9.0 else 0.0))
    np.testing.assert_allclose(p, t, atol=0.02)


def test_a_leap_that_creeps_back_is_given_back():
    """The estimate model's own jumps decay (envs/estimate/core.py)."""
    t, p, _, _ = fly(30.0, lambda t: t + (1.0 * np.exp(-(t - 4.0) / 5.0) if t > 4.0 else 0.0))
    np.testing.assert_allclose(p, t, atol=0.03)


def test_after_a_silence_a_step_is_a_correction():
    # 3 s on the accelerometer alone: EKF2 is 0.9 m off, and says so when the camera is back.
    silent = lambda t: 4.0 < t < 7.0  # noqa: E731
    t, p, _, _ = fly(12.0, lambda t: t + (0.1 * (t - 4.0) ** 2 if silent(t) else 0.0),
                     stale=silent)
    np.testing.assert_allclose(p[t > 7.1], t[t > 7.1], atol=0.03)
    # Three metres are more than half a second can explain: another place, not a correction.
    short = lambda t: 4.0 < t < 4.5  # noqa: E731
    t, p, _, _ = fly(12.0, lambda t: t + (3.0 if t > 4.5 else 0.0), stale=short)
    np.testing.assert_allclose(p, t, atol=0.03)


def test_after_a_long_silence_the_camera_is_believed_whatever_it_says():
    """EKF2's tilt was 4 deg off, so 3.5 s without a camera took it 4.8 m away (Gazebo, random seed
    20): the way back is no leap, and taken for one it left the drone 5 m off for good."""
    silent = lambda t: 4.0 < t < 7.5  # noqa: E731
    t, p, _, _ = fly(12.0, lambda t: t - (0.4 * (t - 4.0) ** 2 if silent(t) else 0.0),
                     stale=silent)
    np.testing.assert_allclose(p[t > 7.6], t[t > 7.6], atol=0.03)


def test_a_frozen_picture_is_flown_through_on_the_accelerometer():
    """EKF2 stands still from 4 to 7 s, as the camera does; the drone is speeding up."""
    speed = lambda t: 1.0 + 0.1 * max(t - 4.0, 0.0)  # noqa: E731
    true = lambda t: t + 0.05 * max(t - 4.0, 0.0) ** 2  # noqa: E731
    frozen = lambda t: 4.0 <= t < 7.0  # noqa: E731
    t, p, v, alone = fly(12.0, lambda t: true(4.0) if frozen(t) else true(t),
                         lambda t: 0.0 if frozen(t) else speed(t),
                         fix=lambda t: 4.0 if frozen(t) else t,
                         acc=lambda t: 0.1 if t > 4.0 else 0.0)
    held = (t > 4.0) & (t < 4.0 + CFG.frozen_s + DT)
    assert not alone[t < 4.0].any() and alone[(t > 4.2) & (t < 7.0)].all()
    assert not alone[t > 7.0 + CFG.agree_s + 2 * DT].any()
    np.testing.assert_allclose(p[~held], [true(x) for x in t[~held]], atol=0.03)
    np.testing.assert_allclose(v[~held], [speed(x) for x in t[~held]], atol=0.03)


@pytest.mark.parametrize("off, end", [(1.5, 1.5), (5.0, 0.0)])
def test_an_estimate_that_stays_away_is_believed_only_if_it_can_be_right(off, end):
    """After four seconds alone 1.5 m is the accelerometer's error, and 5 m another place."""
    t, p, _, alone = fly(20.0, lambda t: t if t < 4.5 else t + off,
                         fix=lambda t: 4.0 if 4.0 <= t < 6.0 else t)
    assert alone[(t > 6.0) & (t < 5.9 + CFG.give_up_s)].all()
    assert not alone[t > 6.1 + CFG.give_up_s].any()
    assert p[-1] == pytest.approx(t[-1] + end, abs=0.05)


@pytest.mark.parametrize("still_off", [0.0, 1.2])
def test_a_leap_can_be_undone_while_the_picture_is_frozen(still_off):
    """The camera finds its place again behind a frozen picture (Gazebo, random seed 1: the
    offset of a leap that was no longer there put the drone 0.9 m off). Or it does not."""
    frozen = lambda t: 5.0 <= t < 6.2  # noqa: E731
    t, p, _, alone = fly(15.0, lambda t: 5.0 + 1.2 if frozen(t) else
                         t + (0.0 if t < 4.0 else 1.2 if t < 5.0 else still_off),
                         fix=lambda t: 5.0 if frozen(t) else t)
    np.testing.assert_allclose(p[t > 5.2], t[t > 5.2], atol=0.05)
    assert not alone[t > 6.2 + CFG.agree_s + 2 * DT].any()


def test_torch_and_numpy_agree_and_drones_do_not_mix():
    torch = pytest.importorskip("torch")
    rng = np.random.default_rng(2)
    n, steps = 6, 900
    leap = rng.uniform(-2, 2, (n, 2))
    at, freeze = rng.integers(200, 500, n), rng.integers(500, 700, n)
    many = PositionGuard(CFG, n, DT, torch, dtype=torch.float64)
    single = [PositionGuard(CFG, 1, DT, np) for _ in range(n)]
    vel = rng.uniform(-1, 1, (n, 3))
    held = np.zeros((n, 3))
    for k in range(steps):
        pos = vel * k * DT + rng.normal(0, 0.003, (n, 3))
        pos[:, :2] += leap * (k >= at)[:, None]
        ice = (k >= freeze) & (k < freeze + 100)
        held = np.where(ice[:, None], held, pos)
        stale, dv = rng.random(n) < 0.002, rng.normal(0, 0.001, (n, 3))
        if k == 350:
            many.reset(torch.tensor([2]))
            single[2] = PositionGuard(CFG, 1, DT, np)
        t = lambda a: torch.as_tensor(a)  # noqa: E731
        got = many.step(t(held), t(vel), t(held), t(stale), t(dv), DT)
        for i, g in enumerate(single):
            s = slice(i, i + 1)
            want = g.step(held[s], vel[s], held[s], stale[s], dv[s], DT)
            for a, b in zip(got, want, strict=True):
                np.testing.assert_allclose(a[s].numpy(), b, atol=1e-9)
    assert float(many.size.max()) > 0.5


def test_ekf2_without_a_position_is_flown_through_too():
    g = PositionGuard(CFG, 1, DT, np)
    x = np.array([[1.0, 0.0, 0.0]])
    for k in range(600):
        t = k * DT
        lost = t > 4.0  # what it said last stays there
        p, _, alone, _ = g.step(x * min(t, 4.0), x, x * k, np.array([False]), 0.0 * x, DT,
                                np.array([lost]))
        assert abs(p[0, 0] - t) < 0.02 or t < 4.05
    assert alone[0]
