"""Surprises (``surprise.py``): drawn as said, nothing changed with them off, each one acting on
what it should."""

from __future__ import annotations

import math

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from envs.route_follow import RouteFollowConfig, RouteFollowEnv  # noqa: E402
from envs.route_follow.baseline import RoutePd  # noqa: E402
from envs.route_follow.surprise import (  # noqa: E402
    KINDS,
    NAMES,
    SurpriseConfig,
    Surprises,
    as_gusts,
    draw,
    draw_shift,
)

BASE = {"airframe": "gz_x500_sitl", "episode_length_s": 14.0, "contact_radius_m": 0.4,
        "ranges": {"present_prob": 1.0}, "push": {"enabled": True}, "centre": {"enabled": True}}


def one(kind: str, at: float = 1.0, seconds: float = 2.0, size: float = 1.0, beam: int = 1,
        direction=(0.0, 1.0, 0.0), n: int = 2) -> Surprises:
    """Every drone with the same one event."""
    s = Surprises(SurpriseConfig(events=(1, 1)), n, 1, torch.device("cpu"), torch.float32)
    s.kind[:], s.beam[:], s.at[:] = NAMES.index(kind), beam, at
    s.duration[:], s.size[:] = seconds, size
    s.direction[:] = torch.tensor(direction)
    return s


def clock(t: float, n: int = 2) -> torch.Tensor:
    return torch.full((n,), float(t))


def test_draws_stay_inside_their_ranges_and_every_kind_comes():
    cfg = SurpriseConfig(events=(2, 4))
    ev = draw(cfg, 3000, np.full(3000, 25.0), np.random.default_rng(3))
    count = (ev.kind >= 0).sum(1)
    assert set(count) == {2, 3, 4}
    assert set(ev.kind[ev.kind >= 0]) == set(range(len(NAMES)))
    assert ev.at.min() >= cfg.first_s and ev.at.max() <= 25.0 - cfg.last_s
    for k, name in enumerate(NAMES):
        (lo, hi), (short, long) = KINDS[name]
        is_k = ev.kind == k
        assert lo <= ev.size[is_k].min() and ev.size[is_k].max() <= hi
        assert short <= ev.duration[is_k].min() and ev.duration[is_k].max() <= long
    np.testing.assert_allclose(np.linalg.norm(ev.direction, axis=-1), 1.0)
    listed = ev.listed(0)
    assert len(listed) == count[0] and listed == sorted(listed, key=lambda r: r["at_s"])


def test_the_walls_never_close_in_on_the_line():
    room = np.array([0.1, 0.5, 2.0] * 200)
    shift = draw_shift(SurpriseConfig(shift_m=(0.0, 0.5)), room, np.random.default_rng(1))
    far = np.linalg.norm(shift, axis=-1)
    assert np.all(far <= 0.6 * room + 1e-9) and far.max() <= 0.5 and np.all(shift[:, 2] == 0)


def test_bad_settings_are_refused():
    with pytest.raises(ValueError, match="kinds"):
        SurpriseConfig(events=(1, 1), kinds=("meteor",))
    with pytest.raises(ValueError, match="events"):
        SurpriseConfig(events=(3, 1))
    with pytest.raises(ValueError, match="unknown"):
        SurpriseConfig.from_dict({"evnets": 2})
    with pytest.raises(ValueError, match="EKF2"):
        RouteFollowConfig.from_dict({"surprise": {"events": 1}})


def test_a_jump_stays_a_slide_stops_and_a_frozen_picture_holds():
    pos, vel = torch.zeros(2, 3), torch.ones(2, 3)
    calm, age = torch.zeros(2, dtype=torch.bool), torch.zeros(2)

    def seen(s: Surprises, t: float, at: torch.Tensor = pos) -> tuple:
        return s.estimate(at, vel, calm, age, clock(t), 0.01)

    s = one("jump", size=1.5, seconds=math.inf)
    assert seen(s, 0.9)[0].abs().max() == 0
    assert seen(s, 100.0)[0][0].tolist() == [0.0, 1.5, 0.0]
    s = one("slide", size=0.2, seconds=4.0)
    assert seen(s, 3.0)[0][0, 1] == pytest.approx(0.4)
    assert seen(s, 50.0)[0][0, 1] == pytest.approx(0.8)
    s = one("freeze", seconds=2.0)
    first = seen(s, 1.5, pos + 1.0)
    later = seen(s, 2.5, pos + 3.0)
    assert torch.equal(first[0], later[0]) and later[1].abs().max() == 0 and not later[2].any()
    assert torch.equal(seen(s, 3.5, pos + 3.0)[0], pos + 3.0)
    s = one("silence", seconds=2.0)
    assert not seen(s, 0.5)[2].any()
    for _ in range(3):
        out = seen(s, 1.5)
    assert out[2].all() and out[3][0] == pytest.approx(0.03)


def test_heading_barometer_and_thrust():
    s = one("turn", size=20.0, seconds=6.0, direction=(-1.0, 0.0, 0.0))
    assert s.heading(clock(1.5))[0] == pytest.approx(-math.radians(10.0))
    assert s.heading(clock(4.0))[0] == pytest.approx(-math.radians(20.0))
    assert s.heading(clock(7.5))[0] == 0.0
    s = one("door", size=0.7, seconds=5.0)
    assert s.baro(clock(2.0))[0] == pytest.approx(0.7) and s.baro(clock(7.0))[0] == 0
    s = one("weak", size=0.2, seconds=math.inf)
    assert s.power(clock(0.5))[0] == 1.0 and s.power(clock(90.0))[0] == pytest.approx(0.8)


def test_rangefinders():
    r = torch.tensor([[5.0, 1.0, 2.0, 1.5, 1.5]] * 2)
    dead = one("beam_dead", seconds=math.inf).beams(r, clock(2.0))
    assert dead[0, 1] == math.inf and torch.equal(dead[0, [0, 2, 3, 4]], r[0, [0, 2, 3, 4]])
    s = one("beam_block", size=0.5)
    assert s.beams(r, clock(2.0))[0].tolist() == [5.0, 0.5, 2.0, 1.5, 1.5]
    assert torch.equal(s.beams(r, clock(4.0)), r)
    assert one("beam_long", size=1.0).beams(r, clock(2.0))[0, 1] == 2.0
    s = one("beam_stuck", seconds=5.0)
    s.beams(r, clock(1.1))
    assert s.beams(r + 1.0, clock(3.0))[0].tolist() == [6.0, 1.0, 3.0, 2.5, 2.5]
    assert torch.equal(s.beams(r + 1.0, clock(7.0)), r + 1.0)
    s = one("fog", size=0.5, seconds=9.0, n=400)
    many = s.beams(torch.full((400, 5), 2.0), clock(2.0, 400))
    lost = many.isinf().float().mean()
    short = ((many < 2.0).float().mean() / (1 - lost)).item()
    assert 0.4 < lost < 0.6 and 0.14 < short < 0.26


def test_a_beam_that_hangs_is_not_used():
    """The same reading again and again for hung_s; a live one has noise on it."""
    env = RouteFollowEnv(RouteFollowConfig.from_dict(
        {**BASE, "ranges": {"present_prob": 1.0, "hung_s": 0.3}, "surprise": {"events": 1}}), 2)
    env.surprises = one("beam_stuck", at=1.0, seconds=2.0)
    pd = RoutePd(env)
    obs, _ = env.get_observations()
    used = {}
    for _ in range(round(4.0 / env.dt)):
        obs, *_ = env.step(pd(obs))
        used[round(float(env.episode_time[0]), 3)] = env.range_input()[1][0, 1:].tolist()
    used = {t: ok for t, ok in used.items() if t > 0.1}  # from the first reading on
    hung = [t for t, ok in used.items() if not ok[0]]
    assert 1.25 < min(hung) < 1.45 and 2.9 < max(hung) < 3.1
    assert all(all(ok[1:]) for ok in used.values())


def test_a_knock_changes_the_speed_by_its_size():
    cfg = SurpriseConfig(events=(1, 1), kinds=("knock",))
    ev = draw(cfg, 5, np.full(5, 20.0), np.random.default_rng(0))
    k, mass = np.full(5, 0.028), 2.0
    start, seconds, wind = as_gusts(ev, mass, k)
    dv = k[:, None] * np.linalg.norm(wind, axis=-1) ** 2 * seconds / mass
    np.testing.assert_allclose(dv, ev.size)
    np.testing.assert_allclose(start, ev.at)


def flown(cfg: dict, steps: int = 200) -> RouteFollowEnv:
    env = RouteFollowEnv(RouteFollowConfig.from_dict(cfg), 6, seed=5)
    pd = RoutePd(env)
    obs, _ = env.get_observations()
    for _ in range(steps):
        obs, *_ = env.step(pd(obs))
    return env


def test_an_env_with_empty_surprises_flies_the_same_flight():
    """The routes, the wind and every sensor draw stay where they were."""
    plain = flown(BASE)
    empty = flown({**BASE, "surprise": {"events": [0, 1], "shift_m": 0.0, "first_s": 1e3}})
    torch.testing.assert_close(empty.state.pos, plain.state.pos, atol=1e-4, rtol=0)


def test_the_shifted_walls_are_where_the_rangefinders_find_them():
    env = flown({**BASE, "surprise": {"shift_m": 0.4}}, steps=1)
    geo, wp = env.geo, env.geo.waypoints
    shift = geo.piece_start[:, 0] - wp[:, 0]
    assert (shift.norm(dim=-1) > 0.05).all()
    mid = 0.5 * (wp[:, 0] + wp[:, 1])
    assert (geo.clearance(mid + shift) > geo.clearance(mid) - 1e-5).all()
    assert geo.distance_to_route(mid).abs().max() < 1e-5


def test_every_kind_flies():
    cfg = {**BASE, "episode_length_s": 10.0, "surprise": {"events": 4, "first_s": 0.5}}
    env = RouteFollowEnv(RouteFollowConfig.from_dict(cfg), 48, seed=5)
    assert {e["kind"] for events in env.surprises.events for e in events} == set(NAMES)
    pd = RoutePd(env)
    obs, _ = env.get_observations()
    for _ in range(600):
        obs, *_ = env.step(pd(obs))
        assert torch.isfinite(obs).all()
