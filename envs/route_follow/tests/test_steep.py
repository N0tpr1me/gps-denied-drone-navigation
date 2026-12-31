"""Shafts and steep pipes: flown as a hover that climbs or sinks (docs/route-places.md)."""

from __future__ import annotations

import math

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from envs.route_follow import OBS, RouteFollowConfig, RouteFollowEnv  # noqa: E402
from envs.route_follow.baseline import RoutePd  # noqa: E402
from envs.route_follow.config import RouteGen  # noqa: E402
from envs.route_follow.routes import headings, sample_routes, steep, turn_dwell  # noqa: E402

SHAFT = np.array([[[0, 0, 2.0], [6, 0, 2.0], [6, 0, 12.0], [6, 5, 12.0], [6, 5, 4.0]]])


def test_a_shaft_keeps_the_heading_and_stops_at_its_ends() -> None:
    assert steep(SHAFT)[0].tolist() == [False, True, False, True]
    np.testing.assert_allclose(headings(SHAFT)[0], [[1, 0, 0], [1, 0, 0], [0, 1, 0], [0, 1, 0]],
                               atol=1e-12)
    # A second at the foot, the quarter turn at the head, a second above the next shaft.
    np.testing.assert_allclose(turn_dwell(SHAFT)[0], [0, 1, 2, 1, 0])
    plumb = np.array([[[0, 0, 1.0], [0, 0, 9.0], [0, 0, 1.0]]])
    np.testing.assert_allclose(headings(plumb)[0], [[1, 0, 0], [1, 0, 0]])
    np.testing.assert_allclose(turn_dwell(plumb)[0], [0, 1, 0])


def test_drawing_shafts_leaves_the_other_draws_alone() -> None:
    plain, more = (sample_routes(RouteGen(steep_prob=p, branches=2), 200, 30.0,
                                 np.random.default_rng(4)) for p in (0.0, 1.0))
    assert not steep(plain.waypoints).any()
    assert (steep(more.waypoints).sum(-1) == 1).all()
    z = np.diff(more.waypoints, axis=1)[..., 2] / more.seg_len
    plumb = np.isclose(np.abs(z), 1.0).any(-1).mean()
    assert 0.35 < plumb < 0.65 and (z > 0.5).any() and (z < -0.5).any()


def test_beside_a_shaft_stand_its_walls() -> None:
    env = shaft_env()
    at = lambda *p: env.geo.clearance(torch.tensor([p], dtype=env.dtype))  # noqa: E731
    assert float(at(6.0, 0.0, 7.0)) == pytest.approx(1.2, abs=1e-5)
    assert float(at(6.0, 0.5, 7.0)) == pytest.approx(0.7, abs=1e-5)  # half_width to the side
    assert float(at(6.9, 0.0, 7.0)) == pytest.approx(0.6, abs=1e-5)  # half_height ahead
    assert float(at(6.0, 0.0, 14.0)) < 0


def shaft_env(**over) -> RouteFollowEnv:
    """One drone on SHAFT, in a corridor 2.4 m wide and 3 m high, no wind."""
    cfg = RouteFollowConfig.from_dict({
        "airframe": "gz_x500_sitl", "episode_length_s": 60.0, "contact_radius_m": 0.4,
        "ranges": {"present_prob": 1.0}, "route": {"tunnel_prob": 0.0},
        "disturbance": {"mean_speed": 0.0, "gust_speed": 0.0, "turb_sigma": 0.0}, **over})
    env = RouteFollowEnv(cfg, 1, seed=1)
    from envs.route_follow.routes import _finish

    one = np.array([1.0])
    env.geo.set(torch.arange(1), _finish(SHAFT.astype(float), np.array([False]), 1.2 * one,
                                         1.5 * one, one, one, 0.5 * one, 0.2))
    env.place_on_target()
    return env


def test_up_a_shaft_the_policy_sees_a_hover() -> None:
    env = shaft_env()
    env.episode_time[:] = 13.0  # past the first leg and its rest, on the way up
    env.episode_step[:] = int(13.0 / env.dt)
    env.place_on_target()
    assert bool(env.steep[0]) and float(env.target_speed[0]) > 0.5
    np.testing.assert_allclose(env.frame[0].numpy(), np.eye(3), atol=1e-6)
    obs = env.obs_buf[0]
    for name in ("vel", "target_speed", "preview", "remaining"):
        assert float(obs[OBS[name]].abs().max()) < 1e-5, name


@pytest.mark.parametrize("centre", [False, True])
def test_the_yardstick_flies_up_and_down(centre: bool) -> None:
    env = shaft_env(centre={"enabled": centre})
    pd = RoutePd(env)
    obs, _ = env.get_observations()
    far = 0.0
    for _ in range(int(float(env.geo.dwell.sum() + 40.0) / env.dt)):
        obs, _, done, _ = env.step(pd(obs))
        assert not bool(done.any())
        far = max(far, float(env.step_cross_track[0]))
        if float(env.target_s[0]) >= float(env.geo.length[0]):
            break
    assert float(env.target_s[0]) == pytest.approx(float(env.geo.length[0]))
    assert far < 0.6


def test_in_a_shaft_the_wall_in_front_puts_the_drift_right() -> None:
    from envs.route_follow.centre import CentreFilter
    from envs.route_follow.config import CentreInput

    f = CentreFilter(CentreInput(enabled=True), 1, torch.device("cpu"), torch.float64)
    t = lambda *v: torch.tensor([v], dtype=torch.float64)  # noqa: E731

    def reach(at: np.ndarray, x: float, y: float) -> float:
        side = at[0] * y - at[1] * x
        return -(at[0] * x + at[1] * y) + math.sqrt(1.5 ** 2 - side ** 2)

    frame = torch.tensor([[[0.0, 0, -1], [0, 1, 0], [1, 0, 0]]], dtype=torch.float64)  # up
    drift = np.array([0.4, -0.3, 0.0])  # the estimate less the truth
    where = np.zeros(3)
    for k in range(200):  # ten seconds up a round shaft 3 m across, off its middle by the drift
        where = np.array([-drift[0], -drift[1], 0.05 * k]) - np.r_[f.offset[0, :2].numpy(), 0.0]
        r = t(*(reach(where, *way) for way in ((1, 0), (0, 1), (0, -1))), math.inf, math.inf)
        pos = t(*(where + drift))
        f.update(0.05, t(0.05)[0], pos, t(0.0, 0.0, where[2]), frame,
                 t(math.inf, math.inf), t(5.0)[0], t(math.pi)[0],
                 torch.eye(3, dtype=torch.float64)[None], r, torch.isfinite(r),
                 torch.zeros(1, dtype=torch.bool))
    np.testing.assert_allclose(where[:2], [0.0, 0.0], atol=0.05)


def test_every_steep_route_can_be_drawn_and_flown() -> None:
    cfg = RouteFollowConfig.from_dict({
        "airframe": "gz_x500_sitl", "episode_length_s": 25.0, "contact_radius_m": 0.4,
        "ranges": {"present_prob": 1.0}, "centre": {"enabled": True},
        "route": {"steep_prob": 1.0, "tunnel_radius_m": [1.5, 2.0],
                  "corridor_width_m": [3.0, 4.0], "corridor_height_m": [3.0, 4.0]}})
    env = RouteFollowEnv(cfg, 24, seed=2)
    pd = RoutePd(env)
    obs, _ = env.get_observations()
    crashed = torch.zeros(24, dtype=torch.bool)
    for _ in range(env.max_episode_length - 1):
        obs, _, done, _ = env.step(pd(obs))
        crashed |= done
    assert int(crashed.sum()) <= 2


def test_a_corner_beside_a_short_leg_is_made_at_rest() -> None:
    corner = lambda leg: np.array([[[0, 0, 2], [5, 0, 2], [5, leg, 2], [9, leg, 2]]], float)  # noqa: E731
    np.testing.assert_allclose(turn_dwell(corner(1.7))[0], [0, 2, 2, 0])
    np.testing.assert_allclose(turn_dwell(corner(2.5))[0], [0, 0, 0, 0])
    bend = np.array([[[0, 0, 2], [5, 0, 2], [6, 0.5, 2], [9, 0.5, 2]]], float)  # 27 degrees
    np.testing.assert_allclose(turn_dwell(bend)[0], [0, 0, 0, 0])
