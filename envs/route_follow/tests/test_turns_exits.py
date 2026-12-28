"""Turns on the spot, tunnel exits into the wind and the push input (docs/route-turns-exits.md)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from envs.route_follow.config import RouteFollowConfig, RouteGen
from envs.route_follow.routes import sample_routes, turn_route

torch = pytest.importorskip("torch")

from envs.route_follow.env import NUM_OBS, OBS, PUSH, RouteFollowEnv  # noqa: E402
from envs.route_follow.geometry import RouteGeometry  # noqa: E402
from envs.sims.torch_quad import GRAVITY  # noqa: E402


@pytest.mark.parametrize("angle", [120.0, 180.0, -135.0])
def test_nothing_the_policy_sees_flips_at_a_sharp_turn(angle: float) -> None:
    """The fault of 2026-12-25: at a half turn the route frame used to flip within one step."""
    r = turn_route(8.0, 8.0, angle, tunnel=False)
    g = RouteGeometry.from_routes(r)
    dt, yaws, arc = 0.02, [], []
    for t in np.arange(0.0, float(r.duration[0]) + 1.0, dt):
        s, _, k, turned = g.target_at(torch.tensor([t], dtype=torch.float32))
        f, stop = g.frame_at(s, k, turned, 1.0)
        yaws.append(math.atan2(float(f[0, 1, 0]), float(f[0, 0, 0])))
        arc.append(float(s))
        assert float(stop) == pytest.approx(8.0 if int(k) == 0 else 16.0)
    yaws = np.unwrap(yaws)
    assert np.abs(np.diff(yaws)).max() / dt < math.radians(46.0)
    assert math.degrees(yaws[0]) == pytest.approx(0.0, abs=1e-3)
    assert math.degrees(yaws[-1]) == pytest.approx(angle, abs=1e-2)
    # The target rests on the joint for as long as the turn takes.
    rest = np.isclose(arc, 8.0, atol=1e-4).sum() * dt
    assert rest == pytest.approx(abs(angle) / 45.0, abs=0.15)
    assert arc[-1] == pytest.approx(16.0)


def test_a_right_angle_is_still_flown_through() -> None:
    r = turn_route(8.0, 8.0, 90.0, tunnel=False)
    assert r.dwell.sum() == 0 and r.corner_speed[0, 1] == pytest.approx(0.2)


def test_sharp_and_open_routes_leave_the_others_alone() -> None:
    plain = sample_routes(RouteGen(), 1000, 30.0, np.random.default_rng(3))
    sharp = sample_routes(RouteGen(sharp_turn_prob=0.5), 1000, 30.0, np.random.default_rng(3))
    turned = (sharp.dwell > 0).any(-1)
    assert 0.40 < turned.mean() < 0.52  # half, less the draws under 100 degrees
    np.testing.assert_allclose(sharp.duration, 25.0, rtol=0.02)
    d = np.diff(sharp.waypoints, axis=1)
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    assert ((d[:, 1:] * d[:, :-1]).sum(-1) < -0.999).any(-1).mean() > 0.2  # there and back
    assert plain.dwell.sum() == 0 and not plain.open_from.any()
    out = sample_routes(RouteGen(open_prob=1.0), 200, 30.0, np.random.default_rng(3))
    assert set(np.unique(out.open_from)) == {1, 2, 3}


def test_out_of_the_tunnel_there_is_only_the_ground() -> None:
    r = turn_route(10.0, 10.0, 0.0, tunnel=True, radius=1.5, height=2.0)
    r.open_from = np.array([1])
    g = RouteGeometry.from_routes(r)
    at = lambda x, y, z: float(g.clearance(torch.tensor([[x, y, z]])))  # noqa: E731
    assert at(5.0, 1.0, 2.0) == pytest.approx(0.5)  # the wall, inside
    assert at(8.0, 3.0, 2.0) < 0  # rock beside it
    assert at(16.0, 6.0, 2.0) == pytest.approx(1.5)  # the ground, where the floor was
    beam = torch.tensor([[[0.0, 1.0, 0.0], [0.0, 0.0, -1.0]]])
    d = g.trace(torch.tensor([[16.0, 0.0, 2.0]]), beam, 8.0)[0]
    assert math.isinf(float(d[0])) and float(d[1]) == pytest.approx(1.5, abs=2e-3)


def exit_env(**push) -> RouteFollowEnv:
    cfg = RouteFollowConfig.from_dict({
        "airframe": "gz_x500_sitl", "contact_radius_m": 0.4,
        "route": {"open_prob": 1.0, "turn_deg": 0.0, "climb_deg": 0.0},
        "disturbance": {"mean_speed": 0.0, "gust_speed": 0.0, "turb_sigma": 0.0},
        "open_air": {"mean_speed": 8.0, "mean_heading_deg": 90.0, "gust_speed": 0.0,
                     "turb_sigma": 0.0},
        "push": {"enabled": True, "noise_std": 0.0, "bias_std": 0.0, **push}})
    return RouteFollowEnv(cfg, 4, seed=1)


def test_the_wind_waits_at_the_exit() -> None:
    env = exit_env()
    g, still = env.geo, torch.zeros(4, 3)
    sideways = []
    for d in (-3.0, 3.0):
        state = env.state
        state.pos[:], state.vel[:] = g.exit + d * g.exit_x, still
        sideways.append(env._draft_force(state)[:, 1])
    k = env.wind.k_quad
    assert torch.allclose(sideways[1], 64.0 * k, rtol=0.02)  # blowing to world +y
    assert torch.allclose(sideways[0], 0.64 * k, rtol=0.2)  # a tenth of the speed inside


def test_the_push_input_reads_the_wind_over_the_mass() -> None:
    env = exit_env()
    assert env.num_obs == PUSH.stop == NUM_OBS + 2
    ids = torch.arange(4)
    hover = torch.zeros(4, 4)
    hover[:, 3] = 2.0 * env.cfg.quad.mass * GRAVITY / env.cfg.quad.max_thrust - 1.0
    env.geo.exit[ids, 0] = -50.0  # the drone starts well outside
    env.wind.wall_point[:, 0] = -50.0
    for _ in range(120):
        obs, *_ = env.step(hover)
    want = 64.0 * env.wind.k_quad / env.cfg.quad.mass
    got = obs[:, PUSH]
    assert torch.allclose(got[:, 1], want, rtol=0.25)  # to the route's left; it drifts along
    assert got[:, 0].abs().max() < 0.15 * float(want.min())
    assert env.cfg.push.tau_s < 0.5


def test_without_push_the_layout_is_v2s() -> None:
    env = RouteFollowEnv(RouteFollowConfig.from_dict({}), 2, seed=0)
    assert env.obs_buf.shape == (2, NUM_OBS) and OBS["range_ok"].stop == NUM_OBS
