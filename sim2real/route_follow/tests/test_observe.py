"""The flight's observation, beams and network are the training env's, input by input."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from envs.route_follow import OBS, RouteFollowConfig, RouteFollowEnv  # noqa: E402
from envs.route_follow.config import RANGE_DIRS  # noqa: E402
from sim2real.px4.tools.export_policy_header import parse_mlp  # noqa: E402
from sim2real.route_follow import observe  # noqa: E402
from sim2real.route_follow.walls import RouteWalls  # noqa: E402

POLICY = Path(__file__).resolve().parents[3] / "training/policies/route_follow_v2"
META = json.loads(POLICY.with_suffix(".json").read_text())


def test_layout_and_beams_are_the_envs() -> None:
    assert {k: [s.start, s.stop] for k, s in OBS.items()} == META["input"]["layout"]
    np.testing.assert_array_equal(observe.RANGE_DIRS, np.array(RANGE_DIRS))


@pytest.mark.parametrize("over", [
    {}, {"route": {**META["env_cfg"]["route"], "sharp_turn_prob": 1.0}, "push": {"enabled": True}},
], ids=["v2", "sharp turns and push"])
def test_observation_matches_the_training_env(over: dict) -> None:
    env = RouteFollowEnv(RouteFollowConfig.from_dict({**META["env_cfg"], **over}), num_envs=6,
                         seed=3)
    # Each drone somewhere else along its route, one of them while the route turns on the spot.
    stop = env.geo.dwell.argmax(-1)
    motion = env.geo.dwell.gather(1, stop[:, None])[:, 0]
    if over:
        at = torch.linspace(0.0, 25.0, 501)
        turned = torch.stack([env.geo.target_at(t.expand(6))[3] for t in at])
        env.episode_time[:3] = at[(turned > 0).float().argmax(0)][:3]
        env.episode_step[:] = (env.episode_time / env.dt).long()
        env.place_on_target()
        assert (motion > 0).any()
    swung = 0
    rng = torch.Generator().manual_seed(0)
    checked = 0
    for step in range(400):
        # Gentle random commands near hover: the drones wander and tilt, on moving targets.
        a = 0.15 * torch.randn(6, 4, generator=rng)
        a[:, 3] = 0.17
        obs, *_ = env.step(a)
        if step % 40:
            continue
        for i in range(6):
            val, ok = env.range_input()
            gyro = env.rate_pid.gyro if env.rate_pid.gyro_alpha < 1.0 else env.state.ang_vel
            mine = observe.observation(
                walls_of(env, i), META["env_cfg"], float(env.episode_time[i]),
                env.estimate_pos[i].numpy(), env.estimate_vel[i].numpy(),
                env.state.quat[i].numpy(), gyro[i].numpy(), env.last_action[i].numpy(),
                bool(env.estimate_stale[i]), float(env.estimate_age[i]), val[i].numpy(),
                ok[i].numpy(), env.push[i].numpy() if over else None)
            swung += 0 < float(env.geo.target_at(env.episode_time)[3][i]) < 1
            np.testing.assert_allclose(mine, obs[i].numpy(), atol=2e-4)
            checked += 1
    assert checked == 60 and (swung > 0) == bool(over)


def walls_of(env: RouteFollowEnv, i: int) -> RouteWalls:
    """Env ``i``'s current route as the NumPy walls (its geometry's own tensors)."""
    g = env.geo
    w = RouteWalls.__new__(RouteWalls)
    for name in ("waypoints", "seg_len", "seg_x", "cum", "corner_speed", "dwell"):
        setattr(w, name, getattr(g, name)[i].double().numpy())
    w.speed, w.accel = float(g.speed[i]), float(g.accel[i])
    return w


def test_beams_match_the_env_without_noise() -> None:
    cfg = {**META["env_cfg"]["ranges"], "noise_std_m": 0.0, "noise_frac": 0.0,
           "outlier_prob": 0.0}
    from envs.route_follow.routes import straight_route

    walls = RouteWalls(straight_route(10.0, tunnel=False, half_width=1.2, half_height=1.5,
                                      height=2.0))
    r, ok = observe.Beams(walls, cfg, seed=1).sample(np.array([5.0, 0.2, 2.0]),
                                                     np.array([1.0, 0, 0, 0]))
    np.testing.assert_allclose(r[1:], [1.0, 1.4, 1.5, 1.5], atol=2e-3)
    assert ok[1:].all()


def test_network_and_file_round_trip(tmp_path: Path) -> None:
    ort = pytest.importorskip("onnxruntime")
    from envs.route_follow.routes import turn_route

    net = parse_mlp(POLICY.with_suffix(".onnx"))
    meta = {"max_thrust_n": 34.2, "hover_thrust_n": 20.2, "thrust_cmd_range": [0.1, 0.9]}
    routes = turn_route(8.0, 8.0, 90.0, tunnel=False)
    observe.pack(tmp_path / "p.npz", routes, net, meta)
    walls, net2, meta2 = observe.unpack(tmp_path / "p.npz")
    assert walls.length == pytest.approx(16.0) and meta2["max_thrust_n"] == 34.2
    policy = observe.Policy(net2, META["input"]["history"])
    session = ort.InferenceSession(str(POLICY.with_suffix(".onnx")))
    rng = np.random.default_rng(0)
    window = None
    for _ in range(5):
        obs = rng.normal(0, 0.5, observe.NUM_OBS).astype(np.float32)
        window = np.tile(obs, (3, 1)) if window is None else np.vstack([window[1:], obs])
        want = session.run(None, {"obs": window.reshape(1, -1)})[0][0]
        np.testing.assert_allclose(policy(obs), np.clip(want, -1, 1), atol=1e-4)


def test_hover_thrust_gives_the_hover_command() -> None:
    meta = {"max_thrust_n": 34.0, "hover_thrust_n": 20.0, "thrust_cmd_range": [0.1, 0.9]}
    hover = 2.0 * 20.0 / 34.0 - 1.0
    assert observe.thrust_command(hover, meta, 0.73) == pytest.approx(0.73)
    assert observe.thrust_command(1.0, meta, 0.73) == 0.9
