"""The flight's observation, beams and network are the training env's, input by input."""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from envs.frames import quat_to_matrix  # noqa: E402
from envs.route_follow import OBS, RouteFollowConfig, RouteFollowEnv  # noqa: E402
from envs.route_follow.baseline import RoutePd  # noqa: E402
from envs.route_follow.config import RANGE_DIRS  # noqa: E402
from sim2real.px4.tools.export_policy_header import parse_mlp  # noqa: E402
from sim2real.route_follow import observe, run_mission  # noqa: E402
from sim2real.route_follow.walls import RouteWalls  # noqa: E402
from sim2real.route_follow.world import load_route_world  # noqa: E402

POLICY = Path(__file__).resolve().parents[3] / "training/policies/route_follow_v2"
META = json.loads(POLICY.with_suffix(".json").read_text())


def test_layout_and_beams_are_the_envs() -> None:
    assert {k: [s.start, s.stop] for k, s in OBS.items()} == META["input"]["layout"]
    np.testing.assert_array_equal(observe.RANGE_DIRS, np.array(RANGE_DIRS))


@pytest.mark.parametrize("over", [
    {}, {"route": {**META["env_cfg"]["route"], "sharp_turn_prob": 1.0}, "push": {"enabled": True}},
    {"route": {**META["env_cfg"]["route"], "steep_prob": 1.0}, "push": {"enabled": True}},
    {"estimate": {**META["env_cfg"]["estimate"], "dropout_rate_hz": 0.5}, "wait": {"tell": False}},
], ids=["v2", "sharp turns and push", "shafts and push", "silences kept quiet"])
def test_observation_matches_the_training_env(over: dict) -> None:
    env = RouteFollowEnv(RouteFollowConfig.from_dict({**META["env_cfg"], **over}), num_envs=6,
                         seed=3)
    turns, push = bool(over.get("route")), bool(over.get("push"))
    # Each drone somewhere else along its route, one of them while the route turns on the spot.
    stop = env.geo.dwell.argmax(-1)
    motion = env.geo.dwell.gather(1, stop[:, None])[:, 0]
    if turns:
        at = torch.linspace(0.0, 25.0, 501)
        turned = torch.stack([env.geo.target_at(t.expand(6))[3] for t in at])
        env.episode_time[:3] = at[(turned > 0).float().argmax(0)][:3]
        env.episode_step[:] = (env.episode_time / env.dt).long()
        env.place_on_target()
        assert (motion > 0).any()
    swung = silent = 0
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
                walls_of(env, i), {**META["env_cfg"], **over}, float(env.episode_time[i]),
                env.estimate_pos[i].numpy(), env.estimate_vel[i].numpy(),
                env.state.quat[i].numpy(), gyro[i].numpy(), env.last_action[i].numpy(),
                bool(env.estimate_stale[i]), float(env.estimate_age[i]), val[i].numpy(),
                ok[i].numpy(), env.push[i].numpy() if push else None)
            silent += bool(env.estimate_stale[i])
            swung += 0 < float(env.geo.target_at(env.episode_time)[3][i]) < 1
            np.testing.assert_allclose(mine, obs[i].numpy(), atol=2e-4)
            checked += 1
        if "wait" in over:
            assert (obs[:, OBS["stale"]] == 0).all() and (obs[:, OBS["age"]] == 0).all()
    assert checked == 60 and (swung > 0) == turns and (silent > 0 or "wait" not in over)


SILENCE = {"surprise": {"events": 2, "kinds": ["silence"]}, "fusion": {"imu_bias_mps2": 0.1},
           "wait": {"enabled": True}, "push": {"enabled": True}, "guard": {"enabled": True}}


@pytest.mark.parametrize("route, more", [
    ({"branches": 2, "turn_deg": [-90.0, 90.0]}, {}),
    ({"tunnel_prob": 1.0, "sharp_turn_prob": 1.0}, {}),
    ({"tunnel_prob": 0.0, "open_prob": 1.0}, {}), ({}, SILENCE),
    ({"steep_prob": 1.0, "corridor_width_m": [2.4, 4.0], "tunnel_radius_m": [1.2, 2.0]}, {})],
    ids=["branches", "sharp turns", "exits", "silent camera", "shafts"])
def test_centre_filter_matches_the_training_env(route: dict, more: dict) -> None:
    n = 12
    cfg = RouteFollowConfig.from_dict({
        "airframe": "gz_x500_sitl", "episode_length_s": 20.0, "route": route,
        "ranges": {"present_prob": 1.0, "outlier_prob": 0.02}, "centre": {"enabled": True},
        "estimate": {"bias_walk_std_m_per_sqrt_s": 0.15, "bias_max_m": 3.0}, **more})
    env = RouteFollowEnv(cfg, n, seed=11)
    controller = RoutePd(env)
    clocks = [observe.Clock(asdict(cfg.wait)) for _ in range(n)]
    mine = [observe.CentreFilter(asdict(cfg.centre)) for _ in range(n)]
    walls = [walls_of(env, i) for i in range(n)]
    alive = np.ones(n, dtype=bool)
    dt = env.range_period_steps * env.dt
    theirs = env.centre.update
    moved_along, most, apart = 0, 0.0, []

    def both(*args) -> None:
        nonlocal moved_along, most
        alive[env.episode_step.numpy() == 0] = False  # crashed: this is its next route
        pos, ok = env.estimate_pos.numpy(), env.range_input()[1].numpy()
        for i in np.flatnonzero(alive):
            f = mine[i]
            passage = walls[i].passage_at(pos[i] + f.offset, float(env.target_s[i]))
            before = f.offset.copy()
            f.update(dt, float(env.target_speed[i]) * dt, pos[i], *passage,
                     quat_to_matrix(env.state.quat[i].numpy()), env.range_meas[i].numpy(), ok[i],
                     bool(env.estimate_stale[i]))
            moved_along += abs((f.offset - before) @ passage[1][:, 0]) > 1e-6
            most = max(most, np.abs(f.offset).max())
        theirs(*args)
        apart.extend(max(np.abs(mine[i].offset - env.centre.offset[i].numpy()).max(),
                         np.abs(mine[i].rate - env.centre.rate[i].numpy()).max(),
                         np.abs(mine[i].width - env.centre.width[i].numpy()).max())
                     for i in np.flatnonzero(alive))

    env.centre.update = both
    obs, _ = env.get_observations()
    for _ in range(env.max_episode_length - 1):
        blind = env.estimate_stale.numpy().copy(), env.estimate_age.numpy().copy()
        obs, _, done, _ = env.step(controller(obs))
        alive[done.numpy()] = False
        for i in np.flatnonzero(alive):
            t = clocks[i].step(float(env.episode_time[i]), bool(blind[0][i]), float(blind[1][i]))
            assert abs(t - float(env.route_time[i])) < 2 * env.dt
    waited = [c.now - c.t for c in clocks]
    assert (max(waited) > 1.0) == bool(more)
    assert alive.sum() >= n // 3 and moved_along > 0  # enough of them flew to the end to compare
    # float32 there and float64 here fall on either side of a threshold now and then, which is
    # one reading's worth of correction until the next readings close it.
    assert np.percentile(apart, 98) < 2e-3 and max(apart) < 0.05, (
        np.percentile(apart, [50, 98, 100]))
    assert most > 0.3  # there was drift to take out


def walls_of(env: RouteFollowEnv, i: int) -> RouteWalls:
    """Env ``i``'s current route as the NumPy walls (its geometry's own tensors)."""
    g = env.geo
    w = RouteWalls.__new__(RouteWalls)
    for name in ("waypoints", "seg_len", "seg_x", "seg_y", "seg_h", "cum", "corner_speed",
                 "dwell"):
        setattr(w, name, getattr(g, name)[i].double().numpy())
    w.speed, w.accel, w.steep = float(g.speed[i]), float(g.accel[i]), g.steep[i].numpy()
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


@pytest.mark.parametrize("name, centre, flies", [
    ("v3", None, True), ("v3", False, False), ("v2", None, False), ("v2", True, True)])
def test_which_policies_fly_with_the_centre_filter(tmp_path: Path, name: str,
                                                   centre: bool | None, flies: bool) -> None:
    onnx = POLICY.with_name(f"route_follow_{name}.onnx")
    rw = load_route_world(Path(run_mission.__file__).parent / "routes/pipe_narrow.yaml")
    run_mission.write_policy(tmp_path / "p.npz", onnx, rw, centre)
    assert observe.unpack(tmp_path / "p.npz")[2]["env_cfg"]["centre"]["enabled"] is flies
    assert ("centre filter" in run_mission.controller_name(onnx, True, centre)) is flies
    assert "centre filter" not in run_mission.controller_name(onnx, False, centre)


@pytest.mark.parametrize("guard, told", [(None, False), (False, True)])
def test_v3_is_not_told_of_a_silent_camera(tmp_path: Path, guard: bool | None, told: bool) -> None:
    """Told, it coasts (docs/route-places.md); ``--no-guard`` flies it as before."""
    rw = load_route_world(Path(run_mission.__file__).parent / "routes/pipe_narrow.yaml")
    onnx = POLICY.with_name("route_follow_v3.onnx")
    run_mission.write_policy(tmp_path / "p.npz", onnx, rw, None, guard)
    wait = observe.unpack(tmp_path / "p.npz")[2]["env_cfg"]["wait"]
    assert wait["tell"] is told and wait["enabled"] is not told
