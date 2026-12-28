"""The mirror (envs/route_follow/mirror.py): a route and a drone reflected left to right give the
mirrored observation, and a mirrored policy answers it with the mirrored command."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from envs.route_follow.config import RouteFollowConfig
from envs.route_follow.mirror import mirror_action, mirror_obs
from envs.route_follow.routes import sample_routes
from sim2real.route_follow import observe
from sim2real.route_follow.walls import RouteWalls

REPO = Path(__file__).resolve().parents[3]
Y = np.array([1.0, -1.0, 1.0])


def test_a_reflected_flight_gives_the_mirrored_observation():
    # No exact half turn: straight back, the route's direction always swings round to the left.
    cfg = RouteFollowConfig.from_dict({"route": {"sharp_turn_prob": 0.5, "half_turn_frac": 0.0}})
    env = json.loads((REPO / "training/policies/route_follow_v2.json").read_text())["env_cfg"]
    routes = sample_routes(cfg.route, 6, 30.0, np.random.default_rng(3))
    rng = np.random.default_rng(4)
    for i in range(6):
        one = {k: np.asarray(getattr(routes, k))[i:i + 1].copy() for k in observe.ROUTE_FIELDS}
        walls = RouteWalls(SimpleNamespace(**one))
        reflected = RouteWalls(SimpleNamespace(**one | {"waypoints": one["waypoints"] * Y}))
        for t in (0.0, 4.0, 11.0):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            vel, w, push = rng.normal(size=3), rng.normal(size=3), rng.normal(size=3)
            pos = walls.point_at(walls.target_s(t)) + rng.normal(size=3)
            act, r, ok = rng.uniform(-1, 1, 4), rng.uniform(0.3, 4, 5), rng.random(5) > 0.3
            swap = [0, 2, 1, 3, 4]
            turn = np.array([-1.0, 1.0, -1.0])
            a = observe.observation(walls, env, t, pos, vel, q, w, act, True, 0.2, r, ok, push)
            b = observe.observation(reflected, env, t, pos * Y, vel * Y,
                                    q * [1, -1, 1, -1], w * turn, act * [*turn, 1.0], True, 0.2,
                                    r[swap], ok[swap], push * Y)
            np.testing.assert_allclose(mirror_obs(torch.as_tensor(a), 40).numpy(), b, atol=1e-9)


def test_the_mirror_undoes_itself_on_a_stacked_history():
    x = torch.randn(5, 3 * 38)
    torch.testing.assert_close(mirror_obs(mirror_obs(x, 38), 38), x)
    torch.testing.assert_close(mirror_obs(x, 38)[:, 38:76], mirror_obs(x[:, 38:76], 38))
    with pytest.raises(ValueError):
        mirror_obs(x, 40)


def test_a_mirrored_policy_is_the_mean_of_both_views(tmp_path):
    ort = pytest.importorskip("onnxruntime")
    from training.mirror_policy import mirror_policy

    src = REPO / "training/policies/route_follow_v2.onnx"
    mirror_policy(src, tmp_path / "m.onnx")

    def run(path, x):
        s = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        return torch.as_tensor(s.run(None, {"obs": x.numpy()})[0])

    x = torch.randn(64, 3 * 38)
    new = run(tmp_path / "m.onnx", x)
    want = 0.5 * (run(src, x) + mirror_action(run(src, mirror_obs(x, 38))))
    torch.testing.assert_close(new, want, atol=1e-4, rtol=1e-4)
    torch.testing.assert_close(run(tmp_path / "m.onnx", mirror_obs(x, 38)), mirror_action(new),
                               atol=1e-4, rtol=1e-4)
