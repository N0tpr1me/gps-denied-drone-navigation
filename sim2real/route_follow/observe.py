"""What the Route Follow policy sees and does, in NumPy, for the flight in Gazebo.

The policy was trained on ``envs/route_follow/env.py`` (torch, many drones at once). To fly it on
real PX4 its 38 inputs have to be built from PX4's own estimate, one drone at a time, inside the
SITL image, which has neither torch nor ONNX Runtime. This module is that: the same observation,
the same rangefinders, the network as plain matrix products, and the file the host packs them in
(:func:`pack`). ``tests/test_observe.py`` holds it to the training env input by input, so a
difference between the mock and Gazebo is the flight's and not a wiring mistake here.

World ENU, body FLU, quaternions (w, x, y, z), body to world, as everywhere in Python.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from envs.frames import quat_to_matrix
from sim2real.route_follow.walls import RouteWalls, left_of

NUM_OBS = 38
NUM_PUSH = 2  # more, for a policy trained with cfg.push
NUM_RANGES = 5
# The beams, body FLU: forward, left, right, up, down (envs/route_follow/config.py RANGE_DIRS).
RANGE_DIRS = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, -1.0, 0], [0, 0, 1.0], [0, 0, -1.0]])
ROUTE_FIELDS = ("waypoints", "tunnel", "half_width", "half_height", "radius", "speed", "accel",
                "corner_speed", "arched", "seg_scale", "branch_start", "branch_dir", "branch_len",
                "branch_scale")


def _route_x(walls: RouteWalls, s: float, lookahead: float, lo: float, hi: float) -> np.ndarray:
    s0 = min(s, max(hi - lookahead, lo))
    chord = walls.point_at(min(s0 + lookahead, hi)) - walls.point_at(s0)
    if np.linalg.norm(chord) < 1e-4:
        chord = walls.segment_x_at(s)
    return chord / np.linalg.norm(chord)


def route_frame(walls: RouteWalls, s: float, lookahead: float, k: int = 0, turned: float = 0.0
                ) -> np.ndarray:
    """(3, 3), columns x along the route, y left, z, for the target at ``s`` on segment ``k``
    with ``turned`` of the turn on the spot at its end done (``RouteGeometry.frame_at``)."""
    lo, hi = walls.leg(k)
    x = _route_x(walls, s, lookahead, lo, hi)
    if turned > 0:
        x1 = _route_x(walls, hi, lookahead, *walls.leg(k + 1))
        turn = (math.atan2(x1[1], x1[0]) - math.atan2(x[1], x[0])) % (2 * math.pi)
        turn -= 2 * math.pi if turn > math.pi + 1e-3 else 0.0
        h = math.atan2(x[1], x[0]) + turned * turn
        e0, e1 = math.asin(np.clip(x[2], -1, 1)), math.asin(np.clip(x1[2], -1, 1))
        e = e0 + turned * (e1 - e0)
        x = np.array([math.cos(e) * math.cos(h), math.cos(e) * math.sin(h), math.sin(e)])
    y = left_of(x)
    return np.stack([x, y, np.cross(x, y)], axis=-1)


class PushFilter:
    """The push input (``envs/route_follow/config.py`` PushInput): the accelerometer's reading
    across the thrust axis, turned to the world and low-passed."""

    def __init__(self, tau_s: float) -> None:
        self.tau_s, self.world = tau_s, np.zeros(3)

    def update(self, acc_flu: np.ndarray, quat: np.ndarray, dt: float) -> np.ndarray:
        across = np.array([acc_flu[0], acc_flu[1], 0.0])
        self.world += (1.0 - math.exp(-dt / self.tau_s)) * (quat_to_matrix(quat) @ across
                                                            - self.world)
        return self.world


def observation(walls: RouteWalls, env: dict[str, Any], t: float, pos: np.ndarray,
                vel: np.ndarray, quat: np.ndarray, ang_vel: np.ndarray, last_action: np.ndarray,
                stale: bool, age: float, ranges: np.ndarray, range_ok: np.ndarray,
                push: np.ndarray | None = None) -> np.ndarray:
    """The 38 inputs (``RouteFollowEnv._observe``) ``t`` seconds into the route. ``pos`` and
    ``vel`` are the estimate, ``quat`` and ``ang_vel`` (body rates) PX4's attitude and gyro;
    ``push`` (world, ``PushFilter``) adds the two of a policy trained with it."""
    s, speed, k, turned = (float(v) for v in walls.target_at(t))
    target = walls.point_at(s)
    frame = route_frame(walls, s, env["heading_lookahead_m"], int(k), turned)
    stop = walls.leg(int(k))[1]
    rot = quat_to_matrix(quat)
    clip = env["obs_pos_clip_m"]
    ahead = walls.point_at(np.minimum(s + np.asarray(env["preview_m"]), stop)) - target
    val = np.where(range_ok, np.minimum(ranges, env["ranges"]["obs_max_m"]), 0.0)
    return np.nan_to_num(np.concatenate([
        np.clip((np.asarray(pos) - target) @ frame, -clip, clip),
        np.asarray(vel) @ frame,
        [speed],
        (ahead @ frame).reshape(-1),
        -rot[2],  # gravity's direction in the body
        (rot[:, 0] @ frame)[:2],
        np.asarray(ang_vel) / env["max_rate_rad_s"],
        last_action,
        [float(stale), min(age, 1.0) if stale else 0.0],
        [float(np.clip((stop - s) / env["remaining_cap_m"], 0.0, 1.0))],
        val,
        np.asarray(range_ok, dtype=float),
        [] if push is None else (np.asarray(push) @ frame)[:2],
    ])).astype(np.float32)


class Beams:
    """The five rangefinders on the TRUE pose, against the route's exact walls, with the mock's
    noise and stray readings (``RouteFollowEnv._sample_ranges``; no dust here)."""

    def __init__(self, walls: RouteWalls, cfg: dict[str, Any], seed: int, present: bool = True):
        self.walls, self.cfg, self.present = walls, cfg, present
        self.rng = np.random.default_rng([int(seed), 0x7A6])

    def sample(self, pos: np.ndarray, quat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(readings, usable), each (5,)."""
        c = self.cfg
        if not self.present:
            return np.zeros(NUM_RANGES), np.zeros(NUM_RANGES, dtype=bool)
        true = self.walls.trace(pos, RANGE_DIRS @ quat_to_matrix(quat).T, c["max_m"])
        r = true + self.rng.standard_normal(NUM_RANGES) * (
            c["noise_std_m"] + c["noise_frac"] * np.minimum(true, c["max_m"]))
        u = self.rng.random((NUM_RANGES, 2))
        r = np.where(u[:, 0] < c["outlier_prob"],
                     c["min_m"] + u[:, 1] * (c["max_m"] - c["min_m"]), r)
        return r, np.isfinite(r) & (r >= c["min_m"]) & (r <= c["max_m"])


class Policy:
    """The network with its rolling window of observations, oldest first; the window starts
    full of the first observation, as in training (``training/ppo_env.py`` ObsHistory)."""

    def __init__(self, net: dict[str, Any], history: int):
        self.net, self.history = net, int(history)
        self.window: np.ndarray | None = None

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        """Four actions in [-1, 1]: body rates (roll, pitch, yaw; FLU) and thrust."""
        if self.window is None:
            self.window = np.tile(obs, (self.history, 1))
        else:
            self.window = np.vstack([self.window[1:], obs])
        h = (self.window.reshape(-1) - self.net["mean"]) / self.net["std"]
        for w, b, act in self.net["layers"]:
            h = w @ h + b
            if act == "Elu":
                h = np.where(h > 0, h, np.expm1(np.minimum(h, 0.0)))
            elif act is not None:
                raise ValueError(f"activation {act} is not supported")
        return np.clip(np.nan_to_num(h), -1.0, 1.0)


def pack(path: Path, routes: Any, net: dict[str, Any], meta: dict[str, Any],
         open_from: int | None = None) -> None:
    """One route (``open_from``: the waypoint where its tunnel ends), the network
    (``export_policy_header.parse_mlp``) and the settings, in one ``.npz`` the flight script
    reads without torch or ONNX."""
    arrays = {f"route_{k}": np.asarray(getattr(routes, k))[:1] for k in ROUTE_FIELDS}
    arrays |= {"mean": net["mean"], "std": net["std"]}
    for i, (w, b, _) in enumerate(net["layers"]):
        arrays |= {f"w{i}": w, f"b{i}": b}
    meta = {**meta, "open_from": open_from, "activations": [a for _, _, a in net["layers"]]}
    np.savez(path, meta=np.array(json.dumps(meta)), **arrays)


def unpack(path: Path) -> tuple[RouteWalls, dict[str, Any], dict[str, Any]]:
    """(walls, net, meta) from :func:`pack`'s file."""
    with np.load(path) as f:
        meta = json.loads(str(f["meta"]))
        walls = RouteWalls(SimpleNamespace(**{k: f[f"route_{k}"] for k in ROUTE_FIELDS}),
                           open_from=meta["open_from"])
        net = {"mean": f["mean"], "std": f["std"],
               "layers": [(f[f"w{i}"], f[f"b{i}"], a)
                          for i, a in enumerate(meta["activations"])]}
    return walls, net, meta


def thrust_command(action: float, meta: dict[str, Any], hover_cmd: float) -> float:
    """PX4's normalised thrust for the thrust action: the policy asks for newtons, and hover's
    share of the throttle, measured in the hover before the route, turns them into a command
    (the module's mapping, ``RouteFollowEnv.thrust_cmd_per_n``)."""
    newtons = 0.5 * (action + 1.0) * meta["max_thrust_n"]
    lo, hi = meta["thrust_cmd_range"]
    return float(min(max(newtons * hover_cmd / meta["hover_thrust_n"], lo), hi))
