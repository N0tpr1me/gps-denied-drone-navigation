"""The mock's position fix from a live camera: pictures drawn from where the drone really is,
Basalt's answer handed to the same EKF2-like fusion the made-up fix goes through.

``LiveEstimator`` stands where ``StructureHoldEnv.estimator`` (``envs/estimate``) does, for one env.
Every control step it makes the IMU sample of that step; every camera frame it draws both
pictures at the true pose and sends them (``camera.py``); the pose for a frame is handed on
``delay_s`` after the frame, as a real tracker's is. What it gets wrong is therefore its own
doing, and it changes with how the drone flies, which a recorded error cannot do.

Before the flight the tracker is given ``rest_s`` at rest at the start pose, as it starts on the
ground on a real drone, and its frame is lined up with the world's on the last pose of it.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import torch

from envs.estimate.core import EstimateSample
from eval.vio_live.camera import LiveCamera
from eval.vio_render import euroc
from eval.vio_render.trajectory import G, log_so3, rot_from_quat


class LiveEstimator:
    def __init__(self, env: Any, params: dict[str, Any], condition: dict[str, Any], seed: int,
                 folder: Path, program: Path, name: str):
        if env.num_envs != 1:
            raise ValueError("a live camera flies one env at a time")
        self.env, self.dt = env, env.dt
        self.cam = LiveCamera(params, condition, seed, env.dt, folder, program, name)
        self.every = int(round(self.cam.frame_s / env.dt))
        self.delay = int(round(float(params.get("delay_s", 0.1)) / env.dt))
        self.rest = int(round(float(params.get("rest_s", 3.0)) / env.dt))
        # The control: the drone flies on the truth, as late as the fix would be, and the tracker
        # only watches. What the loop itself does to the error is the difference between the two.
        self.open_loop = bool(params.get("open_loop", False))
        self.seen: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        self.log: list[tuple[float, ...]] = []

    # ------------------------------------------------------------ what the env calls

    def reset(self, pos: torch.Tensor, vel: torch.Tensor, env_ids: Any = None) -> None:
        """Called again when the episode ends: only the first start is flown."""
        if self.log:
            return
        self.k = -self.rest
        self.pos, self.vel, self.rot = self._truth()
        self.pending: int | None = None
        self.poses: list[tuple[int, np.ndarray]] = []
        for _ in range(self.rest):
            self._advance(self.pos, self.vel, self.rot, flying=False)
        self.cam.line_up(self.poses[-1][1], self.pos, self.rot)
        self.poses.clear()
        self.now = self.fixed = (self.pos.copy(), np.zeros(3))
        self.log.append((0.0, *self.pos, *self.pos))

    def step(self, pos: torch.Tensor, vel: torch.Tensor) -> EstimateSample:
        p, v, r = self._truth()
        self._advance(p, v, r)
        while self.poses and self.poses[0][0] + self.delay <= self.k:
            k, pose = self.poses.pop(0)
            self.fixed = self.cam.fix(pose)
            self.now = self.seen.pop(k) if self.open_loop else self.fixed
        self.log.append((self.k * self.dt, *p, *self.fixed[0]))
        t = lambda a: torch.as_tensor(a, dtype=pos.dtype)[None]  # noqa: E731
        no = torch.zeros(1, dtype=torch.bool)
        return EstimateSample(t(self.now[0]), t(self.now[1]), no, torch.zeros(1, dtype=pos.dtype),
                              no, no)

    # ------------------------------------------------------------ the tracker's inputs

    def _truth(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        s = self.env.sim.state
        q = s.quat.double().cpu().numpy()
        return (s.pos[0].double().cpu().numpy(), s.vel[0].double().cpu().numpy(),
                rot_from_quat(q)[0])

    def _stamp(self, k: int) -> int:
        return euroc.stamp_ns((k + self.rest) * self.dt)

    def _advance(self, pos: np.ndarray, vel: np.ndarray, rot: np.ndarray,
                 flying: bool = True) -> None:
        """One control step: its IMU sample, then the picture at its end if one is due."""
        dt = self.dt
        # What an IMU that averages over its period reads: the turn and the change in speed.
        gyro = log_so3((self.rot.T @ rot)[None])[0] / dt
        mid = self.rot @ _half(self.rot.T @ rot)
        accel = mid.T @ ((vel - self.vel) / dt + np.array([0.0, 0.0, G]))
        self.k += 1
        self.cam.imu(self._stamp(self.k), gyro, accel, flying)
        self.pos, self.vel, self.rot = pos.copy(), vel.copy(), rot
        if self.pending is not None:  # an IMU sample later than the picture is in: it can answer
            self.poses.append((self.pending, self.cam.answer(self._stamp(self.pending))))
            self.pending = None
        if (self.k + self.rest) % self.every == 0:
            self.cam.picture(self._stamp(self.k), self.k * dt, self.k + self.rest, pos, rot, gyro)
            self.pending = self.k
            if self.open_loop:
                self.seen[self.k] = (pos.copy(), vel.copy())


def _half(rel: np.ndarray) -> np.ndarray:
    """The rotation half way through ``rel``."""
    w = log_so3(rel[None])[0] / 2.0
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * kx + (1 - math.cos(th)) * kx @ kx
