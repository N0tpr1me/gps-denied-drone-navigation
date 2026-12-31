"""The mock's position fix from a live camera: pictures drawn from where the drone really is,
Basalt's answer handed to the same EKF2-like fusion the made-up fix goes through.

``LiveEstimator`` stands where ``StructureHoldEnv.estimator`` (``envs/estimate``) does, for one env.
Every control step it makes the IMU sample of that step; every camera frame it renders both
pictures at the true pose, under the condition's air, light and hazards, and sends them; the pose
for a frame is handed on ``delay_s`` after the frame, as a real tracker's is. What it gets wrong
is therefore its own doing, and it changes with how the drone flies, which a recorded error
cannot do.

Before the flight the tracker is given ``rest_s`` at rest at the start pose, as it starts on the
ground on a real drone, and its frame is lined up with the world's on the last pose of it.
"""

from __future__ import annotations

import math
import zlib
from pathlib import Path
from typing import Any

import numpy as np
import torch

from envs.estimate.core import EstimateSample
from eval.vio_live.basalt import BasaltLive
from eval.vio_render import degrade, euroc
from eval.vio_render.camera import RigConfig, world_from_cam
from eval.vio_render.hazards import Hazards
from eval.vio_render.raster import RasterRenderer
from eval.vio_render.scene import build_scene
from eval.vio_render.trajectory import FlightConfig, G, log_so3, rot_from_quat


class LiveEstimator:
    def __init__(self, env: Any, params: dict[str, Any], condition: dict[str, Any], seed: int,
                 folder: Path, program: Path, name: str):
        if env.num_envs != 1:
            raise ValueError("a live camera flies one env at a time")
        self.env, self.dt = env, env.dt
        self.rig = RigConfig.from_dict(params.get("rig", {}))
        self.camera = degrade.CameraModel.from_dict(params.get("camera", {}))
        # The IMU's errors are the rendered flights' (trajectory.FlightConfig).
        self.imu_cfg = FlightConfig.from_dict({**params.get("imu", {}), "imu_hz": 1.0 / env.dt})
        self.every = int(round(1.0 / (float(params.get("camera_hz", 20.0)) * env.dt)))
        self.delay = int(round(float(params.get("delay_s", 0.1)) / env.dt))
        self.rest = int(round(float(params.get("rest_s", 3.0)) / env.dt))
        err = euroc.CalibError.from_dict(params.get("calib_error", {}))
        self.offset_ns = int(err.time_offset_ms * 1e6)
        scene = build_scene(params["scene"])
        self.renderer = RasterRenderer(scene, self.rig)
        self.cond = degrade.Condition.from_dict(condition)
        cseed = seed * 1000 + zlib.crc32(self.cond.name.encode()) % 1000
        self.hazards = (Hazards(self.cond, self.rig, scene.shade(scene.quads[0]), cseed)
                        if self.cond.has_hazards else None)
        self.wind = tuple(params.get("dust_drift_mps", (0.5, 0.0)))
        self.dust = (degrade.DustCloud(self.cond, self.wind, cseed)
                     if self.cond.dust_per_m3 > 0 else None)
        self.seed = seed
        self.rng = np.random.default_rng([seed, 0x1A])
        calib = euroc.basalt_calib(self.rig, self.imu_cfg, err, seed)
        self.vio = BasaltLive(folder, program, calib, name, **params.get("basalt", {}))
        self.log: list[tuple[float, ...]] = []

    # ------------------------------------------------------------ what the env calls

    def reset(self, pos: torch.Tensor, vel: torch.Tensor, env_ids: Any = None) -> None:
        """Called again when the episode ends: only the first start is flown."""
        if self.log:
            return
        self.k = -self.rest
        self.pos, self.vel, self.rot = self._truth()
        n = self.imu_cfg
        self.ab = n.accel_bias_std * self.rng.standard_normal(3)
        self.gb = n.gyro_bias_std * self.rng.standard_normal(3)
        self.pending: int | None = None
        self.poses: list[tuple[int, np.ndarray, np.ndarray]] = []
        self.r_wv, self.p_wv = np.eye(3), self.pos.copy()
        for _ in range(self.rest):
            self._advance(self.pos, self.vel, self.rot, still=True)
        self._line_up()
        self.now = (self.pos.copy(), np.zeros(3))
        self.log.append((0.0, *self.pos, *self.pos))

    def step(self, pos: torch.Tensor, vel: torch.Tensor) -> EstimateSample:
        p, v, r = self._truth()
        self._advance(p, v, r)
        while self.poses and self.poses[0][0] + self.delay <= self.k:
            _, ep, ev = self.poses.pop(0)
            self.now = (self.r_wv @ ep + self.p_wv, self.r_wv @ ev)
        self.log.append((self.k * self.dt, *p, *self.now[0]))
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
                 still: bool = False) -> None:
        """One control step: its IMU sample, then the picture at its end if one is due."""
        n, dt, hz = self.imu_cfg, self.dt, 1.0 / self.dt
        # What an IMU that averages over its period reads: the turn and the change in speed.
        gyro = log_so3((self.rot.T @ rot)[None])[0] / dt
        mid = self.rot @ _half(self.rot.T @ rot)
        accel = mid.T @ ((vel - self.vel) / dt + np.array([0.0, 0.0, G]))
        r = self.rng.standard_normal((6, 3))
        self.ab = self.ab + n.accel_bias_walk * math.sqrt(dt) * r[0]
        self.gb = self.gb + n.gyro_bias_walk * math.sqrt(dt) * r[1]
        shake = 0.0 if still else 1.0
        self.k += 1
        self.vio.imu(
            self._stamp(self.k),
            gyro + self.gb + n.gyro_noise_density * math.sqrt(hz) * r[2]
            + shake * n.vib_gyro_rms * r[3],
            accel + self.ab + n.accel_noise_density * math.sqrt(hz) * r[4]
            + shake * n.vib_accel_rms * r[5])
        self.pos, self.vel, self.rot = pos.copy(), vel.copy(), rot
        if self.pending is not None:  # an IMU sample later than the picture is in: it can answer
            got = self.vio.pose(self._stamp(self.pending) + self.offset_ns)
            self.poses.append((self.pending, got[:3], got[7:]))
            self.last = got
            self.pending = None
        if (self.k + self.rest) % self.every == 0:
            self._picture(gyro)
            self.pending = self.k

    def _picture(self, gyro: np.ndarray) -> None:
        t = self.k * self.dt
        views = []
        for cam in (0, 1):
            rot_wc, centre = world_from_cam(self.rig, cam, self.pos, self.rot)
            rad, rng = self.renderer.render(rot_wc, centre)
            views.append(degrade.apply(self.cond, rad, rng, dust=self.dust, rig=self.rig,
                                       rot_wc=rot_wc, centre=centre, t=t, hazards=self.hazards))
        mean = float(views[0].mean())
        if self.hazards is not None:
            mean *= self.hazards.metered(t, self.every * self.dt)
        exp_ms, gain = self.camera.exposure(mean)
        out = []
        for cam, img in enumerate(views):
            if self.camera.motion_blur:
                r_bc, _ = self.rig.body_from_cam(cam)
                img = degrade.motion_blur(img, *degrade.blur_px(self.rig, gyro, r_bc, exp_ms))
            noise = np.random.default_rng([self.seed, self.k + self.rest, cam, 0x5E])
            out.append(self.camera.capture(img, exp_ms, gain, noise))
        self.vio.frame(self._stamp(self.k) + self.offset_ns, *out)

    def _line_up(self) -> None:
        """The tracker's frame onto the world's: heading and place from the last pose at rest (it
        gets level from gravity by itself)."""
        self.poses.clear()
        r_vb = rot_from_quat(self.last[None, 3:7])[0]
        yaw = (math.atan2(self.rot[1, 0], self.rot[0, 0])
               - math.atan2(r_vb[1, 0], r_vb[0, 0]))
        c, s = math.cos(yaw), math.sin(yaw)
        self.r_wv = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        self.p_wv = self.pos - self.r_wv @ self.last[:3]


def _half(rel: np.ndarray) -> np.ndarray:
    """The rotation half way through ``rel``."""
    w = log_so3(rel[None])[0] / 2.0
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * kx + (1 - math.cos(th)) * kx @ kx
