"""A stereo camera, its IMU and a live tracker, whoever flies the drone: the mock
(``estimator.py``) or Gazebo (``server.py``).

``imu`` puts the IMU's errors on a clean sample and sends it, ``picture`` draws both pictures at a
true pose under the condition's air, light and hazards and sends them, ``answer`` waits for the
tracker's pose of a picture. Positions are in the structure frame of the drawn scene (the wall at
x = 0, z up, the drone at x < 0); ``line_up`` lays the tracker's own frame onto it once.
"""

from __future__ import annotations

import math
import zlib
from pathlib import Path
from typing import Any

import numpy as np

from eval.vio_live.basalt import BasaltLive
from eval.vio_render import degrade, euroc
from eval.vio_render.camera import RigConfig, world_from_cam
from eval.vio_render.hazards import Hazards
from eval.vio_render.raster import RasterRenderer
from eval.vio_render.scene import build_scene
from eval.vio_render.trajectory import FlightConfig, rot_from_quat


class LiveCamera:
    """``params``: ``rig``, ``camera``, ``imu``, ``scene``, ``calib_error``, ``dust_drift_mps``,
    ``camera_hz`` and ``basalt``, as ``eval/configs/vio_live.yaml`` has them."""

    def __init__(self, params: dict[str, Any], condition: dict[str, Any], seed: int, imu_dt: float,
                 folder: Path, program: Path, name: str):
        self.dt, self.seed = imu_dt, seed
        self.frame_s = 1.0 / float(params.get("camera_hz", 20.0))
        self.rig = RigConfig.from_dict(params.get("rig", {}))
        self.camera = degrade.CameraModel.from_dict(params.get("camera", {}))
        # The IMU's errors are the rendered flights' (trajectory.FlightConfig).
        self.imu_cfg = FlightConfig.from_dict({**params.get("imu", {}), "imu_hz": 1.0 / imu_dt})
        err = euroc.CalibError.from_dict(params.get("calib_error", {}))
        self.offset_ns = int(err.time_offset_ms * 1e6)
        scene = build_scene(params["scene"])
        self.renderer = RasterRenderer(scene, self.rig)
        self.cond = degrade.Condition.from_dict(condition)
        cseed = seed * 1000 + zlib.crc32(self.cond.name.encode()) % 1000
        self.hazards = (Hazards(self.cond, self.rig, scene.shade(scene.quads[0]), cseed)
                        if self.cond.has_hazards else None)
        self.dust = (degrade.DustCloud(self.cond, tuple(params.get("dust_drift_mps", (0.5, 0.0))),
                                       cseed)
                     if self.cond.dust_per_m3 > 0 else None)
        self.rng = np.random.default_rng([seed, 0x1A])
        self.ab = self.imu_cfg.accel_bias_std * self.rng.standard_normal(3)
        self.gb = self.imu_cfg.gyro_bias_std * self.rng.standard_normal(3)
        self.r_wv, self.p_wv = np.eye(3), np.zeros(3)
        calib = euroc.basalt_calib(self.rig, self.imu_cfg, err, seed)
        self._tracker = lambda again="": BasaltLive(
            Path(folder) / again, program, calib, name + again, **params.get("basalt", {}))
        self.vio = self._tracker()

    def stop(self) -> None:
        """The pilot stops the tracker. Nothing is sent until ``start``: Basalt waits for its
        first picture with a short queue for IMU samples, and a full one blocks it for good."""
        self.vio.close()
        self.vio = None

    def start(self) -> None:
        """... and starts it again: a new program with nothing of the old one in it, in front of
        the same scene."""
        self.vio = self._tracker("again")

    def imu(self, t_ns: int, gyro: np.ndarray, accel: np.ndarray, flying: bool) -> None:
        """One IMU sample, clean in; the propellers shake it only when they turn."""
        n, dt = self.imu_cfg, self.dt
        per_sample = math.sqrt(1.0 / dt)
        r = self.rng.standard_normal((6, 3))
        self.ab = self.ab + n.accel_bias_walk * math.sqrt(dt) * r[0]
        self.gb = self.gb + n.gyro_bias_walk * math.sqrt(dt) * r[1]
        shake = 1.0 if flying else 0.0
        if self.vio is None:
            return
        self.vio.imu(
            t_ns,
            gyro + self.gb + n.gyro_noise_density * per_sample * r[2]
            + shake * n.vib_gyro_rms * r[3],
            accel + self.ab + n.accel_noise_density * per_sample * r[4]
            + shake * n.vib_accel_rms * r[5])

    def picture(self, t_ns: int, t: float, number: int, pos: np.ndarray, rot: np.ndarray,
                gyro: np.ndarray) -> None:
        """Both pictures at the true pose, stamped ``t_ns``; ``t`` is the clock the condition's
        dust, people and lamps run on, ``number`` picks the sensor noise."""
        views = []
        for cam in (0, 1):
            rot_wc, centre = world_from_cam(self.rig, cam, pos, rot)
            rad, rng = self.renderer.render(rot_wc, centre)
            views.append(degrade.apply(self.cond, rad, rng, dust=self.dust, rig=self.rig,
                                       rot_wc=rot_wc, centre=centre, t=t, hazards=self.hazards))
        mean = float(views[0].mean())
        if self.hazards is not None:
            mean *= self.hazards.metered(t, self.frame_s)
        exp_ms, gain = self.camera.exposure(mean)
        out = []
        for cam, img in enumerate(views):
            if self.camera.motion_blur:
                r_bc, _ = self.rig.body_from_cam(cam)
                img = degrade.motion_blur(img, *degrade.blur_px(self.rig, gyro, r_bc, exp_ms))
            noise = np.random.default_rng([self.seed, number, cam, 0x5E])
            out.append(self.camera.capture(img, exp_ms, gain, noise))
        self.vio.frame(t_ns + self.offset_ns, *out)

    def answer(self, t_ns: int) -> np.ndarray:
        """The tracker's own pose for the picture stamped ``t_ns`` (position, quaternion w x y z,
        velocity), once an IMU sample later than it has gone out."""
        return self.vio.pose(t_ns + self.offset_ns)

    def line_up(self, pose: np.ndarray, pos: np.ndarray, rot: np.ndarray) -> None:
        """The tracker's frame onto the world's: heading and place, from one pose at rest (it gets
        level from gravity by itself)."""
        r_vb = rot_from_quat(pose[None, 3:7])[0]
        yaw = math.atan2(rot[1, 0], rot[0, 0]) - math.atan2(r_vb[1, 0], r_vb[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        self.r_wv = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        self.p_wv = pos - self.r_wv @ pose[:3]

    def fix(self, pose: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Position and velocity in the world's frame."""
        return self.r_wv @ pose[:3] + self.p_wv, self.r_wv @ pose[7:]

    def close(self) -> None:
        if self.vio is not None:
            self.vio.close()
