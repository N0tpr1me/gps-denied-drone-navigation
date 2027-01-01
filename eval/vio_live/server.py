"""The camera tracker of a Gazebo flight (docs/camera-live.md), on the host beside its container.

    with camera_server(profile, out):   # the runners do this for a profile with a camera block
        subprocess.run(docker_command)

``sim2real/estimate_bridge/run_bridge.py`` sends the drone's true pose at 50 Hz and Gazebo's own IMU
at 250 Hz through a socket in the flight's folder. This end puts the IMU's errors on top, draws both
pictures 20 times a second of simulated time from the true pose between two samples, runs Basalt
and sends its fix back. Lined up with the world once, from the drone at rest on the ground.

The camera and its IMU sit in ``base_link``, 0.24 m above the x500's model frame, which is what the
bridge sends; the fix goes back 0.24 m lower, so that heights read as they do without a camera.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import socket
import subprocess
import sys
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from eval.vio_live.camera import LiveCamera
from eval.vio_render.euroc import stamp_ns
from eval.vio_render.trajectory import rot_from_quat
from sim2real.estimate_bridge.camera import (
    FIX_ROW,
    IMU,
    IMU_ROW,
    POSE_ROW,
    SOCKET,
    CameraLink,
    read_exactly,
)
from training.runlib import load_yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG = REPO_ROOT / "eval/configs/vio_live.yaml"
IMU_HZ = 250.0  # the x500 model's
BODY_UP_M = 0.24  # base_link above the model frame (envs/structure_hold/airframes.py)
FLYING_M = 0.05  # off the ground: the propellers shake the IMU
RESTART_S = 3.0  # a restarted tracker gets its first picture this long after the old one's last


class WallFrame:
    """Gazebo's world and the drawn scene's: the wall at x = 0 with the drone on its -x side,
    heights as they are."""

    def __init__(self, point: tuple[float, ...], normal_toward: tuple[float, ...]):
        x = np.array([normal_toward[0], normal_toward[1], 0.0])
        x /= np.linalg.norm(x)
        self.rot = np.stack([x, np.cross([0.0, 0.0, 1.0], x), [0.0, 0.0, 1.0]])
        self.origin = np.array([point[0], point[1], 0.0])

    def pos(self, p: np.ndarray) -> np.ndarray:
        return self.rot @ (p - self.origin)

    def back(self, p: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return self.rot.T @ p + self.origin, self.rot.T @ v


class Tracker:
    """Messages in, fixes out; no sockets here, so a test can feed it."""

    def __init__(self, link: CameraLink, params: dict[str, Any], seed: int, cam: Any = None,
                 folder: Path | None = None, program: Path | None = None, name: str = ""):
        self.cam = cam if cam is not None else LiveCamera(
            params, link.condition, seed, 1.0 / IMU_HZ, folder, program, name)
        self.frame = WallFrame(link.wall_point, link.wall_normal_toward)
        self.period = 1.0 / float(params.get("camera_hz", 20.0))
        self.rest_s = float(params.get("rest_s", 3.0))
        self.zero = link.clock_zero_s
        self.gyro = np.zeros(3)
        self.poses: list[tuple[float, np.ndarray, np.ndarray]] = []
        self.start: tuple[float, np.ndarray, np.ndarray] | None = None
        self.pictures = 0
        self.pending: float | None = None
        self.last_imu = -math.inf
        self.lined_up = False
        self.restart_s = link.restart_at_s or math.inf
        self.stopped = False
        self.rest_from = 0.0  # when the running tracker got its first picture

    def imu(self, t: float, gyro: np.ndarray, accel: np.ndarray) -> list[tuple[float, ...]]:
        flying = bool(self.poses) and self.poses[-1][1][2] > self.start[1][2] + FLYING_M
        self.gyro = gyro
        self.cam.imu(stamp_ns(t), gyro, accel, flying)
        self.last_imu = t
        return self._answers()

    def pose(self, t: float, pos: np.ndarray, quat: np.ndarray) -> list[tuple[float, ...]]:
        rot_w = rot_from_quat(quat[None])[0]
        body = self.frame.pos(pos + rot_w @ np.array([0.0, 0.0, BODY_UP_M]))
        rot = self.frame.rot @ rot_w
        self.poses = [*self.poses[-1:], (t, body, rot)]
        if self.start is None:
            self.start = self.poses[0]
        out = []
        while len(self.poses) == 2 and (tp := self._next_picture()) <= t + 1e-9:
            out += self._answers()  # one picture at a time
            if self.pending is not None:
                break  # no IMU sample since: the next pose draws it
            if tp - self.start[0] >= self.restart_s:
                self.cam.stop()
                self.restart_s, self.lined_up, self.stopped = math.inf, False, True
                self.rest_from = tp - self.start[0] + RESTART_S
            if tp - self.start[0] < self.rest_from:
                self.pictures += 1
                continue
            if self.stopped:
                self.cam.start()
                self.stopped, self.last_imu = False, -math.inf  # it has seen no sample yet
            p, r = self._between(tp)
            self.cam.picture(stamp_ns(tp), tp - self.start[0] - self.zero, self.pictures, p, r,
                             self.gyro)
            self.pending, self.seen = tp, (p, r)
            self.pictures += 1
            out += self._answers()
        return out

    def _next_picture(self) -> float:
        return self.start[0] + (self.pictures + 1) * self.period

    def _between(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """The pose at ``t`` between the last two samples, 20 ms apart."""
        (t0, p0, r0), (t1, p1, r1) = self.poses
        a = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
        u, _, vt = np.linalg.svd((1 - a) * r0 + a * r1)
        return (1 - a) * p0 + a * p1, u @ vt

    def _answers(self) -> list[tuple[float, ...]]:
        if self.pending is None or self.last_imu <= self.pending + 0.004:
            return []
        t, self.pending = self.pending, None
        got = self.cam.answer(stamp_ns(t))
        if not self.lined_up:
            if t - self.start[0] >= self.rest_from + self.rest_s:
                self.cam.line_up(got, *self.seen)
                self.lined_up = True
            return []
        p, v = self.frame.back(*self.cam.fix(got))
        return [(t, p[0], p[1], p[2] - BODY_UP_M, *v)]


def serve(folder: Path) -> int:
    profile = yaml.safe_load((folder / "estimate_config.yaml").read_text())
    link = CameraLink.from_dict(profile["camera"])
    params = {**load_yaml(CONFIG)["params"], **link.params}
    program = Path(params["program"])
    program = program if program.is_absolute() else REPO_ROOT / program
    os.chdir(folder)  # a socket's path may not be longer than about 100 letters
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    listener.bind(SOCKET)
    listener.listen(1)
    tracker = Tracker(link, params, int(profile["seed"]), None, folder / "camera", program,
                      f"vio-live-{folder.name}")
    print("camera server: waiting for the bridge", flush=True)
    sock, _ = listener.accept()
    busy = 0.0
    try:
        while (kind := read_exactly(sock, 1)) is not None:
            shape = IMU_ROW if kind == IMU else POSE_ROW
            row = read_exactly(sock, shape.size)
            if row is None:
                break
            began = time.monotonic()
            t, *v = shape.unpack(row)
            a, b = np.array(v[:3]), np.array(v[3:])
            for fix in (tracker.imu if kind == IMU else tracker.pose)(t, a, b):
                sock.sendall(FIX_ROW.pack(*fix))
            busy += time.monotonic() - began
    except (BrokenPipeError, ConnectionResetError):
        pass  # the flight is over
    finally:
        tracker.cam.close()
        said = {"pictures": tracker.pictures, "lined_up": tracker.lined_up,
                "ms_per_picture": round(1000 * busy / max(tracker.pictures, 1), 1)}
        (folder / "camera_server.json").write_text(json.dumps(said) + "\n")
    return 0


@contextlib.contextmanager
def camera_server(profile: Any, out: Path) -> Iterator[None]:
    """The server beside one flight, for a profile with a camera; nothing for any other."""
    if profile.camera is None:
        yield
        return
    out = Path(out).resolve()
    log = open(out / "camera_server.log", "w")
    proc = subprocess.Popen(
        [sys.executable, "-m", "eval.vio_live.server", "--folder", str(out)], cwd=REPO_ROOT,
        stdout=log, stderr=subprocess.STDOUT, env={**os.environ, "OMP_NUM_THREADS": "1"})
    try:
        end = time.monotonic() + 60.0
        while not (out / SOCKET).exists():
            if proc.poll() is not None or time.monotonic() > end:
                raise RuntimeError(f"the camera server did not start (see {log.name})")
            time.sleep(0.1)
        yield
    finally:
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=30)
        log.close()
        (out / SOCKET).unlink(missing_ok=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--folder", type=Path, required=True)
    sys.exit(serve(ap.parse_args().folder.resolve()))
