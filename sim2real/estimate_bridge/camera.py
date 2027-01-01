"""The bridge's end of a live camera tracker (docs/camera-live.md, ``eval/vio_live/server.py``).

A profile with a ``camera`` block sends PX4 no made-up estimate: the drone's true pose and Gazebo's
IMU go to the camera server on the host through a socket in the flight's folder, the server draws
the pictures and runs Basalt on them, and its fix comes back to be sent to EKF2 ``delay_s`` of
simulated time after the picture. The simulation runs at ``sim_speed`` of real time so that the
server keeps up; a fix that still comes later than ``delay_s`` is sent when it comes and counted.

The block names the ``condition`` (``eval/vio_render/degrade.py``) and, under ``params``, anything
of ``eval/configs/vio_live.yaml`` that differs. The runner adds the wall.

This side needs nothing beyond NumPy: it runs in the SITL image.
"""

from __future__ import annotations

import queue
import socket
import struct
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

SOCKET = "camera.sock"  # in the flight's folder
IMU, POSE = b"I", b"P"
IMU_ROW = struct.Struct("<7d")  # t, gyro, accel (body, FLU)
POSE_ROW = struct.Struct("<8d")  # t, position (ENU), quaternion w x y z
FIX_ROW = struct.Struct("<7d")  # t of the picture, position, velocity (ENU)


@dataclass(frozen=True)
class CameraLink:
    condition: dict[str, Any] = field(default_factory=lambda: {"name": "clear"})
    delay_s: float = 0.1
    sim_speed: float = 0.25
    clock_zero_s: float = 35.0  # the condition's clock starts this long after the first sample,
    # about when the hold does
    params: dict[str, Any] = field(default_factory=dict)
    restart_at_s: float = 0.0  # the pilot restarts the tracker this long after the first pose
    wall_point: tuple[float, float, float] | None = None  # set by the runner
    wall_normal_toward: tuple[float, float, float] | None = None

    def __post_init__(self) -> None:
        if "name" not in self.condition:
            raise ValueError("camera condition needs a name")
        if not 0.0 < self.sim_speed <= 1.0:
            raise ValueError("camera sim_speed must be in (0, 1]")
        if not self.delay_s > 0:
            raise ValueError("camera delay_s must be positive")
        if not self.restart_at_s >= 0:
            raise ValueError("camera restart_at_s must be >= 0")

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> CameraLink:
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown camera keys: {sorted(unknown)}")
        d = dict(d)
        for k in ("wall_point", "wall_normal_toward"):
            if d.get(k) is not None:
                d[k] = tuple(float(v) for v in d[k])
        return cls(**d)

    def to_dict(self) -> dict[str, Any]:
        out = dict(self.__dict__)
        for k in ("wall_point", "wall_normal_toward"):
            out[k] = None if out[k] is None else list(out[k])
        return out


def read_exactly(sock: socket.socket, n: int) -> bytes | None:
    """``n`` bytes, or None when the other end has closed."""
    out = b""
    while len(out) < n:
        got = sock.recv(n - len(out))
        if not got:
            return None
        out += got
    return out


class CameraClient:
    """The socket, a reader of the fixes, and the log ``camera.csv``: one row per fix sent."""

    def __init__(self, link: CameraLink, folder: Path):
        self.link = link
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 21)
        self.sock.connect(str(Path(folder) / SOCKET))
        self.lock = threading.Lock()
        self.fixes: queue.Queue = queue.Queue()
        self.waiting: tuple[float, ...] | None = None
        self.sent = self.late = 0
        self.log = open(Path(folder) / "camera.csv", "w")
        self.log.write("t,t_picture,ex,ey,ez,evx,evy,evz\n")
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        while (row := read_exactly(self.sock, FIX_ROW.size)) is not None:
            self.fixes.put(FIX_ROW.unpack(row))

    def _send(self, kind: bytes, row: bytes) -> None:
        with self.lock:
            self.sock.sendall(kind + row)

    def imu(self, t: float, gyro: tuple[float, ...], accel: tuple[float, ...]) -> None:
        self._send(IMU, IMU_ROW.pack(t, *gyro, *accel))

    def pose(self, t: float, pos: tuple[float, ...], quat: tuple[float, ...]) -> None:
        self._send(POSE, POSE_ROW.pack(t, *pos, *quat))

    def due(self, t: float, tick_s: float) -> tuple[np.ndarray, np.ndarray] | None:
        """The newest fix whose picture is ``delay_s`` old at ``t``: position and velocity, ENU."""
        out = None
        while True:
            if self.waiting is None:
                try:
                    self.waiting = self.fixes.get_nowait()
                except queue.Empty:
                    break
            if self.waiting[0] + self.link.delay_s > t + 1e-6:
                break
            out, self.waiting = self.waiting, None
            if t - out[0] - self.link.delay_s > tick_s + 1e-6:
                self.late += 1
        if out is None:
            return None
        self.sent += 1
        self.log.write(",".join(f"{v:.6f}" for v in (t, *out)) + "\n")
        return np.array(out[1:4]), np.array(out[4:7])

    def close(self) -> None:
        self.log.close()
        self.sock.close()
