"""Talk to ``basalt_live`` (``basalt_live.cpp``): IMU samples and pictures in, a pose per picture
back, over the pipes of a container."""

from __future__ import annotations

import json
import queue
import struct
import subprocess
import threading
from pathlib import Path

import numpy as np

from eval.vio_render.euroc import BASALT_CONFIG


class BasaltLive:
    """One running tracker. ``folder`` holds the compiled program and gets the two settings
    files and the log."""

    def __init__(self, folder: Path, program: Path, calib: dict, name: str,
                 image: str = "dronenav-basalt", docker: str = "docker"):
        folder = Path(folder).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "basalt_calib.json").write_text(json.dumps(calib))
        (folder / "basalt_config.json").write_text(json.dumps({"value0": BASALT_CONFIG}))
        self.name, self.docker = name, docker.split()
        self._log = open(folder / "basalt.log", "w")
        self.proc = subprocess.Popen(
            [*self.docker, "run", "-i", "--rm", "--name", name, "--entrypoint", "/live/basalt_live",
             "-v", f"{Path(program).resolve().parent}:/live:ro", "-v", f"{folder}:/data:ro", image,
             "/data/basalt_calib.json", "/data/basalt_config.json"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._log)
        self._poses: queue.Queue = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        size = 8 + 80
        while True:
            row = self.proc.stdout.read(size)
            if len(row) < size:
                self._poses.put(None)
                return
            t_ns, *v = struct.unpack("<q10d", row)
            self._poses.put((t_ns, np.array(v)))

    def imu(self, t_ns: int, gyro: np.ndarray, accel: np.ndarray) -> None:
        self.proc.stdin.write(b"I" + struct.pack("<q6d", t_ns, *gyro, *accel))

    def frame(self, t_ns: int, left: np.ndarray, right: np.ndarray) -> None:
        self.proc.stdin.write(b"F" + struct.pack("<q", t_ns) + left.tobytes() + right.tobytes())

    def pose(self, t_ns: int, timeout_s: float = 60.0) -> np.ndarray | None:
        """The pose for the picture stamped ``t_ns`` (position, quaternion w x y z, velocity), once
        an IMU sample later than it has been sent; None if the tracker gave none for it."""
        self.proc.stdin.flush()
        while True:
            got = self._poses.get(timeout=timeout_s)
            if got is None:
                raise RuntimeError(f"basalt_live stopped (see {self._log.name})")
            if got[0] == t_ns:
                return got[1]
            if got[0] > t_ns:
                raise RuntimeError(f"pose for {got[0]} while waiting for {t_ns}")

    def close(self) -> None:
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=20)
        except (OSError, subprocess.TimeoutExpired):
            subprocess.run([*self.docker, "kill", self.name], capture_output=True, check=False)
            self.proc.wait(timeout=20)
        self._log.close()
