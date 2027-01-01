"""A live camera in a Gazebo flight: the bridge's end (``camera.py``) and the server's
(``eval/vio_live/server.py``), with a stand-in tracker that is always right."""

from __future__ import annotations

import dataclasses
import math
import socket

import numpy as np
import pytest

from eval.vio_live.server import BODY_UP_M, Tracker, WallFrame
from eval.vio_render.trajectory import rot_from_quat
from sim2real.estimate_bridge.camera import FIX_ROW, SOCKET, CameraClient, CameraLink
from sim2real.estimate_bridge.config import EstimateProfile, load_profile
from sim2real.gazebo.scenario import load_scenario

LINK = CameraLink(wall_point=(2.0, -1.0, 0.0), wall_normal_toward=(0.0, 1.0, 0.0))


def quat(yaw: float, pitch: float = 0.0) -> np.ndarray:
    cy, sy, cp, sp = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2),
                      math.sin(pitch / 2))
    return np.array([cy * cp, -sy * sp, cy * sp, sy * cp])


class PerfectCamera:
    """Answers with the pose its picture was drawn from."""

    def __init__(self):
        self.pictures, self.imus, self.lined, self.restarts, self.up = [], [], None, 0, True

    def stop(self):
        self.up = False

    def start(self):
        self.restarts, self.up, self.imus = self.restarts + 1, True, []  # it has seen nothing

    def imu(self, t_ns, gyro, accel, flying):
        if self.up:
            self.imus.append((t_ns, flying))

    def picture(self, t_ns, t, number, pos, rot, gyro):
        assert self.up
        self.pictures.append((t_ns, t, number, pos, rot))

    def answer(self, t_ns):
        assert self.pictures[-1][0] == t_ns and self.imus[-1][0] > t_ns
        return np.concatenate([self.pictures[-1][3], [1, 0, 0, 0], [0.5, 0.0, 0.25]])

    def line_up(self, pose, pos, rot):
        self.lined = pos

    def fix(self, pose):
        return pose[:3], pose[7:]


def fly(seconds: float = 6.0, link: CameraLink = LINK) -> tuple[PerfectCamera, list, list]:
    """The bridge's two streams, Gazebo's rates: IMU 250 Hz, poses 50 Hz; off after 4 s."""
    cam = PerfectCamera()
    tr = Tracker(link, {"rest_s": 3.0, "camera_hz": 20.0}, 1, cam)
    fixes, truth = [], []
    for k in range(int(seconds * 250)):
        t = 10.0 + k * 0.004
        fixes += tr.imu(t, np.zeros(3), np.array([0, 0, 9.8]))
        if k % 5 == 0:
            pos = np.array([1.0 + 0.1 * (t - 10), -2.0, max(0.0, 0.5 * (t - 14.0))])
            truth.append((t, *pos))
            fixes += tr.pose(t, pos, quat(math.pi / 2))
    return cam, fixes, truth


def test_pictures_come_at_twenty_a_second_from_between_the_samples():
    cam, _, _ = fly()
    stamps = np.array([p[0] for p in cam.pictures])
    assert np.all(np.diff(stamps) == 50_000_000)
    assert [p[2] for p in cam.pictures] == list(range(len(stamps)))
    # Drone 1 m from a wall to the north: 1 m on the -x side, sideways motion along -y.
    first, later = cam.pictures[0], cam.pictures[40]
    assert first[3][0] == pytest.approx(-1.0) and first[3][2] == pytest.approx(BODY_UP_M)
    assert first[4] == pytest.approx(np.eye(3), abs=1e-9)
    assert later[3][1] - first[3][1] == pytest.approx(-0.1 * 2.0, abs=1e-9)
    # The scene's clock is at zero when the hold is about to start.
    assert first[1] == pytest.approx(0.05 - LINK.clock_zero_s)


def test_fixes_come_back_in_gazebos_world_after_the_rest():
    cam, fixes, truth = fly()
    truth = np.array(truth)
    assert fixes[0][0] > 13.0 - 1e-6 and cam.lined is not None
    for t, x, y, z, vx, vy, vz in fixes:
        assert (x, y, z) == pytest.approx(
            [np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2, 3)], abs=6e-3)
        assert (vx, vy, vz) == pytest.approx((0.0, 0.5, 0.25))
    # The propellers shake the IMU only once the drone has left the ground.
    flying = [f for _, f in cam.imus]
    assert not any(flying[: 4 * 250]) and all(flying[-250:])


def test_a_restarted_tracker_is_silent_long_enough_and_lined_up_again():
    cam, fixes, _ = fly(20.0, dataclasses.replace(LINK, restart_at_s=8.03))
    t = np.array([f[0] for f in fixes])
    k = int(np.argmax(np.diff(t)))
    assert cam.restarts == 1 and t[k] == pytest.approx(18.0)
    # Over the 5 s of silence PX4's module takes for a restart (StillFix in Watchdog.hpp).
    assert t[k + 1] - t[k] == pytest.approx(6.05, abs=0.06) and t[-1] > 29.9
    assert cam.lined[1] == pytest.approx(-(t[k + 1] - 10.0 - 0.05) * 0.1 + 1.0, abs=0.01)
    assert fly(6.0)[0].restarts == 0


def test_wall_frame_there_and_back():
    f = WallFrame((3.0, 1.0, 0.0), (0.6, 0.8, 0.0))
    p, v = np.array([1.0, 2.0, 3.0]), np.array([0.1, 0.2, 0.3])
    q, w = f.back(f.pos(p), f.rot @ v)
    assert q == pytest.approx(p) and w == pytest.approx(v)
    assert f.pos(np.array([3.0, 1.0, 0.0]) - 2.0 * np.array([0.6, 0.8, 0.0]))[0] == \
        pytest.approx(-2.0)
    assert np.linalg.det(f.rot) == pytest.approx(1.0)
    assert rot_from_quat(quat(0.3)[None])[0][0, 0] == pytest.approx(math.cos(0.3))


def test_a_fix_goes_out_when_its_picture_is_old_enough(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(SOCKET)
    server.listen(1)
    client = CameraClient(LINK, tmp_path)
    other, _ = server.accept()
    for t in (1.0, 1.05, 1.1):
        other.sendall(FIX_ROW.pack(t, t, 0, 0, 0, 0, 0))
    while client.fixes.qsize() < 3:
        pass
    assert client.due(1.08, 0.02) is None
    assert client.due(1.10, 0.02)[0][0] == 1.0 and client.late == 0
    assert client.due(1.12, 0.02) is None
    # Two came due at once: the newer one goes, and the older was late.
    assert client.due(1.21, 0.02)[0][0] == 1.1 and client.late == 1
    client.close()
    other.close()
    server.close()
    assert len((tmp_path / "camera.csv").read_text().splitlines()) == 3


def test_profile_round_trip_and_what_it_refuses():
    prof = load_profile("camera_wet").with_wall(load_scenario("wall1m_wind_4ms"))
    assert prof.sim_speed == 0.15 and prof.camera.wall_point == (0.0, 0.0, 0.0)
    assert EstimateProfile.from_dict(prof.to_dict()) == prof
    assert load_profile("camera_clear").sim_speed == 0.25
    assert load_profile("vio_at_engage").sim_speed == 1.0
    with pytest.raises(ValueError, match="own mistakes"):
        freeze = {"kind": "freeze", "at_s": 5.0, "duration_s": 2.0}
        EstimateProfile.from_dict({"name": "x", "camera": {}, "field_faults": [freeze]})
    with pytest.raises(ValueError, match="unknown camera keys"):
        CameraLink.from_dict({"colour": True})
