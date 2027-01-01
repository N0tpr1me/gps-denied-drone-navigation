"""The live camera estimator (eval/vio_live): what it sends a tracker adds up to the flight, and
what comes back reaches the fusion late, in the world's frame. A stand-in tracker that is always
right takes Basalt's place, so no Docker is needed."""

from __future__ import annotations

import math

import numpy as np
import pytest
import torch
import yaml

from envs.structure_hold.config import StructureHoldConfig
from envs.structure_hold.env import StructureHoldEnv
from eval.gate1 import CascadedPd, make_factory
from eval.vio_live import camera
from eval.vio_live import estimator as live
from eval.vio_live.fly import table
from eval.vio_render.trajectory import quat_from_rot, rot_from_quat

QUIET = dict(accel_noise_density=0.0, gyro_noise_density=0.0, accel_bias_walk=0.0,
             gyro_bias_walk=0.0, accel_bias_std=0.0, gyro_bias_std=0.0, vib_accel_rms=0.0,
             vib_gyro_rms=0.0)
PARAMS = {"rig": {"width": 64, "height": 48}, "imu": QUIET, "rest_s": 0.5,
          "scene": {"kind": "wall", "texels_per_m": 16.0, "floor_z_m": 0.0},
          "calib_error": {"time_offset_ms": 2.0}}
YAW = 0.7  # the tracker's own heading zero


class Perfect:
    """Answers with the true pose, in a frame of its own turned by ``YAW``."""

    def __init__(self, *_args, **_kw):
        self.imus, self.frames = [], []
        self.truth = None

    def imu(self, t_ns, gyro, accel):
        self.imus.append((t_ns, gyro, accel))

    def frame(self, t_ns, left, right):
        assert left.shape == (48, 64) and left.dtype == np.uint8
        self.frames.append((t_ns, *self.truth()))

    def pose(self, t_ns):
        assert self.imus[-1][0] > t_ns  # Basalt waits for an IMU sample later than the picture
        stamp, pos, vel, rot = self.frames[-1]
        assert stamp == t_ns
        c, s = math.cos(YAW), math.sin(YAW)
        r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return np.concatenate([r @ (pos - 5.0), quat_from_rot((r @ rot)[None])[0], r @ vel])


def fly_300(monkeypatch, tmp_path, tracker=Perfect, **params):
    monkeypatch.setattr(camera, "BasaltLive", tracker)
    cfg = StructureHoldConfig.from_dict({
        "airframe": "gz_x500", "hold_distance": 1.5, "episode_length_s": 4.0,
        "fusion": {"enabled": True, "vision_rate_hz": 20.0, "ev_delay_s": 0.1,
                   "height_source": "baro"}})
    env = StructureHoldEnv(cfg, num_envs=1, seed=3, device="cpu")
    est = live.LiveEstimator(env, {**PARAMS, **params}, {"name": "clear"}, 3, tmp_path,
                             tmp_path / "x", "t")
    est.cam.vio.truth = lambda: (est.pos, est.vel, est.rot)
    env.estimator = est
    env.reset()
    ctl = CascadedPd(env)
    obs, _ = env.get_observations()
    states = [est._truth()]
    for _ in range(300):
        obs, *_ = env.step(ctl(obs))
        states.append(est._truth())
    return env, est, states


@pytest.fixture
def flown(monkeypatch, tmp_path):
    return fly_300(monkeypatch, tmp_path)


class Sliding(Perfect):
    """A tracker that slides off by 0.2 m/s once it has started."""

    def pose(self, t_ns):
        out = super().pose(t_ns)
        out[0] += 0.2 * max(t_ns - self.imus[0][0] - 6e8, 0.0) * 1e-9
        return out


def test_with_the_loop_open_the_drone_does_not_follow_the_tracker(monkeypatch, tmp_path):
    end, fed = {}, {}
    for name, open_loop in (("closed", False), ("open", True)):
        env, est, states = fly_300(monkeypatch, tmp_path, Sliding, open_loop=open_loop)
        trace = np.array(est.log)
        off = trace[est.delay:, 4:7] - trace[: -est.delay, 1:4]
        assert np.linalg.norm(off[-1]) == pytest.approx(0.58, abs=0.08)  # both see it slide
        end[name] = states[-1][0]
        fed[name] = env.estimator.now[0] - trace[-est.delay - 1, 1:4]
    assert np.linalg.norm(end["closed"] - end["open"]) > 0.15
    assert np.linalg.norm(fed["open"]) < 0.05 < 0.4 < np.linalg.norm(fed["closed"])


def test_the_imu_adds_up_to_the_flight(flown):
    env, est, states = flown
    imus = est.cam.vio.imus[-300:]
    dt = env.dt
    pos, vel, rot = (x.copy() for x in states[0])
    g = np.array([0.0, 0.0, live.G])
    for _, gyro, accel in imus:
        # As Basalt integrates it: the acceleration in the attitude half way through the step.
        half = live._half(_turn(gyro * dt))
        acc = rot @ half @ accel - g
        pos = pos + vel * dt + 0.5 * acc * dt * dt
        vel = vel + acc * dt
        rot = rot @ _turn(gyro * dt)
    assert vel == pytest.approx(states[-1][1], abs=1e-3)
    assert pos == pytest.approx(states[-1][0], abs=0.01)
    assert rot == pytest.approx(states[-1][2], abs=1e-3)


def _turn(w: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    q = np.concatenate([[math.cos(th / 2)], math.sin(th / 2) * w / th])
    return rot_from_quat(q[None])[0]


def test_a_right_tracker_comes_back_late_and_in_the_world(flown):
    _, est, _ = flown
    trace = np.array(est.log)
    late = est.delay
    assert late == 10
    # Every fix is the truth of a picture taken 0.1 to 0.15 s before (20 Hz pictures).
    truth, fix = trace[:, 1:4], trace[:, 4:7]
    for k in range(40, 300, 7):
        near = np.linalg.norm(truth[k - late - 5 : k - late + 1] - fix[k], axis=1)
        assert near.min() < 1e-6


def test_one_picture_every_twentieth_of_a_second(flown):
    _, est, _ = flown
    stamps = np.array([f[0] for f in est.cam.vio.frames])
    assert np.all(np.diff(stamps) == 50_000_000)
    assert len(stamps) == (50 + 300) // 5


def test_the_config_flies_v24_and_the_pd_on_the_same_thing():
    cfg = yaml.safe_load(open("eval/configs/vio_live.yaml"))["params"]
    assert [c["name"] for c in cfg["controllers"]] == ["v24", "pd"]
    env = StructureHoldEnv(StructureHoldConfig.from_dict(cfg["env"]), num_envs=1, seed=1,
                           device="cpu")
    assert env.dt == pytest.approx(0.01)
    assert make_factory(cfg["controllers"][1], "cpu") is CascadedPd
    assert torch.isfinite(env.get_observations()[0]).all()


def test_the_table_has_a_row_per_scene_and_controller():
    row = dict(crash=False, p95_m=0.1, fix_error_max_m=0.2, worst_toward_surface_m=0.1)
    rows = [dict(row, condition=c, controller=k) for c in ("clear", "wet") for k in ("v24", "pd")]
    assert table(rows).count("\n") == 5
