"""The flow sensor the bridge sends in place of the vision stream (flow.py), read back the way
PX4 v1.17's VehicleOpticalFlow reads it."""

from __future__ import annotations

import math

import numpy as np
import pytest

from envs.frames import matrix_to_quat
from sim2real.estimate_bridge.config import EstimateProfile, load_profile
from sim2real.estimate_bridge.flow import FlowSensor
from sim2real.estimate_bridge.run_estimate import DEFAULT_PARAMS, px4_params_for, source_fused

CLEAN = {"noise_rad_s": 0.0, "scale_std": 0.0, "bias_rad_s": 0.0, "range_noise_m": 0.0}
DT = 0.02


def px4_velocity(f) -> np.ndarray:
    """VehicleOpticalFlow.cpp: flow_compensated = -flow - (-angle), then the FRD velocity."""
    comp = (f.angle[:2] - f.flow) / f.dt
    return np.array([-f.range_m * comp[1], f.range_m * comp[0]])


def rot(yaw: float, pitch: float, roll: float) -> np.ndarray:
    cy, sy, cp, sp, cr, sr = (g(a) for a in (yaw, pitch, roll) for g in (math.cos, math.sin))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def fly(unit, vel, r_of_t, steps=50, z=2.0, t_rel=None):
    out = []
    for k in range(steps):
        t = 10.0 + k * DT
        out.append(unit.update(t, np.array([1.0, 2.0, z]) + np.asarray(vel) * k * DT,
                               matrix_to_quat(r_of_t(k * DT)), t_rel))
    return [f for f in out if f is not None]


def test_the_speed_comes_back() -> None:
    vel = np.array([0.6, -0.3, 0.0])
    r = rot(0.7, 0.05, -0.08)
    f = fly(FlowSensor.from_dict(CLEAN).unit(1), vel, lambda t: r)
    want = (r.T @ vel) * np.array([1.0, -1.0, -1.0])
    np.testing.assert_allclose(px4_velocity(f[-1]), want[:2], atol=1e-3)
    assert f[-1].range_m == pytest.approx(2.0 / r[2, 2], abs=1e-6)


def test_turning_on_the_spot_is_no_speed() -> None:
    f = fly(FlowSensor.from_dict(CLEAN).unit(1), [0, 0, 0],
            lambda t: rot(0.4 * t, 0.2 * math.sin(6 * t), 0.15 * math.cos(5 * t)))
    assert max(np.abs(px4_velocity(x)).max() for x in f) < 1e-3
    # FRD: a nose going down is a negative turn about y, FLU a positive one.
    down = fly(FlowSensor.from_dict(CLEAN).unit(1), [0, 0, 0], lambda t: rot(0, 0.5 * t, 0))
    assert down[0].angle[1] == pytest.approx(-0.5 * DT, rel=1e-3)


def test_a_blank_floor_and_a_moving_one() -> None:
    blank = FlowSensor.from_dict({**CLEAN, "lost_at_s": [5.0, 2.0]})
    assert fly(blank.unit(1), [1, 0, 0], lambda t: np.eye(3), t_rel=6.0)[0].quality == 0
    assert fly(blank.unit(1), [1, 0, 0], lambda t: np.eye(3), t_rel=7.5)[0].quality > 0
    # The drone takes off from solid ground and is over the water 3 s after the anchor.
    for t_rel, share in ((None, 0.0), (1.5, 0.5), (5.0, 1.0)):
        water = FlowSensor.from_dict({**CLEAN, "floor_mps": [0.0, 0.3]}).unit(1)
        f = fly(water, [0, 0, 0], lambda t: np.eye(3), t_rel=t_rel)
        np.testing.assert_allclose(px4_velocity(f[-1]), [0.0, 0.3 * share], atol=1e-6)  # right


def test_each_flight_draws_its_own_sensor() -> None:
    cfg = FlowSensor(lost_every_s=20.0)
    a, b, c = cfg.unit(3), cfg.unit(3), cfg.unit(4)
    assert a.scale == b.scale != c.scale and a.blank == b.blank != c.blank
    gaps = np.diff([s for s, _ in a.blank])
    assert 15.0 < gaps.mean() < 27.0
    far = fly(FlowSensor.from_dict(CLEAN).unit(1), [0, 0, 0], lambda t: np.eye(3), z=9.0)
    assert far[0].range_m is None


@pytest.mark.parametrize("name", ["flow", "flow_blank", "flow_water"])
def test_flow_profiles(name: str) -> None:
    a, b = load_profile(f"{name}_at_engage"), load_profile(f"{name}_at_hover")
    assert a.flow == b.flow is not None
    assert EstimateProfile.from_dict(a.to_dict()).flow == a.flow
    params = px4_params_for(a, DEFAULT_PARAMS)
    assert params["EKF2_EV_CTRL"] == 0 and params["EKF2_OF_CTRL"] == 1
    assert source_fused(a, {"vision_fused": False, "flow_fused": True})
    assert not source_fused(a, {"vision_fused": True, "flow_fused": True})
    with pytest.raises(ValueError, match="flow goes without"):
        EstimateProfile.from_dict({"name": "x", "flow": {}, "gps": {}})
