"""pass_flight.py's reset following: the path moves with EKF2's own position jumps only."""

from types import SimpleNamespace

import pytest

pytest.importorskip("pymavlink")

from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

from sim2real.px4.pass_flight import PassVehicle, ResetFollower  # noqa: E402


def test_the_path_moves_by_the_jump_and_not_by_the_flight():
    f = ResetFollower()
    f.sample(3, (0.0, 0.0, -2.5))
    f.sample(3, (0.4, 0.0, -2.5))  # moved, no reset
    assert f.shift == [0.0, 0.0, 0.0] and f.resets == 0
    f.sample(4, (0.4, 2.5, -2.5))
    assert f.shift == pytest.approx([0.0, 2.5, 0.0]) and f.resets == 1
    f.sample(4, (0.4, 2.6, -2.5))
    f.sample(5, (0.0, 2.6, -2.5))
    assert f.shift == pytest.approx([-0.4, 2.5, 0.0]) and f.resets == 2


def test_a_velocity_or_heading_reset_leaves_the_path_alone():
    f = ResetFollower()
    f.sample(1, (0.0, 0.0, -2.5))
    f.sample(2, (0.015, 0.0, -2.5))
    assert f.shift == [0.0, 0.0, 0.0] and f.resets == 0


def test_the_vios_own_odometry_is_not_ekf2s():
    """PX4 forwards the bridge's ODOMETRY to the flight script beside its own. Taking the two
    for one stream read every sample as a reset, and tuned PX4 flew off (seen in Gazebo)."""
    v = PassVehicle.__new__(PassVehicle)
    v.follower = ResetFollower()

    def odometry(source: int, counter: int, x: float) -> SimpleNamespace:
        return SimpleNamespace(get_type=lambda: "ODOMETRY", estimator_type=source,
                               reset_counter=counter, x=x, y=0.0, z=-2.5)

    for x in (0.0, 0.01, 0.02):
        v._handle(odometry(mavlink.MAV_ESTIMATOR_TYPE_AUTOPILOT, 4, x))
        v._handle(odometry(mavlink.MAV_ESTIMATOR_TYPE_VIO, 0, x + 0.3))
    assert v.follower.resets == 0 and v.follower.shift == [0.0, 0.0, 0.0]
    v._handle(odometry(mavlink.MAV_ESTIMATOR_TYPE_AUTOPILOT, 5, 1.02))
    assert v.follower.resets == 1 and v.follower.shift == pytest.approx([1.0, 0.0, 0.0])
