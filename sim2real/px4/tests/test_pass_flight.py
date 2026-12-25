"""pass_flight.py's reset following: the path moves with EKF2's own position jumps only."""

import pytest

pytest.importorskip("pymavlink")

from sim2real.px4.pass_flight import ResetFollower  # noqa: E402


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
