"""The scorer of the failsafe flights (run_failsafe.py) on made-up paths."""

import math

import numpy as np
import pytest

from eval.metrics import Surface, Trace
from sim2real.px4.run_failsafe import score

WALL = Surface([1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
DECK = Surface([0.0, 0.0, 4.0], [0.0, 0.0, 1.0])
EVENT = 30.0


def flight(after):
    """On the ground, a hold at 2.5 m, then ``after(seconds since the event)`` -> x, y, z."""
    t = np.arange(0.0, 60.0, 0.1)
    pos = np.array([[0.0, 0.0, 0.0] if ti < 5 else [0.0, 0.0, 2.5] if ti < EVENT
                    else after(ti - EVENT) for ti in t])
    return Trace(t=t, pos=pos, pos_sp=np.array([0.0, 0.0, 2.5]))


def test_landing_straight_down_is_clean():
    seq = [{"t": 10.0, "mode": "Hold"}, {"t": 30.5, "mode": "Hold"}, {"t": 35.5, "mode": "Land"}]
    row = score(flight(lambda s: [0.0, 0.0, max(2.5 - 0.5 * s, 0.0)]), EVENT, WALL, None, seq)
    assert row["landed"] and not row["contact"]
    assert row["min_clearance_m"] == pytest.approx(1.0)
    assert row["max_climb_m"] == 0.0 and row["down_after_s"] == pytest.approx(4.5, abs=0.2)
    assert [m["mode"] for m in row["modes"]] == ["Hold", "Land"]
    assert row["modes"][1]["after_s"] == 5.5


def test_drift_into_the_wall_is_a_contact_in_the_air_only():
    in_air = score(flight(lambda s: [min(0.05 * s, 0.7), 0.0, 2.5]), EVENT, WALL, None, [])
    assert in_air["contact"] and not in_air["landed"] and in_air["down_after_s"] is None
    slid = score(flight(lambda s: [0.0, 0.0, 2.5] if s < 1 else [0.7, 0.0, 0.0]),
                 EVENT, WALL, None, [])
    assert not slid["contact"] and slid["landed_clearance_m"] == pytest.approx(0.3)


def test_a_climb_reaches_the_deck():
    row = score(flight(lambda s: [0.0, 0.0, min(2.5 + s, 3.9)]), EVENT, WALL, DECK, [])
    assert row["deck_contact"] and row["max_climb_m"] == pytest.approx(1.4)


def test_home_goes_behind_the_drone():
    # The flight script runs in the SITL image; CI has no pymavlink.
    pytest.importorskip("pymavlink")
    from sim2real.px4.failsafe_flight import EARTH_M_PER_DEG, behind

    lat, lon = behind(47.0, 8.0, math.pi / 2, 12.0)  # facing east, the wall there
    assert lat == pytest.approx(47.0, abs=1e-9)
    assert (8.0 - lon) * EARTH_M_PER_DEG * math.cos(math.radians(47.0)) == pytest.approx(12.0)
