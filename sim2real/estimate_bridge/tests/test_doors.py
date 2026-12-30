"""Doors on the barometer (doors.py)."""

import pytest

from sim2real.estimate_bridge.config import EstimateProfile, load_profile
from sim2real.estimate_bridge.doors import M_PER_HPA, QNH_HPA, Doors, qnh_hpa


def px4_altitude(pressure_pa: float, qnh: float) -> float:
    """PX4 v1.17 lib/atmosphere getAltitudeFromPressure."""
    t1, a, g, r = 288.15, -6.5 / 1000.0, 9.80665, 287.1
    p1, p = qnh * 100 / 1000.0, pressure_pa / 1000.0
    return ((p / p1) ** (-(a * r) / g) * t1 - t1) / a


def test_px4_reads_the_step_from_the_sea_level_pressure():
    for ground_pa in (101325.0, 95600.0):  # sea level, and the worlds' 488 m
        read = px4_altitude(ground_pa, qnh_hpa(1.0)) - px4_altitude(ground_pa, QNH_HPA)
        assert read == pytest.approx(1.0, abs=0.02)
    assert pytest.approx(8.3, abs=0.2) == M_PER_HPA


def test_steps_add_up_and_repeat_with_the_seed():
    steps = Doors().building(3)
    assert steps.height_error_m(9.9) == 0.0
    late = steps.height_error_m(69.9)
    assert len(steps.steps) == 3 and all(0.2 <= abs(s) <= 1.0 for s in steps.steps)
    assert late == pytest.approx(sum(steps.steps), abs=0.01)
    assert steps.height_error_m(11.0) == pytest.approx(steps.steps[0] * 0.632, abs=0.001)
    assert Doors().building(3).height_error_m(69.9) == late
    assert Doors().building(4).height_error_m(69.9) != late


def test_profiles_carry_the_doors():
    for name in ("doors_at_engage", "doors_at_hover"):
        prof = load_profile(name)
        assert prof.doors == Doors()
        assert EstimateProfile.from_dict(prof.to_dict()) == prof
    assert load_profile("vio_at_engage").doors is None
    with pytest.raises(ValueError):
        Doors.from_dict({"every": 3})


def test_named_doors_go_where_they_are_told():
    d = Doors.from_dict({"tau_s": 0.2, "steps": [[3.0, 0.6], [8.0, -0.6]]})
    assert Doors.from_dict(d.to_dict()) == d
    steps = d.building(1)
    assert steps.height_error_m(2.9) == 0.0
    assert steps.height_error_m(7.0) == pytest.approx(0.6, abs=1e-3)
    assert steps.height_error_m(12.0) == pytest.approx(0.0, abs=1e-3)
    with pytest.raises(ValueError):
        Doors(steps=((-1.0, 0.5),))
