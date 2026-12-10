import numpy as np
import pytest

from sim2real.estimate_bridge.config import load_profile
from sim2real.estimate_bridge.glass import Glass


def test_glass_profiles_load_and_round_trip():
    for name in ("glass_at_engage", "glass_behind_at_engage"):
        prof = load_profile(name)
        assert prof.glass is not None and prof.fault_anchor == "engage"
        assert Glass.from_dict(prof.to_dict()["glass"]) == prof.glass


def test_glass_reads_long_for_its_share_of_the_time_in_stretches():
    g = Glass(extra_m=(1.0, 1.0), frac=(0.5, 0.5), dwell_s=0.5)
    face = g.face(seed=3)
    t = np.arange(0.0, 600.0, 0.05)  # 20 Hz for 10 min
    r = np.array([face.reading(1.5, float(x), 12.0) for x in t])
    long = np.isclose(r, 2.5)
    assert np.all(long | np.isclose(r, 1.5))
    assert 0.4 < long.mean() < 0.6
    flips = np.count_nonzero(long[1:] != long[:-1])
    assert 300 < flips < 900  # a redraw every 0.5 s on average, half of them a change
    # the same seed draws the same face; no return stays no return; past max_m: none
    assert g.face(seed=3).extra_m == face.extra_m
    assert face.reading(None, 601.0, 12.0) is None
    deep = Glass(extra_m=(20.0, 20.0), frac=(1.0, 1.0)).face(seed=1)
    assert deep.reading(1.5, 0.0, 12.0) is None


def test_glass_rejects_bad_keys():
    with pytest.raises(ValueError):
        Glass.from_dict({"extra": [1, 2]})
    with pytest.raises(ValueError):
        Glass(frac=(0.5, 1.5))
