"""Per-minute numbers of a long hold (eval/long_hold.py) on a made-up drift."""

import numpy as np
import pytest

from eval.long_hold import MIN_WINDOW_S, minute_numbers
from eval.metrics import Surface, Trace


def test_a_slow_drift_shows_as_offset_not_wobble():
    t = np.arange(0.0, 600.0, 0.1)
    drift = 0.001 * t  # toward the wall, 0.6 m over the ten minutes
    n = len(t)
    pos = np.stack([drift, np.zeros(n), np.full(n, 2.5)], axis=1)
    trace = Trace(t=t, pos=pos, pos_sp=np.array([0.0, 0.0, 2.5]))
    rows = minute_numbers(trace, (0.0, 599.9), Surface([1.0, 0.0, 0.0], [1.0, 0.0, 0.0]))
    assert len(rows) == 10 and MIN_WINDOW_S > 60
    assert rows[0]["toward_m"] == pytest.approx(0.03, abs=0.002)
    assert rows[-1]["toward_m"] == pytest.approx(0.57, abs=0.002)
    assert all(r["wobble_p95_m"] < 0.035 for r in rows)
    assert rows[-1]["min_clearance_m"] == pytest.approx(0.4, abs=0.01)
