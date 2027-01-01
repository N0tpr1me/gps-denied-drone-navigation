"""The ground start study's copy of the module's check before take-off (StillFix, Watchdog.hpp);
the check itself is tested in sim2real/px4/tests/test_watchdog.cpp."""

from __future__ import annotations

import numpy as np
import pytest

from eval.vio_live.ground_start import (
    blocked_until_2027,
    blocks,
    score,
    slot_means,
    starts,
    walked,
)

DT = 0.05


def means(speed_at, seconds=25.0):
    t = 9.0 + DT * np.arange(int(seconds / DT))
    return slot_means(t, np.stack([speed_at(t - 9.0), 0 * t, 0 * t], 1))


def test_the_distance_counts_fast_or_slowly_early_or_late():
    for begin in (0.0, 0.6, 8.4, 17.2):
        fast = means(lambda s, b=begin: 0.65 * ((s >= b) & (s < b + 0.9)))
        assert blocks(fast, 0.3) and not blocked_until_2027(fast, 0.3)
    slow = means(lambda s: 0.08 * (s > 5.0))
    assert blocks(slow, 0.3) and not blocked_until_2027(slow, 0.3)
    assert walked(slow).max() == pytest.approx(0.8, abs=0.01)
    assert not blocks(means(lambda s: 0.02 + 0 * s), 0.3)  # 0.2 m in ten seconds, for good


def test_noise_that_averages_out_is_standing_still():
    assert walked(means(lambda s: 0.5 * np.where(np.arange(s.size) % 2, 1.0, -1.0))).max() < 0.01


def test_a_gap_over_five_seconds_is_a_new_start():
    t = np.concatenate([np.arange(0, 10, DT), np.arange(16.05, 20, DT), np.arange(24, 26, DT)])
    a, b = starts(t)
    assert t[a][-1] < 10 and t[b][0] == 16.05 and t[b][-1] > 25
    x = np.where(t < 16, 0.1 * np.minimum(t, 7.0), 0.0)  # 0.7 m wrong, then right after the gap
    f = np.stack([t, x - 1.0, 0 * t, 0 * t, 0.1 * (t < 7.0), 0 * t, 0 * t], 1)
    one, two = score("wet", 3, f, np.array([-1.0, 0.0, 0.0]), 0.3)
    assert one["wrong_max_m"] == pytest.approx(0.7) and one["blocked"] and one["slots"] == 9
    assert two["wrong_max_m"] == 0.0 and not two["blocked"] and two["start"] == 2
