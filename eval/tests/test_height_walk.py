"""The barometer check's Python side: the same cases as sim2real/px4/tests/test_height_walk.cpp."""
from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pytest

from eval import height_walk as hw

HEADER = Path(__file__).parents[2] / "sim2real/px4/structure_hold/HeightWalk.hpp"


def fly(gap, seconds: float = 60.0) -> tuple[np.ndarray, np.ndarray]:
    t = np.arange(0.0, seconds, 0.02)
    noise = np.random.default_rng(1).normal(0.0, 0.05, len(t))
    return hw.height_walk(t, 120.0 + gap(t) + noise, np.zeros_like(t))


def test_water_walks_and_a_door_does_not() -> None:
    times, walks = fly(lambda t: -0.045 * t)
    assert 14.0 < times[np.argmax(-walks > 0.45)] < 32.0 and walks.min() < -0.9
    _, walks = fly(lambda t: 1.0 * np.floor((t + 10.0) / 20.0) * -1.0, 180.0)
    assert np.abs(walks).max() < 0.4  # a door every 20 s, all the same way: 9 m in all
    _, walks = fly(lambda t: -0.005 * t, 600.0)
    assert np.abs(walks).max() < 0.45  # a barometer that warms up: 3 m in ten minutes


def test_a_gap_starts_it_over() -> None:
    t = np.r_[np.arange(0.0, 20.0, 0.02), np.arange(40.0, 60.0, 0.02)]
    _, walks = hw.height_walk(t, np.where(t > 30.0, 5.0, 0.0), np.zeros_like(t))
    assert np.abs(walks).max() == pytest.approx(0.0, abs=1e-9)


def test_the_numbers_are_the_modules() -> None:
    text = HEADER.read_text()

    def const(name: str) -> float:
        return float(re.search(rf"{name} = ([\d.]+)", text)[1])

    assert const("SLOT_US") == hw.SLOT_S * 1e6 and const("GAP_US") == hw.GAP_S * 1e6
    assert const("SLOTS") == hw.SLOTS and const("DOOR_SLOTS") == hw.DOOR_SLOTS
    assert const("DOOR_EVERY") == hw.DOOR_EVERY and const("DOOR_M") == hw.DOOR_M
