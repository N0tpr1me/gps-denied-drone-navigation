"""Walls that are not flat (docs/uneven-faces.md): the four faces the mock and Gazebo share.

A face is one line seen from above, the same at every height: points ``(along, depth)``, metres
to the right of someone facing it and behind the wall plane; a point that stands out toward the
drone has a negative depth. ``sim2real/gazebo/faces.py`` draws the Gazebo worlds from the lines,
``envs/structure_hold`` flies along them (``wall_face``). NumPy only.
"""

from __future__ import annotations

import math

import numpy as np

FACET_M = 0.25  # a round face is drawn, read and scored as flat pieces this long (2 mm off)
HALF_LENGTH_M = 10.0  # of a straight face, as the wall_slab world's


def _round(radius_m: float, reach_m: float) -> tuple[tuple[float, float], ...]:
    """Part of a round pier or tank, nearest (positive radius: seen from outside) or furthest
    (negative: from inside) at 0, as far as ``reach_m`` to either side."""
    r = abs(radius_m)
    n = max(2, math.ceil(2 * r * math.asin(min(reach_m / r, 1.0)) / FACET_M))
    angle = np.linspace(-1.0, 1.0, n + 1) * math.asin(min(reach_m / r, 1.0))
    depth = (1.0 - np.cos(angle)) * r * math.copysign(1.0, radius_m)
    return tuple((round(float(r * math.sin(a)), 4), round(float(d), 4))
                 for a, d in zip(angle, depth, strict=True))


def _proud(blocks: list[tuple[float, float, float]]) -> tuple[tuple[float, float], ...]:
    """A flat wall with ``(from, to, proud)`` blocks standing out of it."""
    points = [(-HALF_LENGTH_M, 0.0)]
    for a, b, proud in blocks:
        points += [(a, 0.0), (a, -proud), (b, -proud), (b, 0.0)]
    return (*points, (HALF_LENGTH_M, 0.0))


FACES: dict[str, tuple[tuple[float, float], ...]] = {
    # A round bridge pier or a storage tank from outside, 10 m across.
    "pier_round": _round(5.0, 4.9),
    # The inside of a tank or a silo, 12 m across: whoever flies straight on flies into it.
    "tank_inside": _round(-6.0, 5.9),
    # A flat wall with a column 1.2 m wide that stands out by half a metre.
    "wall_column": _proud([(-0.6, 0.6, 0.5)]),
    # Ribs (sheet piles, stiffeners, formwork beams): 12 cm wide, 25 cm deep, one a metre.
    "wall_ribs": _proud([(k - 0.06, k + 0.06, 0.25) for k in range(-9, 10)]),
}
