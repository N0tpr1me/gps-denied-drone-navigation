"""Places that are not a tunnel: solid boxes standing in the open, for the Gazebo routes.

The mock's passages are tubes and rectangles joined end to end (``envs/route_follow/geometry.py``).
A rack with an empty bay, a girder that hangs from a deck, a flight of stairs under the next one
are not. A route file with ``kind: open`` names one of the ``SCENES`` here instead: boxes, each a
centre, a size and a rotation, over the ground at z = 0. ``walls.RouteWalls`` measures the
distance to them exactly, the rangefinders are traced against them, the Gazebo world draws them,
and as with the tunnels nothing in Gazebo is solid (``world.py``). NumPy only.

World ENU, metres; every scene puts the take-off point at the route file's first waypoint.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Solids:
    center: np.ndarray  # (M, 3)
    half: np.ndarray  # (M, 3) half the size along the box's own axes
    rot: np.ndarray  # (M, 3, 3) the box's axes in the world, as columns

    def distance(self, pos: np.ndarray) -> np.ndarray:
        """Distance from ``pos`` (..., 3) to the nearest box, negative inside one."""
        rel = np.asarray(pos, dtype=float)[..., None, :] - self.center
        q = np.abs(np.einsum("...mi,mij->...mj", rel, self.rot)) - self.half
        out = np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(q.max(-1), 0.0)
        return out.min(-1)


class Boxes:
    """Collects boxes given by their edges or, tilted, by the line along their top."""

    def __init__(self) -> None:
        self.rows: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []

    def span(self, x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> None:
        lo, hi = np.array([x[0], y[0], z[0]], float), np.array([x[1], y[1], z[1]], float)
        self.rows.append((0.5 * (lo + hi), 0.5 * (hi - lo), np.eye(3)))

    def ramp(self, foot: tuple[float, float, float], head: tuple[float, float, float],
             width: float, thick: float) -> None:
        """A slab whose top runs from ``foot`` up to ``head``, ``width`` across."""
        a, b = np.array(foot, float), np.array(head, float)
        x = (b - a) / np.linalg.norm(b - a)
        y = np.cross([0.0, 0.0, 1.0], x)
        y /= np.linalg.norm(y)
        z = np.cross(x, y)
        self.rows.append((0.5 * (a + b) - 0.5 * thick * z,
                          np.array([0.5 * np.linalg.norm(b - a), 0.5 * width, 0.5 * thick]),
                          np.stack([x, y, z], axis=1)))

    def solids(self) -> Solids:
        c, h, r = zip(*self.rows, strict=True)
        return Solids(np.array(c), np.array(h), np.array(r))


# The warehouse: two aisles 1.7 m wide between four rows of racks 1.1 m deep, the middle two back
# to back. The drone flies past the second level, where some bays are empty: a rangefinder looks
# through those, over the 0.2 m between the backs, into the next aisle.
AISLE_M, RACK_M, FLUE_M = 1.7, 1.1, 0.2
BAY_M, BAYS, RACK_FROM_M = 2.7, 6, 2.5
LEVEL_M = (1.8, 3.6)  # the shelf the drone flies past
AISLE_Y = (0.0, AISLE_M + 2 * RACK_M + FLUE_M)
LOADED = ("110101", "101101", "011011", "110110")  # row by row, front to back


def warehouse() -> Solids:
    b = Boxes()
    end = RACK_FROM_M + BAYS * BAY_M
    a = 0.5 * AISLE_M
    rows = (-a - RACK_M, a, a + RACK_M + FLUE_M, AISLE_Y[1] + a)
    for y0, loaded in zip(rows, LOADED, strict=True):
        y = (y0, y0 + RACK_M)
        b.span((RACK_FROM_M, end), y, (0.0, LEVEL_M[0]))  # full below,
        b.span((RACK_FROM_M, end), y, (LEVEL_M[1] - 0.12, 7.0))  # and above
        for k in range(BAYS + 1):
            x = RACK_FROM_M + k * BAY_M
            b.span((x - 0.05, x + 0.05), y, LEVEL_M)
        for k, full in enumerate(loaded):
            if full == "1":
                x = RACK_FROM_M + k * BAY_M
                b.span((x + 0.15, x + BAY_M - 0.15), (y[0] + 0.05, y[1] - 0.05),
                       (LEVEL_M[0], LEVEL_M[0] + 1.5))
    x, y = (-3.0, end + 4.3), (rows[0] - 0.3, rows[3] + RACK_M + 0.3)
    b.span((x[0] - 0.2, x[0]), y, (0.0, 9.0))
    b.span((x[1], x[1] + 0.2), y, (0.0, 9.0))
    b.span(x, (y[0] - 0.2, y[0]), (0.0, 9.0))
    b.span(x, (y[1], y[1] + 0.2), (0.0, 9.0))
    b.span((x[0] - 0.2, x[1] + 0.2), (y[0] - 0.2, y[1] + 0.2), (9.0, 9.2))
    return b.solids()


# The bridge runs along x. Girders 1.8 m deep hang under its deck, 2.8 m apart, and end on a
# pier; the drone flies between two of them, drops under them, goes round the pier and out from
# under the deck's edge.
GIRDER_GAP_M, GIRDER_M, GIRDER_Z = 2.8, 0.5, (5.2, 7.0)
DECK_Y_M = 6.0
PIER_X = (21.2, 22.8)


def bridge() -> Solids:
    b = Boxes()
    b.span((-6.0, 32.0), (-DECK_Y_M, DECK_Y_M), (GIRDER_Z[1], GIRDER_Z[1] + 0.3))
    for k in (-1.5, -0.5, 0.5, 1.5):
        y = k * (GIRDER_GAP_M + GIRDER_M)
        b.span((-6.0, 32.0), (y - 0.5 * GIRDER_M, y + 0.5 * GIRDER_M), GIRDER_Z)
    b.span(PIER_X, (-1.5, 1.5), (0.0, 4.4))
    b.span(PIER_X, (-DECK_Y_M, DECK_Y_M), (4.4, GIRDER_Z[0]))  # its cap, under the girders
    return b.solids()


# The stairwell: flights 1.5 m wide and 1.6 m up over a run of 2.6 m (32 degrees), either side of
# a wall 0.2 m thick, with landings 1.6 m deep at both ends; 3.2 m from floor to floor.
STAIR_M, RUN_M, RISE_M, LANDING_M, CORE_M, SLAB_M = 1.5, 2.6, 1.6, 1.6, 0.2, 0.2
STAIR_Y = STAIR_M + CORE_M  # the second flight's middle
HALF_FLIGHTS = 4


def stairwell() -> Solids:
    b = Boxes()
    x, y = (-LANDING_M, RUN_M + LANDING_M), (-0.5 * STAIR_M, STAIR_Y + 0.5 * STAIR_M)
    top = (HALF_FLIGHTS + 2) * RISE_M
    for k in range(HALF_FLIGHTS):
        z, there = k * RISE_M, k % 2 == 0
        side = 0.0 if there else STAIR_Y
        a, c = (0.0, RUN_M) if there else (RUN_M, 0.0)
        b.ramp((a, side, z), (c, side, z + RISE_M), STAIR_M, SLAB_M)
        land = (RUN_M, x[1]) if there else (x[0], 0.0)
        b.span(land, y, (z + RISE_M - SLAB_M, z + RISE_M))
    b.span((0.0, RUN_M), (0.5 * STAIR_M, 0.5 * STAIR_M + CORE_M), (0.0, top))
    b.span((x[0] - 0.2, x[0]), y, (0.0, top))
    b.span((x[1], x[1] + 0.2), y, (0.0, top))
    b.span((x[0] - 0.2, x[1] + 0.2), (y[0] - 0.2, y[0]), (0.0, top))
    b.span((x[0] - 0.2, x[1] + 0.2), (y[1], y[1] + 0.2), (0.0, top))
    b.span((x[0] - 0.2, x[1] + 0.2), (y[0] - 0.2, y[1] + 0.2), (top - SLAB_M, top))
    return b.solids()


SCENES: dict[str, Callable[[], Solids]] = {
    "warehouse": warehouse, "bridge": bridge, "stairwell": stairwell}


def stair_route(clear_m: float = 1.5) -> list[list[float]]:
    """The waypoints up :func:`stairwell`, ``clear_m`` above the stairs: what
    ``routes/stairwell.yaml`` lists (a test holds the two together)."""
    ends = (-0.5 * LANDING_M, RUN_M + 0.5 * LANDING_M)
    out = [[ends[0], 0.0, clear_m]]
    for k in range(HALF_FLIGHTS):
        z, there = clear_m + k * RISE_M, k % 2 == 0
        y, nxt = (0.0, STAIR_Y) if there else (STAIR_Y, 0.0)
        foot, head = (0.0, RUN_M) if there else (RUN_M, 0.0)
        far = ends[1] if there else ends[0]
        out += [[foot, y, z], [head, y, z + RISE_M], [far, y, z + RISE_M]]
        if k < HALF_FLIGHTS - 1:
            out.append([far, nxt, z + RISE_M])
    return [[round(v, 3) for v in p] for p in out]
