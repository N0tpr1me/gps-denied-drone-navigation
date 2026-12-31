"""One route's walls and moving target in NumPy, for the Gazebo side of Route Follow.

The mock (``envs/route_follow/geometry.py``) holds every env's route on torch tensors. The
Gazebo runner scores a flight from its ulog on the host and the SITL image has no torch, so
this is the same geometry for a single route in NumPy: the same union of pieces (one box,
arched box or capsule per segment and per side branch), the same ``clearance`` (a lower
bound on the distance to the nearest wall, positive in free air), the same centreline
distance and the same target speed plan. ``tests/test_walls.py`` pins it to the torch
version on random routes of every world, so a Gazebo flight is judged against exactly the
walls a mock episode is.

``envs.route_follow`` imports torch, so nothing of it is imported here at the top: the policy's
flight script (``policy_flight.py``) uses this class inside the SITL image, on a route the host
wrote to a file.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from envs.route_follow.routes import Routes
    from sim2real.route_follow.scenes import Solids


STOP_TURN_DEG = 100.0  # routes.py; tests/test_walls.py holds the two together
SHORT_LEG_M, SHORT_TURN_DEG = 2.0, 45.0
TURN_RATE_DPS = 45.0
RETRACE_COS = -0.95
STRAIGHT_TAN = 1e-3  # as in RouteGeometry
STEEP_DEG, STEEP_REST_S, PLUMB_COS = 30.0, 1.0, 0.02


def _unit(v: np.ndarray) -> np.ndarray:
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


def headings(waypoints: np.ndarray) -> np.ndarray:
    """The level direction each segment heads in, (S, 3) (``routes.py`` ``headings``)."""
    d = np.diff(waypoints, axis=0)
    level = d * np.array([1.0, 1.0, 0.0])
    ways = [None if np.linalg.norm(a) <= PLUMB_COS * max(np.linalg.norm(b), 1e-9)
            else a / np.linalg.norm(a) for a, b in zip(level, d, strict=True)]
    now = next((h for h in ways if h is not None), np.array([1.0, 0.0, 0.0]))
    out = []
    for h in ways:
        now = now if h is None else h
        out.append(now)
    return np.array(out)


def steep(waypoints: np.ndarray) -> np.ndarray:
    """(S,) bool: the segments flown as a climbing or sinking hover (``routes.py``)."""
    return np.abs(_unit(np.diff(waypoints, axis=0))[:, 2]) > math.sin(math.radians(STEEP_DEG))


def turn_dwell(waypoints: np.ndarray) -> np.ndarray:
    """One route's rest at each waypoint, (S + 1,) s
    (``envs/route_follow/routes.py`` ``turn_dwell``, which the SITL image cannot import)."""
    def between(a: np.ndarray) -> np.ndarray:
        return np.degrees(np.arccos(np.clip((a[1:] * a[:-1]).sum(-1), -1.0, 1.0)))

    d = np.diff(waypoints, axis=0)
    turn, length = between(_unit(d)), np.linalg.norm(d, axis=-1)
    tight = np.minimum(length[1:], length[:-1]) < SHORT_LEG_M
    sharp = turn > np.where(tight, SHORT_TURN_DEG, STOP_TURN_DEG)
    up, swing = steep(waypoints), between(headings(waypoints))
    inner = np.where(up[1:] | up[:-1], np.maximum(swing / TURN_RATE_DPS, STEEP_REST_S),
                     np.where(sharp, turn / TURN_RATE_DPS, 0.0))
    return np.concatenate([[0.0], inner, [0.0]])


def left_of(x: np.ndarray) -> np.ndarray:
    """Horizontal unit vector to the left of direction ``x`` (z cross x), (..., 3)."""
    return _unit(np.stack([-x[..., 1], x[..., 0], np.zeros_like(x[..., 0])], -1))


class RouteWalls:
    """Route ``index`` of a :class:`Routes`, as NumPy arrays (module docstring).

    ``open_from``: the route leaves the tunnel at that waypoint (default: the route's own, as
    the mock draws it). The tunnel ends there in a flat rock face, and past the face is open air
    over the ground: z = 0 in Gazebo, where a route file names the waypoint, and the tunnel's
    floor carried on in the mock.

    ``solids`` (``scenes.py``): no tunnel at all, but boxes that stand in the open air over the
    ground; ``open_from`` is then only where the wind outside begins."""

    def __init__(self, routes: Routes, index: int = 0, open_from: int | None = None,
                 solids: Solids | None = None):
        i = int(index)
        self.solids = solids
        wp = np.asarray(routes.waypoints[i], dtype=float)
        d = np.diff(wp, axis=0)
        self.waypoints = wp
        self.seg_len = np.linalg.norm(d, axis=-1)
        self.seg_x = _unit(d)
        self.seg_h, self.steep = headings(wp), steep(wp)
        self.seg_y = left_of(self.seg_h)
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.tunnel = bool(routes.tunnel[i])
        self.arched = bool(routes.arched[i])
        self.half_width = float(routes.half_width[i])
        self.half_height = float(routes.half_height[i])
        self.radius = float(routes.radius[i])
        self.speed = float(routes.speed[i])
        self.accel = float(routes.accel[i])
        self.corner_speed = np.asarray(routes.corner_speed[i], dtype=float)
        self.dwell = turn_dwell(wp)
        on = routes.branch_len[i] > 0
        bdir = np.asarray(routes.branch_dir[i][on], dtype=float).reshape(-1, 3)
        bx = _unit(bdir) if len(bdir) else bdir
        by = left_of(bx) if len(bx) else bx
        shift = np.asarray(routes.wall_shift[i], dtype=float)
        self.piece_start = shift + np.concatenate([wp[:-1], routes.branch_start[i][on]]
                                                  ).reshape(-1, 3)
        self.piece_x = np.concatenate([self.seg_x, bx]).reshape(-1, 3)
        self.piece_y = np.concatenate([self.seg_y, by]).reshape(-1, 3)
        self.piece_z = np.cross(self.piece_x, self.piece_y)
        self.piece_len = np.concatenate([self.seg_len, routes.branch_len[i][on]])
        self.piece_scale = np.concatenate([routes.seg_scale[i], routes.branch_scale[i][on]])
        self.num_branches = int(on.sum())
        self.ground_z = 0.0
        own = int(getattr(routes, "open_from", [0] * (i + 1))[i])
        if open_from is None and own > 0:
            half = self.radius if self.tunnel else self.half_height
            self.ground_z = float(wp[own, 2] - half * routes.seg_scale[i][own - 1])
            open_from = own
        self.open_from = None if open_from is None else int(open_from)
        if self.open_from is not None:
            k = self.open_from
            if not 0 < k < len(self.seg_len):
                raise ValueError("open_from must be a waypoint between the first and the last")
            keep = np.r_[np.ones(k, bool), np.zeros(len(self.seg_len) - k, bool),
                         np.ones(self.num_branches, bool)]
            for name in ("start", "x", "y", "z", "len", "scale"):
                setattr(self, f"piece_{name}", getattr(self, f"piece_{name}")[keep])
            self.exit, self.exit_x = wp[k] + shift, self.seg_x[k - 1]

    @property
    def length(self) -> float:
        return float(self.cum[-1])

    @property
    def duration(self) -> float:
        """Time the target takes from the first waypoint to rest on the last, s."""
        return float(self.segment_durations().sum() + self.dwell.sum())

    def segment_durations(self) -> np.ndarray:
        from envs.route_follow.routes import segment_times

        return segment_times(self.seg_len[None], self.corner_speed[None],
                             np.array([self.speed]), np.array([self.accel]))[0]

    # ---------------------------------------------------------------- walls

    def clearance(self, pos: np.ndarray) -> np.ndarray:
        """Distance to the nearest wall, floor or ceiling for ``pos`` (..., 3), positive in
        free air; a lower bound on the true distance, as ``RouteGeometry.clearance``. Among
        ``solids`` it is the true distance."""
        p = np.asarray(pos, dtype=float)
        if self.solids is not None:
            return np.minimum(self.solids.distance(p), p[..., 2])
        rel = p[..., None, :] - self.piece_start  # (..., P, 3)
        a = (rel * self.piece_x).sum(-1)
        b = (rel * self.piece_y).sum(-1)
        c = (rel * self.piece_z).sum(-1)
        length, scale = self.piece_len, self.piece_scale
        if self.tunnel:
            along = np.minimum(np.maximum(a, 0.0), length)
            off = rel - along[..., None] * self.piece_x
            per_piece = self.radius * scale - np.linalg.norm(off, axis=-1)
        else:
            hw, hh = self.half_width * scale, self.half_height * scale
            ends = np.minimum(a + hw, length + hw - a)
            if self.arched:
                # Vertical walls up to the springline c0, a half circle of radius hw above.
                c0 = hh - hw
                walls = np.minimum(c + hh, np.maximum(
                    hw - np.sqrt(b * b + (c - c0) ** 2),
                    np.minimum(hw - np.abs(b), c0 - c)))
            else:
                walls = np.minimum(hw - np.abs(b), hh - np.abs(c))
            per_piece = np.minimum(ends, walls)
        clear = per_piece.max(axis=-1)
        if self.open_from is not None:
            outside = np.minimum(((p - self.exit) * self.exit_x).sum(-1),
                                 p[..., 2] - self.ground_z)
            clear = np.maximum(clear, outside)
        return clear

    def trace(self, origin: np.ndarray, dirs: np.ndarray, max_m: float, iters: int = 40,
              tol_m: float = 1e-3) -> np.ndarray:
        """Distance along each unit beam ``dirs`` (R, 3) from ``origin`` (3,) to the first
        wall by sphere tracing, ``inf`` past ``max_m``, 0 for an origin outside the walls
        (``RouteGeometry.trace``)."""
        o = np.asarray(origin, dtype=float)
        d = np.asarray(dirs, dtype=float)
        dist = np.zeros(len(d))
        for _ in range(int(iters)):
            c = self.clearance(o + dist[:, None] * d)
            dist = dist + np.where(dist <= max_m, np.maximum(c, 0.0), 0.0)
        c = self.clearance(o + dist[:, None] * d)
        hit = np.abs(c) <= tol_m + 1e-6 * dist
        out = np.where(hit | ~(dist > max_m), dist, math.inf)
        return out if float(self.clearance(o)) > 0 else np.zeros_like(out)

    # ---------------------------------------------------------------- along the route

    def distance_to_route(self, pos: np.ndarray) -> np.ndarray:
        """Distance from ``pos`` (..., 3) to the centreline polyline: the cross-track
        error."""
        rel = np.asarray(pos, dtype=float)[..., None, :] - self.waypoints[:-1]
        along = np.minimum(np.maximum((rel * self.seg_x).sum(-1), 0.0), self.seg_len)
        return np.linalg.norm(rel - along[..., None] * self.seg_x, axis=-1).min(axis=-1)

    def progress(self, pos: np.ndarray) -> np.ndarray:
        """Arc length of the centreline point nearest ``pos`` (..., 3)."""
        rel = np.asarray(pos, dtype=float)[..., None, :] - self.waypoints[:-1]
        along = np.minimum(np.maximum((rel * self.seg_x).sum(-1), 0.0), self.seg_len)
        dist = np.linalg.norm(rel - along[..., None] * self.seg_x, axis=-1)
        k = dist.argmin(axis=-1)
        return self.cum[:-1][k] + np.take_along_axis(along, k[..., None], -1)[..., 0]

    def passage_at(self, pos: np.ndarray, s: float, window: float = 3.0
                   ) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float]:
        """For one ``pos`` (3,) with the target at arc length ``s``: the centreline point
        nearest it, the segment's frame (3, 3), how wide and how high half the passage can be
        with straight walls there (2,), the way left to the segment's end and the heading change
        at that end (``RouteGeometry.passage_at``, which explains each)."""
        cum, length = self.cum, self.seg_len
        lo = np.minimum(np.maximum(s - window - cum[:-1], 0.0), length)
        hi = np.minimum(np.maximum(s + window - cum[:-1], 0.0), length)
        rel = np.asarray(pos, dtype=float) - self.waypoints[:-1]
        along = np.maximum(np.minimum((rel * self.seg_x).sum(-1), hi), lo)
        off = np.linalg.norm(rel - along[:, None] * self.seg_x, axis=-1)
        off = off + 1e-2 * np.abs(cum[:-1] + along - s) + 1e-3 * np.arange(len(off))
        k = int(np.where((cum[1:] < s - window) | (cum[:-1] > s + window), math.inf, off).argmin())
        x, a, n = self.seg_x[k], float(along[k]), float(length[k])

        def tan_half(j: int) -> np.ndarray:  # of the heading's change at a joint, the climb's
            if not 0 <= j < len(length) - 1:
                return np.zeros(2)
            x0, x1 = self.seg_x[j], self.seg_x[j + 1]
            c0, c1 = (math.atan2(u[2], math.hypot(*u[:2])) for u in (x0, x1))
            cos = min(float(self.seg_h[j] @ self.seg_h[j + 1]), 1.0)
            return np.array([0.0 if cos < -0.98 else math.sqrt((1.0 - cos) / (1.0 + cos)),
                             0.0 if x0 @ x1 < RETRACE_COS else math.tan(0.5 * abs(c1 - c0))])

        before, after = tan_half(k - 1), tan_half(k)
        room = np.stack([a / np.maximum(before, STRAIGHT_TAN),
                         (n - a) / np.maximum(after, STRAIGHT_TAN)])
        half = np.where(np.stack([before, after]) > STRAIGHT_TAN, room, math.inf).min(0)
        turn = math.pi
        if k < len(length) - 1 and not (self.steep[k] or self.steep[k + 1]):
            h, h1 = self.seg_h[k], self.seg_h[k + 1]
            turn = math.atan2(h[0] * h1[1] - h[1] * h1[0], h[0] * h1[0] + h[1] * h1[1])
        y = self.seg_y[k]
        return (self.waypoints[k] + a * x, np.stack([x, y, np.cross(x, y)], -1), half, n - a,
                turn)

    def point_at(self, s: np.ndarray) -> np.ndarray:
        """Centreline point at arc length ``s`` (...,), clamped to the route."""
        s = np.clip(np.asarray(s, dtype=float), 0.0, self.length)
        k = np.clip(np.searchsorted(self.cum[1:-1], s, side="right"), 0, len(self.seg_len) - 1)
        return self.waypoints[k] + (s - self.cum[k])[..., None] * self.seg_x[k]

    def segment_x_at(self, s: np.ndarray) -> np.ndarray:
        """Direction of the segment that arc length ``s`` (...,) lies on, (..., 3)."""
        s = np.maximum(np.asarray(s, dtype=float), 0.0)
        return self.seg_x[np.searchsorted(self.cum[1:-1], s, side="right")]

    def target_s(self, t: np.ndarray) -> np.ndarray:
        """The target's arc length at time ``t`` (...,) since the route started."""
        return self.target(t)[0]

    def target(self, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The target's arc length and speed at time ``t`` (...,) since the route started: from
        rest, through each corner at its corner speed, to rest on the last waypoint
        (``RouteGeometry.target``, same formula)."""
        return self.target_at(t)[:2]

    def target_at(self, t: np.ndarray) -> tuple[np.ndarray, ...]:
        """``target``, then the segment the target is on and how much of the turn on the spot at
        its end is done, 0 to 1 (``RouteGeometry.target_at``)."""
        t = np.asarray(t, dtype=float)
        u0, u1 = self.corner_speed[:-1], self.corner_speed[1:]
        v, a, length = self.speed, self.accel, self.seg_len
        vp = np.minimum(v, np.sqrt(np.maximum((2 * a * length + u0 * u0 + u1 * u1) / 2, 0.0)))
        vp = np.maximum(np.maximum(vp, np.maximum(u0, u1)), 1e-9)
        t1 = (vp - u0) / a
        d1 = (vp * vp - u0 * u0) / (2 * a)
        tc = np.maximum(length - d1 - (vp * vp - u1 * u1) / (2 * a), 0.0) / vp
        move = t1 + tc + (vp - u1) / a
        dur = move + self.dwell[1:]
        tcum = np.concatenate([[0.0], np.cumsum(dur)])
        k = np.clip(np.searchsorted(tcum[1:-1], t, side="right"), 0, len(dur) - 1)
        tau = np.maximum(t - tcum[k], 0.0)
        back = np.maximum(move[k] - tau, 0.0)
        rest = self.dwell[1:][k]
        turned = np.where(rest > 0, np.clip((tau - move[k]) / np.maximum(rest, 1e-9), 0.0, 1.0),
                          0.0)
        s_local = np.where(
            tau < t1[k], u0[k] * tau + 0.5 * a * tau * tau,
            np.where(tau < t1[k] + tc[k], d1[k] + vp[k] * (tau - t1[k]),
                     length[k] - (u1[k] * back + 0.5 * a * back * back)))
        speed = np.where(tau < t1[k], u0[k] + a * tau,
                         np.where(tau < t1[k] + tc[k], vp[k], u1[k] + a * back))
        s = np.minimum(self.cum[:-1][k] + np.maximum(s_local, 0.0), self.length)
        done = t >= tcum[-1]
        return np.where(done, self.length, s), np.where(done, 0.0, speed), k, turned

    def leg(self, k: int) -> tuple[float, float]:
        """Arc lengths where the leg segment ``k`` belongs to starts and ends
        (``RouteGeometry.leg``)."""
        stop = self.dwell > 0
        stop[[0, -1]] = True
        return float(self.cum[:k + 1][stop[:k + 1]].max()), float(self.cum[k + 1:][
            stop[k + 1:]].min())
