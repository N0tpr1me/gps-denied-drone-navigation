"""Route geometry on tensors: the walls, the moving target, the route frame, rangefinder
beams. One ``RouteGeometry`` holds every env's route; ``set`` replaces some envs' routes.

**Walls.** A corridor is one box per segment, ``half_width`` either side and
``half_height`` above and below the centreline, each box extended ``half_width`` past both
ends of its segment so the outside of a turn is filled. A tunnel is one capsule per segment
(radius ``radius`` around it, round ends). The free air is the union of the pieces, and
``clearance`` is the largest of the per-piece distances to that piece's boundary. That is
never more than the true distance to the union's boundary (it can be less near the inside
of a turn), so contact is never missed and beams can be sphere-traced safely: stepping by
the clearance never steps through a wall.

The other worlds (``routes.py``) are more pieces of the same kind: an arched corridor's
cross-section is its box's lower part (vertical walls from the floor up to ``half_height -
half_width``) under a half circle of radius ``half_width`` whose top is the box's top; a
narrowed segment scales its piece's cross-section; a side branch is one more piece (box,
arched box or capsule, as the route's) from a centreline point out at right angles. Every
piece is a union member, so the clearance stays a lower bound.

Out in the open (``routes.py`` ``open_from``) there are no more pieces: past the flat face the
tunnel ends in, the free air is everything above the ground, which is the tunnel's floor
carried on.

``Routes.wall_shift`` moves every wall sideways and leaves the route where it is: a plan that is
off (``surprise.py``).

**Target.** The point at arc length ``s`` along the centreline, ``s`` following the route's
speed plan in time (``routes.py``: from rest, through each corner at its corner speed, to
rest on the last waypoint, and at rest on a joint while the route turns on the spot there).

**Route frame.** x points from the target to the target ``lookahead`` metres further on
(the chord, so the frame turns smoothly through a corner instead of jumping at the joint;
on the last ``lookahead`` metres it keeps the chord of that stretch), y is horizontal and
to the left, z completes it (up, tilted with a climb). A **leg** is the route between two
stops: the chord and the preview never look past the leg's end, and while the target rests at
a turn on the spot the frame swings from this leg's direction to the next one's
(``frame_at``). Without a sharp turn the whole route is one leg. On a steep segment (``routes.py``
``STEEP_DEG``) the frame is level, along the segment's heading.
"""

from __future__ import annotations

import math

import numpy as np
import torch

from envs.route_follow.routes import RETRACE_COS, Routes, headings, steep

_Z = (0.0, 0.0, 1.0)
STRAIGHT_TAN = 1e-3  # a joint that turns by less is straight on: float32 makes 2e-4 out of none


def _unit(v: torch.Tensor, eps: float = 1e-9) -> torch.Tensor:
    return v / v.norm(dim=-1, keepdim=True).clamp(min=eps)


def left_of(x: torch.Tensor) -> torch.Tensor:
    """Horizontal unit vector to the left of direction ``x`` (z cross x), (..., 3)."""
    z = torch.tensor(_Z, dtype=x.dtype, device=x.device).expand_as(x)
    return _unit(torch.cross(z, x, dim=-1))


def frame_from_x(x: torch.Tensor) -> torch.Tensor:
    """Rotation (..., 3, 3) whose columns are the frame's x, y (left, horizontal), z axes."""
    x = _unit(x)
    y = left_of(x)
    z = torch.cross(x, y, dim=-1)
    return torch.stack([x, y, z], dim=-1)


def swing(x0: torch.Tensor, x1: torch.Tensor, frac: torch.Tensor) -> torch.Tensor:
    """Direction ``frac`` (N,) of the way from unit ``x0`` to ``x1`` (N, 3): the heading turned
    the short way round (to the left for a half turn), the slope blended."""
    h0, h1 = torch.atan2(x0[:, 1], x0[:, 0]), torch.atan2(x1[:, 1], x1[:, 0])
    turn = torch.remainder(h1 - h0, 2 * math.pi)
    turn = torch.where(turn > math.pi + 1e-3, turn - 2 * math.pi, turn)
    h = h0 + frac * turn
    e0, e1 = torch.asin(x0[:, 2].clamp(-1.0, 1.0)), torch.asin(x1[:, 2].clamp(-1.0, 1.0))
    e = e0 + frac * (e1 - e0)
    return torch.stack([torch.cos(e) * torch.cos(h), torch.cos(e) * torch.sin(h),
                        torch.sin(e)], -1)


class RouteGeometry:
    def __init__(self, num_envs: int, segments: int, device: torch.device | str = "cpu",
                 dtype: torch.dtype = torch.float32, branches: int = 0):
        n, s, b = int(num_envs), int(segments), int(branches)
        self.num_envs, self.segments, self.branches = n, s, b
        z = lambda *shape: torch.zeros(*shape, dtype=dtype, device=device)  # noqa: E731
        self.dtype, self.device = dtype, torch.device(device)
        self.waypoints = z(n, s + 1, 3)
        self.seg_x = z(n, s, 3)  # unit tangent
        self.seg_y = z(n, s, 3)  # horizontal left
        self.seg_z = z(n, s, 3)  # x cross y
        self.seg_h = z(n, s, 3)  # the level direction it heads in (routes.headings)
        self.steep = torch.zeros(n, s, dtype=torch.bool, device=device)
        self.seg_len = z(n, s)
        self.cum = z(n, s + 1)  # arc length at each waypoint
        self.tunnel = torch.zeros(n, dtype=torch.bool, device=device)
        self.half_width, self.half_height, self.radius = z(n), z(n), z(n)
        self.speed, self.accel = z(n), z(n)
        self.corner_speed = z(n, s + 1)
        self.dwell = z(n, s + 1)  # rest at each waypoint for a turn on the spot, s
        self.along = torch.ones(n, s, dtype=dtype, device=device)  # see draft_along
        self.open_from = torch.zeros(n, dtype=torch.long, device=device)  # 0: never opens
        self.exit, self.exit_x, self.ground_z = z(n, 3), z(n, 3), z(n)
        self.seg_x[..., 0] = self.seg_h[..., 0] = 1.0
        self.seg_y[..., 1] = 1.0
        self.seg_z[..., 2] = 1.0
        self.half_width[:] = self.half_height[:] = self.radius[:] = 1.0
        self.speed[:] = self.accel[:] = 1.0
        # The wall pieces: the S route segments, then the B branch slots.
        p = s + b
        self.arched = torch.zeros(n, dtype=torch.bool, device=device)
        self.piece_start = z(n, p, 3)
        self.piece_x, self.piece_y, self.piece_z = z(n, p, 3), z(n, p, 3), z(n, p, 3)
        self.piece_x[..., 0] = self.piece_y[..., 1] = self.piece_z[..., 2] = 1.0
        self.piece_len = z(n, p)
        self.piece_scale = torch.ones(n, p, dtype=dtype, device=device)
        self.piece_on = torch.zeros(n, p, dtype=torch.bool, device=device)
        self.piece_on[:, :s] = True

    @classmethod
    def from_routes(cls, routes: Routes, device: torch.device | str = "cpu",
                    dtype: torch.dtype = torch.float32) -> RouteGeometry:
        n, s = routes.waypoints.shape[0], routes.waypoints.shape[1] - 1
        geo = cls(n, s, device, dtype, branches=routes.branch_len.shape[1])
        geo.set(torch.arange(n, device=geo.device), routes)
        return geo

    def set(self, env_ids: torch.Tensor, routes: Routes) -> None:
        t = lambda a: torch.as_tensor(a, dtype=self.dtype, device=self.device)  # noqa: E731
        wp = t(routes.waypoints)
        d = wp[:, 1:] - wp[:, :-1]
        length = d.norm(dim=-1)
        x = _unit(d)
        h = t(headings(np.asarray(routes.waypoints)))
        y = left_of(h)
        self.waypoints[env_ids] = wp
        self.seg_h[env_ids] = h
        self.steep[env_ids] = torch.as_tensor(steep(np.asarray(routes.waypoints)),
                                              device=self.device)
        self.seg_x[env_ids] = x
        self.seg_y[env_ids] = y
        self.seg_z[env_ids] = torch.cross(x, y, dim=-1)
        self.seg_len[env_ids] = length
        self.cum[env_ids] = torch.cat([torch.zeros_like(length[:, :1]), length.cumsum(-1)], -1)
        self.tunnel[env_ids] = torch.as_tensor(routes.tunnel, device=self.device)
        self.half_width[env_ids] = t(routes.half_width)
        self.half_height[env_ids] = t(routes.half_height)
        self.radius[env_ids] = t(routes.radius)
        self.speed[env_ids] = t(routes.speed)
        self.accel[env_ids] = t(routes.accel)
        self.corner_speed[env_ids] = t(routes.corner_speed)
        self.dwell[env_ids] = t(routes.dwell)
        back = (x[:, 1:] * x[:, :-1]).sum(-1) < RETRACE_COS
        self.along[env_ids] = torch.cat([torch.ones_like(length[:, :1]),
                                         torch.where(back, -1.0, 1.0).to(length)],
                                        -1).cumprod(-1)
        self.arched[env_ids] = torch.as_tensor(routes.arched, device=self.device)
        s, nb = self.segments, routes.branch_len.shape[1]
        if nb > self.branches:
            raise ValueError(f"{nb} branches but room for {self.branches}")
        k = wp.shape[0]
        bx = t(routes.branch_dir)
        start = torch.zeros(k, self.branches, 3, dtype=self.dtype, device=self.device)
        bdir = torch.zeros_like(start)
        bdir[..., 0] = 1.0
        blen = torch.zeros(k, self.branches, dtype=self.dtype, device=self.device)
        bscale = torch.ones_like(blen)
        start[:, :nb], blen[:, :nb], bscale[:, :nb] = (t(routes.branch_start),
                                                       t(routes.branch_len),
                                                       t(routes.branch_scale))
        if nb:
            bdir[:, :nb] = bx
        by = left_of(bdir)
        shift = t(routes.wall_shift)
        self.piece_start[env_ids] = torch.cat([wp[:, :-1], start], 1) + shift[:, None]
        self.piece_x[env_ids] = torch.cat([x, bdir], 1)
        self.piece_y[env_ids] = torch.cat([y, by], 1)
        self.piece_z[env_ids] = torch.cat([torch.cross(x, y, dim=-1),
                                           torch.cross(bdir, by, dim=-1)], 1)
        self.piece_len[env_ids] = torch.cat([length, blen], 1)
        self.piece_scale[env_ids] = torch.cat([t(routes.seg_scale), bscale], 1)
        on = torch.ones(k, s + self.branches, dtype=torch.bool, device=self.device)
        on[:, s:] = blen > 0
        opens = torch.as_tensor(routes.open_from, dtype=torch.long, device=self.device)
        self.open_from[env_ids] = opens
        inside = torch.arange(s, device=self.device)[None, :] < opens[:, None]
        on[:, :s] = inside | (opens == 0)[:, None]
        rows, last = torch.arange(k, device=self.device), (opens - 1).clamp(min=0)
        self.exit[env_ids] = wp[rows, opens] + shift
        self.exit_x[env_ids] = x[rows, last]
        half = torch.where(self.tunnel[env_ids], self.radius[env_ids], self.half_height[env_ids])
        self.ground_z[env_ids] = wp[rows, opens, 2] - half * t(routes.seg_scale)[rows, last]
        self.piece_on[env_ids] = on

    @property
    def length(self) -> torch.Tensor:
        return self.cum[:, -1]

    # ---------------------------------------------------------------- along the route

    def _segment_of(self, s: torch.Tensor) -> torch.Tensor:
        """Segment index for arc length ``s`` of shape (N,) or (N, K)."""
        squeeze = s.dim() == 1
        ss = s[:, None] if squeeze else s
        k = torch.searchsorted(self.cum[:, 1:-1].contiguous(), ss.contiguous(), right=True)
        return k[:, 0] if squeeze else k

    def point_at(self, s: torch.Tensor) -> torch.Tensor:
        """Centreline point at arc length ``s`` (N,) or (N, K), clamped to the route."""
        s = torch.minimum(s.clamp(min=0.0), self.length.view(-1, *([1] * (s.dim() - 1))))
        k = self._segment_of(s)
        if s.dim() == 1:
            idx = k[:, None, None].expand(-1, 1, 3)
            w0 = self.waypoints.gather(1, idx)[:, 0]
            x = self.seg_x.gather(1, idx)[:, 0]
            c = self.cum.gather(1, k[:, None])[:, 0]
            return w0 + (s - c)[:, None] * x
        idx = k[..., None].expand(-1, -1, 3)
        w0 = self.waypoints.gather(1, idx)
        x = self.seg_x.gather(1, idx)
        c = self.cum.gather(1, k)
        return w0 + (s - c)[..., None] * x

    def segment_x_at(self, s: torch.Tensor) -> torch.Tensor:
        """Tangent of the segment that arc length ``s`` (N,) lies on, (N, 3)."""
        k = self._segment_of(s.clamp(min=0.0))
        return self.seg_x.gather(1, k[:, None, None].expand(-1, 1, 3))[:, 0]

    def is_steep(self, k: torch.Tensor) -> torch.Tensor:
        """(N,) bool: segment ``k`` (N,) is flown as a climbing or sinking hover."""
        return self.steep.gather(1, k[:, None])[:, 0]

    def draft_along(self, s: torch.Tensor) -> torch.Tensor:
        """The direction a draft follows through the passage at arc length ``s`` (N,), (N, 3):
        the segment's, except on a stretch flown back the way it came, where the air has not
        turned round with the drone."""
        k = self._segment_of(s.clamp(min=0.0))
        return self.segment_x_at(s) * self.along.gather(1, k[:, None])

    def target(self, t: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """The target's arc length and speed at time ``t`` (N,) since the route started: per
        segment, from its entry corner speed up toward cruise and down to its exit corner
        speed (``routes.segment_times``, same formula) and its rest there, then at rest on the
        last waypoint."""
        return self.target_at(t)[:2]

    def target_at(self, t: torch.Tensor) -> tuple[torch.Tensor, ...]:
        """``target``'s arc length and speed, then the segment the target is on (N,) and how
        much of the turn on the spot at that segment's end is done, 0 to 1 (N,)."""
        length, u = self.seg_len, self.corner_speed
        u0, u1 = u[:, :-1], u[:, 1:]
        v, a = self.speed[:, None], self.accel[:, None]
        vp = torch.minimum(v, torch.sqrt(((2 * a * length + u0 * u0 + u1 * u1) / 2).clamp(
            min=0.0)))
        vp = torch.maximum(vp, torch.maximum(u0, u1)).clamp(min=1e-9)
        t1 = (vp - u0) / a
        d1 = (vp * vp - u0 * u0) / (2 * a)
        d2 = (vp * vp - u1 * u1) / (2 * a)
        tc = (length - d1 - d2).clamp(min=0.0) / vp
        move = t1 + tc + (vp - u1) / a
        dur = move + self.dwell[:, 1:]
        tcum = torch.cat([torch.zeros_like(dur[:, :1]), dur.cumsum(-1)], -1)
        k = torch.searchsorted(tcum[:, 1:-1].contiguous(), t[:, None].contiguous(),
                               right=True)
        g = lambda x: x.gather(1, k)[:, 0]  # noqa: E731
        tau = (t - g(tcum)).clamp(min=0.0)
        a1, u0k, u1k, vpk = a[:, 0], g(u0), g(u1), g(vp)
        t1k, tck, movek, lk, d1k = g(t1), g(tc), g(move), g(length), g(d1)
        back = (movek - tau).clamp(min=0.0)
        rest = g(self.dwell[:, 1:])
        turned = torch.where(rest > 0, (tau - movek) / rest.clamp(min=1e-9),
                             torch.zeros_like(rest)).clamp(0.0, 1.0)
        s_local = torch.where(
            tau < t1k, u0k * tau + 0.5 * a1 * tau * tau,
            torch.where(tau < t1k + tck, d1k + vpk * (tau - t1k),
                        lk - (u1k * back + 0.5 * a1 * back * back)))
        speed = torch.where(tau < t1k, u0k + a1 * tau,
                            torch.where(tau < t1k + tck, vpk, u1k + a1 * back))
        s = (g(self.cum[:, :-1]) + s_local.clamp(min=0.0)).minimum(self.length)
        done = t >= tcum[:, -1]
        return (torch.where(done, self.length, s),
                torch.where(done, torch.zeros_like(speed), speed), k[:, 0], turned)

    def leg(self, k: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Arc lengths (N,), (N,) where the leg segment ``k`` (N,) belongs to starts and ends:
        the nearest stops before and after it (module docstring)."""
        stop = self.dwell > 0
        stop[:, 0] = stop[:, -1] = True
        i = torch.arange(self.segments + 1, device=self.device)[None, :]
        before = torch.where(stop & (i <= k[:, None]), self.cum, torch.zeros_like(self.cum))
        after = torch.where(stop & (i > k[:, None]), self.cum, self.length[:, None])
        return before.max(-1).values, after.min(-1).values

    def frame_at(self, s: torch.Tensor, k: torch.Tensor, turned: torch.Tensor,
                 lookahead: float) -> tuple[torch.Tensor, torch.Tensor]:
        """Route frame (N, 3, 3) for the target at ``s`` on segment ``k`` with ``turned`` of
        the turn at its end done (``target_at``), and the arc length (N,) this leg ends at."""
        lo, hi = self.leg(k)
        frame = self._level(k, self.route_frame(s, lookahead, lo, hi))
        if bool((turned > 0).any()):
            k1 = (k + 1).clamp(max=self.segments - 1)
            _, hi1 = self.leg(k1)
            after = self._level(k1, self.route_frame(hi, lookahead, hi, hi1))
            swung = frame_from_x(swing(frame[:, :, 0], after[:, :, 0], turned))
            frame = torch.where((turned > 0)[:, None, None], swung, frame)
        return frame, hi

    def _level(self, k: torch.Tensor, frame: torch.Tensor) -> torch.Tensor:
        """``frame`` (N, 3, 3), or the level one of segment ``k`` (N,) where that is steep."""
        h = self.seg_h.gather(1, k[:, None, None].expand(-1, 1, 3))[:, 0]
        return torch.where(self.is_steep(k)[:, None, None], frame_from_x(h), frame)

    def route_frame(self, s: torch.Tensor, lookahead: float, lo: torch.Tensor | None = None,
                    hi: torch.Tensor | None = None) -> torch.Tensor:
        """Route frame (N, 3, 3) at arc length ``s`` (module docstring) on the leg from ``lo``
        to ``hi`` (default: the whole route)."""
        hi = self.length if hi is None else hi
        lo = torch.zeros_like(hi) if lo is None else lo
        s0 = torch.minimum(s, torch.maximum(hi - lookahead, lo))
        chord = self.point_at(torch.minimum(s0 + lookahead, hi)) - self.point_at(s0)
        short = chord.norm(dim=-1, keepdim=True) < 1e-4
        chord = torch.where(short, self.segment_x_at(s), chord)
        return frame_from_x(chord)

    # ---------------------------------------------------------------- walls

    def clearance(self, pos: torch.Tensor) -> torch.Tensor:
        """Distance to the nearest wall, floor or ceiling, positive in free air, for
        ``pos`` (N, 3) or (N, K, 3). A lower bound on the true distance (module docstring)."""
        squeeze = pos.dim() == 2
        p = pos[:, None, :] if squeeze else pos  # (N, K, 3)
        rel = p[:, :, None, :] - self.piece_start[:, None]  # (N, K, P, 3)
        a = (rel * self.piece_x[:, None]).sum(-1)
        b = (rel * self.piece_y[:, None]).sum(-1)
        c = (rel * self.piece_z[:, None]).sum(-1)
        length = self.piece_len[:, None]
        scale = self.piece_scale[:, None]  # (N, 1, P)
        hw = self.half_width[:, None, None] * scale
        hh = self.half_height[:, None, None] * scale
        ends = torch.minimum(a + hw, length + hw - a)
        walls = torch.minimum(hw - b.abs(), hh - c.abs())
        if bool(self.arched.any()):
            # Vertical walls up to the springline c0, a half circle of radius hw above it.
            c0 = hh - hw
            arch = torch.minimum(c + hh, torch.maximum(
                hw - torch.sqrt(b * b + (c - c0) ** 2),
                torch.minimum(hw - b.abs(), c0 - c)))
            walls = torch.where(self.arched[:, None, None], arch, walls)
        box = torch.minimum(ends, walls)
        along = torch.minimum(a.clamp(min=0.0), length)
        off = rel - along[..., None] * self.piece_x[:, None]
        capsule = self.radius[:, None, None] * scale - off.norm(dim=-1)
        per_piece = torch.where(self.tunnel[:, None, None], capsule, box)
        per_piece = torch.where(self.piece_on[:, None], per_piece,
                                torch.full_like(per_piece, -math.inf))
        out = per_piece.max(dim=-1).values
        opens = self.open_from > 0
        if bool(opens.any()):
            outside = torch.minimum(((p - self.exit[:, None]) * self.exit_x[:, None]).sum(-1),
                                    p[..., 2] - self.ground_z[:, None])
            out = torch.where(opens[:, None], torch.maximum(out, outside), out)
        return out[:, 0] if squeeze else out

    def distance_to_route(self, pos: torch.Tensor) -> torch.Tensor:
        """Distance from ``pos`` (N, 3) to the centreline polyline, (N,): the cross-track
        error."""
        rel = pos[:, None, :] - self.waypoints[:, :-1, :]
        along = torch.minimum((rel * self.seg_x).sum(-1).clamp(min=0.0), self.seg_len)
        return (rel - along[..., None] * self.seg_x).norm(dim=-1).min(dim=-1).values

    def progress(self, pos: torch.Tensor) -> torch.Tensor:
        """Arc length of the centreline point nearest ``pos`` (N, 3), (N,)."""
        rel = pos[:, None, :] - self.waypoints[:, :-1, :]
        along = torch.minimum((rel * self.seg_x).sum(-1).clamp(min=0.0), self.seg_len)
        dist = (rel - along[..., None] * self.seg_x).norm(dim=-1)
        k = dist.argmin(dim=-1, keepdim=True)
        return (self.cum[:, :-1].gather(1, k) + along.gather(1, k))[:, 0]

    def passage_at(self, pos: torch.Tensor, s: torch.Tensor, window: float = 3.0
                   ) -> tuple[torch.Tensor, ...]:
        """Where the drone is on the route, for the centre filter: the centreline point nearest
        ``pos`` (N, 3); the frame (N, 3, 3; columns along, left, up) of the segment it is on;
        how wide half the passage can be with both side walls still straight there, and how high
        half of it with floor and roof straight (N, 2), as at a joint that turns by an angle the
        walls meet tan(angle / 2) half widths away from it;
        how far it is to the segment's end (N,); and the heading change there, left positive
        (N,), pi where the route ends or turns back. Looks no further than ``window`` m of
        route either side of arc length ``s`` (N,): another leg that happens to pass close by
        is not meant."""
        lo = (s[:, None] - window - self.cum[:, :-1]).clamp(min=0.0).minimum(self.seg_len)
        hi = (s[:, None] + window - self.cum[:, :-1]).clamp(min=0.0).minimum(self.seg_len)
        rel = pos[:, None, :] - self.waypoints[:, :-1, :]
        along = torch.maximum(torch.minimum((rel * self.seg_x).sum(-1), hi), lo)
        off = (rel - along[..., None] * self.seg_x).norm(dim=-1)
        # Out and back along one passage, both legs are as near: the one the target is on, and
        # the first while it turns round.
        off = off + 1e-2 * (self.cum[:, :-1] + along - s[:, None]).abs() + 1e-3 * torch.arange(
            self.segments, device=self.device)
        out = (self.cum[:, 1:] < s[:, None] - window) | (self.cum[:, :-1] > s[:, None] + window)
        k = torch.where(out, torch.full_like(off, math.inf), off).argmin(dim=-1)
        rows = torch.arange(self.num_envs, device=self.device)
        x, a = self.seg_x[rows, k], along[rows, k]
        # The side walls turn with the heading, the floor and the roof with the climb.
        climb = torch.atan2(self.seg_x[..., 2], self.seg_x[..., :2].norm(dim=-1))
        head = self.seg_h[..., :2]
        cos = (head[:, 1:] * head[:, :-1]).sum(-1).clamp(-1.0, 1.0)
        tan = torch.sqrt((1.0 - cos) / (1.0 + cos).clamp(min=1e-6))
        # A half turn goes back along the same passage: its walls run straight on to the end.
        tan = torch.where(cos < -0.98, torch.zeros_like(tan), tan)
        bend = torch.tan(0.5 * (climb[:, 1:] - climb[:, :-1]).abs())
        # Up a shaft and down it again likewise.
        back = (self.seg_x[:, 1:] * self.seg_x[:, :-1]).sum(-1) < RETRACE_COS
        tan = torch.stack([tan, torch.where(back, torch.zeros_like(bend), bend)], -1)
        end = torch.zeros_like(tan[:, :1])
        before, after = torch.cat([end, tan], 1)[rows, k], torch.cat([tan, end], 1)[rows, k]
        way = torch.stack([a, self.seg_len[rows, k] - a], -1)
        far = torch.full_like(before, math.inf)
        half = torch.minimum(
            torch.where(before > STRAIGHT_TAN, way[:, :1] / before.clamp(min=STRAIGHT_TAN), far),
            torch.where(after > STRAIGHT_TAN, way[:, 1:] / after.clamp(min=STRAIGHT_TAN), far))
        x0, x1 = head[:, :-1], head[:, 1:]
        turn = torch.atan2(x0[..., 0] * x1[..., 1] - x0[..., 1] * x1[..., 0], (x0 * x1).sum(-1))
        # At the end of a steep segment, or where one begins, all the walls say is that there is
        # one ahead.
        turn = torch.where(self.steep[:, 1:] | self.steep[:, :-1], math.pi, turn)
        turn = torch.cat([turn, torch.full_like(turn[:, :1], math.pi)], 1)[rows, k]
        frame = torch.stack([x, self.seg_y[rows, k], self.seg_z[rows, k]], -1)
        return (self.waypoints[rows, k] + a[:, None] * x, frame, half,
                self.seg_len[rows, k] - a, turn)

    def trace(self, origin: torch.Tensor, dirs: torch.Tensor, max_m: float,
              iters: int = 40, tol_m: float = 1e-3) -> torch.Tensor:
        """Distance along each beam from ``origin`` (N, 3) in directions ``dirs`` (N, R, 3,
        unit) to the first wall, by sphere tracing on ``clearance``; ``inf`` past ``max_m``
        and 0 for an origin already outside. A beam that has not converged after ``iters``
        steps reads short (where it got to), never long."""
        dist = torch.zeros(dirs.shape[:2], dtype=dirs.dtype, device=dirs.device)
        for _ in range(int(iters)):
            c = self.clearance(origin[:, None, :] + dist[..., None] * dirs)
            dist = dist + torch.where(dist <= max_m, c.clamp(min=0.0), torch.zeros_like(c))
        c = self.clearance(origin[:, None, :] + dist[..., None] * dirs)
        inside = self.clearance(origin) > 0
        hit = c.abs() <= tol_m + 1e-6 * dist
        # Not converged (no hit, inside max_m): dist as it stands, which reads short.
        out = torch.where(hit | ~(dist > max_m), dist, torch.full_like(dist, float("inf")))
        return torch.where(inside[:, None], out, torch.zeros_like(out))
