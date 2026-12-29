"""The position estimate kept to the middle of the passage by the side, roof and floor beams.

A position estimate drifts with the distance flown, and nothing in a tunnel puts it right again:
after 300 m it is 1 to 2 m off, more than the room beside the drone, and a controller that
follows it flies into the wall (docs/route-centre-filter.md). The rangefinders do know where the
middle is. This is the small classical filter between the two: it keeps a slow correction
(``offset``, world frame) that is added to the estimate before the controller sees it, so quick
motion still comes from the estimate and only the slow part, the drift, from the walls.

The two walls are read as places across the route's line: the corrected position plus the
reading on one side, minus the reading on the other. In a passage of width ``width`` with the
line down its middle they belong at plus and minus half of it.

- The estimate has drifted: both walls are out of place by the same amount. That amount is taken
  out, with time constant ``tau_s``.
- One side opens (a side passage, a corner), or something stands on one side: one wall moved and
  the other did not. Nothing is corrected.

Both are one rule: the correction is the middle one of (left wall's error, right wall's error,
0). No threshold decides what a side passage is. A passage that really is wider or narrower now
is believed once it has been so for ``wide_m`` or ``narrow_m`` of flight.

The very first reading has no such history, so there it takes the passage to be as wide as the two
readings say while they differ by no more than ``start_max_m`` allows, and twice the nearer wall
otherwise.

Along the route the side walls say nothing, but the route does not go through walls (``_ahead``).
A wall ahead that is nearer than the next turn or the end allows moves the estimate on, and a wall
still beside the drone where the route should have opened moves it back. More room than expected
moves nothing: a crossing looks the same.

Out in the open the offset is let go, and the ground stays no nearer than the floor was.

What it assumes is what the range inputs and the centring yardstick always assumed: the route
runs down the middle. It keeps no map: one offset and the width of the passage here.

``sim2real/route_follow/observe.py`` ``CentreFilter`` is the same filter in NumPy for one drone;
``sim2real/route_follow/tests/test_observe.py`` holds the two together.
"""

from __future__ import annotations

import math

import torch

from envs.route_follow.config import CentreInput

# (the beam towards plus, the one towards minus, the body axis they lie on): RANGE_DIRS.
PAIRS = ((1, 2, 1), (3, 4, 2))


class CentreFilter:
    def __init__(self, cfg: CentreInput, num_envs: int, device: torch.device, dtype: torch.dtype):
        self.cfg = cfg
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=device)  # noqa: E731
        self.offset = z(num_envs, 3)  # added to the estimate, world, m
        self.width = z(num_envs, 2)  # the passage across and up, m; 0: not measured yet
        self.new_width, self.new_for = z(num_envs, 2), z(num_envs, 2)  # a new one, seen for m
        self.last = z(num_envs, 2, 5) + math.inf  # the two readings before; inf: no return
        self.open_s = z(num_envs)  # how long there has been no roof, s

    def reset(self, ids: torch.Tensor) -> None:
        for x in (self.offset, self.width, self.new_width, self.new_for, self.open_s):
            x[ids] = 0.0
        self.last[ids] = math.inf

    def update(self, dt: float, moved: torch.Tensor, pos: torch.Tensor, line: torch.Tensor,
               frame: torch.Tensor, half: torch.Tensor, left: torch.Tensor, turn: torch.Tensor,
               body: torch.Tensor, r: torch.Tensor, ok: torch.Tensor) -> None:
        """One set of readings ``r`` (N, 5) with usable flags ``ok``, ``dt`` s after the last
        and ``moved`` (N,) m further along the route. ``pos`` is the estimate, ``line`` the
        route's point nearest the corrected position, ``frame`` (N, 3, 3) the passage there
        (columns along, left, up), ``half`` (N,) how wide half a passage can be with straight
        walls there, ``left`` (N,) the way to the segment's end and ``turn`` (N,) the heading
        change there (``RouteGeometry.passage_at``), and ``body`` (N, 3, 3) the drone's attitude
        (columns its axes in the world)."""
        c = self.cfg
        gain = 1.0 - math.exp(-dt / c.tau_s)
        # The middle one of each beam's last three readings: one stray return moves nothing.
        r = torch.where(ok, r, torch.full_like(r, math.inf))
        last = torch.cat([self.last, r[:, None]], 1)
        self.last, r = last[:, 1:], last.median(1).values
        ok = torch.isfinite(r)
        straight = half > 0.5 * self.width[:, 0]
        for i, (plus, minus, ax) in enumerate(PAIRS):
            across = frame[:, :, 1 + i]
            cos = (body[:, :, ax] * across).sum(-1)
            ahead = cos > 0  # else the drone faces back along the passage
            a = torch.where(ahead, r[:, plus], r[:, minus]) * cos.abs()
            b = torch.where(ahead, r[:, minus], r[:, plus]) * cos.abs()
            seen = ok[:, plus] & ok[:, minus] & (cos.abs() > c.min_cos) & straight
            y = ((pos + self.offset - line) * across).sum(-1)
            wall_a, wall_b = y + a, y - b
            # The first reading: a little off the middle is the estimate's error since the
            # take-off (EKF2's height starts up to 0.45 m off); more is a side passage, and the
            # nearer wall is the passage's.
            first = seen & (self.width[:, i] <= 0)
            start = torch.where((wall_a + wall_b).abs() <= 2.0 * c.start_max_m, a + b,
                                2.0 * torch.minimum(wall_a, -wall_b).clamp(min=0.1))
            width = torch.where(first, start, self.width[:, i])
            # A new width builds up belief while it lasts, up to wide_m of flight, and loses it
            # quicker (all of it in narrow_m) when it does not.
            now = a + b
            again = (now - self.new_width[:, i]).abs() <= c.same_m
            belief = self.new_for[:, i] + torch.where(again, moved, -c.wide_m / c.narrow_m * moved)
            new = torch.where(belief < 0, now, self.new_width[:, i])
            belief = belief.clamp(0.0, c.wide_m)
            need = torch.where(new < width, c.narrow_m, c.wide_m)
            near = (now - width).abs() <= c.same_m
            take = (belief >= need) & ((new - width).abs() > c.same_m)
            eased = width + (now - width) * moved.clamp(max=1.0)
            width = torch.where(take, new, torch.where(near, eased, width))
            err_a, err_b = wall_a - 0.5 * width, wall_b + 0.5 * width
            lo, hi = torch.minimum(err_a, err_b), torch.maximum(err_a, err_b)
            err = torch.maximum(lo, torch.minimum(hi, torch.zeros_like(hi)))  # median with 0
            err = err.clamp(-c.max_step_m, c.max_step_m)
            self.offset -= torch.where(seen, gain * err, torch.zeros_like(err))[:, None] * across
            self.width[:, i] = torch.where(seen, width, self.width[:, i])
            self.new_width[:, i] = torch.where(seen, new, self.new_width[:, i])
            self.new_for[:, i] = torch.where(seen, belief, self.new_for[:, i])
        self._ahead(gain, pos, line, frame, left, turn, body, r, ok)
        # Out in the open (the floor still there and no roof) a GPS fix takes over from the drift
        # the offset stood for, so it is let go. The ground stays no nearer than the passage's
        # floor was: EKF2 steps its height by up to a metre when that fix comes, and with no roof
        # to hit, up is the safe way out.
        self.open_s = torch.where(ok[:, 4] & ~ok[:, 3], self.open_s + dt, 0.0)
        in_open = self.open_s > c.open_after_s
        fade = math.exp(-dt / c.open_tau_s)
        self.offset *= torch.where(in_open, fade, 1.0)[:, None]
        up = frame[:, :, 2]
        cos = (body[:, :, 2] * up).sum(-1)
        ground = ((pos + self.offset - line) * up).sum(-1) - r[:, 4] * cos
        low = (ground + 0.5 * self.width[:, 1] - c.ahead_slack_m).clamp(0.0, c.max_step_m)
        use = in_open & (cos > c.min_cos) & (self.width[:, 1] > 0)
        self.offset -= torch.where(use, gain * low, torch.zeros_like(low))[:, None] * up

    def _ahead(self, gain: float, pos: torch.Tensor, line: torch.Tensor, frame: torch.Tensor,
               left: torch.Tensor, turn: torch.Tensor, body: torch.Tensor, r: torch.Tensor,
               ok: torch.Tensor) -> None:
        """How far along the drone is, from the one thing the walls say about it: the route does
        not go through them. A wall ahead nearer than the route's next turn or its end allows:
        the drone is further on than it thinks. A wall still beside it where the route should
        have opened to that side: not as far. More room than expected says nothing, since a
        crossing or a side passage looks the same."""
        c = self.cfg
        hw, hh = 0.5 * self.width[:, 0].clamp(min=1e-3), 0.5 * self.width[:, 1].clamp(min=1e-3)
        sure = ((self.new_width - self.width).abs() <= c.same_m).all(-1) & (
            self.new_for >= c.narrow_m).all(-1)
        ang = turn.abs()
        corner = (ang > c.corner_rad[0]) & (ang < c.corner_rad[1])
        off = torch.einsum("nij,ni->nj", frame, pos + self.offset - line)
        off[:, 0] -= left  # from here on along is measured from the segment's end
        # The wall ahead, if the forward beam runs down the passage and not into its side: at a
        # turn the far side of the next passage, at an end (or where the route turns back) half
        # a passage's width away at least; both are nearer off the line in a round tunnel.
        f = torch.where(ok[:, 0], r[:, 0], torch.zeros_like(left))
        beam = torch.einsum("nij,ni->nj", frame, body[:, :, 0]) * f[:, None]
        hit = off + beam
        rho2 = (hit[:, 1] / hw) ** 2 + (hit[:, 2] / hh) ** 2
        down = ok[:, 0] & (rho2 < c.ahead_frac ** 2) & (beam[:, 0] > c.ahead_cos * f)
        skew = hit[:, 1] * torch.sign(turn) * torch.cos(turn)
        round_hw = hw * torch.sqrt((1.0 - (hit[:, 2] / hh) ** 2).clamp(min=0.0))
        room = torch.where(corner, (round_hw + skew) / torch.sin(ang).clamp(min=0.1),
                           hw * torch.sqrt((1.0 - rho2).clamp(min=0.0)))
        short = (hit[:, 0] - room + c.ahead_slack_m).clamp(max=0.0)
        short = torch.where(down & (ang > c.corner_rad[0]), short, torch.zeros_like(short))
        # The wall beside it on the side the route turns to, which ends tan(turn / 2) half
        # widths before the turn.
        across = (body[:, :, 1] * frame[:, :, 1]).sum(-1)
        side = torch.where((turn > 0) == (across > 0), r[:, 1], r[:, 2]) * across.abs()
        side = side + torch.sign(turn) * off[:, 1]
        still = corner & (across.abs() > c.ahead_cos) & ((side - hw).abs() <= c.same_m)
        early = (off[:, 0] + hw * torch.tan(0.5 * ang) - c.ahead_slack_m).clamp(min=0.0)
        early = torch.where(still, early, torch.zeros_like(early))
        err = short + early
        use = sure & (err.abs() < c.ahead_max_m)
        step = gain * err.clamp(-c.max_step_m, c.max_step_m)
        self.offset -= torch.where(use, step, torch.zeros_like(step))[:, None] * frame[:, :, 0]
