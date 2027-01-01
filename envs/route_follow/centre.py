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
0). No threshold decides what a side passage is. It has one exception: where the two walls
disagree and even the smaller error is more than ``start_max_m``, nothing is corrected. That is a
narrower passage beside an opening (an aisle entered at an empty bay of its racks), not an
estimate that is a metre off. Without the exception the drone was put a metre out of the middle
and, because no width fits from there, stayed there (docs/route-places.md "The empty bay"). A
passage that really is wider or narrower now is believed once it has been so for ``wide_m`` or
``narrow_m`` of flight, if the line is still near its middle: room on one side alone is a chamber,
or a beam that reads too far.

The very first reading has no such history, so there it takes the passage to be as wide as the two
readings say while they differ by no more than ``start_max_m`` allows, and twice the nearer wall
otherwise.

Along the route the side walls say nothing, but the route does not go through walls (``_ahead``).
A wall ahead that is nearer than the next turn or the end allows moves the estimate on, and a wall
still beside the drone where the route should have opened moves it back.
A turn's far wall further off than expected moves the estimate back, but only where the beam really
ends on a wall within ``ahead_max_m`` of it. Both count only for a wall that has stood still while
the drone flew toward it (``_solid``): what a hanging beam reads flies along.

**The camera slides away.** It then reports a wrong speed as well as a wrong place. Put only the
place right and the drone flies beside the middle, by as much as makes up for the speed it believes
it has (0.9 m at 0.24 m/s, docs/surprises.md). So the side walls correct the speed too
(``rate``), by the share ``live_gain``; it fades with ``live_s`` where they say nothing.

**The camera is silent.** EKF2 then dead reckons on the accelerometer, whose small error grows into
a wrong speed and, in a few seconds, metres. The walls then correct the speed in full, and whatever
a beam hits serves as a mark that stands still (``_marks``): the wall ahead for the way along, the
side walls where they cannot be paired once the drone waits (``WaitInput``). When the camera is back
the estimate jumps to it, and what was learned since it went is let go.

**Up a shaft.** The up and down beams look along it, so the place across it that the side beams do
not see is the forward beam's (``_shaft``): in a round or square shaft the wall in front belongs
as far away as the side walls. In a steep pipe the up and down beams still cross it, at a slant.

Out in the open the offset is let go, and the ground stays no nearer than the floor was.

What it assumes is what the range inputs and the centring yardstick always assumed: the route
runs down the middle. It keeps no map: one offset, the width of the passage here and what the beams
end on.

``sim2real/route_follow/observe.py`` ``CentreFilter`` is the same filter in NumPy for one drone;
``sim2real/route_follow/tests/test_observe.py`` holds the two together.
"""

from __future__ import annotations

import math

import torch

from envs.route_follow.config import CentreInput
from envs.route_follow.routes import STEEP_DEG

# (the beam towards plus, the one towards minus, the body axis they lie on): RANGE_DIRS.
PAIRS = ((1, 2, 1), (3, 4, 2))
STEEP_RISE = math.sin(math.radians(STEEP_DEG))
PLUMB_RISE = 0.95  # a passage that rises more than this per metre is a shaft
STEEP_COS = 0.5  # the up and down beams are used up to this slant in a steep pipe


class CentreFilter:
    def __init__(self, cfg: CentreInput, num_envs: int, device: torch.device, dtype: torch.dtype):
        self.cfg = cfg
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=device)  # noqa: E731
        self.offset = z(num_envs, 3)  # added to the estimate, world, m
        self.rate = z(num_envs, 3)  # added to the estimate's velocity, world, m/s
        self.was_stale = z(num_envs) > 0
        self.silent_s = z(num_envs)
        self.held = z(num_envs, 3)  # the offset when the camera went silent
        # What the forward, left and right beams hit: which way it lies and how far out, m.
        self.mark_dir, self.mark = z(num_envs, 3, 3), z(num_envs, 3)
        self.mark_last = z(num_envs, 3) + math.nan  # nan: nothing marked
        # The wall ahead again, to see whether it stands still as the drone comes up to it.
        self.wall_dir, self.wall_at = z(num_envs, 3), z(num_envs) + math.nan
        self.wall_m = z(num_envs)  # flown toward it since then, m
        self.width = z(num_envs, 2)  # the passage across and up, m; 0: not measured yet
        self.widest = z(num_envs)  # across, the widest it has been
        self.new_width, self.new_for = z(num_envs, 2), z(num_envs, 2)  # a new one, seen for m
        self.last = z(num_envs, 2, 5) + math.inf  # the two readings before; inf: no return
        self.open_s = z(num_envs)  # how long there has been no roof, s

    def reset(self, ids: torch.Tensor) -> None:
        for x in (self.offset, self.rate, self.width, self.widest, self.new_width, self.new_for,
                  self.open_s):
            x[ids] = 0.0
        self.was_stale[ids] = False
        self.mark_last[ids] = self.wall_at[ids] = math.nan
        self.wall_m[ids] = 0.0
        self.last[ids] = math.inf

    def update(self, dt: float, moved: torch.Tensor, pos: torch.Tensor, line: torch.Tensor,
               frame: torch.Tensor, half: torch.Tensor, left: torch.Tensor, turn: torch.Tensor,
               body: torch.Tensor, r: torch.Tensor, ok: torch.Tensor,
               stale: torch.Tensor) -> None:
        """One set of readings ``r`` (N, 5) with usable flags ``ok``, ``dt`` s after the last
        and ``moved`` (N,) m further along the route. ``pos`` is the estimate, ``line`` the
        route's point nearest the corrected position, ``frame`` (N, 3, 3) the passage there
        (columns along, left, up), ``half`` (N, 2) how wide and how high half a passage
        can be with straight walls there, ``left`` (N,) the way to the segment's end and
        ``turn`` (N,) the heading change there (``RouteGeometry.passage_at``), ``body``
        (N, 3, 3) the drone's attitude (columns its axes in the world), and ``stale`` (N,)
        whether the estimate is dead reckoning."""
        c = self.cfg
        g = lambda tau: (1.0 - math.exp(-dt / tau), c.rate_gain * dt / (4.0 * tau * tau))  # noqa: E731
        gain, rate_gain = g(c.tau_s)
        gains = ((gain, rate_gain), g(c.tau_up_s))
        self.held = torch.where((stale & ~self.was_stale)[:, None], self.offset, self.held)
        back = (self.was_stale & ~stale)[:, None]
        self.was_stale = stale.clone()
        self.silent_s = torch.where(stale, self.silent_s + dt, 0.0)
        self.offset = torch.where(back, self.held, self.offset)
        self.rate = torch.where(back, 0.0, self.rate).clamp(-c.max_rate_mps, c.max_rate_mps)
        self.offset += self.rate * dt
        # With the camera there the speed is put right by a share, and forgotten along every axis
        # the walls say nothing about.
        share = torch.where(stale, 1.0, c.live_gain)
        fade = torch.where(stale, 0.0, 1.0 - math.exp(-dt / c.live_s))
        self._forget(fade, frame[:, :, 0])
        # The middle one of each beam's last three readings: one stray return moves nothing.
        r = torch.where(ok, r, torch.full_like(r, math.inf))
        last = torch.cat([self.last, r[:, None]], 1)
        self.last, r = last[:, 1:], last.median(1).values
        ok = torch.isfinite(r)
        straight = half > 0.5 * self.width
        rise = frame[:, 2, 0].abs()
        steep, plumb = rise > STEEP_RISE, rise > PLUMB_RISE
        lone = stale & (moved <= 1e-6)
        for i, (plus, minus, ax) in enumerate(PAIRS):
            across = frame[:, :, 1 + i]
            cos = (body[:, :, ax] * across).sum(-1)
            ahead = cos > 0  # else the drone faces back along the passage
            a = torch.where(ahead, r[:, plus], r[:, minus]) * cos.abs()
            b = torch.where(ahead, r[:, minus], r[:, plus]) * cos.abs()
            slant = torch.where(steep, STEEP_COS, c.min_cos) if i else c.min_cos
            seen = ok[:, plus] & ok[:, minus] & (cos.abs() > slant) & straight[:, i]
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
            # The line runs down the middle of the new width too, or it is no passage's width.
            fits = (wall_a + wall_b).abs() <= 2.0 * c.start_max_m
            take = again & (belief >= need) & ((new - width).abs() > c.same_m) & fits
            eased = width + (now - width) * moved.clamp(max=1.0)
            width = torch.where(take, new, torch.where(near, eased, width))
            err_a, err_b = wall_a - 0.5 * width, wall_b + 0.5 * width
            lo, hi = torch.minimum(err_a, err_b), torch.maximum(err_a, err_b)
            err = torch.maximum(lo, torch.minimum(hi, torch.zeros_like(hi)))  # median with 0
            # One wall alone, further out of place than an estimate gets between two corrections.
            alone = (hi - lo > c.same_m) & (err.abs() > c.start_max_m)
            err = torch.where(alone, 0.0, err)
            err = err.clamp(-c.max_step_m, c.max_step_m)
            err = torch.where(seen, err, torch.zeros_like(err))[:, None] * across
            self.offset -= gains[i][0] * err
            # A camera's speed is only corrected by two side walls that stand as far apart as they
            # should: one alone would not say when it is enough, and up the barometer has a say.
            both = stale | (seen & near & (i == 0))
            self.rate -= gains[i][1] * (share * both)[:, None] * err
            self._forget(torch.where(both, 0.0, fade), across)
            if i == 0:
                lone, known = lone & ~seen, seen & near
            self.width[:, i] = torch.where(seen, width, self.width[:, i])
            self.new_width[:, i] = torch.where(seen, new, self.new_width[:, i])
            self.new_for[:, i] = torch.where(seen, belief, self.new_for[:, i])
        self._shaft(gain, rate_gain * share, pos, line, frame, body, r, plumb & known & ok[:, 0])
        self.widest = torch.maximum(self.widest, self.width[:, 0])
        solid = self._solid(moved, pos, body, r, ok)
        down = self._ahead(gain, rate_gain * stale, pos, line, frame, left, turn, body, r, ok,
                           solid)
        self._marks(gain, rate_gain, pos, body, r, ok,
                    torch.stack([stale & (down | plumb), lone, lone], -1))
        # Out in the open (the floor still there and no roof) a GPS fix takes over from the drift
        # the offset stood for, so it is let go. The ground stays no nearer than the passage's
        # floor was: EKF2 steps its height by up to a metre when that fix comes, and with no roof
        # to hit, up is the safe way out.
        self.open_s = torch.where(ok[:, 4] & ~ok[:, 3] & ~steep, self.open_s + dt, 0.0)
        in_open = self.open_s > c.open_after_s
        self.offset *= torch.where(in_open, math.exp(-dt / c.open_tau_s), 1.0)[:, None]
        up = frame[:, :, 2]
        cos = (body[:, :, 2] * up).sum(-1)
        ground = ((pos + self.offset - line) * up).sum(-1) - r[:, 4] * cos
        low = (ground + 0.5 * self.width[:, 1] - c.ahead_slack_m).clamp(0.0, c.max_step_m)
        use = in_open & (cos > c.min_cos) & (self.width[:, 1] > 0)
        self.offset -= torch.where(use, gain * low, torch.zeros_like(low))[:, None] * up

    def _forget(self, share: torch.Tensor, axis: torch.Tensor) -> None:
        self.rate -= (share * (self.rate * axis).sum(-1))[:, None] * axis

    def _shaft(self, gain: float, rate_gain: torch.Tensor, pos: torch.Tensor,
               line: torch.Tensor, frame: torch.Tensor, body: torch.Tensor, r: torch.Tensor,
               use: torch.Tensor) -> None:
        """In a shaft whose width is known, the wall in front as far off as the side walls. A
        shaft that is no wider in front than ``start_max_m`` allows is round or square; in any
        other the route is not where the front wall would put it, and nothing is done."""
        c = self.cfg
        level = -torch.sign(frame[:, 2, 0])[:, None] * frame[:, :, 2]  # the way the drone faces
        cos = (body[:, :, 0] * level).sum(-1)
        reach = torch.where(use, r[:, 0], torch.zeros_like(r[:, 0]))
        err = ((pos + self.offset - line) * level).sum(-1) + reach * cos - 0.5 * self.width[:, 0]
        use = use & (cos > c.ahead_cos) & (err.abs() <= c.start_max_m)
        err = torch.where(use, err.clamp(-c.max_step_m, c.max_step_m), 0.0)[:, None] * level
        self.offset -= gain * err
        self.rate -= rate_gain[:, None] * err

    def _solid(self, moved: torch.Tensor, pos: torch.Tensor, body: torch.Tensor,
               r: torch.Tensor, ok: torch.Tensor) -> torch.Tensor:
        """Whether what the forward beam reads is a wall (N,): it has stood still for ``solid_m``
        of flight toward it. A beam that hangs, or with something in front of it, reads a wall
        that moves along with the drone."""
        c = self.cfg
        ahead = torch.cat([body[:, :2, 0], torch.zeros_like(body[:, :1, 0])], -1)
        ahead = ahead / ahead.norm(dim=-1, keepdim=True).clamp(min=1e-6)
        reach = torch.where(ok[:, 0], r[:, 0], torch.full_like(r[:, 0], math.nan))[:, None]
        hit = pos + self.offset + reach * body[:, :, 0]
        self.wall_m += moved
        near = ((hit * self.wall_dir).sum(-1) - self.wall_at).abs() <= (
            c.same_m + c.solid_frac * self.wall_m)
        stands = near & ((body[:, :, 0] * self.wall_dir).sum(-1) > c.ahead_cos)
        self.wall_dir = torch.where(stands[:, None], self.wall_dir, ahead)
        self.wall_at = torch.where(stands, self.wall_at, (hit * ahead).sum(-1))
        self.wall_m = torch.where(stands, self.wall_m, torch.zeros_like(self.wall_m))
        return self.wall_m >= c.solid_m

    def _ahead(self, gain: float, rate_gain: torch.Tensor, pos: torch.Tensor, line: torch.Tensor,
               frame: torch.Tensor, left: torch.Tensor, turn: torch.Tensor, body: torch.Tensor,
               r: torch.Tensor, ok: torch.Tensor, solid: torch.Tensor) -> torch.Tensor:
        """How far along the drone is, from the one thing the walls say about it: the route does
        not go through them. A wall ahead nearer than the route's next turn or its end allows:
        the drone is further on than it thinks. A wall still beside it where the route should
        have opened to that side, or a turn's far wall that is too far off: not as far. At the
        route's end more room says nothing, since the tunnel may go on. Returns whether the
        forward beam runs down the passage (N,), and not into its side, floor or roof."""
        c = self.cfg
        hw, hh = 0.5 * self.width[:, 0].clamp(min=1e-3), 0.5 * self.width[:, 1].clamp(min=1e-3)
        other = (self.new_width - self.width).abs()
        sure = (other <= c.same_m).all(-1) & (self.new_for >= c.narrow_m).all(-1)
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
        miss = hit[:, 0] - room
        # A wall that is too near counts whatever the passage's width is doing (the last of a
        # tunnel narrows), by as much as that leaves; one too far only while it is steady, and by
        # what it is too far for the widest the passage has been: past the turn at the end of a
        # narrow stretch it may be that wide again.
        far = 0.5 * (self.widest - self.width[:, 0]) / torch.sin(ang).clamp(min=0.1)
        slack = c.ahead_slack_m + torch.where(
            miss > 0, far, torch.where(sure, 0.0, 0.5 * other[:, 0]))
        short = miss.sign() * (miss.abs() - slack).clamp(min=0.0)
        short = torch.where(corner, short, short.clamp(max=0.0))  # a tunnel may go on past the end
        short = torch.where(down & solid & (ang > c.corner_rad[0]), short, torch.zeros_like(short))
        # The wall beside it on the side the route turns to, which ends tan(turn / 2) half
        # widths before the turn.
        across = (body[:, :, 1] * frame[:, :, 1]).sum(-1)
        side = torch.where((turn > 0) == (across > 0), r[:, 1], r[:, 2]) * across.abs()
        side = side + torch.sign(turn) * off[:, 1]
        still = corner & (across.abs() > c.ahead_cos) & ((side - hw).abs() <= c.same_m)
        early = (off[:, 0] + hw * torch.tan(0.5 * ang) - c.ahead_slack_m).clamp(min=0.0)
        early = torch.where(still & sure, early, torch.zeros_like(early))
        err = torch.where(short > 0, torch.maximum(short, early), short + early)
        use = (sure | (short < 0)) & (err.abs() < c.ahead_max_m) & (self.width > 0).all(-1)
        err = err.clamp(-c.max_step_m, c.max_step_m)
        err = torch.where(use, err, torch.zeros_like(err))[:, None] * frame[:, :, 0]
        self.offset -= gain * err
        self.wall_at -= gain * (err * self.wall_dir).sum(-1)
        self.rate -= rate_gain[:, None] * err  # one-sided: only while it has to
        return down

    def _marks(self, gain: float, rate_gain: float, pos: torch.Tensor, body: torch.Tensor,
               r: torch.Tensor, ok: torch.Tensor, use: torch.Tensor) -> None:
        """While the camera is silent, what a beam hits is a mark that stands still: the forward
        beam's while it runs down the passage (with the nose up to brake it ends on the roof,
        and that place moves with the nose), the side beams' once the drone waits and the two
        walls cannot be paired (``use``, (N, 3)). If the mark seems to move, it is the estimate
        that does. A beam that suddenly reads something else gets a new mark; one that would mean
        more than the accelerometer can have gone wrong by (a beam that hangs) is not believed."""
        c = self.cfg
        dirs = torch.stack([body[:, :, 0], body[:, :, 1], -body[:, :, 1]], 1)  # (N, 3, 3)
        level = torch.cat([dirs[..., :2], torch.zeros_like(dirs[..., :1])], -1)
        level = level / level.norm(dim=-1, keepdim=True).clamp(min=1e-6)
        fresh = torch.isnan(self.mark_last)
        d = torch.where(fresh[..., None], level, self.mark_dir)
        at = pos + self.offset
        cos = (dirs * d).sum(-1)
        reach = torch.where(ok[:, :3], r[:, :3], torch.zeros_like(r[:, :3]))
        place = (at[:, None] * d).sum(-1) + reach * cos
        good = use & ok[:, :3] & (cos > c.ahead_cos)
        same = good & ~fresh & ((place - self.mark_last).abs() < c.mark_jump_m)
        self.mark = torch.where(same, self.mark, place)
        self.mark_dir = torch.where(same[..., None], self.mark_dir, d)
        self.mark_last = torch.where(good & (same | fresh), place, math.nan)
        err = torch.where(same, place - self.mark, torch.zeros_like(place))
        err = err.clamp(-c.max_step_m, c.max_step_m)
        t = self.silent_s[:, None]
        most = c.same_m + 0.5 * c.imu_mps2 * t * t
        moved = ((self.offset - self.held)[:, None] * d).sum(-1)
        fits = (moved - gain * err).abs() <= torch.maximum(most, moved.abs())
        err = torch.where(fits, err, torch.zeros_like(err))
        both = same[:, 1:].sum(-1).clamp(min=1)
        step = err[:, :1] * d[:, 0] + (err[:, 1:, None] * d[:, 1:]).sum(1) / both[:, None]
        self.offset -= gain * step
        self.rate -= rate_gain * step
