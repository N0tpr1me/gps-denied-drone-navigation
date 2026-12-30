"""A position that leaps or stands still while the drone does neither is not believed.

PX4's EKF2 takes what the camera says for the truth, sooner or later. Two of the things a camera
does without warning (docs/surprises.md) put a drone in a tunnel on the wall that way:

- **A leap.** The camera takes another place for this one and its position jumps by a metre. EKF2
  turns the first second of it down and then resets to it, in one step. The controller sees itself
  a metre off its line and flies the metre.
- **A frozen picture.** The camera's process hangs and sends its last position again and again, on
  time, so nothing calls it stale. EKF2 takes the drone to be standing still, and the controller
  pushes to catch up with a target that it is in truth already ahead of: 3.6 m too far after 2.5 s.

Neither needs a wall to be seen; it is enough to know how a drone moves. This guard stands between
EKF2 and the controller (and before the centre filter, ``envs/route_follow/centre.py``) and looks at
EKF2's position, its velocity, the camera's own messages and the accelerometer:

- A step in the position larger than ``leap_m`` beyond what the velocity explains is taken out again
  (``offset``). After a gap in the camera's messages a step is EKF2 putting its own dead reckoning
  right, and is let through up to what that can have gathered (``imu_mps2``); after ``blind_s``
  without a camera the camera is believed whatever it says, since nothing else is left to go by.
- If the position later creeps back the way it leapt while the velocity says the drone does not
  move that way, the offset is given back as it goes.
- If the camera's position has not changed at all for ``frozen_s`` (a live one always has noise on
  it), the guard goes back to just before that and carries on with the accelerometer alone, telling
  the controller that the fix is stale. EKF2 is believed again once it agrees with that for
  ``agree_s``, or ``give_up_s`` after the camera is back; what is then between them is a
  correction or, if the accelerometer cannot have gone so wrong, a leap. An earlier leap may be
  undone by then: EKF2 is taken as it is or less its leaps, whichever agrees better.

Horizontal only: the height rests on the barometer. NumPy or torch, whichever module is passed as
``xp``: the mock flies it for many drones at once and the flight script in Gazebo for one, with the
same code. World ENU, SI.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class GuardConfig:
    enabled: bool = False
    leap_m: float = 0.2  # a step this much larger than the velocity explains is a leap
    gap_s: float = 1.0  # for so long after the camera was silent a step may be a correction,
    imu_mps2: float = 0.3  # as large as an accelerometer error of this can explain,
    blind_s: float = 3.0  # and after a silence this long as large as it likes
    frozen_s: float = 0.12  # the camera's position unchanged for this long: frozen
    agree_m: float = 0.5  # EKF2 is back when it is this near the dead reckoning
    agree_s: float = 0.2  # for this long,
    give_up_s: float = 2.0  # or when the camera has been back for this long
    blend_s: float = 1.0  # what is left between the two then fades with this time constant

    def __post_init__(self) -> None:
        if min(self.leap_m, self.gap_s, self.blind_s, self.frozen_s, self.agree_m, self.agree_s,
               self.give_up_s, self.blend_s) <= 0 or self.imu_mps2 < 0:
            raise ValueError("guard's distances and times must be positive")

    @classmethod
    def from_dict(cls, d: dict[str, Any] | None) -> GuardConfig:
        d = dict(d or {})
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown guard keys: {sorted(unknown)}")
        return cls(**d)


class PositionGuard:
    """``n`` drones. ``like`` is passed on to ``xp.zeros`` (torch: dtype and device)."""

    def __init__(self, cfg: GuardConfig, n: int, dt: float, xp: Any, **like: Any):
        self.cfg, self.n, self.xp, self.like = cfg, n, xp, like
        self.steps = int(math.ceil(cfg.frozen_s / dt)) + 4  # back to before it froze
        z = lambda *s: xp.zeros(s, **like)  # noqa: E731
        self.offset = z(n, 2)  # added to EKF2's position: the leaps taken out
        self.size = z(n)  # how large the offset was after the last leap
        self.soft = z(n, 2)  # what is left of the dead reckoning after a freeze, fading
        self.last_pos, self.last_fix = z(n, 2), z(n, 3)
        self.seen = z(n)  # steps since the reset, for the first one's sake
        self.same_s = z(n)  # how long the camera's position has not changed
        self.gap, self.since_gap = z(n), z(n) + 1e3  # the last silence: how long, how long ago
        self.blind = z(n) > 0  # it was longer than blind_s
        self.p, self.v = z(n, 2), z(n, 2)  # the dead reckoning
        self.coast_s, self.live_s, self.near_s = z(n), z(n), z(n)
        self.coasting = z(n) > 0
        self.past: deque = deque(maxlen=self.steps)  # (position, velocity, speed gained, offset)

    def reset(self, ids: Any) -> None:
        for x in (self.offset, self.size, self.soft, self.seen, self.same_s, self.gap, self.p,
                  self.v, self.coast_s, self.live_s, self.near_s):
            x[ids] = 0.0
        self.since_gap[ids] = 1e3
        self.coasting[ids] = self.blind[ids] = False
        # The new drone has no past: it starts where it is now (step fills it in).

    def step(self, pos: Any, vel: Any, fix: Any, stale: Any, dv: Any, dt: float,
             lost: Any = None) -> tuple[Any, Any, Any, Any]:
        """EKF2's ``pos`` and ``vel`` (N, 3), the camera's last position ``fix`` (N, 3), whether
        it is ``stale`` (N,) and the speed gained since the last step by the accelerometer ``dv``
        (N, 3). ``lost`` (N,): EKF2 has stopped giving a position altogether, as it does once the
        camera has been silent for 5 s; the same dead reckoning takes over. Returns the position
        and the velocity to fly on, whether they are dead reckoned (N,) and for how long already
        (N,) s."""
        c, xp = self.cfg, self.xp
        p, v, dv = pos[:, :2], vel[:, :2], dv[:, :2]
        first = self.seen == 0
        if bool(first.any()):
            f = first[:, None]
            self.last_pos = xp.where(f, p, self.last_pos)
            self.past = deque(((xp.where(f, p, a), xp.where(f, v, b), xp.where(f, 0.0 * dv, d),
                                xp.where(f, 0.0 * o, o)) for a, b, d, o in self.past),
                              maxlen=self.steps)
        self.seen = self.seen + 1

        # The camera: silent, or saying the same again?
        self.gap = xp.where(stale, xp.where(self.since_gap > 0, 0.0 * self.gap, self.gap) + dt,
                            self.gap)
        self.since_gap = xp.where(stale, 0.0 * self.since_gap, self.since_gap + dt)
        self.blind = (stale & (self.gap >= c.blind_s)) | (self.blind & (self.since_gap < c.gap_s))
        same = (fix == self.last_fix).all(-1) & ~stale & ~first
        self.last_fix = xp.where(same[:, None], self.last_fix, fix)
        self.same_s = xp.where(same, self.same_s + dt, 0.0 * self.same_s)
        frozen = self.same_s >= c.frozen_s
        frozen = frozen if lost is None else frozen | (lost & ~first)

        # A leap: more than the drone can have flown since the last step.
        step = p - self.last_pos - v * dt
        self.last_pos = 1.0 * p
        far = xp.sqrt((step * step).sum(-1))
        allowed = c.leap_m + (self.since_gap < c.gap_s) * (0.5 * c.imu_mps2 * self.gap * self.gap)
        leap = (far > allowed) & ~self.blind & ~self.coasting & ~frozen & ~first
        # Creeping back the way it came: the same, bit by bit.
        length = xp.sqrt((self.offset * self.offset).sum(-1))
        way = self.offset / (length + 1e-9)[:, None]
        back = (step * way).sum(-1)
        eased = xp.where(length - back < 0, 0.0 * length, length - back)
        eased = xp.where(eased > self.size, self.size, eased)
        crept = (length > 0) & ~self.coasting & (far <= c.leap_m)
        self.offset = xp.where(leap[:, None], self.offset - step,
                               xp.where(crept[:, None], eased[:, None] * way, self.offset))
        self.size = xp.where(leap, xp.sqrt((self.offset * self.offset).sum(-1)), self.size)

        # A frozen picture: from just before it, on the accelerometer.
        self.past.append((1.0 * p, 1.0 * v, 1.0 * dv, 1.0 * self.offset))
        begin = frozen & ~self.coasting
        if bool(begin.any()):
            (q, u, _, o), *rest = self.past
            for _, _, gained, _ in rest:
                q = q + (u + 0.5 * gained) * dt
                u = u + gained
            b = begin[:, None]
            self.p, self.v = xp.where(b, q, self.p), xp.where(b, u, self.v)
            self.offset = xp.where(b, o, self.offset)
            self.coasting = self.coasting | begin
        go = (self.coasting & ~begin)[:, None]
        self.p = xp.where(go, self.p + (self.v + 0.5 * dv) * dt, self.p)
        self.v = xp.where(go, self.v + dv, self.v)
        self.coast_s = xp.where(self.coasting, self.coast_s + dt, 0.0 * self.coast_s)
        live = self.coasting & ~frozen & ~stale
        # What is between the two: with the leaps still in EKF2's position, or with the camera
        # back where it was before them, whichever is the smaller.
        off = self.p - p
        undone = off + self.offset
        home = (undone * undone).sum(-1) < (off * off).sum(-1)
        off = xp.where(home[:, None], undone, off)
        near = live & ((off * off).sum(-1) < c.agree_m ** 2)
        self.live_s = xp.where(live, self.live_s + dt, 0.0 * self.live_s)
        self.near_s = xp.where(near, self.near_s + dt, 0.0 * self.near_s)
        done = (self.near_s >= c.agree_s) | (self.live_s >= c.give_up_s)
        # Further apart than the dead reckoning can have gone wrong: the camera came back in
        # another place, which is a leap.
        far = (off * off).sum(-1) > (c.leap_m + c.agree_m + 0.5 * c.imu_mps2 * self.coast_s
                                     * self.coast_s) ** 2
        far = far & ~self.blind
        self.offset = xp.where((done & home)[:, None], 0.0 * self.offset, self.offset)
        moved = (done & far)[:, None]
        self.offset = xp.where(moved, self.offset + off, self.offset)
        self.size = xp.where(done & far, xp.sqrt((self.offset * self.offset).sum(-1)), self.size)
        self.soft = xp.where(moved, 0.0 * self.soft, xp.where(
            done[:, None], off, self.soft * math.exp(-dt / c.blend_s)))
        self.coasting = self.coasting & ~done
        # What EKF2 still has to put right after a freeze is a correction, not a leap.
        self.gap = xp.where(self.coasting, self.coast_s, self.gap)
        self.since_gap = xp.where(self.coasting, 0.0 * self.since_gap, self.since_gap)

        k = self.coasting[:, None]
        out_p, out_v = 1.0 * pos, 1.0 * vel
        out_p[:, :2] = xp.where(k, self.p, p + self.soft) + self.offset
        out_v[:, :2] = xp.where(k, self.v, v)
        return out_p, out_v, self.coasting, self.coast_s
