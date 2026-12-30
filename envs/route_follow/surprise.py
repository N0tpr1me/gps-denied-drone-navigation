"""Things that go wrong without warning on a route: what, when and how hard is drawn per episode.

Every earlier stress set makes one known thing worse from the first second to the last
(``eval/configs/route_follow_stress.yaml``). A real flight meets something else: it is going
well, then a train pushes the air through the tunnel, and while the drone is still rocking the
camera jumps. This module draws such a flight's events (``draw``): how many, which, at what
moment, how strong, which way. None of them is announced to the controller, and neither the route
policy nor the centre filter was made with any of the combinations in mind (docs/surprises.md).

| kind | what it stands for | size | how long |
| --- | --- | --- | --- |
| ``jump`` | the camera takes the wrong place, or GPS comes back off | 0.5 to 2 m | for good |
| ``slide`` | the camera follows something that moves (dust) | 0.1 to 0.4 m/s | 3 to 8 s, kept |
| ``silence`` | the camera or its link stops | - | 2 to 8 s |
| ``freeze`` | the camera's picture hangs: same position, still on time | - | 1 to 3 s |
| ``turn`` | steel or a cable swings the compass heading | 10 to 30 deg | 3 to 10 s |
| ``door`` | a door or a train steps the pressure the height comes from | 0.3 to 1 m | 3 to 10 s |
| ``blast`` | a train, a fan or a door drives the air, from any side | 4 to 10 m/s | 1 to 4 s |
| ``knock`` | something hits the drone: a bird, a cable, a falling stone | 0.5 to 1.5 m/s | 0.15 s |
| ``weak`` | a chipped propeller or a tired battery: less thrust | 10 to 25 % | for good |
| ``beam_dead`` | one rangefinder dies | - | for good |
| ``beam_stuck`` | one rangefinder repeats its last reading | - | 5 to 20 s |
| ``beam_block`` | something in front of one rangefinder | 0.3 to 0.8 of the way | 2 to 6 s |
| ``beam_long`` | a wet or shiny wall: one rangefinder reads too far | 0.5 to 3 m | 3 to 10 s |
| ``fog`` | dust or steam: readings lost, others short | 30 to 80 % lost | 3 to 8 s |

The sizes are assumptions, not measurements. A knock moves the drone and does not spin it, and
what stands in front of a rangefinder cannot be hit.

``shift_m`` is the surprise that is there from the start: the passage lies beside where the plan
has it. The walls are moved, the route is not; never by more than 0.6 of the room the drone has.

``draw`` is NumPy only, and the Gazebo runner flies the same draws
(``sim2real/route_follow/surprise.py``). ``Surprises`` applies them to many mock drones at once.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:
    import torch

INF = math.inf
# kind -> (size from, to), (seconds from, to)
KINDS: dict[str, tuple[tuple[float, float], tuple[float, float]]] = {
    "jump": ((0.5, 2.0), (INF, INF)),
    "slide": ((0.1, 0.4), (3.0, 8.0)),
    "silence": ((1.0, 1.0), (2.0, 8.0)),
    "freeze": ((1.0, 1.0), (1.0, 3.0)),
    "turn": ((10.0, 30.0), (3.0, 10.0)),
    "door": ((0.3, 1.0), (3.0, 10.0)),
    "blast": ((4.0, 10.0), (1.0, 4.0)),
    "knock": ((0.5, 1.5), (0.15, 0.15)),
    "weak": ((0.10, 0.25), (INF, INF)),
    "beam_dead": ((1.0, 1.0), (INF, INF)),
    "beam_stuck": ((1.0, 1.0), (5.0, 20.0)),
    "beam_block": ((0.3, 0.8), (2.0, 6.0)),
    "beam_long": ((0.5, 3.0), (3.0, 10.0)),
    "fog": ((0.3, 0.8), (3.0, 8.0)),
}
NAMES = tuple(KINDS)
NUM_BEAMS = 5
FOG_SHORT = 0.2  # the share of a fog's readings that come back short,
FOG_SHORT_FRAC = (0.1, 0.9)  # from this much of the way
TURN_RAMP_S = 1.0  # EKF2 follows a compass over about this long
SHIFT_ROOM_FRAC = 0.6


@dataclass(frozen=True)
class SurpriseConfig:
    """``events``: how many per episode, (min, max). ``kinds``: drawn from these, evenly.
    ``first_s``: not before; ``last_s``: not in the last seconds of flying. Off by default."""

    events: tuple[int, int] = (0, 0)
    kinds: tuple[str, ...] = NAMES
    shift_m: tuple[float, float] = (0.0, 0.0)
    first_s: float = 2.0
    last_s: float = 2.0

    def __post_init__(self) -> None:
        for name in ("events", "shift_m"):
            v = getattr(self, name)
            v = (v, v) if isinstance(v, (int, float)) else tuple(v)
            if len(v) != 2 or not 0 <= v[0] <= v[1]:
                raise ValueError(f"surprise {name} must be (min, max) with 0 <= min <= max")
            object.__setattr__(self, name, v)
        object.__setattr__(self, "kinds", tuple(self.kinds))
        unknown = set(self.kinds) - set(NAMES)
        if unknown or not self.kinds:
            raise ValueError(f"surprise kinds must be some of {NAMES}, got {sorted(unknown)}")
        if self.first_s < 0 or self.last_s < 0:
            raise ValueError("surprise first_s and last_s must be >= 0")

    @property
    def active(self) -> bool:
        return self.events[1] > 0 or self.shift_m[1] > 0

    @classmethod
    def from_dict(cls, d: dict[str, Any] | None) -> SurpriseConfig:
        d = dict(d or {})
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown surprise keys: {sorted(unknown)}")
        return cls(**d)


@dataclass
class Events:
    """``events[1]`` slots per episode; ``kind`` -1 is an empty one."""

    kind: np.ndarray  # (N, M) index into NAMES
    at: np.ndarray  # (N, M) s into the route
    duration: np.ndarray  # (N, M) s, inf for good
    size: np.ndarray  # (N, M) in the kind's own unit
    direction: np.ndarray  # (N, M, 3) unit, horizontal; its x sign is a door's
    beam: np.ndarray  # (N, M) which rangefinder

    def listed(self, i: int = 0) -> list[dict[str, Any]]:
        """Episode ``i``'s events in order of time, for a file or a table."""
        rows = [{"kind": NAMES[k], "at_s": float(self.at[i, j]),
                 "duration_s": float(self.duration[i, j]), "size": float(self.size[i, j]),
                 "direction": [float(v) for v in self.direction[i, j]],
                 "beam": int(self.beam[i, j])}
                for j, k in enumerate(self.kind[i]) if k >= 0]
        return sorted(rows, key=lambda r: r["at_s"])


def draw(cfg: SurpriseConfig, n: int, fly_s: np.ndarray, rng: np.random.Generator) -> Events:
    """``n`` episodes' events; ``fly_s`` (n,) is how long each route is flown."""
    m = cfg.events[1]
    count = rng.integers(cfg.events[0], m + 1, size=n)
    pick = np.array([NAMES.index(k) for k in cfg.kinds])[rng.integers(0, len(cfg.kinds), (n, m))]
    span = np.maximum(np.asarray(fly_s) - cfg.first_s - cfg.last_s, 0.0)
    at = cfg.first_s + rng.random((n, m)) * span[:, None]
    size_rng = np.array([KINDS[k][0] for k in NAMES])[pick]
    dur_rng = np.array([KINDS[k][1] for k in NAMES])[pick]
    u, v = rng.random((n, m)), rng.random((n, m))
    size = size_rng[..., 0] + u * (size_rng[..., 1] - size_rng[..., 0])
    ends = np.isfinite(dur_rng[..., 1])
    lo, hi = np.where(ends, dur_rng[..., 0], 0.0), np.where(ends, dur_rng[..., 1], 0.0)
    duration = np.where(ends, lo + v * (hi - lo), INF)
    a = rng.uniform(0.0, 2.0 * math.pi, (n, m))
    direction = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], -1)
    beam = rng.integers(0, NUM_BEAMS, (n, m))
    kind = np.where(np.arange(m)[None, :] < count[:, None], pick, -1)
    return Events(kind, at, duration, size, direction, beam)


def draw_shift(cfg: SurpriseConfig, room: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """(n, 3) m: how far the walls stand from where the plan has them. ``room`` (n,): what the
    drone has beside it on the line, in the tightest place."""
    n = len(room)
    far = np.minimum(rng.uniform(*cfg.shift_m, size=n), SHIFT_ROOM_FRAC * np.maximum(room, 0.0))
    a = rng.uniform(0.0, 2.0 * math.pi, n)
    return np.stack([far * np.cos(a), far * np.sin(a), np.zeros(n)], -1)


def as_gusts(ev: Events, mass: float, k_quad: np.ndarray
             ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The blasts and knocks as extra gusts for ``envs/disturbance``: starts, durations (N, M) and
    winds (N, M, 3). A knock is the gust that changes the drone's speed by its size: drag is
    ``k_quad`` v^2, so v = sqrt(mass size / (k_quad seconds))."""
    blast, knock = ev.kind == NAMES.index("blast"), ev.kind == NAMES.index("knock")
    secs = np.where(np.isfinite(ev.duration), ev.duration, 0.0)
    hit = np.sqrt(mass * ev.size / (np.asarray(k_quad)[:, None] * np.maximum(secs, 1e-3)))
    speed = np.where(blast, ev.size, np.where(knock, hit, 0.0))
    return np.where(blast | knock, ev.at, 0.0), np.where(blast | knock, secs, 0.0), \
        speed[..., None] * ev.direction


class Surprises:
    """The events of ``n`` mock drones on tensors: what each one does to the estimate, the
    heading, the barometer, the rangefinders and the thrust. The air (``as_gusts``) and the
    shifted walls go in through the env's own wind and geometry."""

    def __init__(self, cfg: SurpriseConfig, n: int, seed: int, device: torch.device,
                 dtype: torch.dtype):
        import torch

        self.cfg, self.n, self.device, self.dtype = cfg, n, device, dtype
        self.rng = np.random.default_rng([int(seed), 0x5B2])
        self.gen = torch.Generator(device=device).manual_seed(int(seed) * 7883 + 0x5B2)
        m = cfg.events[1]
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=device)  # noqa: E731
        self.kind = torch.full((n, m), -1, dtype=torch.long, device=device)
        self.beam = torch.zeros(n, m, dtype=torch.long, device=device)
        self.at, self.duration, self.size = z(n, m), z(n, m), z(n, m)
        self.direction = z(n, m, 3)
        self.events: list[list[dict[str, Any]]] = [[] for _ in range(n)]
        self.held_pos = z(n, 3)  # a frozen picture's position
        self.held = torch.zeros(n, dtype=torch.bool, device=device)
        self.silent_s = z(n)
        self.stuck = torch.full((n, NUM_BEAMS), math.nan, dtype=dtype, device=device)

    def reset(self, ids: torch.Tensor, fly_s: np.ndarray) -> Events:
        import torch

        ev = draw(self.cfg, int(ids.numel()), fly_s, self.rng)
        t = lambda a: torch.as_tensor(a, dtype=self.dtype, device=self.device)  # noqa: E731
        self.kind[ids] = torch.as_tensor(ev.kind, device=self.device)
        self.beam[ids] = torch.as_tensor(ev.beam, device=self.device)
        self.at[ids], self.duration[ids], self.size[ids] = t(ev.at), t(ev.duration), t(ev.size)
        self.direction[ids] = t(ev.direction)
        for j, i in enumerate(ids.tolist()):
            self.events[i] = ev.listed(j)
        self.clear(ids)
        return ev

    def clear(self, ids: torch.Tensor) -> None:
        self.held[ids] = False
        self.silent_s[ids] = 0.0
        self.stuck[ids] = math.nan

    def _on(self, name: str, t: torch.Tensor) -> torch.Tensor:
        """(N, M): the events of this kind going on at ``t`` (N,)."""
        since = t[:, None] - self.at
        return (self.kind == NAMES.index(name)) & (since >= 0) & (since < self.duration)

    def _begun(self, name: str, t: torch.Tensor) -> torch.Tensor:
        """(N, M) s since each event of this kind began, no longer than it lasts; else 0."""
        since = (t[:, None] - self.at).clamp(min=0.0).minimum(self.duration)
        return since * (self.kind == NAMES.index(name))

    def estimate(self, pos: torch.Tensor, vel: torch.Tensor, stale: torch.Tensor,
                 age: torch.Tensor, t: torch.Tensor, dt: float) -> tuple[torch.Tensor, ...]:
        """What the camera reports once the events are in it: position, velocity, stale, age."""
        import torch

        far = self.size * self._on("jump", t) + self.size * self._begun("slide", t)
        pos = pos + (far[..., None] * self.direction).sum(1)
        fast = self.size * self._on("slide", t)  # it sees itself move, too
        vel = vel + (fast[..., None] * self.direction).sum(1)
        frozen = self._on("freeze", t).any(-1)
        self.held_pos = torch.where((frozen & ~self.held)[:, None], pos, self.held_pos)
        self.held = frozen
        pos = torch.where(frozen[:, None], self.held_pos, pos)
        vel = torch.where(frozen[:, None], torch.zeros_like(vel), vel)
        silent = self._on("silence", t).any(-1)
        self.silent_s = torch.where(silent, self.silent_s + dt, 0.0)
        return pos, vel, stale | silent, torch.maximum(age, self.silent_s)

    def heading(self, t: torch.Tensor) -> torch.Tensor:
        """(N,) rad: how far the heading PX4 believes is off, left positive."""
        since = t[:, None] - self.at
        left = self.duration - since  # it swings back as it came
        ramp = (since.minimum(left) / TURN_RAMP_S).clamp(0.0, 1.0) * self._on("turn", t)
        side = 1.0 - 2.0 * (self.direction[..., 0] < 0).to(self.dtype)
        return (ramp * self.size * side).sum(-1) * (math.pi / 180.0)

    def baro(self, t: torch.Tensor) -> torch.Tensor:
        """(N,) m the barometer's height is off by."""
        side = 1.0 - 2.0 * (self.direction[..., 0] < 0).to(self.dtype)
        return (self._on("door", t) * self.size * side).sum(-1)

    def power(self, t: torch.Tensor) -> torch.Tensor:
        """(N,) the share of the commanded thrust the rotors still give."""
        return (1.0 - self._on("weak", t) * self.size).prod(-1)

    def beams(self, r: torch.Tensor, t: torch.Tensor) -> torch.Tensor:
        """The five readings (N, 5) with the events in them; ``inf`` is no return."""
        import torch

        def per_beam(name: str, value: torch.Tensor) -> torch.Tensor:
            on = self._on(name, t).to(self.dtype)
            return torch.zeros_like(r).scatter_reduce(1, self.beam, on * value, "amax")

        r = r + per_beam("beam_long", self.size)
        block = per_beam("beam_block", self.size)
        r = torch.where(block > 0, r * block, r)
        one = torch.ones_like(self.size)
        stuck = per_beam("beam_stuck", one) > 0
        self.stuck = torch.where(stuck, torch.where(self.stuck.isnan(), r, self.stuck), math.nan)
        r = torch.where(stuck, self.stuck, r)
        lost = (self._on("fog", t) * self.size).amax(-1) if self.size.shape[1] else None
        if lost is not None:
            u = torch.rand(self.n, NUM_BEAMS, 3, generator=self.gen, device=self.device,
                           dtype=self.dtype)
            lo, hi = FOG_SHORT_FRAC
            short = (lost > 0)[:, None] & (u[..., 1] < FOG_SHORT)
            r = torch.where(short, r * (lo + (hi - lo) * u[..., 2]), r)
            r = torch.where(u[..., 0] < lost[:, None], torch.full_like(r, INF), r)
        return torch.where(per_beam("beam_dead", one) > 0, torch.full_like(r, INF), r)
