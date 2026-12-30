"""Field faults nobody scripted: which ones, when, how hard and which way comes from the seed.

The ``field_*`` profiles make one known fault at one known moment, 20 s into the hold, and both
the module and its tests were built around them. A profile with a ``random_faults`` block draws
its faults instead, when the runner gives it the flight's seed (``EstimateProfile.with_seed``), so
seed 5 is the same bad day for whoever flies it (docs/surprises.md "On the wall"):

    random_faults: {count: [2, 3], window_s: [5.0, 45.0]}

Faults may overlap. The severities are those of the scripted profiles and up to half as much
again; ``degrade`` is dust, which spoils the rangefinder too. A ``jump`` is a drift over in 0.1 s.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from sim2real.estimate_bridge.field_faults import FieldFault

KINDS = ("jump", "drift", "silence", "freeze", "reset_origin", "restart", "runaway", "degrade")
JUMP_S = 0.1
_STREAM = 0xD7
# field_degrade's dust at full severity (profiles/field_degrade_at_engage.yaml).
DUST = {"noise_m": 0.05, "vel_noise_mps": 0.2, "walk_mps": 0.1, "loss_hz": 0.25,
        "range_noise_m": 0.05, "range_loss_frac": 0.2, "range_short_frac": 0.1}


@dataclass(frozen=True)
class RandomFaults:
    count: tuple[int, int] = (2, 3)  # how many, both ends included
    window_s: tuple[float, float] = (5.0, 45.0)  # they start between these, after the anchor
    kinds: tuple[str, ...] = KINDS

    def __post_init__(self) -> None:
        if not 0 <= self.count[0] <= self.count[1]:
            raise ValueError("random_faults needs 0 <= count[0] <= count[1]")
        if not 0 <= self.window_s[0] <= self.window_s[1]:
            raise ValueError("random_faults needs 0 <= window_s[0] <= window_s[1]")
        if not self.kinds or set(self.kinds) - set(KINDS):
            raise ValueError(f"random_faults kinds must be some of {KINDS}")

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> RandomFaults:
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown random_faults keys: {sorted(unknown)}")
        return cls(**{k: tuple(v) for k, v in d.items()})

    def draw(self, seed: int) -> tuple[FieldFault, ...]:
        rng = np.random.default_rng([int(seed), _STREAM])
        n = int(rng.integers(self.count[0], self.count[1] + 1))
        out = [self._one(str(rng.choice(self.kinds)), rng) for _ in range(n)]
        return tuple(sorted(out, key=lambda f: f.at_s))

    def _one(self, kind: str, rng: np.random.Generator) -> FieldFault:
        u = lambda lo, hi: round(float(rng.uniform(lo, hi)), 3)  # noqa: E731
        at, angle = u(*self.window_s), rng.uniform(0.0, 2.0 * np.pi)
        way = (round(float(np.cos(angle)), 3), round(float(np.sin(angle)), 3), 0.0)
        if kind == "jump":
            return FieldFault("drift", at, JUMP_S, rate_mps=u(0.3, 1.5) / JUMP_S, direction=way)
        if kind == "drift":
            return FieldFault("drift", at, u(5.0, 20.0), rate_mps=u(0.02, 0.1), direction=way)
        if kind == "reset_origin":
            return FieldFault("reset_origin", at)
        if kind == "runaway":
            return FieldFault("runaway", at, u(3.0, 12.0), accel_mps2=u(0.2, 0.75), direction=way)
        if kind == "degrade":
            hard = u(0.5, 1.5)
            return FieldFault("degrade", at, u(8.0, 20.0), ramp_s=u(0.0, 5.0), loss_s=0.5,
                              **{k: round(v * hard, 4) for k, v in DUST.items()})
        seconds = {"silence": (2.0, 10.0), "freeze": (1.0, 6.0), "restart": (1.0, 5.0)}[kind]
        return FieldFault(kind, at, u(*seconds))
