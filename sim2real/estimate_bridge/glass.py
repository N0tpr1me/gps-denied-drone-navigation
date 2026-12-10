"""A forward rangefinder facing glass, a mirror-like or wet face, or water.

The beam goes through such a face or bounces away for stretches and reads whatever is behind
it: too far by half a metre to several metres, reading after reading, then the face again
(docs/wall-range.md "Readings that are too long"). This is the mock's ``cfg.range.glass_*``
(envs/structure_hold) on the bridge's rangefinder, so Gazebo flies what the mock scored: per
flight an extra distance drawn in ``extra_m`` and a share of the time through the face drawn
in ``frac``; a new stretch starts every ``dwell_s`` on average, through the face with that
share. The draws come from the profile's seed and their own generator, so the estimate's
draws are the ones the same seed flies without glass. The numbers are assumed, not measured
on a sensor. A profile carries it as ``glass: {extra_m: [0.5, 3.0], frac: [0.2, 0.8]}``;
it acts only where the runner adds the rangefinder (``run_gazebo --rangefinder``).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

GLASS_STREAM = 0x61A  # the mock's glass generator key (env.glass_rng)


@dataclass(frozen=True)
class Glass:
    extra_m: tuple[float, float] = (0.5, 3.0)
    frac: tuple[float, float] = (0.2, 0.8)
    dwell_s: float = 0.5

    def __post_init__(self) -> None:
        if not 0.0 <= self.extra_m[0] <= self.extra_m[1]:
            raise ValueError("glass extra_m must be an ordered pair >= 0")
        if not 0.0 <= self.frac[0] <= self.frac[1] <= 1.0:
            raise ValueError("glass frac must be an ordered pair in [0, 1]")
        if not self.dwell_s > 0:
            raise ValueError("glass dwell_s must be positive")

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> Glass:
        unknown = set(d) - {"extra_m", "frac", "dwell_s"}
        if unknown:
            raise ValueError(f"unknown glass keys: {sorted(unknown)}")
        pair = lambda k, default: tuple(float(v) for v in d.get(k, default))  # noqa: E731
        return cls(extra_m=pair("extra_m", cls.extra_m), frac=pair("frac", cls.frac),
                   dwell_s=float(d.get("dwell_s", cls.dwell_s)))

    def to_dict(self) -> dict[str, Any]:
        return {"extra_m": list(self.extra_m), "frac": list(self.frac), "dwell_s": self.dwell_s}

    def face(self, seed: int) -> GlassFace:
        return GlassFace(self, seed)


class GlassFace:
    """One flight's face: its extra distance, its share of the time through, the stretch."""

    def __init__(self, glass: Glass, seed: int):
        self.glass = glass
        self.rng = np.random.default_rng([int(seed), GLASS_STREAM])
        self.extra_m = float(self.rng.uniform(*glass.extra_m))
        self.frac = float(self.rng.uniform(*glass.frac))
        self.through = bool(self.rng.random() < self.frac)
        self.last_t: float | None = None

    def reading(self, r: float | None, t: float, max_m: float) -> float | None:
        """The reading at sim time ``t`` for a clean one ``r`` (None: no return). Through
        the face it is ``r`` plus the extra, or no return past the sensor's ``max_m``."""
        dt = 0.0 if self.last_t is None else max(t - self.last_t, 0.0)
        self.last_t = t
        if self.rng.random() < min(dt / self.glass.dwell_s, 1.0):
            self.through = bool(self.rng.random() < self.frac)
        if r is None or not self.through:
            return r
        r = r + self.extra_m
        return r if r <= max_m else None
