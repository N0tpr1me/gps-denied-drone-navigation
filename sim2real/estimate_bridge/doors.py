"""A door, a shutter or a fan changes the air pressure, and the barometer reads a new height.

Indoors a slammed door moves the pressure by a few pascals, and 12 Pa reads as 1 m. The
mock has it as ``fusion.baro_step_*`` (envs/estimate/ekf.py); this is the same event in
Gazebo, on PX4's own barometer path and its real EKF2. A profile carries it as
``doors: {every_s: 20, first_s: 10, step_m: [0.2, 1.0], tau_s: 1.0}``: from ``first_s`` after
the bridge's anchor, one step every ``every_s``, up or down at random by a height drawn in
``step_m``, reached with the time constant ``tau_s``, and the steps add up. The draws come from
the profile's seed and their own generator, so both controllers meet the same doors on a seed.
The sizes are the mock's and assumed, not measured in a building.

How it reaches PX4: Gazebo's barometer cannot be told to change, so the bridge moves
``SENS_BARO_QNH`` instead, the sea level pressure PX4 turns every barometer reading into a
height with. Only that conversion reads it (PX4 v1.17 ``VehicleAirData``), so the height EKF2
gets steps exactly as if the air pressure had: a lower room pressure and a higher sea level
pressure are the same reading. What it does not change is the logged raw pressure.

``steps: [[12.0, 0.6], [17.5, -0.6]]`` names the doors instead of drawing them: seconds after the
anchor and metres (the random flights, ``sim2real/route_follow/surprise.py``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

DOOR_STREAM = 0xD00
QNH_HPA = 1013.25  # SENS_BARO_QNH's default
# Metres of height PX4 reads per hPa of sea level pressure, at the default: R T / (g p0).
M_PER_HPA = 287.05 * 288.15 / (9.80665 * QNH_HPA)
QNH_PARAM = "SENS_BARO_QNH"


@dataclass(frozen=True)
class Doors:
    every_s: float = 20.0
    first_s: float = 10.0
    step_m: tuple[float, float] = (0.2, 1.0)
    tau_s: float = 1.0
    steps: tuple[tuple[float, float], ...] = ()  # (at_s, metres), in place of the draws

    def __post_init__(self) -> None:
        if not self.every_s > 0 or not self.first_s >= 0 or not self.tau_s > 0:
            raise ValueError("doors need every_s > 0, first_s >= 0 and tau_s > 0")
        if not 0.0 <= self.step_m[0] <= self.step_m[1]:
            raise ValueError("doors step_m must be an ordered pair >= 0")
        if any(len(s) != 2 or not s[0] >= 0 for s in self.steps):
            raise ValueError("doors steps are [seconds >= 0, metres] pairs")

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> Doors:
        unknown = set(d) - {"every_s", "first_s", "step_m", "tau_s", "steps"}
        if unknown:
            raise ValueError(f"unknown doors keys: {sorted(unknown)}")
        lo, hi = d.get("step_m", cls.step_m)
        return cls(every_s=float(d.get("every_s", cls.every_s)),
                   first_s=float(d.get("first_s", cls.first_s)),
                   step_m=(float(lo), float(hi)), tau_s=float(d.get("tau_s", cls.tau_s)),
                   steps=tuple((float(t), float(m)) for t, m in d.get("steps") or ()))

    def to_dict(self) -> dict[str, Any]:
        d = {"every_s": self.every_s, "first_s": self.first_s,
             "step_m": list(self.step_m), "tau_s": self.tau_s}
        return d | ({"steps": [list(s) for s in self.steps]} if self.steps else {})

    def building(self, seed: int) -> DoorSteps:
        return DoorSteps(self, seed)


class DoorSteps:
    """One flight's doors: how far off the barometer reads at a time after the anchor."""

    def __init__(self, doors: Doors, seed: int):
        self.doors = doors
        self.rng = np.random.default_rng([int(seed), DOOR_STREAM])
        self.steps: list[float] = []

    def height_error_m(self, t_rel: float) -> float:
        """The barometer height's error ``t_rel`` seconds after the anchor (0 before it)."""
        d = self.doors
        if d.steps:
            return sum(m * (1.0 - math.exp(-(t_rel - at) / d.tau_s))
                       for at, m in d.steps if t_rel >= at)
        if not t_rel >= d.first_s:
            return 0.0
        n = int((t_rel - d.first_s) // d.every_s) + 1
        while len(self.steps) < n:
            self.steps.append(float(self.rng.uniform(*d.step_m) * self.rng.choice((-1, 1))))
        return sum(s * (1.0 - math.exp(-(t_rel - d.first_s - k * d.every_s) / d.tau_s))
                   for k, s in enumerate(self.steps[:n]))


def qnh_hpa(height_error_m: float) -> float:
    """``SENS_BARO_QNH`` that makes PX4 read ``height_error_m`` too high."""
    return QNH_HPA + height_error_m / M_PER_HPA
