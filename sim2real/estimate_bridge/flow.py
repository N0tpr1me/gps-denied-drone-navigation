"""A downward flow sensor and rangefinder in place of the camera tracking, for Gazebo flights.

Many small drones have no VIO: a flow sensor under them (a few grams, a few dollars) sees how fast
the floor slides past, a rangefinder beside it says how far down that floor is, and the two give a
speed. Nobody tells such a drone where it is. PX4's EKF2 adds the speed up to a position, and that
position walks away for as long as the drone flies (``docs/flow-only.md``).

PX4's own simulated flow sensor renders a camera image, which our headless flights have no
graphics card for. So the bridge computes the sensor's reading from Gazebo's truth and sends it as
the real ones do: OPTICAL_FLOW_RAD and a downward DISTANCE_SENSOR. From there on it is PX4's own
code, ``VehicleOpticalFlow`` and EKF2's flow fusion with its terrain state, as on a real drone. With
a ``flow`` block in the profile no ODOMETRY is sent at all and the runners lay ``flow.params`` over
the PX4 set.

What makes the speed wrong (all sizes assumed, from what such sensors are sold as doing):

- noise on every reading (``noise_rad_s``): the position takes a random walk;
- a scale that is off by a few per cent for the whole flight (``scale_std``: the lens, the mounting
  height), and a small steady reading at rest (``bias_rad_s``): the position creeps;
- a floor with nothing to see on it for a while (``lost_every_s``, ``lost_s``: dark, blank or
  dusty): the sensor says its quality is nil and EKF2 is left with the accelerometer;
- a floor that moves (``floor_mps``, world ENU: water, with leaves on it): the drone goes along.
  It took off from solid ground, a bank or a boat, and comes over the water from the anchor on,
  within ``FLOOR_RAMP_S``.

Sign conventions are PX4 v1.17's (``VehicleOpticalFlow.cpp``): in the body's FRD axes and with the
range R along the optical axis, the reading is ``angle_x - v_y dt / R`` and
``angle_y + v_x dt / R``, where ``angle`` is what the body turned in ``dt``. World ENU, SI.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields
from typing import Any

import numpy as np

from envs.frames import quat_to_matrix

FLU_TO_FRD = np.array([1.0, -1.0, -1.0])
QUALITY = 200  # of 255, where the floor can be seen
HORIZON_S = 3600.0
FLOOR_RAMP_S = 3.0


@dataclass(frozen=True)
class FlowSensor:
    rate_hz: float = 50.0
    noise_rad_s: float = 0.1  # white, per reading and axis
    scale_std: float = 0.03
    bias_rad_s: float = 0.004  # std, per axis, one draw a flight
    lost_every_s: float = 0.0  # mean time between two blank stretches of floor; 0: none
    lost_s: tuple[float, float] = (0.3, 3.0)
    lost_at_s: tuple[float, float] | None = None  # or one stretch: (start, length) from the anchor
    floor_mps: tuple[float, float] = (0.0, 0.0)
    min_m: float = 0.08
    max_m: float = 8.0
    range_noise_m: float = 0.02

    def __post_init__(self) -> None:
        if not 0 < self.rate_hz <= 50:
            raise ValueError("flow rate_hz must lie in (0, 50], the truth's rate")
        if min(self.noise_rad_s, self.scale_std, self.bias_rad_s, self.lost_every_s,
               self.range_noise_m) < 0:
            raise ValueError("flow noise, scale, bias and lost_every_s must be >= 0")
        if not 0 < self.lost_s[0] <= self.lost_s[1]:
            raise ValueError("flow lost_s must be a (low, high) pair above 0")
        if not 0 < self.min_m < self.max_m:
            raise ValueError("flow min_m must be below max_m")

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> FlowSensor:
        unknown = set(d) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown flow keys: {sorted(unknown)}")
        return cls(**{k: tuple(float(x) for x in v) if isinstance(v, list | tuple)
                      else None if v is None else float(v) for k, v in d.items()})

    def to_dict(self) -> dict[str, Any]:
        return {k: list(v) if isinstance(v, tuple) else v for k, v in asdict(self).items()}

    def unit(self, seed: int) -> FlowUnit:
        """The sensor of one flight, its scale, bias and blank floors drawn from ``seed``."""
        return FlowUnit(self, seed)


@dataclass(frozen=True)
class FlowReading:
    """One OPTICAL_FLOW_RAD: integrals over ``dt``, FRD axes, and the range beside it."""

    dt: float
    flow: np.ndarray  # (2,) rad
    angle: np.ndarray  # (3,) rad
    quality: int
    range_m: float | None  # None: out of the sensor's reach


class FlowUnit:
    def __init__(self, cfg: FlowSensor, seed: int):
        self.cfg = cfg
        self.rng = np.random.default_rng([int(seed), 0xF10])
        self.scale = 1.0 + cfg.scale_std * self.rng.standard_normal()
        self.bias = cfg.bias_rad_s * self.rng.standard_normal(2)
        self.blank = self._blanks()
        self.last: tuple[float, np.ndarray, np.ndarray] | None = None

    def _blanks(self) -> list[tuple[float, float]]:
        """(from, to) of each blank stretch, s after the anchor."""
        if self.cfg.lost_at_s is not None:
            at, length = self.cfg.lost_at_s
            return [(at, at + length)]
        out, t = [], 0.0
        while self.cfg.lost_every_s > 0 and t < HORIZON_S:
            t += self.rng.exponential(self.cfg.lost_every_s)
            length = self.rng.uniform(*self.cfg.lost_s)
            out.append((t, t + length))
            t += length
        return out

    def sees(self, t_rel: float | None) -> bool:
        return t_rel is None or not any(a <= t_rel < b for a, b in self.blank)

    def update(self, t: float, pos: Any, quat_wxyz: Any, t_rel: float | None = None
               ) -> FlowReading | None:
        """The reading at ``t`` for the true pose (ENU, FLU body to world), or None between two
        readings. The first pose only starts the clock."""
        pos, rot = np.asarray(pos, dtype=float), quat_to_matrix(np.asarray(quat_wxyz, dtype=float))
        if self.last is None:
            self.last = (t, pos, rot)
            return None
        t0, pos0, rot0 = self.last
        dt = t - t0
        if dt < 1.0 / self.cfg.rate_hz - 1e-4:
            return None
        self.last = (t, pos, rot)
        turn = rot0.T @ rot
        angle = 0.5 * np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0],
                                turn[1, 0] - turn[0, 1]]) * FLU_TO_FRD
        over = 0.0 if t_rel is None else min(max(t_rel / FLOOR_RAMP_S, 0.0), 1.0)
        vel = (pos - pos0) / dt - over * np.array([*self.cfg.floor_mps, 0.0])
        v = 0.5 * (rot0 + rot).T @ vel * FLU_TO_FRD
        down = 0.5 * (rot0[2, 2] + rot[2, 2])
        reach = max(0.5 * (pos0[2] + pos[2]), 0.02) / max(down, 0.1)
        rate = self.scale * np.array([v[1], -v[0]]) / reach + self.bias
        rate += self.cfg.noise_rad_s * self.rng.standard_normal(2)
        seen = down > 0.1 and self.sees(t_rel)
        r = pos[2] / max(rot[2, 2], 0.1) + self.cfg.range_noise_m * self.rng.standard_normal()
        return FlowReading(dt, angle[:2] - rate * dt if seen else np.zeros(2), angle,
                           QUALITY if seen else 0,
                           float(r) if self.cfg.min_m <= r <= self.cfg.max_m else None)

