"""What a downward rangefinder sees under the drone besides the plain floor
(``floor:`` in an env config, off by default; docs/height-from-range.md).

A level floor is what the range height was built for. Two things break it, and EKF2 meets
each differently (envs/estimate/ekf.py, ``range_ctrl``):

- **a sloped floor** (``slope_deg``): a ramp, a bank under a bridge, a drift climbing
  through a mine. The ground under Structure Hold's hold point tilts by this much, in a
  direction drawn per episode, about the point under the hold, so it matters once the drone
  moves along the wall (a surface pass). Route Follow's tunnels climb on their own
  (``route.climb_deg``), so it has no slope here;
- **things on the floor** (``box_rate_hz``): a crate, a cart, a person, a vehicle passing
  under. At that rate per second something ``box_height_m`` tall comes under the beam for
  ``box_dwell_s``, then goes; the beam reads short by its height meanwhile.

Only the beam sees either: the ground the env crashes into stays where it was, as the
drone holds a metre or more above both. Torch, batched, with its own random generator so
turning it on leaves every other draw as it was.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any

import torch


@dataclass(frozen=True)
class FloorConfig:
    slope_deg: tuple[float, float] = (0.0, 0.0)  # per episode, random direction
    box_rate_hz: float = 0.0
    box_height_m: tuple[float, float] = (0.3, 1.0)
    box_dwell_s: tuple[float, float] = (1.0, 4.0)

    def __post_init__(self) -> None:
        for name in ("slope_deg", "box_height_m", "box_dwell_s"):
            v = getattr(self, name)
            lo, hi = (float(v), float(v)) if isinstance(v, (int, float)) else map(float, v)
            object.__setattr__(self, name, (lo, hi))
            if not 0 <= lo <= hi:
                raise ValueError(f"floor {name} needs 0 <= min <= max, got {v}")
        if self.slope_deg[1] >= 45.0:
            raise ValueError("floor slope_deg must stay below 45 deg")
        if self.box_rate_hz < 0:
            raise ValueError("floor box_rate_hz must be >= 0")

    @property
    def active(self) -> bool:
        return self.slope_deg[1] > 0 or self.box_rate_hz > 0

    @classmethod
    def from_dict(cls, d: dict[str, Any] | None) -> FloorConfig:
        d = dict(d or {})
        unknown = set(d) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown floor keys: {sorted(unknown)}")
        return cls(**d)


class TorchFloor:
    """Per env: the floor's tilt about a point, and the thing on it under the beam."""

    def __init__(self, cfg: FloorConfig, num_envs: int, seed: int,
                 device: str | torch.device = "cpu", dtype: torch.dtype = torch.float32):
        self.cfg, self.n = cfg, int(num_envs)
        self.device, self.dtype = torch.device(device), dtype
        self.gen = torch.Generator(device=self.device).manual_seed(int(seed) * 7919 + 0xF100)
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=self.device)  # noqa: E731
        self.grad = z(self.n, 2)  # rise per metre along world x and y
        self.origin = z(self.n, 2)  # where the tilted floor meets the level one
        self.box_h, self.box_left = z(self.n), z(self.n)

    def _u(self, k: int) -> torch.Tensor:
        return torch.rand(k, generator=self.gen, device=self.device, dtype=self.dtype)

    def reset(self, env_ids: Any, origin_xy: torch.Tensor) -> None:
        ids = torch.as_tensor(env_ids, device=self.device).reshape(-1)
        k = ids.numel()
        lo, hi = self.cfg.slope_deg
        tan = torch.tan(torch.deg2rad(lo + (hi - lo) * self._u(k)))
        ang = 2 * math.pi * self._u(k)
        self.grad[ids] = tan[:, None] * torch.stack([torch.cos(ang), torch.sin(ang)], -1)
        self.origin[ids] = origin_xy.to(self.dtype)[:, :2]
        self.box_h[ids], self.box_left[ids] = 0.0, 0.0

    def step(self, dt: float) -> None:
        cfg = self.cfg
        if cfg.box_rate_hz <= 0:
            return
        self.box_left = (self.box_left - dt).clamp(min=0.0)
        self.box_h = torch.where(self.box_left > 0, self.box_h, torch.zeros_like(self.box_h))
        u = self._u(3 * self.n).reshape(3, self.n)
        new = (self.box_left <= 0) & (u[0] < cfg.box_rate_hz * dt)
        (hl, hh), (dl, dh) = cfg.box_height_m, cfg.box_dwell_s
        self.box_h = torch.where(new, hl + (hh - hl) * u[1], self.box_h)
        self.box_left = torch.where(new, dl + (dh - dl) * u[2], self.box_left)

    def rise(self, pos: torch.Tensor) -> torch.Tensor:
        """How far the floor under ``pos`` (N, 3) stands above the level floor, (N,) m: the
        slope and the thing on it."""
        return ((pos[:, :2] - self.origin) * self.grad).sum(-1) + self.box_h
