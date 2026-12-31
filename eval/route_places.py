"""The mock flying one of Gazebo's route files, many drones at once.

The mock draws its own passages, tubes and rectangles; a warehouse or a stairwell
(``sim2real/route_follow/scenes.py``) is neither. ``PlaceEnv`` is the training env on a route file
instead: the same route for every drone, the file's walls or boxes, and the very wind the Gazebo
flight of that seed gets. What is left to differ is the estimate's draw, the rangefinders' noise
and the start. It answers in minutes, over hundreds of flights, what a day of Gazebo answers with
eight; Gazebo still has the last word (docs/route-places.md).

``eval/route_follow.py`` flies it for a set that names a ``route_file``.
"""

from __future__ import annotations

from dataclasses import fields, replace
from typing import Any

import numpy as np
import torch

from envs.disturbance import DisturbanceParams
from envs.disturbance import torch_adapter as wind
from envs.route_follow import RouteFollowConfig, RouteFollowEnv
from envs.route_follow.geometry import RouteGeometry
from envs.route_follow.routes import Routes
from envs.sims import QuadState
from sim2real.route_follow.scenes import Solids
from sim2real.route_follow.world import RouteWorld


class SceneGeometry(RouteGeometry):
    """A route among boxes: the walls are theirs and the ground's (``walls.RouteWalls``)."""

    solids: Solids

    def stand(self, solids: Solids) -> None:
        t = lambda a: torch.as_tensor(a, dtype=self.dtype, device=self.device)  # noqa: E731
        self.box_center, self.box_half, self.box_rot = (
            t(solids.center), t(solids.half), t(solids.rot))

    def clearance(self, pos: torch.Tensor) -> torch.Tensor:
        rel = pos[..., None, :] - self.box_center
        q = torch.einsum("...mi,mij->...mj", rel, self.box_rot).abs() - self.box_half
        out = q.clamp(min=0.0).norm(dim=-1) + q.amax(-1).clamp(max=0.0)
        return torch.minimum(out.amin(-1), pos[..., 2])


def place_config(cfg: RouteFollowConfig, rw: RouteWorld) -> RouteFollowConfig:
    """``cfg`` with the episode as long as the route takes and room for its segments. A fog in the
    route file is the mock's dust, from start to end; its other events are Gazebo's alone."""
    b = rw.routes.branch_len.shape[1]
    ranges = cfg.ranges
    fog = [e for e in (rw.events.listed() if rw.events else []) if e["kind"] == "fog"]
    if fog:
        ranges = replace(ranges, dust_prob=1.0, dust_loss_prob=fog[0]["size"],
                         dust_short_prob=0.2, dust_short_frac=(0.1, 0.9))
    return replace(cfg, ranges=ranges, episode_length_s=rw.walls.duration + rw.end_hold_s,
                   route=replace(cfg.route, segments=len(rw.waypoints) - 1, branches=b,
                                 open_prob=0.0, end_hold_s=rw.end_hold_s))


class PlaceEnv(RouteFollowEnv):
    def __init__(self, cfg: RouteFollowConfig, rw: RouteWorld, num_envs: int, seed: int = 0,
                 device: str | torch.device = "cpu", sim: str = "torch"):
        self.world, self.winds = rw, 0
        super().__init__(place_config(cfg, rw), num_envs, seed=seed, device=device, sim=sim)

    def _make_geometry(self) -> RouteGeometry:
        if self.world.solids is None:
            return super()._make_geometry()
        geo = SceneGeometry(self.num_envs, self.cfg.route.segments, self.device, self.dtype,
                            branches=self.cfg.route.branches)
        geo.stand(self.world.solids)
        return geo

    def _draw_routes(self, k: int) -> Routes:
        r = self.world.routes
        out = Routes(**{f.name: np.repeat(getattr(r, f.name), k, axis=0) for f in fields(r)})
        if self.world.open_from is not None and self.world.solids is None:
            out.open_from = np.full(k, self.world.open_from)
        return out

    def _draw_wind(self, routes: Routes, k: int, events: Any = None) -> DisturbanceParams:
        each = [self.world.with_seed(self.seed * 1000 + self.winds + i).wind() for i in range(k)]
        self.winds += k
        return DisturbanceParams(**{f.name: np.concatenate([getattr(p, f.name) for p in each])
                                    for f in fields(DisturbanceParams)})

    def _draft_heading(self) -> torch.Tensor:
        return torch.zeros(self.num_envs, dtype=self.dtype, device=self.device)

    def _draft_force(self, state: QuadState) -> torch.Tensor:
        return wind.disturbance_force(self.wind, self.episode_time, state.pos, state.vel)
