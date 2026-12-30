"""Random flights in Gazebo: a route nobody has flown and things that go wrong on the way.

The seven route files are fixed, and a policy can be good at seven routes. ``--routes random``
flies the mock's own draws instead (``envs/route_follow/routes.py`` and ``surprise.py``, settings
in ``random_flight.yaml``): every seed is another passage with another handful of surprises, the
same ones for whoever flies it. This module turns a seed's draws into what Gazebo and the estimate
bridge already know how to do:

- ``jump`` and ``slide``: the bridge's ``drift`` fault, a very short one, and its ``runaway`` up
  to the slide's speed; ``silence`` and ``freeze`` under their own names
  (``sim2real/estimate_bridge/field_faults.py``);
- ``door``: the barometer's pressure steps, there and back (``doors.py``);
- ``blast`` and ``knock``: more gusts for the wind plugin;
- the rangefinders' faults: ``observe.BeamFaults``, in the policy's own flight script (the Mission
  has no rangefinders to lose);
- ``shift_m``: the walls the flight is scored on, and the rangefinders meet, stand beside where
  the plan has them.

**When.** The bridge counts from the moment the drone reaches its take-off height and the wind
plugin from the start of the world, while the draws count from the start of the route. Both
flights start their route at nearly the same moment (``ROUTE_AFTER_ANCHOR_S``,
``ROUTE_AFTER_WORLD_S``, measured on 2026-12-30: 4.6 to 5.1 s and 34 to 36 s), so an event falls
within a second or two of its draw; the
estimate bridge's and the wind plugin's traces have the exact times.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from envs.disturbance import DisturbanceParams
from envs.route_follow import RouteFollowConfig
from envs.route_follow.routes import sample_routes
from envs.route_follow.surprise import Events, as_gusts, draw, draw_shift
from sim2real.estimate_bridge.config import EstimateProfile
from sim2real.estimate_bridge.doors import Doors
from sim2real.estimate_bridge.field_faults import FieldFault
from sim2real.route_follow.world import RouteWorld

RANDOM = "random"  # the name in place of a route file's
SETTINGS = Path(__file__).resolve().parent / "random_flight.yaml"
CONTACT_RADIUS_M = 0.40
ROUTE_AFTER_ANCHOR_S = 5.0
ROUTE_AFTER_WORLD_S = 35.0
JUMP_S = 0.1  # a jump is a drift this short
DOOR_TAU_S = 0.2
SLIDE_ACCEL = 5.0  # m/s^2: a slide is at its speed at once


def load_settings(path: Path = SETTINGS) -> RouteFollowConfig:
    return RouteFollowConfig.from_dict({"airframe": "gz_x500_sitl",
                                        **yaml.safe_load(path.read_text())})


def random_world(seed: int, cfg: RouteFollowConfig | None = None) -> RouteWorld:
    """The seed's route, walls, air and surprises. The lowest floor of the route is the ground;
    where the route starts higher the drone climbs to it before the flight is scored."""
    cfg = cfg or load_settings()
    rng = np.random.default_rng([int(seed), 0x6A2])
    routes = sample_routes(cfg.route, 1, cfg.episode_length_s, rng)
    half = np.where(routes.tunnel, routes.radius, routes.half_height)[:, None] * routes.seg_scale
    z = routes.waypoints[..., 2]
    lift = -float((np.minimum(z[:, 1:], z[:, :-1]) - half).min())
    routes.waypoints[..., 2] += lift
    if routes.branch_start.size:
        routes.branch_start[..., 2] += lift
    events = draw(cfg.surprise, 1, routes.duration, rng)
    routes.wall_shift = draw_shift(cfg.surprise, routes.narrowest - CONTACT_RADIUS_M, rng)
    kind = "tunnel" if routes.tunnel[0] else "arched" if routes.arched[0] else "corridor"
    first = tuple(ROUTE_AFTER_WORLD_S + t for t in cfg.disturbance.gust_start)
    return RouteWorld(name=RANDOM, seed=int(seed), kind=kind, routes=routes,
                      end_hold_s=cfg.route.end_hold_s,
                      disturbance=replace(cfg.disturbance, gust_start=first),
                      draft_heading_deg=float(rng.choice([0.0, 180.0])), events=events)


def with_gusts(air: DisturbanceParams, ev: Events) -> DisturbanceParams:
    """The world's air with the blasts and knocks in it, on the wind plugin's clock."""
    start, seconds, wind = as_gusts(ev, load_settings().quad.mass, air.k_quad)
    on = seconds[0] > 0
    extra = (start[:, on] + ROUTE_AFTER_WORLD_S, seconds[:, on], wind[:, on])
    names = ("gust_start", "gust_duration", "gust_wind")
    return replace(air, **{name: np.concatenate([getattr(air, name), a], 1)
                           for name, a in zip(names, extra, strict=True)})


def with_faults(prof: EstimateProfile, events: list[dict[str, Any]]) -> EstimateProfile:
    """The estimate profile with the camera's and the barometer's surprises in it."""
    faults, doors = list(prof.field_faults), []
    for e in events:
        at = ROUTE_AFTER_ANCHOR_S + e["at_s"]
        way = tuple(e["direction"])
        if e["kind"] == "jump":
            faults.append(FieldFault("drift", at, JUMP_S, rate_mps=e["size"] / JUMP_S,
                                     direction=way))
        elif e["kind"] == "slide":
            faults.append(FieldFault("runaway", at, e["duration_s"], accel_mps2=SLIDE_ACCEL,
                                     max_speed_mps=e["size"], direction=way))
        elif e["kind"] in ("silence", "freeze"):
            faults.append(FieldFault(e["kind"], at, e["duration_s"]))
        elif e["kind"] == "door":
            step = e["size"] * (-1.0 if way[0] < 0 else 1.0)
            doors += [(at, step), (at + e["duration_s"], -step)]
    if doors:
        prof = replace(prof, doors=Doors(tau_s=DOOR_TAU_S, steps=tuple(sorted(doors))))
    return replace(prof, field_faults=tuple(faults))
