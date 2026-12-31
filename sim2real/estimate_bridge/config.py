"""Estimate profiles: which corruption a SITL run flies on, as one YAML file.

    name: vio_default
    seed: 1                 # overridden by --seed; the scenario's seed is NOT reused, so
                            # wind and estimate draws stay independent, as in training
    divisor: 1              # corruptor runs every divisor-th truth sample (50 Hz / divisor)
    estimate: {...}         # EstimateCorruptionConfig keys; "clean" for no corruption
    fault_anchor: start     # or "engage": fault clock keyed to the first Structure Hold
    fault_anchor_s: 25.0    #   engage, at this fault-clock value (bridge.py docstring);
    bias_from_anchor: false # true: bias walk held at zero until the anchor, so both runners
                            #   meet the same bias from it (bridge.py, "Bias from the anchor")
    fault_anchor_alt_m: null  # or "altitude": keyed to reaching this height above the
                            #   first sample (null: the stock runner fills it from the
                            #   scenario's hover altitude)
    field_faults: []        # scripted field failures (field_faults.py), timed from the
                            #   anchor: [{kind: reset_origin, at_s: 20}, ...]
    random_faults: null     # or random_faults.RandomFaults keys ({count: [2, 3]}): faults drawn
                            #   from the seed when the runner sets it, added to field_faults
    frame_mistake: null     # or {kind: enu_as_ned} / {kind: yaw_offset, yaw_deg: 90}: a
                            #   wiring mistake made on purpose at the MAVLink boundary, to
                            #   test eval/log_health.py on real PX4 logs (bridge.FrameMistake)
    rangefinder: null       # or bridge.Rangefinder keys: the bridge also sends a forward
                            #   DISTANCE_SENSOR against the wall (``run_gazebo --rangefinder``
                            #   fills it from the scenario); not part of the corruption
    gps: null               # or gps.GpsSource keys ({rate_hz: 10, fix: rtk_fixed}): the
                            #   bridge also sends a GPS (HIL_GPS) and the runners lay
                            #   gps_on.params over the PX4 set, so EKF2 fuses it too;
                            #   with ``fused: false`` they lay gps_logged.params instead:
                            #   the receiver is in the log only (RTK as scoring truth)
    gps_faults: []          # scripted GPS failures (gps.py), timed from the anchor
    vision_yaw: null        # or vision_yaw.VisionYaw keys ({offset_deg: 30}): EKF2's heading
                            #   made wrong on purpose, through the vision yaw; the runners lay
                            #   vision_yaw.params over the PX4 set (docs/heading-error.md)
    glass: null             # or glass.Glass keys ({extra_m: [0.5, 3.0], frac: [0.2, 0.8]}):
                            #   the forward rangefinder faces glass or water and reads what
                            #   is behind for stretches (glass.py); acts with a rangefinder only
    doors: null             # or doors.Doors keys ({every_s: 20, step_m: [0.2, 1.0]}): the
                            #   barometer height steps as if doors changed the air pressure
                            #   (doors.py), from the anchor on
    flow: null              # or flow.FlowSensor keys ({noise_rad_s: 0.1}): no camera tracking at
                            #   all. The bridge sends a downward flow sensor and rangefinder
                            #   instead of the vision stream; the runners lay flow.params over
                            #   the PX4 set (docs/flow-only.md)

Shipped profiles live in ``profiles/``: ``clean`` (the T7 reference), ``vio_default``
(the ``envs.estimate`` defaults, i.e. what training uses), ``vio_after_takeoff``
(``vio_default`` with no jump or dropout in the first 24 s, while PX4 arms and takes off)
and ``vio_at_engage`` (``vio_default`` with its jumps and dropouts keyed to the engage,
fault clock 25 s at engage, so every flight meets the same faults at the same time after
engage and none before it); ``vio_at_hover`` is the same schedule keyed to reaching the
hover altitude, for the stock PX4 baseline, which never engages the mode.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import yaml

from envs.estimate import EstimateCorruptionConfig
from sim2real.estimate_bridge.bridge import (
    FAULT_ANCHORS,
    EstimateBridge,
    FrameMistake,
    Rangefinder,
)
from sim2real.estimate_bridge.camera import CameraLink
from sim2real.estimate_bridge.doors import Doors
from sim2real.estimate_bridge.field_faults import FieldFault, parse_field_faults
from sim2real.estimate_bridge.flow import FlowSensor
from sim2real.estimate_bridge.glass import Glass
from sim2real.estimate_bridge.gps import GpsFault, GpsSource, parse_gps_faults
from sim2real.estimate_bridge.random_faults import RandomFaults
from sim2real.estimate_bridge.vision_yaw import VisionYaw

PROFILE_DIR = Path(__file__).resolve().parent / "profiles"
SOURCE_RATE_HZ = 50.0  # Gazebo's /world/<w>/pose/info rate in the PX4 worlds
HOVER_MARGIN_M = 0.3  # ulog_checks.hover_window's margin: where the scored hover begins


@dataclass(frozen=True)
class EstimateProfile:
    name: str
    seed: int = 0
    divisor: int = 1
    estimate: EstimateCorruptionConfig = field(default_factory=EstimateCorruptionConfig)
    fault_anchor: str = "start"
    fault_anchor_s: float = 25.0
    fault_anchor_alt_m: float | None = None  # "altitude" anchor; None until a runner sets it
    bias_from_anchor: bool = False  # bias walk starts at the anchor (bridge.py docstring)
    rangefinder: Rangefinder | None = None  # forward range against the wall (run_bridge)
    field_faults: tuple[FieldFault, ...] = ()  # scripted field failures (field_faults.py)
    frame_mistake: FrameMistake | None = None  # wiring mistake on purpose (log health tests)
    gps: GpsSource | None = None  # a scripted GPS beside the vision stream (gps.py)
    gps_faults: tuple[GpsFault, ...] = ()
    vision_yaw: VisionYaw | None = None  # a scripted heading error (vision_yaw.py)
    glass: Glass | None = None  # the rangefinder faces glass or water (glass.py)
    doors: Doors | None = None  # pressure steps on the barometer (doors.py)
    flow: FlowSensor | None = None  # a flow sensor in place of the vision stream (flow.py)
    camera: CameraLink | None = None  # a live tracker in place of the made-up estimate (camera.py)
    random_faults: RandomFaults | None = None  # not drawn yet: with_seed does (random_faults.py)

    def __post_init__(self) -> None:
        if self.fault_anchor not in FAULT_ANCHORS:
            raise ValueError(f"fault_anchor must be one of {FAULT_ANCHORS}")
        if not self.fault_anchor_s >= 0:
            raise ValueError("fault_anchor_s must be >= 0")
        if self.fault_anchor_alt_m is not None and not self.fault_anchor_alt_m > 0:
            raise ValueError("fault_anchor_alt_m must be > 0")
        if self.gps_faults and self.gps is None:
            raise ValueError("gps_faults need a gps block")
        if self.flow is not None and (self.gps or self.vision_yaw or self.frame_mistake):
            raise ValueError("flow goes without gps, vision_yaw and frame_mistake")
        if self.camera is not None and (self.flow or self.field_faults or self.random_faults):
            raise ValueError("a live camera makes its own mistakes: no flow and no field faults")

    @property
    def dt(self) -> float:
        """Spacing of the truth samples the bridge consumes, s."""
        return 1.0 / SOURCE_RATE_HZ

    @property
    def clean(self) -> bool:
        return self.estimate == EstimateCorruptionConfig.clean()

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> EstimateProfile:
        d = dict(d)
        unknown = set(d) - {"name", "seed", "divisor", "estimate", "fault_anchor",
                            "fault_anchor_s", "fault_anchor_alt_m", "bias_from_anchor",
                            "rangefinder", "field_faults", "frame_mistake", "gps",
                            "gps_faults", "vision_yaw", "glass", "doors", "random_faults",
                            "flow", "camera"}
        if unknown:
            raise ValueError(f"unknown profile keys: {sorted(unknown)}")
        if "name" not in d:
            raise ValueError("profile needs a name")
        est = d.get("estimate", {})
        if est == "clean":
            cfg = EstimateCorruptionConfig.clean()
        elif est is None or isinstance(est, dict):
            cfg = EstimateCorruptionConfig.from_dict(est or {})
        else:
            raise ValueError("estimate must be a mapping of corruption keys or 'clean'")
        divisor = int(d.get("divisor", 1))
        if divisor < 1:
            raise ValueError("divisor must be >= 1")
        alt = d.get("fault_anchor_alt_m")
        rng = d.get("rangefinder")
        mistake = d.get("frame_mistake")
        gps = d.get("gps")
        vyaw = d.get("vision_yaw")
        glass = d.get("glass")
        doors = d.get("doors")
        random = d.get("random_faults")
        flow = d.get("flow")
        camera = d.get("camera")
        return cls(name=str(d["name"]), seed=int(d.get("seed", 0)), divisor=divisor,
                   estimate=cfg, fault_anchor=str(d.get("fault_anchor", "start")),
                   fault_anchor_s=float(d.get("fault_anchor_s", 25.0)),
                   fault_anchor_alt_m=None if alt is None else float(alt),
                   bias_from_anchor=bool(d.get("bias_from_anchor", False)),
                   rangefinder=None if rng is None else Rangefinder.from_dict(rng),
                   field_faults=parse_field_faults(d.get("field_faults")),
                   frame_mistake=None if mistake is None else FrameMistake.from_dict(mistake),
                   gps=None if gps is None else GpsSource.from_dict(gps),
                   gps_faults=parse_gps_faults(d.get("gps_faults")),
                   vision_yaw=None if vyaw is None else VisionYaw.from_dict(vyaw),
                   glass=None if glass is None else Glass.from_dict(glass),
                   doors=None if doors is None else Doors.from_dict(doors),
                   flow=None if flow is None else FlowSensor.from_dict(flow),
                   camera=None if camera is None else CameraLink.from_dict(camera),
                   random_faults=None if random is None else RandomFaults.from_dict(random))

    def with_seed(self, seed: int) -> EstimateProfile:
        """The same profile with another seed (fault anchor and everything else kept). Random
        faults are drawn here, once, so what a run writes down names each of them."""
        drawn = () if self.random_faults is None else self.random_faults.draw(seed)
        return replace(self, seed=seed, field_faults=self.field_faults + drawn,
                       random_faults=None)

    def with_anchor_altitude(self, hover_altitude_m: float,
                             margin_m: float = HOVER_MARGIN_M) -> EstimateProfile:
        """For an ``altitude`` anchor with no height set: anchor where the scored hover
        window begins, ``margin_m`` below the hover altitude (``ulog_checks.hover_window``).
        Other anchors, and a height already set, are returned unchanged."""
        if self.fault_anchor != "altitude" or self.fault_anchor_alt_m is not None:
            return self
        return replace(self, fault_anchor_alt_m=float(hover_altitude_m) - float(margin_m))

    def with_wall(self, sc) -> EstimateProfile:
        """For a live camera: the scenario's wall, which its pictures show. Others unchanged."""
        if self.camera is None:
            return self
        return replace(self, camera=replace(self.camera, wall_point=sc.wall_point,
                                            wall_normal_toward=sc.wall_normal_toward))

    @property
    def sim_speed(self) -> float:
        """Simulated seconds in a real one."""
        return 1.0 if self.camera is None else self.camera.sim_speed

    def _check_drawn(self) -> None:
        if self.random_faults is not None:
            raise ValueError(f"{self.name}: its random faults come from the flight's seed, "
                             "pass --seed (with_seed)")

    def to_dict(self) -> dict[str, Any]:
        self._check_drawn()
        return {"name": self.name, "seed": self.seed, "divisor": self.divisor,
                "estimate": {k: list(v) if isinstance(v, tuple) else v
                             for k, v in self.estimate.__dict__.items()},
                "fault_anchor": self.fault_anchor, "fault_anchor_s": self.fault_anchor_s,
                "fault_anchor_alt_m": self.fault_anchor_alt_m,
                "bias_from_anchor": self.bias_from_anchor,
                "rangefinder": None if self.rangefinder is None else self.rangefinder.to_dict(),
                "field_faults": [f.to_dict() for f in self.field_faults],
                "frame_mistake": (None if self.frame_mistake is None
                                  else self.frame_mistake.to_dict()),
                "gps": None if self.gps is None else self.gps.to_dict(),
                "gps_faults": [f.to_dict() for f in self.gps_faults],
                "vision_yaw": None if self.vision_yaw is None else self.vision_yaw.to_dict(),
                "glass": None if self.glass is None else self.glass.to_dict(),
                "doors": None if self.doors is None else self.doors.to_dict(),
                "flow": None if self.flow is None else self.flow.to_dict(),
                "camera": None if self.camera is None else self.camera.to_dict()}

    def bridge(self, dt: float | None = None, divisor: int | None = None) -> EstimateBridge:
        """The bridge this profile describes (``dt`` / ``divisor`` overrides for replays)."""
        self._check_drawn()
        return EstimateBridge(self.estimate, self.dt if dt is None else dt, self.seed,
                              self.divisor if divisor is None else divisor,
                              self.fault_anchor, self.fault_anchor_s, self.fault_anchor_alt_m,
                              self.bias_from_anchor, self.field_faults, self.gps,
                              self.gps_faults)


def load_profile(path: str | Path) -> EstimateProfile:
    """Load a profile YAML; a bare name is looked up in ``profiles/``."""
    p = Path(path)
    if not p.exists() and not p.suffix:
        p = PROFILE_DIR / f"{path}.yaml"
    with open(p) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{p}: profile must be a mapping")
    return EstimateProfile.from_dict(data)
