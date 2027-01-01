"""What the Route Follow policy sees and does, in NumPy, for the flight in Gazebo.

The policy was trained on ``envs/route_follow/env.py`` (torch, many drones at once). To fly it on
real PX4 its 38 inputs have to be built from PX4's own estimate, one drone at a time, inside the
SITL image, which has neither torch nor ONNX Runtime. This module is that: the same observation,
the same rangefinders, the network as plain matrix products, and the file the host packs them in
(:func:`pack`). ``tests/test_observe.py`` holds it to the training env input by input, so a
difference between the mock and Gazebo is the flight's and not a wiring mistake here.

World ENU, body FLU, quaternions (w, x, y, z), body to world, as everywhere in Python.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from envs.frames import quat_to_matrix
from sim2real.route_follow.scenes import Solids
from sim2real.route_follow.walls import STEEP_DEG, RouteWalls, left_of

NUM_OBS = 38
NUM_PUSH = 2  # more, for a policy trained with cfg.push
NUM_RANGES = 5
FOG_SHORT, FOG_SHORT_FRAC = 0.2, (0.1, 0.9)  # envs/route_follow/surprise.py
# The beams, body FLU: forward, left, right, up, down (envs/route_follow/config.py RANGE_DIRS).
RANGE_DIRS = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, -1.0, 0], [0, 0, 1.0], [0, 0, -1.0]])
STEEP_RISE = math.sin(math.radians(STEEP_DEG))
PLUMB_RISE, STEEP_COS = 0.95, 0.5  # envs/route_follow/centre.py
ROUTE_FIELDS = ("waypoints", "tunnel", "half_width", "half_height", "radius", "speed", "accel",
                "corner_speed", "arched", "seg_scale", "branch_start", "branch_dir", "branch_len",
                "branch_scale", "wall_shift")


def _route_x(walls: RouteWalls, s: float, lookahead: float, lo: float, hi: float) -> np.ndarray:
    s0 = min(s, max(hi - lookahead, lo))
    chord = walls.point_at(min(s0 + lookahead, hi)) - walls.point_at(s0)
    if np.linalg.norm(chord) < 1e-4:
        chord = walls.segment_x_at(s)
    return chord / np.linalg.norm(chord)


def route_frame(walls: RouteWalls, s: float, lookahead: float, k: int = 0, turned: float = 0.0
                ) -> np.ndarray:
    """(3, 3), columns x along the route, y left, z, for the target at ``s`` on segment ``k``
    with ``turned`` of the turn on the spot at its end done (``RouteGeometry.frame_at``)."""
    def along(j: int, at: float) -> np.ndarray:  # level on a steep segment (geometry.py _level)
        return walls.seg_h[j] if walls.steep[j] else _route_x(walls, at, lookahead, *walls.leg(j))

    x = along(k, s)
    if turned > 0:
        x1 = along(k + 1, walls.leg(k)[1])
        turn = (math.atan2(x1[1], x1[0]) - math.atan2(x[1], x[0])) % (2 * math.pi)
        turn -= 2 * math.pi if turn > math.pi + 1e-3 else 0.0
        h = math.atan2(x[1], x[0]) + turned * turn
        e0, e1 = math.asin(np.clip(x[2], -1, 1)), math.asin(np.clip(x1[2], -1, 1))
        e = e0 + turned * (e1 - e0)
        x = np.array([math.cos(e) * math.cos(h), math.cos(e) * math.sin(h), math.sin(e)])
    y = left_of(x)
    return np.stack([x, y, np.cross(x, y)], axis=-1)


class PushFilter:
    """The push input (``envs/route_follow/config.py`` PushInput): the accelerometer's reading
    across the thrust axis, turned to the world and low-passed."""

    def __init__(self, tau_s: float) -> None:
        self.tau_s, self.world = tau_s, np.zeros(3)

    def update(self, acc_flu: np.ndarray, quat: np.ndarray, dt: float) -> np.ndarray:
        across = np.array([acc_flu[0], acc_flu[1], 0.0])
        self.world += (1.0 - math.exp(-dt / self.tau_s)) * (quat_to_matrix(quat) @ across
                                                            - self.world)
        return self.world


class Clock:
    """The route's clock, which stops while there is no position to fly on (``WaitInput``,
    ``envs/route_follow/env.py`` ``step``)."""

    def __init__(self, cfg: dict[str, Any] | None) -> None:
        self.cfg = SimpleNamespace(**(cfg or {"enabled": False}))
        self.t, self.now, self.pace = 0.0, 0.0, 1.0

    def step(self, now: float, stale: bool, age: float) -> float:
        """The time on the route ``now`` seconds after it started."""
        c, dt = self.cfg, max(now - self.now, 0.0)
        if c.enabled and dt > 0:
            blind = stale and age > c.after_s and self.now - self.t < c.max_s
            self.pace = min(max(self.pace + (-dt if blind else dt) / c.ramp_s, 0.0), 1.0)
        self.now += dt
        self.t += dt * self.pace
        return self.t


class CentreFilter:
    """The estimate kept to the middle of the passage, and off the wall ahead, by the
    rangefinders: ``envs/route_follow/centre.py`` for one drone, step for step. That file says
    how it works and why."""

    PAIRS = ((1, 2, 1), (3, 4, 2))

    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = SimpleNamespace(**cfg)
        self.offset = np.zeros(3)  # added to the estimate, world, m
        self.rate = np.zeros(3)  # added to the estimate's velocity, world, m/s
        self.was_stale, self.silent_s, self.held = False, 0.0, np.zeros(3)
        self.wall_dir, self.wall_at, self.wall_m = np.zeros(3), math.nan, 0.0
        self.marks: list[tuple[np.ndarray, float, float] | None] = [None] * 3
        self.width, self.new_width, self.new_for = np.zeros(2), np.zeros(2), np.zeros(2)
        self.widest = 0.0
        self.last = np.full((2, NUM_RANGES), math.inf)
        self.open_s = 0.0

    def update(self, dt: float, moved: float, pos: np.ndarray, line: np.ndarray,
               frame: np.ndarray, half: np.ndarray, left: float, turn: float, body: np.ndarray,
               r: np.ndarray, ok: np.ndarray, stale: bool) -> None:
        c = self.cfg
        (gain, rate_gain), _ = gains = [
            (1.0 - math.exp(-dt / tau), c.rate_gain * dt / (4.0 * tau * tau))
            for tau in (c.tau_s, c.tau_up_s)]
        if stale and not self.was_stale:
            self.held = self.offset.copy()
        elif self.was_stale and not stale:
            self.offset, self.rate = self.held.copy(), np.zeros(3)
        self.was_stale = stale
        self.silent_s = self.silent_s + dt if stale else 0.0
        self.rate = np.clip(self.rate, -c.max_rate_mps, c.max_rate_mps)
        self.offset = self.offset + self.rate * dt
        share, fade = (1.0, 0.0) if stale else (c.live_gain, 1.0 - math.exp(-dt / c.live_s))
        forget = lambda axis: fade * float(self.rate @ axis) * axis  # noqa: E731
        self.rate = self.rate - forget(frame[:, 0])
        last = np.vstack([self.last, np.where(ok, r, math.inf)])
        self.last, r = last[1:], np.median(last, axis=0)
        ok = np.isfinite(r)
        straight = half > 0.5 * self.width
        lone = stale and moved <= 1e-6
        rise, known = abs(float(frame[2, 0])), False
        steep, plumb = rise > STEEP_RISE, rise > PLUMB_RISE
        for i, (plus, minus, ax) in enumerate(self.PAIRS):
            across = frame[:, 1 + i]
            cos = float(body[:, ax] @ across)
            slant = STEEP_COS if steep and i else c.min_cos
            if not (ok[plus] and ok[minus] and abs(cos) > slant and straight[i]):
                self.rate = self.rate - forget(across)
                continue
            lone = lone and i > 0
            a, b = (r[plus], r[minus]) if cos > 0 else (r[minus], r[plus])
            a, b = a * abs(cos), b * abs(cos)
            y = float((pos + self.offset - line) @ across)
            wall_a, wall_b = y + a, y - b
            now = a + b
            width = self.width[i]
            if width <= 0:
                width = (now if abs(wall_a + wall_b) <= 2.0 * c.start_max_m
                         else 2.0 * max(min(wall_a, -wall_b), 0.1))
            again = abs(now - self.new_width[i]) <= c.same_m
            belief = self.new_for[i] + (moved if again else -c.wide_m / c.narrow_m * moved)
            new = now if belief < 0 else self.new_width[i]
            belief = min(max(belief, 0.0), c.wide_m)
            fits = abs(wall_a + wall_b) <= 2.0 * c.start_max_m
            near = abs(now - width) <= c.same_m
            known = near if i == 0 else known
            if fits and again and abs(new - width) > c.same_m and belief >= (
                    c.narrow_m if new < width else c.wide_m):
                width = new
            elif near:
                width += (now - width) * min(moved, 1.0)
            err_a, err_b = wall_a - 0.5 * width, wall_b + 0.5 * width
            err = sorted((err_a, err_b, 0.0))[1]
            if abs(err_a - err_b) > c.same_m and abs(err) > c.start_max_m:
                err = 0.0
            err = min(max(err, -c.max_step_m), c.max_step_m)
            self.offset -= gains[i][0] * err * across
            self.rate = self.rate - (gains[i][1] * share * err * across if stale or near and i == 0
                                     else forget(across))
            self.width[i], self.new_width[i], self.new_for[i] = width, new, belief
        if plumb and known and ok[0]:
            self._shaft(gain, rate_gain * share, pos, line, frame, body, r)
        self.widest = max(self.widest, float(self.width[0]))
        solid = self._solid(moved, pos, body, r, ok)
        down = self._ahead(gain, rate_gain * stale, pos, line, frame, left, turn, body, r, ok,
                           solid)
        self._marks(gain, rate_gain, pos, body, r, ok, (stale and (down or plumb), lone,
                                                               lone))
        self.open_s = self.open_s + dt if ok[4] and not ok[3] and not steep else 0.0
        if self.open_s > c.open_after_s:
            self.offset *= math.exp(-dt / c.open_tau_s)
            up, cos = frame[:, 2], float(body[:, 2] @ frame[:, 2])
            if cos > c.min_cos and self.width[1] > 0:
                ground = float((pos + self.offset - line) @ up) - r[4] * cos
                low = ground + 0.5 * self.width[1] - c.ahead_slack_m
                self.offset -= gain * min(max(low, 0.0), c.max_step_m) * up

    def _shaft(self, gain: float, rate_gain: float, pos: np.ndarray, line: np.ndarray,
               frame: np.ndarray, body: np.ndarray, r: np.ndarray) -> None:
        c = self.cfg
        level = -math.copysign(1.0, frame[2, 0]) * frame[:, 2]
        cos = float(body[:, 0] @ level)
        err = float((pos + self.offset - line) @ level) + r[0] * cos - 0.5 * self.width[0]
        if cos > c.ahead_cos and abs(err) <= c.start_max_m:
            err = min(max(err, -c.max_step_m), c.max_step_m)
            self.offset -= gain * err * level
            self.rate = self.rate - rate_gain * err * level

    def _solid(self, moved: float, pos: np.ndarray, body: np.ndarray, r: np.ndarray,
               ok: np.ndarray) -> bool:
        c, x = self.cfg, body[:, 0]
        hit = pos + self.offset + (r[0] if ok[0] else math.nan) * x
        self.wall_m += moved
        if not (abs(float(hit @ self.wall_dir) - self.wall_at)
                <= c.same_m + c.solid_frac * self.wall_m
                and float(x @ self.wall_dir) > c.ahead_cos):
            ahead = np.array([x[0], x[1], 0.0])
            self.wall_dir = ahead / max(float(np.linalg.norm(ahead)), 1e-6)
            self.wall_at, self.wall_m = float(hit @ self.wall_dir), 0.0
        return self.wall_m >= c.solid_m

    def _ahead(self, gain: float, rate_gain: float, pos: np.ndarray, line: np.ndarray,
               frame: np.ndarray, left: float, turn: float, body: np.ndarray, r: np.ndarray,
               ok: np.ndarray, solid: bool) -> bool:
        c = self.cfg
        if not (self.width > 0).all():
            return False
        other = np.abs(self.new_width - self.width)
        sure = bool(((other <= c.same_m) & (self.new_for >= c.narrow_m)).all())
        hw, hh = 0.5 * np.maximum(self.width, 1e-3)
        ang, side = abs(turn), float(np.sign(turn))
        corner = c.corner_rad[0] < ang < c.corner_rad[1]
        off = (pos + self.offset - line) @ frame
        off[0] -= left
        err = 0.0
        beam = (body[:, 0] @ frame) * (r[0] if ok[0] else 0.0)
        hit = off + beam
        rho2 = (hit[1] / hw) ** 2 + (hit[2] / hh) ** 2
        down = bool(ok[0] and rho2 < c.ahead_frac ** 2 and beam[0] > c.ahead_cos * r[0])
        if down and solid and ang > c.corner_rad[0]:
            room = hw * math.sqrt(1.0 - rho2)
            if corner:
                round_hw = hw * math.sqrt(1.0 - (hit[2] / hh) ** 2)
                room = (round_hw + hit[1] * side * math.cos(turn)) / max(math.sin(ang), 0.1)
            miss = hit[0] - room
            far = 0.5 * (self.widest - self.width[0]) / max(math.sin(ang), 0.1)
            slack = c.ahead_slack_m + (far if miss > 0 else 0.0 if sure else 0.5 * other[0])
            err = math.copysign(max(abs(miss) - slack, 0.0), miss)
            err = err if corner else min(err, 0.0)
        across = float(body[:, 1] @ frame[:, 1])
        beside = r[1] if (turn > 0) == (across > 0) else r[2]
        if sure and corner and abs(across) > c.ahead_cos and abs(
                beside * abs(across) + side * off[1] - hw) <= c.same_m:
            early = max(off[0] + hw * math.tan(0.5 * ang) - c.ahead_slack_m, 0.0)
            err = max(err, early) if err > 0 else err + early
        if (sure or err < 0) and abs(err) < c.ahead_max_m:
            err = min(max(err, -c.max_step_m), c.max_step_m)
            self.offset -= gain * err * frame[:, 0]
            self.wall_at -= gain * err * float(frame[:, 0] @ self.wall_dir)
            self.rate -= rate_gain * err * frame[:, 0]
        return down

    def _marks(self, gain: float, rate_gain: float, pos: np.ndarray, body: np.ndarray,
               r: np.ndarray, ok: np.ndarray, use: tuple[bool, bool, bool]) -> None:
        c = self.cfg
        dirs = (body[:, 0], body[:, 1], -body[:, 1])
        steps: list[np.ndarray | None] = [None] * 3
        for j, u in enumerate(dirs):
            level = np.array([u[0], u[1], 0.0])
            fresh = self.marks[j] is None
            d, mark, before = self.marks[j] or (level / max(np.linalg.norm(level), 1e-6), 0.0, 0.0)
            cos = float(u @ d)
            if not (use[j] and ok[j] and cos > c.ahead_cos):
                self.marks[j] = None
                continue
            place = float((pos + self.offset) @ d) + r[j] * cos
            if fresh:
                self.marks[j] = (d, place, place)
                continue
            if abs(place - before) >= c.mark_jump_m:
                self.marks[j] = None
                continue
            self.marks[j] = (d, mark, place)
            err = min(max(place - mark, -c.max_step_m), c.max_step_m)
            most = c.same_m + 0.5 * c.imu_mps2 * self.silent_s ** 2
            gone = float((self.offset - self.held) @ d)
            if abs(gone - gain * err) > max(most, abs(gone)):
                err = 0.0
            steps[j] = err * d
        side = [x for x in steps[1:] if x is not None]
        step = (np.zeros(3) if steps[0] is None else steps[0]) + sum(side) / max(len(side), 1)
        self.offset = self.offset - gain * step
        self.rate = self.rate - rate_gain * step


def observation(walls: RouteWalls, env: dict[str, Any], t: float, pos: np.ndarray,
                vel: np.ndarray, quat: np.ndarray, ang_vel: np.ndarray, last_action: np.ndarray,
                stale: bool, age: float, ranges: np.ndarray, range_ok: np.ndarray,
                push: np.ndarray | None = None, pace: float = 1.0) -> np.ndarray:
    """The 38 inputs (``RouteFollowEnv._observe``) ``t`` seconds into the route. ``pos`` and
    ``vel`` are the estimate, ``quat`` and ``ang_vel`` (body rates) PX4's attitude and gyro;
    ``push`` (world, ``PushFilter``) adds the two of a policy trained with it. With the centre
    filter on, ``pos`` is the estimate plus its ``offset`` and ``vel`` plus its ``rate``;
    while the target waits (``Clock``) its speed is ``pace`` times the plan's. On a steep segment
    it is a hover's, seen from a frame that climbs with the target."""
    s, speed, k, turned = (float(v) for v in walls.target_at(t))
    target = walls.point_at(s)
    frame = route_frame(walls, s, env["heading_lookahead_m"], int(k), turned)
    stop = walls.leg(int(k))[1]
    rot = quat_to_matrix(quat)
    clip = env["obs_pos_clip_m"]
    ahead = walls.point_at(np.minimum(s + np.asarray(env["preview_m"]), stop)) - target
    if walls.steep[int(k)]:
        vel = np.asarray(vel) - speed * pace * walls.segment_x_at(s)
        ahead, speed, stop = np.zeros_like(ahead), 0.0, s
    val = np.where(range_ok, np.minimum(ranges, env["ranges"]["obs_max_m"]), 0.0)
    stale = stale and (env.get("wait") or {}).get("tell", True)
    return np.nan_to_num(np.concatenate([
        np.clip((np.asarray(pos) - target) @ frame, -clip, clip),
        np.asarray(vel) @ frame,
        [speed * pace],
        (ahead @ frame).reshape(-1),
        -rot[2],  # gravity's direction in the body
        (rot[:, 0] @ frame)[:2],
        np.asarray(ang_vel) / env["max_rate_rad_s"],
        last_action,
        [float(stale), min(age, 1.0) if stale else 0.0],
        [float(np.clip((stop - s) / env["remaining_cap_m"], 0.0, 1.0))],
        val,
        np.asarray(range_ok, dtype=float),
        [] if push is None else (np.asarray(push) @ frame)[:2],
    ])).astype(np.float32)


class BeamFaults:
    """What a random flight's surprises do to the rangefinders (``envs/route_follow/surprise.py``
    ``Surprises.beams`` for one drone). ``events`` is ``Events.listed``'s list."""

    def __init__(self, events: list[dict[str, Any]], seed: int = 0) -> None:
        self.events = events
        self.rng = np.random.default_rng([int(seed), 0x5B2])
        self.stuck = np.full(NUM_RANGES, math.nan)

    def _worst(self, kind: str, t: float, size: float | None = None) -> np.ndarray:
        """(5,): the size of the largest such event going on at each beam, 0 without one."""
        out = np.zeros(NUM_RANGES)
        for e in self.events:
            if e["kind"] == kind and 0 <= t - e["at_s"] < e["duration_s"]:
                out[e["beam"]] = max(out[e["beam"]], e["size"] if size is None else size)
        return out

    def __call__(self, r: np.ndarray, t: float) -> np.ndarray:
        r = r + self._worst("beam_long", t)
        block = self._worst("beam_block", t)
        r = np.where(block > 0, r * block, r)
        stuck = self._worst("beam_stuck", t, 1.0) > 0
        self.stuck = np.where(stuck, np.where(np.isnan(self.stuck), r, self.stuck), math.nan)
        r = np.where(stuck, self.stuck, r)
        lost = self._worst("fog", t).max()
        if lost > 0:
            u = self.rng.random((NUM_RANGES, 3))
            lo, hi = FOG_SHORT_FRAC
            r = np.where(u[:, 1] < FOG_SHORT, r * (lo + (hi - lo) * u[:, 2]), r)
            r = np.where(u[:, 0] < lost, math.inf, r)
        return np.where(self._worst("beam_dead", t, 1.0) > 0, math.inf, r)


class Beams:
    """The five rangefinders on the TRUE pose, against the route's exact walls, with the mock's
    noise and stray readings (``RouteFollowEnv._sample_ranges``; no dust here) and a random
    flight's faults."""

    def __init__(self, walls: RouteWalls, cfg: dict[str, Any], seed: int, present: bool = True,
                 events: list[dict[str, Any]] | None = None):
        self.walls, self.cfg, self.present = walls, cfg, present
        self.rng = np.random.default_rng([int(seed), 0x7A6])
        self.faults = BeamFaults(events, seed) if events else None
        self.raw, self.same_s = np.full(NUM_RANGES, math.nan), np.zeros(NUM_RANGES)

    def sample(self, pos: np.ndarray, quat: np.ndarray, t: float = 0.0
               ) -> tuple[np.ndarray, np.ndarray]:
        """(readings, usable), each (5,), ``t`` seconds into the route."""
        c = self.cfg
        if not self.present:
            return np.zeros(NUM_RANGES), np.zeros(NUM_RANGES, dtype=bool)
        true = self.walls.trace(pos, RANGE_DIRS @ quat_to_matrix(quat).T, c["max_m"])
        r = true + self.rng.standard_normal(NUM_RANGES) * (
            c["noise_std_m"] + c["noise_frac"] * np.minimum(true, c["max_m"]))
        u = self.rng.random((NUM_RANGES, 2))
        r = np.where(u[:, 0] < c["outlier_prob"],
                     c["min_m"] + u[:, 1] * (c["max_m"] - c["min_m"]), r)
        if self.faults is not None:
            r = self.faults(r, t)
        if c.get("hung_s"):  # a policy older than the setting has no such entry
            self.same_s = np.where(r == self.raw, self.same_s + 1.0 / c["rate_hz"], 0.0)
            self.raw = r
            r = np.where(self.same_s >= c["hung_s"], math.inf, r)
        return r, np.isfinite(r) & (r >= c["min_m"]) & (r <= c["max_m"])


class Policy:
    """The network with its rolling window of observations, oldest first; the window starts
    full of the first observation, as in training (``training/ppo_env.py`` ObsHistory)."""

    def __init__(self, net: dict[str, Any], history: int):
        self.net, self.history = net, int(history)
        self.window: np.ndarray | None = None

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        """Four actions in [-1, 1]: body rates (roll, pitch, yaw; FLU) and thrust."""
        if self.window is None:
            self.window = np.tile(obs, (self.history, 1))
        else:
            self.window = np.vstack([self.window[1:], obs])
        h = (self.window.reshape(-1) - self.net["mean"]) / self.net["std"]
        for w, b, act in self.net["layers"]:
            h = w @ h + b
            if act == "Elu":
                h = np.where(h > 0, h, np.expm1(np.minimum(h, 0.0)))
            elif act is not None:
                raise ValueError(f"activation {act} is not supported")
        return np.clip(np.nan_to_num(h), -1.0, 1.0)


def pack(path: Path, routes: Any, net: dict[str, Any], meta: dict[str, Any],
         open_from: int | None = None, solids: Solids | None = None) -> None:
    """One route (``open_from``: the waypoint where its tunnel ends, ``solids``: what stands
    there in place of one), the network
    (``export_policy_header.parse_mlp``) and the settings, in one ``.npz`` the flight script
    reads without torch or ONNX."""
    arrays = {f"route_{k}": np.asarray(getattr(routes, k))[:1] for k in ROUTE_FIELDS}
    arrays |= {"mean": net["mean"], "std": net["std"]}
    for i, (w, b, _) in enumerate(net["layers"]):
        arrays |= {f"w{i}": w, f"b{i}": b}
    if solids is not None:
        arrays |= {f"solids_{k}": getattr(solids, k) for k in ("center", "half", "rot")}
    meta = {**meta, "open_from": open_from, "activations": [a for _, _, a in net["layers"]]}
    np.savez(path, meta=np.array(json.dumps(meta)), **arrays)


def unpack(path: Path) -> tuple[RouteWalls, dict[str, Any], dict[str, Any]]:
    """(walls, net, meta) from :func:`pack`'s file."""
    with np.load(path) as f:
        meta = json.loads(str(f["meta"]))
        solids = (Solids(*(f[f"solids_{k}"] for k in ("center", "half", "rot")))
                  if "solids_center" in f else None)
        walls = RouteWalls(SimpleNamespace(**{k: f[f"route_{k}"] for k in ROUTE_FIELDS}),
                           open_from=meta["open_from"], solids=solids)
        net = {"mean": f["mean"], "std": f["std"],
               "layers": [(f[f"w{i}"], f[f"b{i}"], a)
                          for i, a in enumerate(meta["activations"])]}
    return walls, net, meta


def thrust_command(action: float, meta: dict[str, Any], hover_cmd: float) -> float:
    """PX4's normalised thrust for the thrust action: the policy asks for newtons, and hover's
    share of the throttle, measured in the hover before the route, turns them into a command
    (the module's mapping, ``RouteFollowEnv.thrust_cmd_per_n``)."""
    newtons = 0.5 * (action + 1.0) * meta["max_thrust_n"]
    lo, hi = meta["thrust_cmd_range"]
    return float(min(max(newtons * hover_cmd / meta["hover_thrust_n"], lo), hi))
