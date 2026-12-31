"""The VIO runaway check in the mock: how often it trips on a healthy VIO, and how soon on one
that runs away (``docs/field-faults.md``, "Heavy dust").

The module's ``RunawayFix`` (``sim2real/px4/structure_hold/Watchdog.hpp``, ``SH_WD_VIO_DV``)
compares how much the VIO's velocity changed over 3 s with how much the IMU says the vehicle's
velocity changed. ``RunawayFix`` below is the same check, line for line, batched over envs in
NumPy (``tests/test_vio_runaway.py`` holds the two to the same answers). This script flies the
Structure Hold mock (``envs/structure_hold``, the x500 as SITL flies it, EKF2-like fusion)
with a controller, records each env's raw VIO fix (before the fusion) and an IMU (the true
acceleration plus white noise and a constant bias per env, which the check must tolerate),
and runs the check over it. It does not hand anything back: the episode carries on as the
controller flies it, so a set with a runaway also shows what happens without the check
(every controller follows its estimate; the 3 m box ends the episode).

Per set (``params.sets``, each an ``env`` override on ``params.base_env``) and controller:

- ``trips``: envs whose check tripped, and the false-trip rate per flight hour with a 95 %
  upper bound (a set without a runaway: every trip is false);
- with a runaway (``env.estimate.runaway_at_s``): the share caught, the time from the
  runaway's start to the trip (median, p95, max), how far the vehicle had truly moved from
  the hold point at the trip, and the share that left the 3 m box or crashed and when.

    python -m training.launch --config eval/configs/vio_runaway.yaml --device cpu

``params.slow_limits_mps`` adds the module's second check to the same flights: ``SlowRunaway``
below is ``CleanInertial.hpp`` (``SH_WD_SLOW_DV``, docs/slow-drift.md) as the mock can know it.

``params.limits_mps`` judges several limits on the same flights (``eval/configs/
vio_runaway_limits.yaml``, docs/runaway-limit.md), and ``replay`` runs them over a flight's log:

    python -m eval.vio_runaway replay <flight.ulg> 0.8 0.6 0.4

``params.only`` runs some of the sets (parts of a long config side by side).
"""

from __future__ import annotations

import json
import math
import sys
import time
import traceback
from typing import Any

import numpy as np

# The mock (torch) is imported where it is flown, so the check and the log replay below
# run without it (a partner's ulog on a laptop).

SLOT_US = 250_000
SLOTS = 12
WINDOW_US = 3_000_000
IMU_GAP_US = 500_000
FIX_GAP_US = 2_000_000
TRIP_SLOTS = 2
LEVEL_TAU_S = 8.0  # CleanInertial.hpp's average of EKF2's level


class RunawayFix:
    """``Watchdog.hpp`` ``RunawayFix`` for ``n`` vehicles at once; times in integer
    microseconds, one call per stream sample with a mask of the vehicles it applies to.
    ``limit_mps`` is one limit, or one per vehicle (a flight copied once per limit)."""

    slots = SLOTS
    window_us = WINDOW_US

    def __init__(self, n: int, limit_mps: Any):
        self.n = n
        self.limit = np.broadcast_to(np.asarray(limit_mps, dtype=np.float64), (n,))
        self.v_imu = np.zeros((n, 3))
        self.imu_t = np.zeros(n, dtype=np.int64)
        self.fix_t = np.zeros(n, dtype=np.int64)
        self.slot = np.zeros((n, 3))
        self.slot_n = np.zeros(n, dtype=np.int64)
        self.slot_t = np.zeros(n, dtype=np.int64)
        self.ring = np.zeros((n, self.slots + 1, 3))
        self.ring_t = np.zeros((n, self.slots + 1), dtype=np.int64)
        self.head = np.zeros(n, dtype=np.int64)
        self.count = np.zeros(n, dtype=np.int64)
        self.over = np.zeros(n, dtype=np.int64)
        self.last = np.zeros(n)  # the slot before's disagreement
        self.level = np.zeros(n)  # not in the module: the highest limit that would have tripped
        self.disagreement = np.zeros(n)
        self.runaway = np.zeros(n, dtype=bool)
        self.counter = np.zeros(n, dtype=np.int64)
        self.counter_seen = np.zeros(n, dtype=bool)

    def _restart(self, m: np.ndarray) -> None:
        self.count[m] = 0
        self.over[m] = 0
        self.last[m] = 0.0
        self.slot_n[m] = 0
        self.slot[m] = 0.0
        self.fix_t[m] = 0
        self.disagreement[m] = 0.0

    def inertial(self, t_us: Any, accel: np.ndarray, mask: np.ndarray | None = None) -> None:
        t = np.broadcast_to(np.asarray(t_us, dtype=np.int64), (self.n,))
        m = np.isfinite(accel).all(1) if mask is None else (mask & np.isfinite(accel).all(1))
        ok = m & (self.imu_t > 0) & (t > self.imu_t) & (t - self.imu_t < IMU_GAP_US)
        dt = (t - self.imu_t) * 1e-6
        self.v_imu[ok] += accel[ok] * dt[ok, None]
        self._restart(m & (self.imu_t > 0) & ~ok)
        self.imu_t[m] = t[m]

    def fix(self, t_us: Any, vel: np.ndarray, counter: Any = 0,
            mask: np.ndarray | None = None) -> None:
        t = np.broadcast_to(np.asarray(t_us, dtype=np.int64), (self.n,))
        c = np.broadcast_to(np.asarray(counter, dtype=np.int64), (self.n,))
        m = np.ones(self.n, dtype=bool) if mask is None else mask.copy()
        changed = m & self.counter_seen & (c != self.counter)
        self._restart(changed)
        self.runaway[changed] = False
        self.counter[m] = c[m]
        self.counter_seen[m] = True
        m &= np.isfinite(vel).all(1) & (self.imu_t > 0)
        # A repeat of the last sample time, or one out of order: left out, the window stays.
        m &= ~((self.fix_t > 0) & (t <= self.fix_t) & (self.fix_t - t < SLOT_US))
        self._restart(m & (self.fix_t > 0) & ((t <= self.fix_t) | (t - self.fix_t >= FIX_GAP_US)))
        self.fix_t[m] = t[m]
        self._close(m & (self.slot_n > 0) & (t - self.slot_t >= SLOT_US))  # starts the next
        first = m & (self.slot_n == 0)
        self.slot_t[first] = t[first]
        self.slot[m] += vel[m] - self.v_imu[m]
        self.slot_n[m] += 1

    def _close(self, m: np.ndarray) -> None:
        if not m.any():
            return
        idx = np.flatnonzero(m)
        e = self.slot[idx] / self.slot_n[idx, None]
        self.ring[idx, self.head[idx]] = e
        self.ring_t[idx, self.head[idx]] = self.slot_t[idx]
        self.slot[idx] = 0.0
        self.slot_n[idx] = 0
        self.head[idx] = (self.head[idx] + 1) % (self.slots + 1)
        self.count[idx] = np.minimum(self.count[idx] + 1, self.slots + 1)
        full = idx[self.count[idx] > self.slots]
        if full.size == 0:
            return
        d = np.linalg.norm(self._ran_off(full), axis=1)
        self.disagreement[full] = d
        # TRIP_SLOTS (2) in a row over the limit: the lower of the two is what the limit must beat.
        self.level[full] = np.maximum(self.level[full], np.minimum(self.last[full], d))
        self.last[full] = d
        over = (self.limit[full] > 0) & (d > self.limit[full])
        self.over[full] = np.where(over, self.over[full] + 1, 0)
        self.runaway[full] |= self.over[full] >= TRIP_SLOTS

    def _ran_off(self, full: np.ndarray) -> np.ndarray:
        """The change of the VIO's velocity error over the window."""
        newest = (self.head[full] - 1) % (self.slots + 1)
        span = self.ring_t[full, newest] - self.ring_t[full, self.head[full]]
        scale = np.where(span > self.window_us, self.window_us / np.maximum(span, 1), 1.0)
        return scale[:, None] * (self.ring[full, newest] - self.ring[full, self.head[full]])


class SlowRunaway(RunawayFix):
    """``CleanInertial.hpp`` for the mock: how steadily the VIO's velocity runs off over 6 s from
    an IMU nothing corrects, less part of what it did over the 6 s before and of what the check
    usually reads. ``inertial`` takes the acceleration before EKF2's correction; what EKF2 held
    that correction to be (its level and accelerometer bias, ``ekf``) counts as it was,
    averaged, when the window began, and the attitude carried on from there turns by
    ``gyro_error`` (rad/s: what is wrong with EKF2's gyro bias, as the lean it makes north and
    east)."""

    window = 24
    slots = 2 * window
    window_us = 6_000_000
    prior, usual_part, usual_tau_s = 0.5, 0.7, 20.0

    def __init__(self, n: int, limit_mps: Any, gyro_error: np.ndarray | None = None):
        super().__init__(n, limit_mps)
        self.correction: np.ndarray | None = None
        self.ring_c = np.zeros((n, self.slots + 1, 3))
        self.gyro_error = np.zeros((n, 3)) if gyro_error is None else gyro_error
        self.read = np.zeros((n, self.window, 3))
        self.reads = np.zeros(n, dtype=np.int64)
        self.usual = np.zeros((n, 3))

    def _restart(self, m: np.ndarray) -> None:
        super()._restart(m)
        self.reads[m] = 0

    def ekf(self, correction: np.ndarray, dt: float) -> None:
        if self.correction is None:
            self.correction = np.array(correction, dtype=np.float64)
        self.correction += (correction - self.correction) * dt / (LEVEL_TAU_S + dt)

    def _close(self, m: np.ndarray) -> None:
        self.ring_c[m, self.head[m]] = self.correction[m]
        super()._close(m)

    def _ran_off(self, full: np.ndarray) -> np.ndarray:
        order = (self.head[full, None] + np.arange(self.slots + 1)) % (self.slots + 1)
        at = full[:, None]
        start = order[:, self.window]  # the slot the latest window begins with
        h = ((self.ring_t[at, order] - self.ring_t[full, start][:, None]) * 1e-6)[..., None]
        e = (self.ring[at, order] + self.ring_c[full, start][:, None] * h
             - 0.5 * 9.81 * self.gyro_error[at] * h * h)

        def slope(part: slice) -> np.ndarray:
            w = h[:, part] - h[:, part].mean(1, keepdims=True)
            return self.window_us * 1e-6 * (w * e[:, part]).sum(1) / (w * w).sum(1)

        d = slope(slice(self.window, None)) - self.prior * slope(slice(self.window + 1))
        k = self.reads[full]
        older = self.read[full, k % self.window]  # the reading of a window ago
        old = k - self.window + 1  # how many there are that old
        ready = (old > 0)[:, None]
        gain = np.maximum(1.0 / np.maximum(old, 1), 0.25 / (self.usual_tau_s + 0.25))[:, None]
        self.usual[full] += np.where(ready, gain * (older - self.usual[full]), 0.0)
        self.read[full, k % self.window] = d
        self.reads[full] += 1
        return np.where(ready, d - self.usual_part * self.usual[full], 0.0)


def fly_set(env: Any, controller: Any, p: dict[str, Any], seed: int,
            runaway_at_s: float | None, limits: list[float],
            slow_limits: list[float] | None = None) -> list[list[dict[str, Any]]]:
    """Fly every env's first episode; per limit, one row per env, those of ``slow_limits``
    (``SlowRunaway``) last. The checks hand nothing back, so every limit is judged on the same
    flights."""
    from envs.structure_hold.env import TERM_REASONS

    n, dt, steps = env.num_envs, env.dt, env.max_episode_length
    slow_limits = slow_limits or []
    m, ms = len(limits), len(slow_limits)
    fix_every = max(1, int(round(1.0 / (float(p.get("fix_rate_hz", 50.0)) * dt))))
    rng = np.random.default_rng(seed)
    imu_bias = rng.normal(0.0, float(p.get("imu_bias_mps2", 0.1)), (n, 3))
    imu_noise = float(p.get("imu_noise_mps2", 0.05))
    # EKF2 corrects its acceleration toward the VIO: the vision velocity fusion moves its tilt
    # and accel bias so that the integrated acceleration follows the fix. Modelled as a
    # critically damped velocity / acceleration-offset observer on the raw fix (natural
    # period ekf_tau_s), started converged on the IMU bias. It is why a constant bias does
    # not trip the check, and why a slow runaway can hide from it: EKF2 takes the runaway
    # into its tilt (the Gazebo logs, docs/field-faults.md "Heavy dust").
    tau = float(p.get("ekf_tau_s", 2.5))
    k1, k2 = (2.0 / tau, 1.0 / (tau * tau)) if tau > 0 else (0.0, 0.0)
    c_hat = imu_bias.copy()
    v_hat = env.state.vel.cpu().numpy().astype(np.float64).copy()
    fix_dt = fix_every * dt
    check = RunawayFix(n * m, np.repeat(limits, n))
    # What is wrong with EKF2's gyro bias, constant over a flight.
    gyro = np.radians(rng.normal(0.0, float(p.get("gyro_error_dps", 0.0)), (n, 3)))
    gyro[:, 2] = 0.0  # a turn about the vertical leans nothing
    slow = SlowRunaway(n * ms, np.repeat(slow_limits, n), np.tile(gyro, (ms, 1))) if ms else None

    # The raw fix, as the corruptor reports it (before the fusion the policy reads).
    raw: dict[str, Any] = {}
    step_estimator = env.estimator.step

    def capture(pos: Any, vel: Any, noise: Any = None) -> Any:
        out = step_estimator(pos, vel, noise)
        raw["vel"], raw["stale"] = out.vel, out.stale
        return out

    env.estimator.step = capture
    hold = env.hold_point.cpu().numpy().copy()
    alive = np.ones(n, dtype=bool)
    end_s = np.full(n, steps * dt)
    reason = np.full(n, "timeout", dtype=object)
    trip_s = np.full((m + ms, n), np.nan)
    trip_move = np.full((m + ms, n), np.nan)
    max_dv = np.zeros((2, n))
    obs, _ = env.get_observations()
    for k in range(steps):
        vel_before = env.state.vel.cpu().numpy().copy()
        a = controller(obs)
        obs, _, done, _ = env.step(a)
        done = done.cpu().numpy()
        t_us = int(round((k + 1) * dt * 1e6))
        # step_pos is the true position after the step; state.vel is the next episode's for an
        # env that just ended, so its last IMU sample is skipped.
        vel_after = env.state.vel.cpu().numpy()
        accel = (vel_after - vel_before) / dt + imu_bias + imu_noise * rng.standard_normal((n, 3))
        live = alive & ~done
        if slow is not None:
            slow.inertial(t_us, np.tile(accel, (ms, 1)), np.tile(live, ms))
            slow.ekf(np.tile(c_hat, (ms, 1)), dt)
        accel = accel - c_hat
        v_hat += accel * dt
        check.inertial(t_us, np.tile(accel, (m, 1)), np.tile(live, m))
        if (k + 1) % fix_every == 0:
            v = raw["vel"].cpu().numpy().astype(np.float64)
            fresh = live & ~raw["stale"].cpu().numpy()
            innov = np.where(fresh[:, None], v - v_hat, 0.0)
            v_hat += k1 * fix_dt * innov
            c_hat -= k2 * fix_dt * innov
            check.fix(t_us, np.tile(v, (m, 1)), 0, np.tile(fresh, m))
            if slow is not None:
                slow.fix(t_us, np.tile(v, (ms, 1)), 0, np.tile(fresh, ms))
        max_dv[0] = np.where(live, np.maximum(max_dv[0], check.disagreement[:n]), max_dv[0])
        runaway = check.runaway.reshape(m, n)
        if slow is not None:
            max_dv[1] = np.where(live, np.maximum(max_dv[1], slow.disagreement[:n]), max_dv[1])
            runaway = np.vstack([runaway, slow.runaway.reshape(ms, n)])
        new_trip = live & runaway & np.isnan(trip_s)
        if new_trip.any():
            trip_s[new_trip] = (k + 1) * dt
            pos = env.step_pos.cpu().numpy()
            moved = np.broadcast_to(np.linalg.norm(pos - hold, axis=1), (m + ms, n))
            trip_move[new_trip] = moved[new_trip]
        ended = alive & done
        if ended.any():
            end_s[ended] = (k + 1) * dt
            reason[ended] = [TERM_REASONS[int(r)] for r in env.term_reason.cpu().numpy()[ended]]
        alive &= ~done
        if not alive.any():
            break
    env.estimator.step = step_estimator
    return [[{"env": i, "length_s": float(end_s[i]), "reason": str(reason[i]),
              "trip_s": None if math.isnan(trip_s[j, i]) else float(trip_s[j, i]),
              "trip_move_m": None if math.isnan(trip_move[j, i]) else float(trip_move[j, i]),
              "max_dv_mps": float(max_dv[int(j >= m), i]), "runaway_at_s": runaway_at_s}
             for i in range(n)] for j in range(m + ms)]


def poisson_upper(k: int, conf: float = 0.95) -> float:
    """One-sided upper bound on a Poisson mean after ``k`` events (k = 0: -ln(1 - conf))."""
    if k == 0:
        return -math.log(1.0 - conf)
    # Wilson-Hilferty approximation of the chi-square quantile, plenty for a rate bound.
    z = 1.6448536269514722 if conf == 0.95 else 2.3263478740408408
    nu = 2 * (k + 1)
    return 0.5 * nu * (1 - 2 / (9 * nu) + z * math.sqrt(2 / (9 * nu))) ** 3


def describe(rows: list[dict[str, Any]]) -> dict[str, Any]:
    n = len(rows)
    hours = sum(r["length_s"] for r in rows) / 3600.0
    at = rows[0]["runaway_at_s"] if rows else None
    trips = [r for r in rows if r["trip_s"] is not None]
    out: dict[str, Any] = {"episodes": n, "flight_h": round(hours, 2), "trips": len(trips),
                           "max_dv_p99_mps": float(np.percentile([r["max_dv_mps"] for r in rows],
                                                                 99)) if rows else None}
    ended = [r for r in rows if r["reason"] != "timeout"]
    out["ended_early"] = len(ended)
    out["end_reasons"] = {k: sum(r["reason"] == k for r in ended)
                          for k in sorted({r["reason"] for r in ended})}
    if at is None:
        out["false_trips_per_h"] = len(trips) / hours if hours > 0 else None
        out["false_trips_per_h_95"] = poisson_upper(len(trips)) / hours if hours > 0 else None
        return out
    before = [r for r in trips if r["trip_s"] < at]
    caught = [r for r in trips if r["trip_s"] >= at]
    out["tripped_before_runaway"] = len(before)
    out["caught"] = len(caught)
    if caught:
        delay = np.array([r["trip_s"] - at for r in caught])
        move = np.array([r["trip_move_m"] for r in caught])
        out["time_to_trip_s"] = {"median": float(np.median(delay)),
                                 "p95": float(np.percentile(delay, 95)), "max": float(delay.max())}
        out["moved_at_trip_m"] = {"median": float(np.median(move)),
                                  "p95": float(np.percentile(move, 95)), "max": float(move.max())}
        # Caught before the episode ended (a box exit or crash before the trip is a miss).
        out["caught_before_end"] = sum(r["trip_s"] <= r["length_s"] for r in caught)
    if ended:
        t_end = np.array([r["length_s"] - at for r in ended])
        out["time_to_end_s"] = {"median": float(np.median(t_end)), "min": float(t_end.min())}
    return out


def run(cfg: dict[str, Any], device: str, writer: Any) -> dict[str, Any]:
    import torch

    from envs.structure_hold.config import StructureHoldConfig
    from envs.structure_hold.env import StructureHoldEnv
    from eval.gate1 import check_not_held_out, make_factory
    from training.runlib import merge

    p = cfg["params"]
    seeds = [int(s) for s in p["seeds"]]
    check_not_held_out(*seeds)
    num_envs = int(p.get("num_envs", 128))
    specs = [dict(c) for c in p["controllers"]]
    factories = {s["name"]: make_factory(s, device) for s in specs}
    limits = [float(v) for v in p.get("limits_mps") or [p["limit_mps"]]]
    slow_limits = [float(v) for v in p.get("slow_limits_mps") or []]
    # One limit keeps the names (and the log rows) it always had.
    tags = [f"@{v:g}" for v in limits] if len(limits) + len(slow_limits) > 1 else [""]
    tags += [f"@slow {v:g}" for v in slow_limits]
    report: dict[str, Any] = {"limit_mps": limits[0], "limits_mps": limits,
                              "slow_limits_mps": slow_limits, "seeds": seeds,
                              "num_envs": num_envs, "sets": []}
    t0 = time.perf_counter()
    step = 0
    for s in p["sets"]:
        if p.get("only") and s["name"] not in p["only"]:
            continue
        env_over = merge(p["base_env"], s.get("env"))
        if p.get("episode_length_s") is not None:  # the smoke's shorter flights
            env_over["episode_length_s"] = float(p["episode_length_s"])
        env_cfg = StructureHoldConfig.from_dict(env_over)
        at = env_cfg.estimate.runaway_at_s if env_cfg.estimate.runaway_accel_mps2 > 0 else None
        entry: dict[str, Any] = {"name": s["name"], "runaway_at_s": at,
                                 "runaway_accel_mps2": env_cfg.estimate.runaway_accel_mps2,
                                 "controllers": {}}
        for spec in specs:
            rows: list[list[dict[str, Any]]] = [[] for _ in tags]
            for seed in seeds:
                torch.manual_seed(seed)
                env = StructureHoldEnv(env_cfg, int(s.get("num_envs", num_envs)), seed=seed,
                                       device=device)
                with torch.no_grad():
                    flown = fly_set(env, factories[spec["name"]](env), p, seed, at, limits,
                                    slow_limits)
                for kept, more in zip(rows, flown, strict=True):
                    kept += more
            for tag, r in zip(tags, rows, strict=True):
                d = describe(r)
                name = spec["name"] + tag
                entry["controllers"][name] = d
                writer.metric(step, set=s["name"], controller=name, **{
                    k: v for k, v in d.items() if isinstance(v, (int, float))})
                step += 1
                print(f"[{time.perf_counter() - t0:7.0f} s] {s['name']:>20} {name:>8}: "
                      f"{json.dumps(d)}", flush=True)
        report["sets"].append(entry)
    (writer.run_dir / "vio_runaway.json").write_text(json.dumps(report, indent=2))
    return report


def sweep(imu_t: np.ndarray, accel: np.ndarray, fix_t: np.ndarray, vel: np.ndarray,
          counter: np.ndarray, limits: list[float],
          v_true: np.ndarray | None = None) -> dict[str, Any]:
    """The check at every limit over one flight's IMU and fixes (sample times in microseconds):
    when each would have tripped (its sample time in seconds, None: never), the largest
    disagreement and the highest limit that would have tripped (``trip_level_mps``). With the
    vehicle's true velocity at each fix, also the largest change of the VIO's true velocity error
    over the same 3 s, which is what the check tries to see: a trip with a large one is no false
    alarm."""
    n = len(limits)
    f, real = RunawayFix(n, limits), RunawayFix(1, 0.0)
    trip: list[float | None] = [None] * n
    out = {"max_dv_mps": 0.0, "max_dv_at_s": None, "max_true_dv_mps": None}
    if v_true is not None:
        out["max_true_dv_mps"] = 0.0
    series = []
    order = np.argsort(np.concatenate([imu_t, fix_t]), kind="stable")  # the IMU first on a tie
    for j in order:
        if j < len(imu_t):
            f.inertial(int(imu_t[j]), np.tile(accel[j], (n, 1)))
            real.inertial(int(imu_t[j]), np.zeros((1, 3)))
            continue
        k = j - len(imu_t)
        t, s = int(fix_t[k]), float(fix_t[k]) * 1e-6
        f.fix(t, np.tile(vel[k], (n, 1)), int(counter[k]))
        d, e = float(f.disagreement[0]), math.nan
        if v_true is not None:
            real.fix(t, (vel[k] - v_true[k])[None], int(counter[k]))
            e = float(real.disagreement[0])
            out["max_true_dv_mps"] = max(out["max_true_dv_mps"], e)
        if d > out["max_dv_mps"]:
            out["max_dv_mps"], out["max_dv_at_s"] = d, s
        trip = [s if b is None and r else b for b, r in zip(trip, f.runaway, strict=True)]
        series.append((s, d, e))
    return {**out, "trip_level_mps": float(f.level[0]), "limits_mps": list(limits),
            "trip_at_s": trip, "series": series}


def replay_ulog(path: str, limits: list[float]) -> dict[str, Any]:
    """Run the check over a PX4 log at each limit, as the module would have: the IMU from
    ``vehicle_local_position`` (ax, ay, az), the fix from ``vehicle_visual_odometry`` (NED
    velocity, or body-frame turned by ``vehicle_attitude``), the truth from
    ``vehicle_local_position_groundtruth`` where a simulator logged it. Times are seconds from
    the log's first local position. What a partner's logs need to set SH_WD_VIO_DV, and how the
    Gazebo flights were judged (``sweep``)."""
    from pyulog import ULog

    log = ULog(str(path), message_name_filter_list=[
        "vehicle_local_position", "vehicle_visual_odometry", "vehicle_attitude",
        "vehicle_local_position_groundtruth"])
    data = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    lp, od = data["vehicle_local_position"], data["vehicle_visual_odometry"]
    att, truth = data.get("vehicle_attitude"), data.get("vehicle_local_position_groundtruth")
    fix_t = od["timestamp_sample"].astype(np.int64)
    vel = np.stack([od[f"velocity[{i}]"] for i in range(3)], axis=1).astype(np.float64)
    frame = od["velocity_frame"]
    for k in np.flatnonzero(frame == 3) if att is not None else []:  # BODY_FRD, by the attitude
        j = min(np.searchsorted(att["timestamp"], fix_t[k]), len(att["timestamp"]) - 1)
        w, x, y, z = (float(att[f"q[{i}]"][j]) for i in range(4))
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        vel[k] = r @ vel[k]
    vel[(frame != 1) & ((frame != 3) | (att is None))] = np.nan
    v_true = None
    if truth is not None:
        t = truth["timestamp"].astype(np.int64)
        v_true = np.stack([np.interp(fix_t, t, truth[c]) for c in ("vx", "vy", "vz")], axis=1)
    t0 = int(lp["timestamp"][0])
    r = sweep(lp["timestamp_sample"].astype(np.int64) - t0,
              np.stack([lp["ax"], lp["ay"], lp["az"]], axis=1).astype(np.float64),
              fix_t - t0, vel, od["reset_counter"].astype(np.int64), limits, v_true)
    return {"log": str(path), **r}


def headline(report: dict[str, Any]) -> dict[str, Any]:
    h: dict[str, Any] = {"limit_mps": report["limit_mps"]}
    if len(report["limits_mps"]) > 1:
        h = {"limits_mps": report["limits_mps"]}
    for s in report["sets"]:
        for name, d in s["controllers"].items():
            key = f"{s['name']}/{name}"
            if s["runaway_at_s"] is None:
                h[key] = {"false_trips": d["trips"], "flight_h": d["flight_h"],
                          "per_h_95": d["false_trips_per_h_95"]}
            else:
                h[key] = {"caught": d.get("caught", 0), "of": d["episodes"],
                          "time_to_trip_s": d.get("time_to_trip_s"),
                          "ended_early": d["ended_early"]}
    return h


def main(argv: list[str] | None = None) -> int:
    from training.runlib import RunWriter, entry_args, load_yaml

    if argv is None:
        argv = sys.argv[1:]
    if argv and argv[0] == "replay":
        # python -m eval.vio_runaway replay <flight.ulg> [limit m/s ...]
        r = replay_ulog(argv[1], [float(v) for v in argv[2:]] or [0.8])
        r.pop("series")
        print(json.dumps(r, indent=2))
        return 0
    args = entry_args(argv)
    cfg = load_yaml(args.config)
    writer = RunWriter(args.run_dir)
    try:
        report = run(cfg, args.device, writer)
        writer.summary("ok", headline=headline(report),
                       vs_baseline="the same check over the cascaded PD yardstick's flights")
        return 0
    except Exception as e:  # every failure lands in summary.json, then exit non-zero
        traceback.print_exc()
        writer.summary("failed", error=f"{type(e).__name__}: {e}")
        return 1
    finally:
        writer.close()


if __name__ == "__main__":
    sys.exit(main())
