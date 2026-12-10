"""An EKF2-like fusion of the corrupted position fix with the IMU, as PX4 runs it onboard.

On the vehicle the module never sees the vision fix itself: PX4's EKF2 fuses it with the
accelerometer and the module reads ``vehicle_local_position``. This is that path, cut down
to what shapes the module's input, per axis and batched on tensors:

- a ``[position, velocity]`` Kalman filter running at the *delayed horizon*: it is
  propagated with the acceleration of ``ev_delay_s`` ago (EKF2 buffers the IMU) and fuses a
  fix the moment it arrives as if it were that old (``EKF2_EV_DELAY``: a constant, so a fix
  whose real latency differs is fused at the wrong time, as in Gazebo);
- fixes at ``vision_rate_hz``, position and velocity fused in turn with noise
  ``pos_noise_m`` / ``vel_noise_mps`` (``EKF2_EVP_NOISE`` / ``EKF2_EVV_NOISE``) behind an
  innovation gate of ``gate_sd`` standard deviations (``EKF2_EV_GATE``); none while the fix
  is stale (dropouts), so the filter dead-reckons on the IMU;
- process noise ``accel_noise_mps2`` (``EKF2_ACC_NOISE``) and accelerometer noise
  ``imu_noise_mps2`` on the true acceleration;
- optionally a constant accelerometer error per vehicle, ``imu_bias_mps2`` (the standard
  deviation per axis, drawn at each reset), added while the fix is stale. It stands in for
  what EKF2's bias and attitude states leave unestimated (a 0.5 deg tilt error is 0.09 m/s^2
  sideways): while the fix is fused EKF2 absorbs it, so it only shows in a dropout, as a
  drift of half the error times the dropout's length squared. Off by default: without it the
  filter dead-reckons on the true acceleration and a dropout costs almost nothing;
- EKF2's output predictor: the current state is the IMU propagated forward from the delayed
  horizon, pulled toward it with time constant ``output_tau_s`` (``EKF2_TAU_POS`` /
  ``EKF2_TAU_VEL``).

With ``resets`` on, EKF2 v1.17's vision resets (``ev_pos_control.cpp``, ``ev_vel_control.cpp``,
``ev_height_control.cpp``, ``ev_control.cpp``; vision is the only horizontal aiding and the
height reference), which put an estimate jump in front of the module as a step:

- fixes stop for more than ``stop_after_s`` (2 x ``EV_MAX_INTERVAL``): fusion stops, and the
  first fix after it resets velocity, position and height to the fix;
- horizontal position fixes rejected for ``hpos_reset_after_s`` (``no_aid_timeout_max``,
  1 s): horizontal position reset to the fix; the same for velocity;
- height fixes rejected for ``hgt_reset_after_s`` (``hgt_fusion_timeout_max``, 5 s): height
  fusion stops and restarts on the next fix with a height reset.

A reset moves the delayed state to the fix and shifts the output predictor by the same
amount, so the module sees the whole step at once. Horizontal fixes are fused or rejected as
a pair, as in EKF2.

Height reference (``height_source``): ``"vision"`` is the above, the set-up every policy up
to v22 trained on (``EKF2_HGT_REF`` 3). ``"baro"`` is the benchmark since 2026-11-01
(``EKF2_HGT_REF`` 0, ``docs/decisions.md``): the barometer is the height reference and the
vision height only aids it through EKF2's bias estimator, so the fused height follows the
barometer's own error (a random walk of ``baro_walk_m_per_sqrt_s``, capped at
``baro_walk_max_m``, plus white noise ``baro_noise_m`` per sample at ``baro_rate_hz``, fused
behind EKF2's own loose barometer gate), keeps being aided while the vision fix is stale
(no frozen height, no height resets, no IMU-bias drift in z), and restarts after a dropout
with the horizontal position and the velocity reset to the fix but the height left alone.
The vision height is then not fused at all: the bias estimator absorbs it. ``step`` needs
the true position for the barometer in this mode.

Pressure that is not height (barometer reference only; ``docs/environment-factors.md``): a
barometer reads 12 Pa as one metre, and indoors the air pressure moves by more than that
when a door or a shutter opens, the ventilation starts, or a train pushes air down a tunnel.
``baro_step_rate_hz`` draws such events: each moves the reading by ``baro_step_m`` (either
way), reached with the time constant ``baro_step_tau_s``, and with ``baro_step_decay_s`` set
it leaks back to nothing (a door that shuts again, a train that has passed). ``step`` also
takes ``baro_offset``, metres added to the reading from outside: the env passes the wind on
the static port (``envs/ambient``). The fused height follows all of it, as it follows the
barometer's own walk, because the barometer is the reference. Off by default.

A downward rangefinder as the height reference (``height_source: range``, EKF2_HGT_REF 2;
``docs/environment-factors.md`` "Height from a downward rangefinder"): the answer to those
pressure events over a flat floor, a tunnel's or a hall's. ``step`` takes ``range_height``,
the height the beam gives above the floor beneath (slant distance times the cosine of the
tilt, as EKF2 uses it; NaN without a return), sampled at ``range_rate_hz`` with white noise
``range_noise_m`` and lost beyond ``range_max_m``. The first return after a reset or a gap
sets the floor's level from the current height (EKF2's terrain estimate starting), so the
height does not jump; after that the height follows the range. While there is no return
the barometer carries the height, with all its errors, as EKF2 falls back to it; the
barometer is otherwise not fused (its bias estimator absorbs it). Not modelled: a floor that
changes height under the drone (a step, a box, a passing vehicle) and water or glass under
the beam (``docs/environment-factors.md``).

The range with a terrain state (``range_ctrl`` 0, 1 or 2, EKF2_RNG_CTRL off, conditional,
always; ``docs/height-from-range.md``): PX4 v1.17's own height path instead of the two
models above, checked scenario by scenario against PX4's EKF2 code
(``sim2real/px4/ekf2_height``, within 0.1 m on every one). The vertical states are the
height, the vertical velocity and the floor's height under the drone, updated together as
EKF2 does (Joseph form). The barometer (``height_source: baro``, EKF2_HGT_REF 0) or the range
(``range``, EKF2_HGT_REF 2) is the reference; the other sources aid through their own bias
estimators (EKF2's ``BiasEstimator``: a 3 sd gate, and 1000 times the process noise once the
innovation keeps one sign for 10 s), so a pressure step leaks into the height until the
barometer's bias takes it. The range is fused into the height (``rng_hgt``) or into the floor
(``rng_terrain``) by EKF2's rules: conditional mode only at or below ``range_aid_vmax_mps``
and ``range_aid_hmax_m`` with a stable innovation, the kinematic consistency check (the
range's rate against the vertical velocity), the floor reset to the range after a rejected
start or 5 s of rejections; as the reference, the height reset to the range at the start.
The vision's vertical velocity is fused (``ev_vz``, EKF2_EV_CTRL bit 2), which is what holds
the height while a ramp's range is rejected, and with ``ev_height`` (bit 1, the benchmark's
EKF2_EV_CTRL 7) the vision height aids too. ``range_height`` is the range to the floor below,
which the env traces (``envs/estimate/floor.py`` puts slopes and things on the floor).

Not modelled: attitude and bias states, EKF2's limit of five horizontal resets per fusion
start (after it, EKF2 stops and restarts the fusion, which resets anyway). Off by default;
the ``gz_x500_sitl`` airframe turns it on (docs/decisions.md 2026-10-23).
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any

import torch


@dataclass(frozen=True)
class FusionConfig:
    enabled: bool = False
    vision_rate_hz: float = 50.0  # the bridge sends 50 Hz
    ev_delay_s: float = 0.1  # EKF2_EV_DELAY
    pos_noise_m: float = 0.1  # EKF2_EVP_NOISE
    vel_noise_mps: float = 0.1  # EKF2_EVV_NOISE
    gate_sd: float = 5.0  # EKF2_EV_GATE
    accel_noise_mps2: float = 0.35  # EKF2_ACC_NOISE
    imu_noise_mps2: float = 0.05  # white noise on the true acceleration
    imu_bias_mps2: float = 0.0  # constant per-vehicle accelerometer error, std per axis
    output_tau_s: float = 0.25  # EKF2_TAU_POS, EKF2_TAU_VEL
    resets: bool = False  # EKF2's resets to the fix (module docstring)
    stop_after_s: float = 0.4  # 2 x EV_MAX_INTERVAL
    hpos_reset_after_s: float = 1.0  # no_aid_timeout_max
    hgt_reset_after_s: float = 5.0  # hgt_fusion_timeout_max
    # Height reference: "vision" (EKF2_HGT_REF 3, every policy up to v22) or "baro" (0, the
    # benchmark since 2026-11-01; module docstring).
    height_source: str = "vision"
    # The barometer as EKF2's height comes out (its raw noise is smoothed away by the vision
    # height aiding it): measured on Gazebo x500 hovers on px4_tuned_v2.params, 2026-11-03,
    # EKF2 height minus truth over a 60 s hold: std 0.006 m calm, 0.019 m in 4 m/s wind,
    # a walk of 0.002 to 0.007 m/sqrt(s), 0.001 m left after a 1 s mean, no reaction to a
    # 0.1 m vision height jump or to a 17 s vision dropout.
    baro_rate_hz: float = 50.0
    baro_noise_m: float = 0.02  # white noise per fused sample
    baro_walk_m_per_sqrt_s: float = 0.005  # the barometer's slow error (pressure, wind)
    baro_walk_max_m: float = 0.3
    # Pressure events the barometer reads as height (module docstring). A 10 Pa step, a door
    # onto a windy street, is 0.8 m.
    baro_step_rate_hz: float = 0.0
    baro_step_m: tuple[float, float] = (0.0, 0.0)  # magnitude, random sign
    baro_step_tau_s: float = 1.0
    baro_step_decay_s: float | None = None  # None: the step stays
    # A downward rangefinder (height_source "range"; module docstring): a small lidar such
    # as a TFmini or LightWare, a few cm of noise, good to some metres over a dull floor.
    range_rate_hz: float = 20.0
    range_noise_m: float = 0.03
    range_max_m: float = 8.0
    # PX4 v1.17's own range fusion with a terrain state (module docstring, "The range with a
    # terrain state"). None keeps the older model above; 0, 1, 2 are EKF2_RNG_CTRL (off,
    # conditional, always), with ``height_source`` as EKF2_HGT_REF (baro 0, range 2).
    range_ctrl: int | None = None
    terrain_noise_mps: float = 5.0  # EKF2_TERR_NOISE
    terrain_grad: float = 0.5  # EKF2_TERR_GRAD, m/m
    range_aid_vmax_mps: float = 1.0  # EKF2_RNG_A_VMAX
    range_aid_hmax_m: float = 5.0  # EKF2_RNG_A_HMAX
    range_k_gate: float = 1.0  # EKF2_RNG_K_GATE, the kinematic consistency check
    range_fuse_noise_m: float = 0.1  # EKF2_RNG_NOISE
    range_sfe: float = 0.05  # EKF2_RNG_SFE, m/m
    range_gate_sd: float = 5.0  # EKF2_RNG_GATE
    baro_fuse_noise_m: float = 3.5  # EKF2_BARO_NOISE
    baro_gate_sd: float = 5.0  # EKF2_BARO_GATE
    baro_bias_nsd: float = 0.13  # EKF2's barometer bias estimator, m/s/sqrt(Hz) (common.h)
    ev_vz: bool = True  # EKF2_EV_CTRL bit 2: the vision's vertical velocity (terrain path only)
    # EKF2_EV_CTRL bit 1 (terrain path only): the vision height aids the height through its own
    # bias estimator, as the barometer does when it is not the reference. The benchmark's
    # EKF2_EV_CTRL 7 has it on; off (EV_CTRL 5) unless a config asks for it.
    ev_height: bool = False

    def __post_init__(self) -> None:
        lo, hi = ((float(self.baro_step_m),) * 2 if isinstance(self.baro_step_m, (int, float))
                  else (float(self.baro_step_m[0]), float(self.baro_step_m[1])))
        object.__setattr__(self, "baro_step_m", (lo, hi))
        if not 0 <= lo <= hi or self.baro_step_rate_hz < 0 or self.baro_step_tau_s <= 0:
            raise ValueError("fusion baro_step needs 0 <= min <= max metres, rate >= 0, tau > 0")
        if self.baro_step_decay_s is not None and self.baro_step_decay_s <= 0:
            raise ValueError("fusion baro_step_decay_s must be positive or None")
        for name in ("vision_rate_hz", "pos_noise_m", "vel_noise_mps", "gate_sd",
                     "output_tau_s", "stop_after_s", "hpos_reset_after_s", "hgt_reset_after_s",
                     "baro_rate_hz", "baro_noise_m", "range_rate_hz", "range_noise_m",
                     "range_max_m"):
            if getattr(self, name) <= 0:
                raise ValueError(f"fusion {name} must be positive")
        for name in ("ev_delay_s", "accel_noise_mps2", "imu_noise_mps2", "imu_bias_mps2",
                     "baro_walk_m_per_sqrt_s", "baro_walk_max_m"):
            if getattr(self, name) < 0:
                raise ValueError(f"fusion {name} must be >= 0")
        if self.height_source not in ("vision", "baro", "range"):
            raise ValueError('fusion height_source must be "vision", "baro" or "range"')
        if self.range_ctrl is not None:
            if self.range_ctrl not in (0, 1, 2):
                raise ValueError("fusion range_ctrl must be None, 0, 1 or 2 (EKF2_RNG_CTRL)")
            if self.height_source == "vision":
                raise ValueError("fusion range_ctrl needs height_source baro or range")
            if self.height_source == "range" and self.range_ctrl == 0:
                raise ValueError("fusion height_source range needs range_ctrl 1 or 2")
        if self.ev_height and self.range_ctrl is None:
            raise ValueError("fusion ev_height needs range_ctrl (the EKF2 v1.17 height path)")
        for name in ("range_aid_vmax_mps", "range_aid_hmax_m", "range_k_gate",
                     "range_fuse_noise_m", "range_gate_sd", "baro_fuse_noise_m",
                     "baro_gate_sd"):
            if getattr(self, name) <= 0:
                raise ValueError(f"fusion {name} must be positive")
        for name in ("terrain_noise_mps", "terrain_grad", "range_sfe", "baro_bias_nsd"):
            if getattr(self, name) < 0:
                raise ValueError(f"fusion {name} must be >= 0")

    @property
    def baro(self) -> bool:
        """The barometer is in the height loop: the reference, or the range's fallback."""
        return self.height_source in ("baro", "range")

    @property
    def range(self) -> bool:
        """A downward rangefinder is wired in: the env has to pass ``range_height``."""
        return self.height_source == "range" or bool(self.range_ctrl)

    @property
    def terrain(self) -> bool:
        """PX4 v1.17's range fusion with a terrain state (``range_ctrl`` set)."""
        return self.range_ctrl is not None

    @property
    def baro_steps(self) -> bool:
        return self.baro and self.baro_step_rate_hz > 0 and self.baro_step_m[1] > 0

    @classmethod
    def from_dict(cls, d: dict[str, Any] | None) -> FusionConfig:
        d = dict(d or {})
        unknown = set(d) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown fusion keys: {sorted(unknown)}")
        return cls(**d)


class TorchFusion:
    """Batched fusion for ``num_envs`` vehicles stepped every ``dt`` seconds."""

    def __init__(self, cfg: FusionConfig, num_envs: int, dt: float, seed: int,
                 device: str | torch.device = "cpu", dtype: torch.dtype = torch.float32):
        self.cfg, self.n, self.dt = cfg, int(num_envs), float(dt)
        self.device, self.dtype = torch.device(device), dtype
        self.delay_steps = max(1, round(cfg.ev_delay_s / self.dt))
        self.period = 1.0 / cfg.vision_rate_hz
        self.clock = 0.0  # time since the last fix was due (one schedule for all envs)
        self.gen = torch.Generator(device=self.device).manual_seed(int(seed) * 104729 + 0xEF2)
        z = lambda *s: torch.zeros(*s, dtype=dtype, device=self.device)  # noqa: E731
        n, k = self.n, self.delay_steps + 1
        self.p_d, self.v_d = z(n, 3), z(n, 3)  # delayed-horizon state
        self.P11, self.P12, self.P22 = z(n, 3), z(n, 3), z(n, 3)
        self.p_o, self.v_o = z(n, 3), z(n, 3)  # output predictor (now)
        self.hist_p, self.hist_v = z(k, n, 3), z(k, n, 3)  # output states, oldest first
        self.acc = z(k, n, 3)  # IMU samples, oldest first
        # Resets: time without a fix, since the last fused horizontal position, height and
        # horizontal velocity, and whether fusion has stopped for want of fixes.
        self.no_fix_s = z(n)
        self.since_fuse = z(n, 3)  # [horizontal position, height, horizontal velocity]
        self.stopped = torch.zeros(n, dtype=torch.bool, device=self.device)
        self.resets = 0  # count, for tests and diagnostics
        # Per env, as PX4's vehicle_local_position carries them: how many horizontal position
        # resets so far (xy_reset_counter) and the step of the last one (delta_xy).
        self.xy_reset_count = torch.zeros(n, dtype=torch.long, device=self.device)
        self.xy_reset_step = z(n, 3)
        self.imu_bias = z(n, 3)
        # Barometer height reference: the barometer's slow error, its own tick, and the true
        # height at the delayed horizon it is fused at (buffered like the IMU).
        self.baro_err = z(n)
        self.baro_clock = 0.0
        # Pressure events (cfg.baro_step_*): where the reading is heading, and where it is.
        # Their own generator, so turning them on leaves every other draw as it was.
        self.step_gen = torch.Generator(device=self.device).manual_seed(
            int(seed) * 104729 + 0xBA5)
        self.baro_step_target, self.baro_step = z(n), z(n)
        self.true_z = z(k, n)
        # Downward rangefinder (height_source "range"): its tick, the height it gives at the
        # delayed horizon (buffered like the barometer's truth), the floor's level latched
        # from its first return, and whether the last sample had a return. Its own generator.
        self.range_gen = torch.Generator(device=self.device).manual_seed(
            int(seed) * 104729 + 0xD0E)
        self.range_clock = 0.0
        self.range_z = torch.full((k, n), float("nan"), dtype=dtype, device=self.device)
        self.floor_z = torch.full((n,), float("nan"), dtype=dtype, device=self.device)
        self.range_ok = torch.zeros(n, dtype=torch.bool, device=self.device)
        self.baro_bias = z(n)  # the barometer's offset from the range height, at fallback
        self.baro_on = torch.zeros(n, dtype=torch.bool, device=self.device)
        # PX4 v1.17's range fusion with a terrain state (cfg.range_ctrl; module docstring):
        # the floor's height under the drone and its covariance with the height and the
        # vertical velocity (the rest of the vertical covariance is P11, P12, P22's column 2);
        # EKF2's flags (range fused into the height, into the terrain, range the height
        # reference); the barometer's bias estimator; the kinematic consistency check.
        b = lambda: torch.zeros(n, dtype=torch.bool, device=self.device)  # noqa: E731
        self.terr, self.P13, self.P23, self.P33 = z(n), z(n), z(n), z(n)
        self.terr_init, self.rng_hgt, self.rng_terr, self.ref_range = b(), b(), b(), b()
        self.rng_since_fuse = z(n)
        self.bb, self.bb_var = z(n), z(n)
        # Its offset detector: the signed test ratio low-passed, and how long the innovation
        # has kept one sign (``BiasEstimator::updateOffsetDetection``).
        self.bb_lpf, self.bb_since_pos, self.bb_since_neg = z(n), z(n), z(n)
        # The vision height's bias estimator (cfg.ev_height), the same five numbers.
        self.eb, self.eb_var, self.eb_lpf, self.eb_since_pos, self.eb_since_neg = (
            z(n), z(n), z(n), z(n), z(n))
        self.kc_prev, self.kc_gap, self.kc_lpf = z(n), z(n), z(n)
        self.kc_have, self.kc_ok, self.kc_since = b(), b(), z(n)
        self.reset(torch.arange(n, device=self.device), z(n, 3), z(n, 3))

    def reset(self, env_ids: Any, pos: torch.Tensor, vel: torch.Tensor) -> None:
        """Start ``env_ids`` at ``pos``, ``vel`` (rows for those envs) with a settled filter."""
        ids = env_ids
        self.p_d[ids], self.v_d[ids] = pos, vel
        self.p_o[ids], self.v_o[ids] = pos, vel
        self.P11[ids], self.P12[ids], self.P22[ids] = 0.01, 0.0, 0.01
        self.hist_p[:, ids] = pos
        self.hist_v[:, ids] = vel
        self.acc[:, ids] = 0.0
        self.no_fix_s[ids] = 0.0
        self.since_fuse[ids] = 0.0
        self.stopped[ids] = False
        self.baro_err[ids] = 0.0  # EKF2's height origin is the barometer's level at the start
        self.baro_step_target[ids] = 0.0
        self.baro_step[ids] = 0.0
        self.true_z[:, ids] = pos[:, 2]
        self.range_z[:, ids] = float("nan")
        self.floor_z[ids] = float("nan")
        self.range_ok[ids] = False
        self.baro_bias[ids] = 0.0
        self.baro_on[ids] = False
        for t in (self.terr, self.P13, self.P23, self.P33, self.rng_since_fuse, self.bb,
                  self.bb_var, self.kc_prev, self.kc_gap, self.kc_lpf, self.bb_lpf,
                  self.bb_since_pos, self.bb_since_neg, self.eb, self.eb_var, self.eb_lpf,
                  self.eb_since_pos, self.eb_since_neg):
            t[ids] = 0.0
        for t in (self.terr_init, self.rng_hgt, self.rng_terr, self.ref_range, self.kc_have):
            t[ids] = False
        self.kc_ok[ids] = True
        self.kc_since[ids] = 1e9
        if self.cfg.imu_bias_mps2 > 0:  # no draw when off, so other draws stay as they were
            self.imu_bias[ids] = self.cfg.imu_bias_mps2 * torch.randn(
                pos.shape[0], 3, generator=self.gen, device=self.device, dtype=self.dtype)

    def _pressure_events(self) -> None:
        """One step of the pressure events: new ones arrive, old ones leak away, and the
        reading follows with its lag."""
        cfg, dt = self.cfg, self.dt
        u = torch.rand(self.n, 3, generator=self.step_gen, device=self.device, dtype=self.dtype)
        lo, hi = cfg.baro_step_m
        size = (lo + (hi - lo) * u[:, 1]) * torch.where(u[:, 2] < 0.5, -1.0, 1.0)
        if cfg.baro_step_decay_s is not None:
            self.baro_step_target = self.baro_step_target * (1.0 - dt / max(
                cfg.baro_step_decay_s, dt))
        self.baro_step_target = self.baro_step_target + torch.where(
            u[:, 0] < cfg.baro_step_rate_hz * dt, size, torch.zeros_like(size))
        self.baro_step = self.baro_step + min(1.0, dt / cfg.baro_step_tau_s) * (
            self.baro_step_target - self.baro_step)

    def _range(self, range_height: torch.Tensor) -> None:
        """The downward rangefinder as the height reference (module docstring)."""
        cfg, dt = self.cfg, self.dt
        h = range_height.to(self.dtype)
        h = torch.where(torch.isfinite(h) & (h <= cfg.range_max_m) & (h >= 0), h,
                        torch.full_like(h, float("nan")))
        self.range_z = torch.cat([self.range_z[1:], h[None]], 0)
        self.range_clock += dt
        if self.range_clock < 1.0 / cfg.range_rate_hz - 1e-9:
            return
        self.range_clock -= 1.0 / cfg.range_rate_hz
        noise = cfg.range_noise_m * torch.randn(self.n, generator=self.range_gen,
                                                device=self.device, dtype=self.dtype)
        meas = self.range_z[0] + noise  # at the delayed horizon, as the barometer
        ok = torch.isfinite(meas)
        # A first return, or the first after a gap: the floor's level from the height now.
        start = ok & ~self.range_ok
        self.floor_z = torch.where(start, self.p_d[:, 2] - meas, self.floor_z)
        self.range_ok = ok
        y = torch.zeros_like(self.p_d)
        y[:, 2] = torch.nan_to_num(meas + self.floor_z - self.p_d[:, 2])
        only_z = torch.tensor([False, False, True], device=self.device)
        # Weighted and gated as EKF2 does the range (EKF2_RNG_NOISE 0.1 m, EKF2_RNG_GATE 5):
        # the filter trusts it less than its few cm of noise, which smooths that noise out.
        self._fuse(y, max(cfg.range_noise_m, 0.1) ** 2, True, (ok & ~start)[:, None] & only_z)

    def _fuse_z(self, y: torch.Tensor, h: tuple[float, float, float], var: Any,
                ok: torch.Tensor, gate_sd: float | None = None,
                upd_h: torch.Tensor | None = None,
                upd_t: torch.Tensor | None = None) -> torch.Tensor:
        """One scalar measurement on the vertical states [height, vertical velocity, terrain]
        with row ``h`` and innovation ``y`` (measured minus predicted), as EKF2's
        ``measurementUpdate``; ``upd_h`` False leaves the height and the velocity alone and
        ``upd_t`` False the terrain (``fuseHaglRng``). Returns which envs were fused."""
        a, b, c = h
        Phh, Phv, Pvv = self.P11[:, 2], self.P12[:, 2], self.P22[:, 2]
        Pht, Pvt, Ptt = self.P13, self.P23, self.P33
        ph = (a * Phh + b * Phv + c * Pht, a * Phv + b * Pvv + c * Pvt,
              a * Pht + b * Pvt + c * Ptt)
        S = a * ph[0] + b * ph[1] + c * ph[2] + var
        if gate_sd is not None:
            ok = ok & (y * y < gate_sd ** 2 * S)
        k0, k1, k2 = ph[0] / S, ph[1] / S, ph[2] / S
        if upd_t is not None:
            k2 = torch.where(upd_t, k2, torch.zeros_like(k2))
        if upd_h is not None:
            k0 = torch.where(upd_h, k0, torch.zeros_like(k0))
            k1 = torch.where(upd_h, k1, torch.zeros_like(k1))
        k0, k1, k2 = k0 * ok, k1 * ok, k2 * ok
        dz = torch.zeros_like(self.p_d)
        dz[:, 2] = k0 * y
        self.p_d = self.p_d + dz
        dz = torch.zeros_like(self.v_d)
        dz[:, 2] = k1 * y
        self.v_d = self.v_d + dz
        self.terr = self.terr + k2 * y
        # Joseph form, as EKF2's measurementUpdate: right also when a gain was zeroed.
        k = (k0, k1, k2)
        r = torch.as_tensor(var, dtype=self.dtype, device=self.device)
        P = {(0, 0): Phh, (0, 1): Phv, (1, 1): Pvv, (0, 2): Pht, (1, 2): Pvt, (2, 2): Ptt}
        P.update({(j, i): v for (i, j), v in list(P.items())})
        # A = I - K H; P' = A P A^T + K R K^T on the three vertical states.
        hrow = (a, b, c)
        A = {(i, j): (1.0 if i == j else 0.0) - k[i] * hrow[j] for i in range(3) for j in range(3)}
        AP = {(i, j): sum(A[i, m] * P[m, j] for m in range(3)) for i in range(3) for j in range(3)}
        new = {}
        for i, j in ((0, 0), (0, 1), (1, 1), (0, 2), (1, 2), (2, 2)):
            new[i, j] = sum(AP[i, m] * A[j, m] for m in range(3)) + k[i] * r * k[j]
        for col, (i, j) in ((self.P11, (0, 0)), (self.P12, (0, 1)), (self.P22, (1, 1))):
            col[:, 2] = new[i, j].clamp(min=1e-9) if i == j else new[i, j]
        self.P13, self.P23 = new[0, 2], new[1, 2]
        self.P33 = new[2, 2].clamp(min=1e-9)
        return ok

    def _reset_terrain(self, mask: torch.Tensor, meas: torch.Tensor, var: torch.Tensor) -> None:
        """EKF2's ``resetTerrainToRng``: the floor put where the range says it is under the
        height, the height left alone, and the floor correlated with the height it hangs
        from."""
        Phh, Phv = self.P11[:, 2], self.P12[:, 2]
        self.terr = torch.where(mask, self.p_d[:, 2] - meas, self.terr)
        self.P33 = torch.where(mask, Phh + var, self.P33)
        self.P13 = torch.where(mask, Phh, self.P13)
        self.P23 = torch.where(mask, Phv, self.P23)
        self.rng_since_fuse = torch.where(mask, torch.zeros_like(self.rng_since_fuse),
                                          self.rng_since_fuse)

    def _range_datum(self, mask: torch.Tensor, meas: torch.Tensor, var: torch.Tensor) -> None:
        """EKF2 starting the range as its height reference (``resetAltitudeTo`` the range,
        terrain 0): here the height stays in the world frame, so the floor is put under it
        at the range instead, and the height loses its correlations and takes the range's
        variance, as ``uncorrelateCovarianceSetVariance`` does. The floor's own variance is
        left as it was."""
        self.terr = torch.where(mask, self.p_d[:, 2] - meas, self.terr)
        self.P11[:, 2] = torch.where(mask, var.clamp(min=1e-4), self.P11[:, 2])
        zero = torch.zeros_like(self.P13)
        self.P12[:, 2] = torch.where(mask, zero, self.P12[:, 2])
        self.P13 = torch.where(mask, zero, self.P13)
        self.rng_since_fuse = torch.where(mask, zero, self.rng_since_fuse)

    def _bias_fuse(self, pre: str, offset: torch.Tensor, R: float, active: torch.Tensor) -> None:
        """One sample into EKF2's ``BiasEstimator`` (``bias_estimator.cpp``) for the source
        whose states start with ``pre`` (``bb`` barometer, ``eb`` vision height): ``offset``
        is the sensor's height less the filter's. It gates at 3 sd, keeps its variance under
        the sensor's, and feeds the offset detector that ``_bias_predict`` reads."""
        bias, var = getattr(self, pre), getattr(self, pre + "_var")
        innov = offset - bias
        S = var + (R + self.P11[:, 2]).clamp(min=1e-4)
        ratio = innov * innov / (3.0 ** 2 * S)
        upd = active & (ratio < 1.0)
        k = var / S
        setattr(self, pre, torch.where(upd, bias + k * innov, bias))
        setattr(self, pre + "_var",
                torch.where(upd, ((1 - k) * var).clamp(1e-8, max(R, 1e-4)), var))
        # EKF2 steps these by its own filter period (10 ms) per sample, not by the time.
        alpha = 0.01 / (0.01 + 10.0)
        lpf = getattr(self, pre + "_lpf")
        signed = (torch.sign(innov) * ratio).clamp(-1.0, 1.0)
        setattr(self, pre + "_lpf", torch.where(active, lpf + alpha * (signed - lpf), lpf))
        pos = innov > 0
        sp, sn = getattr(self, pre + "_since_pos"), getattr(self, pre + "_since_neg")
        zero = torch.zeros_like(sp)
        sp = torch.where(active, torch.where(pos, zero, sp + 0.01), sp)
        sn = torch.where(active, torch.where(pos, sn + 0.01, zero), sn)
        setattr(self, pre + "_since_pos", sp)
        setattr(self, pre + "_since_neg", sn)

    def _bias_predict(self, pre: str, R: float, active: torch.Tensor) -> None:
        """``BiasEstimator::predict``: the variance grows by its noise density squared, a
        thousand times faster while the detector sees an offset (the innovation has kept one
        sign for 10 s, or its low-passed signed test ratio is past 0.2)."""
        var_name = pre + "_var"
        offset = ((getattr(self, pre + "_lpf").abs() > 0.2)
                  | (getattr(self, pre + "_since_pos") > 10.0)
                  | (getattr(self, pre + "_since_neg") > 10.0))
        q = self.cfg.baro_bias_nsd ** 2 * self.dt * torch.where(offset, 1000.0, 1.0)
        var = getattr(self, var_name)
        setattr(self, var_name,
                torch.where(active, (var + q).clamp(1e-8, max(R, 1e-4)), var))

    def _baro_terrain(self, z_meas: torch.Tensor) -> None:
        """The barometer in EKF2 v1.17 (``baro_height_control.cpp``): fused as measured, at
        ``EKF2_BARO_NOISE``, while it is the height reference; while the range is, a bias
        estimator follows the barometer's offset from the height and the barometer is fused
        less that offset, so a pressure step goes into the bias, not the height, though
        only slowly until the estimator's offset detector boosts it (``_bias_predict``)."""
        cfg = self.cfg
        R = cfg.baro_fuse_noise_m ** 2
        y = (z_meas - self.bb) - self.p_d[:, 2]  # with the bias as it stood, as EKF2 does
        # The bias estimator runs only while the barometer is not the reference.
        self._bias_fuse("bb", z_meas - self.p_d[:, 2], R, self.ref_range)
        self._fuse_z(y, (1.0, 0.0, 0.0), R + self.bb_var,
                     torch.ones_like(self.ref_range), gate_sd=cfg.baro_gate_sd)

    def _ev_height(self, z_fix: torch.Tensor, ok: torch.Tensor) -> None:
        """The vision height as EKF2 v1.17 aids with it (``ev_height_control.cpp``): never the
        reference here, so always through its bias estimator, at ``EKF2_EVP_NOISE``."""
        cfg = self.cfg
        R = max(cfg.pos_noise_m ** 2, 1e-4)
        y = (z_fix - self.eb) - self.p_d[:, 2]
        self._bias_fuse("eb", z_fix - self.p_d[:, 2], R, ok)
        self._fuse_z(y, (1.0, 0.0, 0.0), R + self.eb_var, ok, gate_sd=cfg.gate_sd)

    def _range_terrain(self, range_height: torch.Tensor) -> None:
        """The downward rangefinder as EKF2 v1.17 fuses it (``range_height_control.cpp``,
        ``range_finder_consistency_check.cpp``; module docstring)."""
        cfg, dt = self.cfg, self.dt
        h_in = range_height.to(self.dtype)
        h_in = torch.where(torch.isfinite(h_in) & (h_in <= cfg.range_max_m) & (h_in >= 0), h_in,
                           torch.full_like(h_in, float("nan")))
        self.range_z = torch.cat([self.range_z[1:], h_in[None]], 0)
        self.rng_since_fuse = self.rng_since_fuse + dt
        self.kc_since = self.kc_since + dt
        self.range_clock += dt
        if self.range_clock < 1.0 / cfg.range_rate_hz - 1e-9:
            return
        period = 1.0 / cfg.range_rate_hz
        self.range_clock -= period
        noise = cfg.range_noise_m * torch.randn(self.n, generator=self.range_gen,
                                                device=self.device, dtype=self.dtype)
        meas = self.range_z[0] + noise  # at the delayed horizon, as the barometer
        valid = torch.isfinite(meas)
        m = torch.nan_to_num(meas)
        h, vz = self.p_d[:, 2], self.v_d[:, 2]
        r_var = cfg.range_fuse_noise_m ** 2 + (cfg.range_sfe * m) ** 2
        var = self.P11[:, 2] + r_var  # getRngVar: EKF2 adds the height's own variance

        # The first return starts the terrain under the drone (EKF2 does it at take-off).
        init = valid & ~self.terr_init
        self._reset_terrain(init, m, var)
        self.terr_init = self.terr_init | init
        v = valid & ~init

        hagl = h - self.terr
        y = m - hagl
        S = self.P11[:, 2] - 2 * self.P13 + self.P33 + var
        ratio = y * y / (cfg.range_gate_sd ** 2 * S)
        rejected = ratio > 1.0

        # Kinematic consistency: the range's rate against the vertical velocity, judged only
        # while the drone is not moving sideways; once failed, the range is not fused until a
        # climb or descent of 0.5 m/s or more agrees with it for a second.
        self.kc_gap = self.kc_gap + period
        kdt = self.kc_gap
        upd = v & self.kc_have & (kdt <= 0.5 + 1e-6)
        innov_k = vz - (m - self.kc_prev) / kdt
        var_k = 2 * r_var.clamp(min=0.001) / (kdt * kdt) + self.P22[:, 2]
        tr = innov_k * innov_k / (var_k * cfg.range_k_gate ** 2)
        alpha = kdt / (2.0 + kdt)
        self.kc_lpf = torch.where(upd, self.kc_lpf + alpha * (torch.sign(innov_k) * tr
                                                              - self.kc_lpf), self.kc_lpf)
        v_h2 = self.v_d[:, 0] ** 2 + self.v_d[:, 1] ** 2
        moving = v_h2 > (self.P22[:, 0] + self.P22[:, 1]).clamp(min=0.1)
        bad = upd & (self.kc_lpf.abs() >= 1.0) & ~moving
        good = upd & (self.kc_lpf.abs() < 1.0) & (vz.abs() > 0.5) & (tr < 1.0) & (
            self.kc_since > 1.0)
        self.kc_ok = (self.kc_ok & ~bad) | good
        self.kc_since = torch.where(bad, torch.zeros_like(self.kc_since), self.kc_since)
        self.kc_prev = torch.where(valid, m, self.kc_prev)
        self.kc_have = self.kc_have | valid
        self.kc_gap = torch.where(valid, torch.zeros_like(self.kc_gap), self.kc_gap)

        # Which way the range is fused (EKF2's rng_hgt / rng_terrain and the height reference).
        ctrl = cfg.range_ctrl
        ref_param = cfg.height_source == "range"
        speed = self.v_d[:, :2].norm(dim=-1)
        on = self.rng_hgt
        scale = torch.where(on, 1.0, 0.7)
        stable = torch.where(on, ratio < 1.0, ratio < 0.01)
        suitable = (hagl < scale * cfg.range_aid_hmax_m) & stable & (
            speed <= scale * cfg.range_aid_vmax_mps)  # !longerThan, as EKF2
        aid = self.rng_terr | self.rng_hgt
        do_cond = aid & suitable & (ctrl == 1)
        do_aid = aid & (ctrl == 2)
        self.rng_hgt = self.rng_hgt & ~(v & on & ~(do_cond | do_aid))
        start = v & ~on & (do_cond | do_aid)
        # HGT_REF range, always on: the height is reset to the range and the floor becomes
        # the datum (terrain 0, the height uncorrelated); otherwise the floor is reset to the
        # range only when the range was rejected.
        ref_reset = start & ref_param & ~do_cond
        reset = start & rejected & ~ref_reset
        self.rng_hgt = self.rng_hgt | start
        if ref_param:
            self.rng_terr = self.rng_terr & ~start
        self._reset_terrain(reset, m, var)
        self._range_datum(ref_reset, m, var)
        reset = reset | ref_reset
        self.ref_range = torch.where(v, self.rng_hgt & (do_cond | ref_param), self.ref_range)
        active = v & (self.rng_hgt | self.rng_terr)
        fused = self._fuse_z(y, (1.0, 0.0, -1.0), var, active & self.kc_ok & ~rejected & ~reset,
                             upd_h=self.rng_hgt, upd_t=self.rng_terr)
        self.rng_since_fuse = torch.where(fused, torch.zeros_like(self.rng_since_fuse),
                                          self.rng_since_fuse)
        # Rejected for hgt_fusion_timeout_max: the terrain is reset to the range.
        failing = active & ~fused & ~reset & (self.rng_since_fuse > 5.0)
        self._reset_terrain(failing, m, var)
        neither = v & ~active
        self._reset_terrain(neither & rejected, m, var)
        self.rng_terr = self.rng_terr | neither

    def _fuse(self, y: torch.Tensor, var: float, h_pos: bool, ok: torch.Tensor,
              gate_var: float | None = None) -> torch.Tensor:
        """One scalar-per-axis measurement of position (``h_pos``) or velocity; returns which
        axes were fused. With ``resets`` the horizontal pair passes or fails the gate together.
        ``gate_var`` is the measurement variance the gate assumes when it is not ``var``."""
        P = self.P11 if h_pos else self.P22
        S = P + var
        ok = ok & (y * y < self.cfg.gate_sd ** 2 * (P + (var if gate_var is None else gate_var)))
        if self.cfg.resets:
            both = ok[:, 0] & ok[:, 1]
            ok = torch.stack([both, both, ok[:, 2]], dim=1)
        if h_pos:
            K1, K2 = self.P11 / S, self.P12 / S
            P11, P12, P22 = (1 - K1) * self.P11, (1 - K1) * self.P12, self.P22 - K2 * self.P12
        else:
            K1, K2 = self.P12 / S, self.P22 / S
            P11, P12, P22 = self.P11 - K1 * self.P12, (1 - K2) * self.P12, (1 - K2) * self.P22
        self.p_d = torch.where(ok, self.p_d + K1 * y, self.p_d)
        self.v_d = torch.where(ok, self.v_d + K2 * y, self.v_d)
        self.P11 = torch.where(ok, P11, self.P11)
        self.P12 = torch.where(ok, P12, self.P12)
        self.P22 = torch.where(ok, P22, self.P22)
        return ok

    def _reset_to(self, mask: torch.Tensor, fix_pos: torch.Tensor | None,
                  fix_vel: torch.Tensor | None) -> None:
        """Reset the masked (N, 3) components of the delayed state to the fix, and shift the
        output predictor by the same step."""
        cfg = self.cfg
        if fix_pos is not None:
            step = torch.where(mask, fix_pos - self.p_d, torch.zeros_like(self.p_d))
            self.p_d = self.p_d + step
            self.p_o, self.hist_p = self.p_o + step, self.hist_p + step
            xy = mask[:, 0] | mask[:, 1]
            self.xy_reset_count += xy.long()
            self.xy_reset_step = torch.where(xy[:, None], step, self.xy_reset_step)
            self.P11 = torch.where(mask, torch.full_like(self.P11, cfg.pos_noise_m ** 2), self.P11)
            self.P12 = torch.where(mask, torch.zeros_like(self.P12), self.P12)
            if cfg.terrain:
                self.P13 = torch.where(mask[:, 2], torch.zeros_like(self.P13), self.P13)
        if fix_vel is not None:
            step = torch.where(mask, fix_vel - self.v_d, torch.zeros_like(self.v_d))
            self.v_d = self.v_d + step
            self.v_o, self.hist_v = self.v_o + step, self.hist_v + step
            var = torch.full_like(self.P22, cfg.vel_noise_mps ** 2)
            self.P22 = torch.where(mask, var, self.P22)
            self.P12 = torch.where(mask, torch.zeros_like(self.P12), self.P12)
            if cfg.terrain:
                self.P23 = torch.where(mask[:, 2], torch.zeros_like(self.P23), self.P23)
        self.resets += int(mask.any(dim=1).sum())

    def step(self, accel: torch.Tensor, fix_pos: torch.Tensor, fix_vel: torch.Tensor,
             fresh: torch.Tensor, true_pos: torch.Tensor | None = None,
             baro_offset: torch.Tensor | None = None,
             range_height: torch.Tensor | None = None) -> tuple[torch.Tensor, torch.Tensor]:
        """Advance one step with the true acceleration ``accel`` (N, 3) and the latest fix;
        ``fresh`` (N,) is False while the fix is stale. ``true_pos`` (N, 3) is what the
        barometer measures the height of, needed with ``height_source`` "baro";
        ``baro_offset`` (N,) is metres added to its reading from outside (the wind on the
        static port). ``range_height`` (N,) is the downward rangefinder's height above the
        floor, NaN without a return, needed with ``height_source`` "range". Returns
        (position, velocity) now."""
        cfg, dt = self.cfg, self.dt
        if cfg.baro and true_pos is None:
            raise ValueError(f'fusion height_source "{cfg.height_source}" needs true_pos')
        if cfg.range and range_height is None:
            raise ValueError('fusion height_source "range" needs range_height')
        accel = torch.nan_to_num(accel) + cfg.imu_noise_mps2 * torch.randn(
            self.n, 3, generator=self.gen, device=self.device, dtype=self.dtype)
        bias = self.imu_bias * (~fresh)[:, None]  # EKF2 absorbs it while aided
        if cfg.baro:
            bias = bias * torch.tensor([1.0, 1.0, 0.0], device=self.device, dtype=self.dtype)
        accel = accel + bias
        self.acc = torch.cat([self.acc[1:], accel[None]], 0)
        a_d = self.acc[0]  # the IMU sample at the delayed horizon
        self.p_d = self.p_d + self.v_d * dt + 0.5 * a_d * dt * dt
        self.v_d = self.v_d + a_d * dt
        q = cfg.accel_noise_mps2 ** 2
        P11 = self.P11 + 2 * dt * self.P12 + dt * dt * self.P22 + q * dt ** 4 / 4
        P12 = self.P12 + dt * self.P22 + q * dt ** 3 / 2
        self.P11, self.P12, self.P22 = P11, P12, self.P22 + q * dt * dt
        if cfg.terrain:
            # The terrain's cross terms ride along with the height; its own variance grows by
            # EKF2_TERR_NOISE and EKF2_TERR_GRAD times the ground speed, per 10 ms filter step
            # as EKF2 adds it (so per second 0.01 x the square), except while the range is
            # the height reference (covariance.cpp).
            self.P13 = self.P13 + dt * self.P23
            q_t = 0.01 * dt * (cfg.terrain_noise_mps ** 2 + cfg.terrain_grad ** 2 * (
                self.v_d[:, 0] ** 2 + self.v_d[:, 1] ** 2))
            self.P33 = torch.where(self.ref_range, self.P33, self.P33 + q_t)
            self._bias_predict("bb", cfg.baro_fuse_noise_m ** 2, self.ref_range)
            if cfg.ev_height:
                self._bias_predict("eb", max(cfg.pos_noise_m ** 2, 1e-4),
                                   torch.ones_like(self.ref_range))
        self.clock += dt
        if cfg.resets:
            self.no_fix_s = torch.where(fresh, torch.zeros_like(self.no_fix_s), self.no_fix_s + dt)
            self.stopped = self.stopped | (self.no_fix_s > cfg.stop_after_s)
            self.since_fuse = self.since_fuse + dt
        if cfg.baro:
            self.true_z = torch.cat([self.true_z[1:], torch.nan_to_num(true_pos)[None, :, 2]], 0)
            self.baro_err = (self.baro_err + cfg.baro_walk_m_per_sqrt_s * dt ** 0.5 * torch.randn(
                self.n, generator=self.gen, device=self.device, dtype=self.dtype)
            ).clamp(-cfg.baro_walk_max_m, cfg.baro_walk_max_m)
            if cfg.baro_steps:
                self._pressure_events()
            self.baro_clock += dt
            if self.baro_clock >= 1.0 / cfg.baro_rate_hz - 1e-9:
                self.baro_clock -= 1.0 / cfg.baro_rate_hz
                z_meas = self.true_z[0] + self.baro_err + cfg.baro_noise_m * torch.randn(
                    self.n, generator=self.gen, device=self.device, dtype=self.dtype)
                if cfg.baro_steps:
                    z_meas = z_meas + self.baro_step
                if baro_offset is not None:
                    z_meas = z_meas + torch.nan_to_num(baro_offset)
                if cfg.terrain:
                    self._baro_terrain(z_meas)
                else:
                    y = torch.zeros_like(self.p_d)
                    only_z = torch.tensor([False, False, True],
                                          device=self.device).expand(self.n, 3)
                    if cfg.range:
                        # The barometer only while the rangefinder has no return, from where its
                        # bias estimate stood when the range went (EKF2 keeps one per source).
                        use = ~self.range_ok
                        start = use & ~self.baro_on
                        self.baro_bias = torch.where(start, z_meas - self.p_d[:, 2],
                                                     self.baro_bias)
                        self.baro_on = use
                        z_meas = z_meas - self.baro_bias
                        only_z = only_z & use[:, None]
                    y[:, 2] = z_meas - self.p_d[:, 2]
                    # Gated as EKF2 gates the barometer (EKF2_BARO_NOISE 3.5 m): its slow error
                    # is never rejected, whatever the filter's own height variance has shrunk to.
                    self._fuse(y, cfg.baro_noise_m ** 2, True, only_z, gate_var=3.5 ** 2)
        if cfg.terrain:
            if cfg.range:
                self._range_terrain(range_height)
        elif cfg.range:
            self._range(range_height)
        if self.clock >= self.period - 1e-9:
            self.clock -= self.period
            ok = fresh[:, None].expand(self.n, 3)
            if cfg.baro:  # the vision height only aids the barometer: nothing to fuse
                ok = ok & torch.tensor([True, True, False], device=self.device)
            if cfg.resets:
                # The first fix after fusion stopped restarts it with a full reset (the
                # height stays on the barometer when that is the reference).
                start = (self.stopped & fresh)[:, None].expand(self.n, 3)
                self._reset_to(start & ok, fix_pos, None)
                self._reset_to(start, None, fix_vel)
                self.since_fuse = torch.where(start[:, :1].expand(self.n, 3),
                                              torch.zeros_like(self.since_fuse), self.since_fuse)
                self.stopped = self.stopped & ~fresh
                ok = ok & ~start
            fused_p = self._fuse(fix_pos - self.p_d, cfg.pos_noise_m ** 2, True, ok)
            fused_v = self._fuse(fix_vel - self.v_d, cfg.vel_noise_mps ** 2, False, ok)
            if cfg.terrain and cfg.ev_vz:  # EKF2_EV_CTRL bit 2: the vision's vertical velocity
                self._fuse_z(fix_vel[:, 2] - self.v_d[:, 2], (0.0, 1.0, 0.0),
                             cfg.vel_noise_mps ** 2, ok[:, 0], gate_sd=cfg.gate_sd)
            if cfg.terrain and cfg.ev_height:
                if cfg.resets:  # a restarted fix: the bias takes the jump, not the height
                    st = start[:, 0]
                    self.eb = torch.where(st, fix_pos[:, 2] - self.p_d[:, 2], self.eb)
                self._ev_height(fix_pos[:, 2], ok[:, 0])
            if cfg.resets:
                fused = torch.stack([fused_p[:, 0], fused_p[:, 2], fused_v[:, 0]], dim=1)
                self.since_fuse = torch.where(fused, torch.zeros_like(self.since_fuse),
                                              self.since_fuse)
                # Rejected for too long while fixes keep coming: reset to the fix.
                live = fresh & ~self.stopped
                hpos = live & (self.since_fuse[:, 0] > cfg.hpos_reset_after_s)
                hgt = live & (self.since_fuse[:, 1] > cfg.hgt_reset_after_s)
                if cfg.baro:  # the height is the barometer's: no vision height resets
                    hgt = torch.zeros_like(hgt)
                hvel = live & (self.since_fuse[:, 2] > cfg.hpos_reset_after_s)
                xy = torch.tensor([True, True, False], device=self.device)
                self._reset_to(hpos[:, None] & xy | hgt[:, None] & ~xy, fix_pos, None)
                self._reset_to(hvel[:, None].expand(self.n, 3), None, fix_vel)
                for col, m in enumerate((hpos, hgt, hvel)):
                    self.since_fuse[:, col] = torch.where(m, 0.0, self.since_fuse[:, col])
        # Output predictor: propagate with the current IMU sample, then pull the whole
        # buffer toward the delayed-horizon state.
        self.v_o = self.v_o + accel * dt
        self.p_o = self.p_o + self.v_o * dt
        self.hist_p = torch.cat([self.hist_p[1:], self.p_o[None]], 0)
        self.hist_v = torch.cat([self.hist_v[1:], self.v_o[None]], 0)
        g = dt / cfg.output_tau_s
        e_p, e_v = (self.p_d - self.hist_p[0]) * g, (self.v_d - self.hist_v[0]) * g
        self.p_o, self.v_o = self.p_o + e_p, self.v_o + e_v
        self.hist_p, self.hist_v = self.hist_p + e_p, self.hist_v + e_v
        return self.p_o, self.v_o
