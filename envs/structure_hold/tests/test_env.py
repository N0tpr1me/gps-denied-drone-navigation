from __future__ import annotations

import dataclasses
import math

import pytest

torch = pytest.importorskip("torch")

from envs.disturbance import DisturbanceConfig  # noqa: E402
from envs.estimate import EstimateCorruptionConfig  # noqa: E402
from envs.structure_hold import (  # noqa: E402
    NUM_ACTIONS,
    NUM_OBS,
    OBS,
    StructureHoldConfig,
    StructureHoldEnv,  # noqa: E402
)
from envs.structure_hold.baseline import CascadedPd  # noqa: E402
from envs.structure_hold.config import RangeSensor, RewardWeights  # noqa: E402


def still_air(**kw) -> StructureHoldConfig:
    return StructureHoldConfig(
        disturbance=DisturbanceConfig(mean_speed=(0.0, 0.0), num_gusts=0, turb_sigma=(0.0, 0.0)),
        estimate=EstimateCorruptionConfig.clean(),
        start_offset_std_m=0.0,
        start_yaw_std_rad=0.0,
        **kw,
    )


def hover_action(env: StructureHoldEnv) -> torch.Tensor:
    a = torch.zeros(env.num_envs, NUM_ACTIONS)
    a[:, 3] = 2.0 * env.cfg.quad.hover_thrust / env.cfg.quad.max_thrust - 1.0
    return a


def test_shapes_and_vecenv_interface():
    env = StructureHoldEnv(StructureHoldConfig(episode_length_s=1.0), num_envs=5, seed=1)
    assert (env.num_obs, env.num_actions, env.max_episode_length) == (NUM_OBS, NUM_ACTIONS, 100)
    obs, extras = env.get_observations()
    assert obs.shape == (5, NUM_OBS) and "observations" in extras
    obs, reward, dones, extras = env.step(torch.zeros(5, NUM_ACTIONS))
    assert obs.shape == (5, NUM_OBS) and reward.shape == (5,) and dones.shape == (5,)
    assert dones.dtype == torch.bool and extras["time_outs"].shape == (5,)
    assert torch.isfinite(obs).all() and torch.isfinite(reward).all()
    with pytest.raises(ValueError, match="actions"):
        env.step(torch.zeros(5, 3))


def test_hold_point_is_between_one_and_three_metres_from_the_wall():
    env = StructureHoldEnv(still_air(), num_envs=64, seed=3)
    clearance = env.clearance()
    assert (clearance >= 1.0).all() and (clearance <= 3.0).all()
    assert torch.allclose(env.hold_point[:, 0], -clearance)
    obs, _ = env.get_observations()
    assert torch.allclose(obs[:, OBS["pos_err"]], torch.zeros(64, 3), atol=1e-6)
    # Level and facing the wall: gravity straight down in the body, heading +x.
    assert torch.allclose(obs[:, OBS["gravity_body"]], torch.tensor([0.0, 0, -1]).expand(64, 3))
    assert torch.allclose(obs[:, OBS["heading"]], torch.tensor([1.0, 0.0]).expand(64, 2))


def test_hover_in_still_air_holds_and_times_out():
    env = StructureHoldEnv(still_air(episode_length_s=2.0), num_envs=4, seed=0)
    start = env.state.pos.clone()
    for i in range(env.max_episode_length):
        obs, reward, dones, extras = env.step(hover_action(env))
        if i < env.max_episode_length - 1:
            assert not dones.any()
            assert torch.allclose(env.state.pos, start, atol=1e-3)
    assert dones.all() and extras["time_outs"].all()
    assert extras["episode"]["crash_rate"] == 0.0
    assert env.counts["timeout"] == 4 and env.counts["contact"] == 0
    assert (obs[:, OBS["last_action"]] == 0).all()  # a fresh episode's first observation


def test_flying_into_the_wall_is_a_contact_and_resets_that_env_only():
    env = StructureHoldEnv(still_air(episode_length_s=5.0), num_envs=3, seed=0)
    env.sim.reset(torch.tensor([1]), env.state._replace(
        pos=torch.tensor([[-0.2, 0.0, 2.0]]), quat=env.state.quat[1:2],
        vel=torch.zeros(1, 3), ang_vel=torch.zeros(1, 3)))
    obs, reward, dones, extras = env.step(hover_action(env))
    assert dones.tolist() == [False, True, False]
    assert not extras["time_outs"][1]
    assert reward[1] < -env.cfg.reward.crash + 2.0 and reward[0] > reward[1]
    assert env.counts["contact"] == 1
    assert env.clearance()[1] >= 1.0  # env 1 restarted at a fresh hold point
    assert env.episode_step.tolist() == [1, 0, 1]


def test_nonfinite_state_is_counted_reset_and_never_shown_to_the_policy():
    env = StructureHoldEnv(still_air(), num_envs=2, seed=0)
    env.sim._state.pos[0, 0] = float("nan")
    obs, reward, dones, _ = env.step(hover_action(env))
    assert dones.tolist() == [True, False]
    assert env.counts["nonfinite"] == 1
    assert torch.isfinite(obs).all() and torch.isfinite(reward).all()
    assert env.state.finite().all()


def test_estimate_corruption_reaches_the_observation():
    cfg = still_air()
    cfg = StructureHoldConfig(
        disturbance=cfg.disturbance,
        estimate=EstimateCorruptionConfig(delay_min_s=0.0, delay_max_s=0.0, pos_noise_std_m=0.5,
                                          jump_rate_hz=0.0, dropout_rate_hz=0.0),
        start_offset_std_m=0.0, start_yaw_std_rad=0.0,
    )
    env = StructureHoldEnv(cfg, num_envs=32, seed=0)
    obs, *_ = env.step(hover_action(env))
    assert obs[:, OBS["pos_err"]].std() > 0.2  # noisy estimate, though the drone sits still
    assert torch.allclose(env.state.pos, env.hold_point, atol=1e-3)  # truth is unaffected


def test_wind_pushes_the_hovering_drone():
    cfg = StructureHoldConfig(
        disturbance=DisturbanceConfig(mean_speed=(8.0, 8.0), num_gusts=0, turb_sigma=(0.0, 0.0)),
        estimate=EstimateCorruptionConfig.clean(), episode_length_s=1.0,
    )
    env = StructureHoldEnv(cfg, num_envs=8, seed=0)
    start = env.state.pos.clone()
    for _ in range(50):
        env.step(hover_action(env))
    assert (env.state.pos - start).norm(dim=-1).min() > 0.05
    assert env.wind_force.norm(dim=-1).min() > 0.1


def test_same_seed_same_rollout_different_seed_differs():
    def run(seed: int) -> torch.Tensor:
        env = StructureHoldEnv(StructureHoldConfig(), num_envs=4, seed=seed)
        for _ in range(30):
            obs, *_ = env.step(hover_action(env))
        return obs.clone()

    assert torch.equal(run(7), run(7))
    assert not torch.equal(run(7), run(8))


def test_baseline_holds_in_still_air_and_mild_wind():
    cfg = StructureHoldConfig(
        disturbance=DisturbanceConfig(mean_speed=(0.0, 4.0), num_gusts=1, gust_speed=(0.0, 2.0),
                                      gust_start=(1.0, 2.0), turb_sigma=(0.0, 0.5)),
        estimate=EstimateCorruptionConfig(jump_rate_hz=0.0, dropout_rate_hz=0.0),
        episode_length_s=6.0,
    )
    env = StructureHoldEnv(cfg, num_envs=16, seed=0)
    controller = CascadedPd(env)
    obs, _ = env.get_observations()
    worst = 0.0
    for i in range(env.max_episode_length):
        obs, reward, dones, extras = env.step(controller(obs))
        assert dones.any() == (i == env.max_episode_length - 1), f"crash at step {i}"
        if i > 200 and not dones.any():  # settled, and not yet reset for the next episode
            worst = max(worst, float((env.state.pos - env.hold_point).norm(dim=-1).max()))
    assert env.counts["timeout"] == 16 and env.counts["contact"] == 0
    assert worst < 0.5, f"baseline drifted {worst:.2f} m"


def test_tilt_beyond_the_free_angle_costs_reward():
    import math

    from envs.sims import QuadState

    cfg = StructureHoldConfig(disturbance=DisturbanceConfig(mean_speed=(0.0, 0.0), num_gusts=0,
                                                            turb_sigma=(0.0, 0.0)),
                              estimate=EstimateCorruptionConfig.clean())
    env = StructureHoldEnv(cfg, num_envs=3, seed=0)
    st = env.sim.state
    quat = torch.zeros(3, 4)
    for i, deg in enumerate((0.0, 30.0, 60.0)):  # level, inside the free cone, beyond it
        half = math.radians(deg) / 2
        quat[i] = torch.tensor([math.cos(half), 0.0, math.sin(half), 0.0])
    env.sim.reset(torch.arange(3), QuadState(pos=env.hold_point.clone(), quat=quat,
                                             vel=st.vel.clone(), ang_vel=st.ang_vel.clone()))
    _, reward, dones, _ = env.step(hover_action(env))
    assert not dones.any()
    level, inside, beyond = reward.tolist()
    assert abs(level - inside) < 0.2  # no tilt term inside the free cone (only drift)
    expected = cfg.reward.tilt * (math.cos(math.radians(45)) - math.cos(math.radians(60)))
    assert inside - beyond > 0.8 * expected


def test_dropout_cap_limits_how_long_the_estimate_stays_stale():
    cfg = StructureHoldConfig(
        disturbance=still_air().disturbance,
        estimate=EstimateCorruptionConfig(dropout_rate_hz=5.0, dropout_min_s=0.2,
                                          dropout_max_s=3.0, jump_rate_hz=0.0),
        start_offset_std_m=0.0, start_yaw_std_rad=0.0, episode_length_s=6.0,
    )

    def longest_dropout_steps(cap: float | None) -> int:
        env = StructureHoldEnv(cfg, num_envs=64, seed=3)
        if cap is not None:
            applied = env.set_dropout_max_s(cap)
            assert applied == pytest.approx(max(cap, cfg.estimate.dropout_min_s))
            assert env.dropout_max_s == pytest.approx(applied)
        longest = 0
        for _ in range(env.max_episode_length - 1):
            env.step(hover_action(env))
            # steps still to go right after a dropout of L steps starts: L - 1
            longest = max(longest, int(env.estimator.dropout_left.max()) + 1)
        return longest

    assert longest_dropout_steps(None) > 100  # up to 3 s with the config as is
    assert 20 <= longest_dropout_steps(0.5) <= 50  # capped at 0.5 s
    assert longest_dropout_steps(0.05) == 20  # never below dropout_min_s (0.2 s = 20 steps)


def test_moving_fast_on_a_stale_estimate_costs_extra_reward():
    cfg = StructureHoldConfig(
        disturbance=still_air().disturbance,
        estimate=EstimateCorruptionConfig(dropout_rate_hz=0.0, jump_rate_hz=0.0,
                                          delay_min_s=0.0, delay_max_s=0.0),
        start_offset_std_m=0.0, start_yaw_std_rad=0.0, reward=RewardWeights(stale_vel=0.3),
    )
    from envs.sims import QuadState

    env = StructureHoldEnv(cfg, num_envs=2, seed=0)
    # Same true state in both envs, 2 m/s sideways; env 1 is in a dropout, env 0 is not.
    st = env.sim.state
    vel = torch.tensor([[0.0, 2.0, 0.0]]).expand(2, 3).clone()
    env.sim.reset(torch.arange(2), QuadState(pos=st.pos.clone(), quat=st.quat.clone(),
                                             vel=vel, ang_vel=st.ang_vel.clone()))
    env.estimator.dropout_left[1] = 50
    _, reward, *_ = env.step(hover_action(env))
    assert bool(env.estimate_stale[1]) and not bool(env.estimate_stale[0])
    expected = cfg.reward.stale_vel * 2.0
    assert reward[0] - reward[1] == pytest.approx(expected, abs=0.05)


def test_facing_away_from_the_wall_and_yawing_cost_reward():
    cfg = StructureHoldConfig(
        disturbance=still_air().disturbance, estimate=EstimateCorruptionConfig.clean(),
        start_offset_std_m=0.0, start_yaw_std_rad=0.0,
    )
    from envs.sims import QuadState
    from envs.sims.torch_quad import quat_from_yaw

    env = StructureHoldEnv(cfg, num_envs=3, seed=0)
    st = env.sim.state
    quat = quat_from_yaw(torch.tensor([0.0, math.pi / 2, 0.0]))  # env 1 faces along the wall
    ang_vel = torch.zeros(3, 3)
    ang_vel[2, 2] = 2.0  # env 2 faces the wall but yaws at 2 rad/s
    env.sim.reset(torch.arange(3), QuadState(pos=st.pos.clone(), quat=quat, vel=st.vel.clone(),
                                             ang_vel=ang_vel))
    _, reward, *_ = env.step(hover_action(env))
    w = cfg.reward
    assert reward[0] - reward[1] == pytest.approx(w.heading * 1.0, abs=0.05)  # 1 - cos(90 deg)
    assert reward[0] - reward[2] == pytest.approx(w.yaw_rate * 2.0, abs=0.05)


def test_rate_setpoint_lags_the_command_with_the_episode_time_constant():
    cfg = still_air(rate_lag_s=(0.2, 0.2))
    env = StructureHoldEnv(cfg, num_envs=2, seed=0)
    a = hover_action(env)
    a[:, 2] = 1.0  # full yaw rate command
    env.step(a)
    assert env.rate_sp[0, 2] == pytest.approx(cfg.max_rate_rad_s * cfg.dt / 0.2)
    for _ in range(19):
        env.step(a)
    # after one time constant the setpoint has covered 1 - (1 - dt/tau)^(tau/dt) of the way
    want = cfg.max_rate_rad_s * (1 - (1 - cfg.dt / 0.2) ** 20)
    assert env.rate_sp[0, 2] == pytest.approx(want, rel=1e-4)
    assert env.state.ang_vel[0, 2] < cfg.max_rate_rad_s * 0.9  # the body lags further still

    env = StructureHoldEnv(still_air(rate_lag_s=(0.0, 0.0)), num_envs=1, seed=0)
    env.step(a[:1])
    assert env.rate_sp[0, 2] == pytest.approx(env.cfg.max_rate_rad_s)  # no lag
    with pytest.raises(ValueError):
        StructureHoldConfig(rate_lag_s=(0.3, 0.1))


# ---------------------------------------------------------------- airframe stress knobs


def test_airframe_randomisation_changes_only_the_airframe():
    """Same seed with and without airframe draws: same hold points, wind and estimate."""
    base = StructureHoldConfig()
    rand = StructureHoldConfig.from_dict({
        "airframe_rand": {"mass_scale": [0.7, 1.5], "inertia_scale": [0.5, 2.0],
                          "hover_thrust_error": [-0.1, 0.1], "motor_tau_s": [0.02, 0.08]},
        "wall_yaw_torque": {"peak_nm": [0.0, 0.02]},
    })
    a = StructureHoldEnv(base, num_envs=16, seed=4)
    b = StructureHoldEnv(rand, num_envs=16, seed=4)
    assert torch.equal(a.hold_point, b.hold_point)
    assert torch.equal(a.wind.mean_wind, b.wind.mean_wind)
    assert torch.equal(a.estimator.delay_steps, b.estimator.delay_steps)
    assert torch.equal(a.thrust_gain, torch.ones(16))
    assert not torch.equal(b.thrust_gain, torch.ones(16))
    assert float(b.mass_scale.min()) >= 0.7 and float(b.mass_scale.max()) <= 1.5
    assert torch.allclose(b.sim.inv_mass * b.mass_scale * b.cfg.quad.mass, torch.ones(16))
    assert (b.yaw_torque_peak.abs() <= 0.02).all() and (b.yaw_torque_peak != 0).any()


def test_heavier_airframe_hovers_on_the_nominal_hover_action():
    """The module scales thrust through the hover point, so with no hover-thrust error the
    nominal hover action holds a heavier airframe level."""
    env = StructureHoldEnv(StructureHoldConfig.from_dict({
        "disturbance": {"mean_speed": 0.0, "num_gusts": 0, "turb_sigma": 0.0},
        "estimate": {"jump_rate_hz": 0.0, "dropout_rate_hz": 0.0},
        "start_offset_std_m": 0.0, "start_yaw_std_rad": 0.0,
        "airframe_rand": {"mass_scale": 1.5}}), num_envs=3, seed=0)
    assert env.cfg.airframe_rand.active
    z0 = env.state.pos[:, 2].clone()
    for _ in range(100):
        env.step(hover_action(env))
    assert (env.state.pos[:, 2] - z0).abs().max() < 0.01


def test_wall_yaw_torque_spins_the_drone_near_the_wall():
    cfg = StructureHoldConfig.from_dict({
        "disturbance": {"mean_speed": 10.0, "num_gusts": 0, "turb_sigma": 0.0},
        "estimate": {"jump_rate_hz": 0.0, "dropout_rate_hz": 0.0},
        "wall_yaw_torque": {"peak_nm": 0.05}, "hold_distance": 1.0})
    env = StructureHoldEnv(cfg, num_envs=4, seed=2)
    env.step(hover_action(env))
    expected = env.yaw_torque_peak * torch.exp(-env.clearance())
    assert torch.allclose(env.yaw_torque, expected, rtol=0.05)
    assert float(env.state.ang_vel[:, 2].abs().min()) > 0  # nothing else yaws it


def test_term_reason_names_the_crash():
    from envs.structure_hold import TERM_REASONS

    env = StructureHoldEnv(still_air(), num_envs=2, seed=0)
    a = torch.zeros(2, NUM_ACTIONS)
    a[:, 3] = -1.0  # no thrust: falls to the ground
    for _ in range(200):
        _, _, done, _ = env.step(a)
        if bool(done.all()):
            break
    assert [TERM_REASONS[int(r)] for r in env.term_reason] == ["ground", "ground"]


@pytest.mark.parametrize("airframe", ["placeholder", "gz_x500"])
def test_thrust_away_from_the_weight_costs_reward(airframe):
    cfg = StructureHoldConfig.from_dict({
        "airframe": airframe, "disturbance": {"mean_speed": [0.0, 0.0], "num_gusts": 0,
                                              "turb_sigma": [0.0, 0.0]},
        "start_offset_std_m": 0.0, "start_yaw_std_rad": 0.0,
        "reward": {"thrust": 1.0, "action_rate": 0.0}})
    env = StructureHoldEnv(cfg, num_envs=2, seed=0)
    a = hover_action(env)
    a[1, 3] = 1.0  # full collective in env 1
    _, reward, *_ = env.step(a)
    weight = cfg.quad.mass * 9.80665
    # Env 0 sits at the hover point (cost ~0); env 1's thrust is way past twice the weight
    # on the placeholder (cost clipped at 1) and 0.9 command on the x500.
    full = min(1.0, env.max_thrust_act[1].item() * cfg.actuation.thrust_fraction(
        torch.tensor(cfg.actuation.thrust_cmd_range[1])).item() / weight - 1.0
    ) if env.thrust_via_module else min(1.0, cfg.quad.max_thrust / weight - 1.0)
    assert reward[0] - reward[1] == pytest.approx(full, abs=0.05)


def test_sensor_noise_is_off_by_default_and_touches_only_rates_attitude_and_velocity():
    base = {"disturbance": {"mean_speed": [0.0, 0.0], "num_gusts": 0, "turb_sigma": [0.0, 0.0]}}
    noisy = {**base, "sensor_noise": {"ang_vel_std_rad_s": 0.2, "gravity_std": 0.02,
                                      "vel_wander_std_mps": 0.1, "vel_wander_tau_s": 0.3}}
    envs = [StructureHoldEnv(StructureHoldConfig.from_dict(d), num_envs=64, seed=3)
            for d in (base, base, noisy)]
    obs = [e.reset()[0] for e in envs]
    for _ in range(50):
        obs = [e.step(hover_action(e))[0] for e in envs]
    torch.testing.assert_close(obs[0], obs[1])  # off: deterministic, nothing drawn
    assert not StructureHoldConfig().sensor_noise.active
    for name in ("ang_vel", "gravity_body", "vel"):
        assert not torch.allclose(obs[2][:, OBS[name]], obs[0][:, OBS[name]])
    torch.testing.assert_close(obs[2][:, OBS["pos_err"]], obs[0][:, OBS["pos_err"]])
    e = envs[2]
    assert (e.noise_std >= 0).all() and (e.noise_std[:, 0] <= 0.2).all()
    w0 = e.vel_wander.clone()
    e.step(hover_action(e))
    # Slow wander: consecutive steps are nearly the same (correlation exp(-dt / tau)).
    corr = torch.corrcoef(torch.stack([w0.flatten(), e.vel_wander.flatten()]))[0, 1]
    assert corr > 0.9


def test_reengage_moves_the_hold_point_about_the_episodes_own_and_zeroes_the_last_action():
    # Off by default: nothing re-engages and the hold point stays put.
    env = StructureHoldEnv(still_air(), num_envs=8, seed=5)
    hold0 = env.hold_point.clone()
    for _ in range(50):
        env.step(hover_action(env))
    assert env.reengage_count == 0 and not env.reengaged.any()
    assert torch.equal(env.hold_point, hold0)

    # On (a rate high enough to fire within the test): only after reengage_min_s, about the
    # episode's own hold point, never nearer the wall than the nearest hold distance.
    cfg = dataclasses.replace(still_air(reengage_rate_hz=20.0, reengage_min_s=0.2,
                                        episode_length_s=5.0), start_offset_std_m=0.3)
    env = StructureHoldEnv(cfg, num_envs=64, seed=5)
    base = env.base_hold.clone()
    assert torch.equal(base, env.hold_point)
    seen = torch.zeros(64, dtype=torch.bool)
    for i in range(100):
        obs, *_ = env.step(hover_action(env))
        if i < 19:  # episode_time < 0.2 s
            assert not env.reengaged.any()
        r = env.reengaged
        seen |= r
        if r.any():
            assert torch.all(obs[r][:, OBS["last_action"]] == 0.0)
            assert torch.all(obs[r][:, OBS["engage_time"]] == 0.0)  # the clock restarts
            assert torch.allclose(obs[r][:, OBS["pos_err"]],
                                  env.estimate_pos[r] - env.hold_point[r], atol=1e-6)
    assert env.reengage_count > 64 and seen.all()
    moved = env.hold_point - base
    assert (moved.abs().sum(-1) > 0).any() and moved.abs().max() < 2.0
    assert (env.hold_point[:, 0] <= -cfg.hold_distance[0] + 1e-6).all()
    assert torch.equal(env.base_hold, base)  # the episode's own hold point never moves

    # Re-engages have their own generator: the episodes' other draws are as with them off.
    off = StructureHoldEnv(dataclasses.replace(cfg, reengage_rate_hz=0.0), 64, seed=5)
    assert torch.equal(off.base_hold, base)
    with pytest.raises(ValueError, match="reengage"):
        StructureHoldConfig(reengage_rate_hz=-1.0)


def test_height_term_charges_height_error_alone():
    from envs.sims import QuadState

    def reward_at(offset: tuple[float, float, float], height: float) -> float:
        cfg = still_air(reward=RewardWeights(height=height, height_scale_m=0.1))
        env = StructureHoldEnv(cfg, num_envs=1, seed=0)
        st = env.sim.state
        pos = env.hold_point + torch.tensor([offset])
        env.sim.reset(torch.arange(1), QuadState(pos=pos, quat=st.quat.clone(),
                                                 vel=st.vel.clone(), ang_vel=st.ang_vel.clone()))
        _, reward, _, _ = env.step(hover_action(env))
        return float(reward[0])

    low, side = (0.0, 0.0, -0.05), (0.0, 0.05, 0.0)
    assert reward_at(low, 0.0) == pytest.approx(reward_at(side, 0.0), abs=1e-3)  # off: the norm
    extra = reward_at(low, 0.0) - reward_at(low, 0.5)
    assert extra == pytest.approx(0.5 * (1 - math.exp(-0.5)), rel=0.05)
    assert reward_at(side, 0.0) - reward_at(side, 0.5) == pytest.approx(0.0, abs=1e-3)


def test_action_band_term_charges_a_ring_not_a_slow_command():
    def band_cost(freq_hz: float) -> float:
        totals = []
        for weight in (0.0, 1.0):  # same actions, same dynamics: the difference is the term
            cfg = still_air(reward=RewardWeights(action_band=weight))
            env = StructureHoldEnv(cfg, num_envs=1, seed=0)
            total = 0.0
            for k in range(400):
                a = hover_action(env)
                a[:, 0] = 0.05 * math.sin(2 * math.pi * freq_hz * k * cfg.dt)
                _, reward, _, _ = env.step(a)
                total += float(reward[0]) if k >= 200 else 0.0
            totals.append(total)
        return (totals[0] - totals[1]) / 200 / (0.05**2 / 2)  # per step, per unit power

    ring, slow = band_cost(3.3), band_cost(0.3)
    # |H|^2 of the first-order 1 to 6 Hz band: 0.49 at 3.3 Hz, 0.057 at 0.3 Hz.
    assert ring == pytest.approx(0.49, rel=0.25)
    assert slow == pytest.approx(0.057, rel=0.3)


def test_toward_wall_vel_charges_the_approach_speed_not_the_position():
    from envs.sims import QuadState

    def reward_at(speed: float, weight: float, offset: float = 0.0) -> float:
        cfg = still_air(reward=RewardWeights(toward_wall_vel=weight,
                                             toward_wall_vel_deadband_mps=0.05))
        env = StructureHoldEnv(cfg, num_envs=1, seed=0)
        st = env.sim.state
        n = env.wall_normal.reshape(1, 3)
        env.sim.reset(torch.arange(1), QuadState(pos=env.hold_point + offset * n,
                                                 quat=st.quat.clone(), vel=speed * n,
                                                 ang_vel=st.ang_vel.clone()))
        _, reward, _, _ = env.step(hover_action(env))
        return float(reward[0])

    # Toward the wall: charged above the deadband (one step of drag and gravity aside).
    assert reward_at(0.5, 0.0) - reward_at(0.5, 1.0) == pytest.approx(0.45, abs=0.02)
    # Away from the wall, inside the deadband, or standing off the hold point toward the
    # wall without moving: not charged.
    assert reward_at(-0.5, 0.0) - reward_at(-0.5, 1.0) == pytest.approx(0.0, abs=1e-6)
    assert reward_at(0.03, 0.0) - reward_at(0.03, 1.0) == pytest.approx(0.0, abs=1e-6)
    assert reward_at(0.0, 0.0, 0.2) - reward_at(0.0, 1.0, 0.2) == pytest.approx(0.0, abs=1e-6)
    with pytest.raises(ValueError, match="toward_wall_vel"):
        StructureHoldConfig(reward=RewardWeights(toward_wall_vel_deadband_mps=-0.1))


def test_engage_time_counts_up_from_the_start_and_saturates_at_its_cap():
    cfg = still_air(engage_obs_cap_s=0.1)
    env = StructureHoldEnv(cfg, num_envs=4, seed=2)
    obs, _ = env.reset()
    assert torch.all(obs[:, OBS["engage_time"]] == 0.0)
    for _ in range(5):
        obs, *_ = env.step(hover_action(env))
    torch.testing.assert_close(obs[:, OBS["engage_time"]],
                               torch.full((4, 1), 5 * cfg.dt / 0.1, dtype=obs.dtype))
    for _ in range(20):
        obs, *_ = env.step(hover_action(env))
    assert torch.all(obs[:, OBS["engage_time"]] == 1.0)


def test_wall_range_input_is_zero_without_a_rangefinder():
    env = StructureHoldEnv(StructureHoldConfig(), num_envs=8, seed=3)
    for _ in range(20):
        obs, *_ = env.step(hover_action(env))
        assert torch.all(obs[:, OBS["wall_range"]] == 0.0)
        assert torch.all(obs[:, OBS["range_ok"]] == 0.0)


def test_wall_range_reads_the_true_error_toward_the_wall_whatever_the_estimate_says():
    # A clean, noiseless rangefinder and a biased estimate: the range input carries the true
    # x error (positive toward the wall), not the estimate's.
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0)
    env = StructureHoldEnv(still_air(range=rc), num_envs=4, seed=5)
    env.reset()
    for _ in range(3):
        obs, *_ = env.step(hover_action(env))
    true_err = env.state.pos[:, 0] - env.hold_point[:, 0]
    assert torch.all(obs[:, OBS["range_ok"]] == 1.0)
    torch.testing.assert_close(obs[:, 21], true_err, atol=2e-3, rtol=0)
    env.estimate_pos[:, 0] += 0.4  # an estimate jump toward the wall
    env._observe()
    torch.testing.assert_close(env.obs_buf[:, 21], true_err, atol=2e-3, rtol=0)
    assert torch.all(env.obs_buf[:, 0] - true_err > 0.35)


def test_wall_range_holds_samples_at_its_rate_and_goes_unusable_when_stale_or_off_axis():
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=10.0,
                     max_age_s=0.15)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=1)
    env.reset()
    ages = []
    for _ in range(30):
        env.step(hover_action(env))
        ages.append(float(env.range_age[0]))
    assert max(ages) < 0.1 + 1e-4 and min(ages) == 0.0  # a new sample every 0.1 s
    env.range_age[:] = 0.2  # older than max_age_s
    assert not env.range_input()[1].any()
    env.range_age[:] = 0.0
    env.sim.state.quat[:] = torch.tensor([math.cos(0.4), 0.0, 0.0, math.sin(0.4)])  # 46 deg yaw
    assert not env.range_input()[1].any()


def test_wall_range_presence_is_drawn_per_episode_and_leaves_other_draws_alone():
    base = StructureHoldConfig()
    with_range = dataclasses.replace(base, range=RangeSensor(present_prob=0.5))
    a = StructureHoldEnv(base, num_envs=256, seed=4)
    b = StructureHoldEnv(with_range, num_envs=256, seed=4)
    assert 0.35 < float(b.range_present.float().mean()) < 0.65
    torch.testing.assert_close(a.hold_point, b.hold_point)
    for _ in range(5):
        a.step(hover_action(a))
        b.step(hover_action(b))
    torch.testing.assert_close(a.estimate_pos, b.estimate_pos)
    ok = b.obs_buf[:, OBS["range_ok"]].squeeze(-1) == 1.0
    assert torch.equal(ok, b.range_present)


def test_reengage_moves_the_range_reference_with_the_hold_point():
    rc = RangeSensor(present_prob=1.0)
    cfg = still_air(range=rc, reengage_rate_hz=50.0, reengage_min_s=0.0)
    env = StructureHoldEnv(cfg, num_envs=16, seed=2)
    for _ in range(10):
        env.step(hover_action(env))
    torch.testing.assert_close(env.range_ref, -env.hold_point[:, 0])


def test_range_spike_gate_drops_one_outlier_and_accepts_a_real_step_at_its_second_reading():
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    assert env.range_input()[1].all()
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()
    env._take_range(take, wall + 5.0)  # an outlier: rejected, input unusable
    assert not env.range_input()[1].any()
    env._take_range(take, wall + 0.01)  # back to normal: accepted
    assert env.range_input()[1].all()
    env._take_range(take, wall - 0.5)  # a real step: rejected once...
    assert not env.range_input()[1].any()
    env._take_range(take, wall - 0.49)  # ...accepted at the second reading
    ok = env.range_input()
    assert ok[1].all()
    off = StructureHoldEnv(still_air(range=dataclasses.replace(rc, spike_gate_m=0.0)),
                           num_envs=2, seed=5)
    off._take_range(take, off.clearance() + 5.0)
    assert off.range_input()[1].all()  # no gate: the outlier is used (clipped)


def test_a_longer_range_step_needs_the_estimate_to_have_moved():
    # Glass, a wet face, water: the beam reads what is behind, too long, reading after
    # reading. The module's sequence from 2026-11-26 to 2026-12-10 (surface_memory off).
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     surface_memory=False)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()
    start = env.estimate_pos.clone()

    def read(extra: float, moved: float = 0.0) -> bool:
        # the estimate ``moved`` m toward the wall since the start, the reading ``extra`` long
        env.estimate_pos = start + moved * env.wall_normal
        env._take_range(take, wall + extra)
        ok = env.range_input()[1]
        assert ok.all() or not ok.any()
        return bool(ok.all())

    assert read(0.0)
    assert not any(read(2.0 + 0.01 * (i % 3)) for i in range(20))  # through the glass
    assert read(0.01)  # the wall again: used at once
    # really 0.6 m further out after a dropout, and the estimate saw it: the second reading
    assert not read(0.6, -0.6) and read(0.6, -0.6)
    assert read(0.6, -0.1)  # an estimate jump with the reading still: used
    # dust: two short returns that agree pass (away from the wall is the safe side), and
    # so does the wall behind them, a longer step back onto where it was
    assert not read(-0.3, -0.1) and read(-0.28, -0.1)
    assert not read(0.6, -0.1) and read(0.6, -0.1)
    assert not read(1.5, -0.1) and not read(1.5, -0.1) and read(0.6, -0.1)  # that goes once
    # a shorter step that stays becomes the wall; the way back is then forgotten
    assert not read(-0.1, -0.1) and read(-0.1, -0.1)
    from envs.structure_hold.env import RANGE_STEADY_READINGS
    assert all(read(-0.1, -0.1) for _ in range(RANGE_STEADY_READINGS))
    assert not any(read(0.6, -0.1) for _ in range(5))

    # switched off, the gate is the one from before: the second long reading is used
    old = StructureHoldEnv(still_air(range=dataclasses.replace(rc, long_step_check=False)),
                           num_envs=2, seed=5)
    old.reset()
    old.step(hover_action(old))
    wall = old.clearance()
    old._take_range(take, wall + 2.0)
    assert not old.range_input()[1].any()
    old._take_range(take, wall + 2.0)
    assert old.range_input()[1].all()


def test_range_surface_memory_follows_the_module():
    # Glass, a wet face, water, dust: the same sequence as test_wall_guard.cpp's
    # (RangeReference since 2026-12-10). A quick step the estimate did not see is a surface
    # change: the input stays usable and continuous. After a gap a step is a move.
    # More surfaces than a real wall has in 10 s, so the uneven check is off.
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     uneven_check=False)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()
    start = env.estimate_pos.clone()
    err0 = env.range_input()[0].clone()

    def read(extra: float, moved: float = 0.0, gap: float = 0.0) -> bool:
        # the estimate ``moved`` m toward the wall since the start, the reading ``extra``
        # long, ``gap`` s without readings before it
        env.estimate_pos = start + moved * env.wall_normal
        env.range_since += 0.05 + gap
        env._take_range(take, wall + extra)
        ok = env.range_input()[1]
        assert ok.all() or not ok.any()
        return bool(ok.all())

    def err() -> float:
        return float((env.range_input()[0] - err0).mean())  # change since the start

    assert read(0.0)
    # through the glass 2 m long: a surface change, the error does not move
    assert not read(2.0) and read(2.0) and abs(err()) < 1e-3
    assert torch.allclose(env.range_off, torch.full((2,), 2.0), atol=1e-3)
    assert read(1.9, 0.1) and abs(err() - 0.1) < 1e-3  # a real 0.1 m toward the wall: followed
    for _ in range(30):  # flicker: each flip lands on the surface remembered, nothing adds up
        assert not read(-0.09, 0.1) and read(-0.09, 0.1) and abs(err() - 0.09) < 1e-3
        assert not read(1.93, 0.1) and read(1.93, 0.1) and abs(err() - 0.07) < 1e-3
    assert not read(0.0) and read(0.0) and abs(err()) < 1e-3
    # dust: two short returns that agree are a surface change too, and the wall behind
    assert not read(-1.1) and read(-1.08) and abs(err()) < 0.03
    assert not read(0.0) and read(0.0) and abs(err()) < 1e-3
    # a quick step is a surface change whatever the estimate says (it jumped 0.3 m then)
    assert not read(-0.3, 0.3) and read(-0.3, 0.3) and abs(err()) < 1e-3
    assert not read(0.0) and read(0.0) and abs(err()) < 1e-3
    # after a gap: backed off 0.6 m and the estimate saw it: a move
    assert not read(0.6, -0.6, gap=1.0) and read(0.6, -0.6) and abs(err() + 0.6) < 1e-3
    # after a gap, a step the estimate did not see is a surface change, either way
    assert not read(-0.1, -0.6, gap=1.0) and read(-0.1, -0.6) and abs(err() + 0.6) < 1e-3
    assert not read(1.1, -0.6, gap=1.0) and read(1.1, -0.6) and abs(err() + 0.6) < 1e-3
    # what the estimate moved in the gap is motion: 0.3 m toward the wall, and the beam
    # back on the remembered surface (the -0.1 one): a switch, the error shows the 0.3 m
    assert not read(-0.4, -0.3, gap=1.0) and read(-0.4, -0.3) and abs(err() + 0.3) < 1e-3
    assert torch.allclose(env.range_off, torch.full((2,), -0.7), atol=1e-3)

    # switched off, it is the check of 2026-11-26: a long reading is never used
    old = StructureHoldEnv(still_air(range=dataclasses.replace(rc, surface_memory=False)),
                           num_envs=2, seed=5)
    old.reset()
    old.step(hover_action(old))
    wall = old.clearance()
    old._take_range(take, wall + 2.0)
    old._take_range(take, wall + 2.0)
    assert not old.range_input()[1].any()


def test_a_slightly_short_return_does_not_make_the_wall_a_new_surface():
    # Dust, readings of a Gazebo flight (test_wall_guard.cpp has the same): 0.69 m after 0.91
    # passes the gate as motion, and the wall behind it is a step from that one. It is where
    # the readings before had it, so it is not a new surface 0.4 m farther away.
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     latch_reference=True)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()
    start = env.estimate_pos.clone()
    last = 4.2

    def see(at_s: float, distance: float) -> float:
        nonlocal last
        env.estimate_pos, env.estimate_vel = start.clone(), torch.zeros_like(env.estimate_vel)
        env.range_since += at_s - last
        env._take_range(take, wall + distance - 1.0)
        last = at_s
        return float(env.range_off.abs().max())

    see(4.26, 1.0)
    dust = [(4.33, 1.05), (4.45, 0.92), (4.57, 0.43), (4.63, 1.03), (4.69, 0.91), (4.75, 0.69),
            (4.81, 0.95), (5.05, 0.95), (5.16, 1.11), (5.35, 0.21), (5.52, 1.03)]
    assert max(see(*d) for d in dust) < 1e-3
    # a wall that really is somewhere else still is, at its second reading
    assert see(5.58, 1.42) < 1e-3
    assert abs(see(5.64, 1.43) - 0.4) < 0.05


def test_range_input_is_dropped_over_an_uneven_front():
    # Racking (test_wall_guard.cpp's sequence, RangeReference::uneven): the third surface not
    # seen before within 10 s drops the input until the next engage.
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     latch_reference=True)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()

    def see(extra: float, seconds: float) -> bool:
        for _ in range(round(seconds / 0.05)):
            env.range_since += 0.05
            env.range_new_ago += 0.05
            env._take_range(take, wall + extra)
        ok = env.range_input()[1]
        assert ok.all() or not ok.any()
        return bool(ok.all())

    assert see(0.0, 1.0)
    assert see(0.6, 1.0) and see(1.2, 1.0) and see(0.6, 1.0)  # a bay, its back, the bay again
    assert not see(0.0, 1.0)  # forgotten by now: the third
    assert not see(0.0, 20.0)
    env.reset()
    env.step(hover_action(env))
    wall = env.clearance()
    assert see(0.0, 1.0) and float(env.range_input()[0].abs().max()) < 0.05
    assert see(0.6, 6.0) and see(1.2, 6.0) and see(1.8, 6.0) and see(2.4, 6.0)  # too slow

    # The beam slides along the side of a box, 0.15 m deeper at each reading, every one inside
    # the gate, and the estimate says the vehicle stands still: surfaces, not motion.
    env.reset()
    env.step(hover_action(env))
    wall = env.clearance()
    assert see(0.0, 1.0)
    for i in range(6):
        see(0.15 * (i + 1), 0.05)
    assert float(env.range_input()[0].abs().max()) < 0.25
    for i in range(6, 20):
        see(0.15 * (i + 1), 0.05)
    assert not see(3.0, 0.5)

    off = StructureHoldEnv(still_air(range=dataclasses.replace(rc, uneven_check=False)),
                           num_envs=2, seed=5)
    off.reset()
    off.step(hover_action(off))
    env, wall = off, off.clearance()
    assert see(0.0, 1.0) and see(0.6, 1.0) and see(1.2, 1.0) and see(1.8, 1.0) and see(2.4, 1.0)


def test_an_engage_starts_the_long_step_check_afresh():
    # The distance accepted in the hold before may be metres off: the first step after an
    # engage passes at its second reading either way, and nothing kept from before the
    # engage brings a longer distance back (RangeReference::engage; surface_memory off).
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     surface_memory=False)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()

    def read(extra: float) -> bool:
        env._take_range(take, wall + extra)
        return bool(env.range_input()[1].all())

    assert not read(-0.5) and read(-0.5)  # a shorter step: the wall's distance is kept
    assert not torch.isnan(env.range_before).any()
    env.range_fresh[:] = True  # what a re-engage does
    env.range_before[:] = math.nan
    assert read(-0.5)  # the same distance: used, and the engage is no longer fresh
    assert not read(0.0) and not read(0.0)  # what was kept before the engage is gone
    env.range_fresh[:] = True
    assert not read(1.1) and read(1.1)  # the first step after an engage, longer: taken
    assert not read(2.0) and not read(2.0)  # after that the estimate has to agree again


def test_latch_reference_takes_the_reading_at_engage_as_the_module_does():
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0,
                     latch_reference=True)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    assert not env.range_input()[1].any()  # one reading is not a latch
    env.step(hover_action(env))
    err, ok = env.range_input()
    assert ok.all() and env.range_latched.all()
    # on the wall at the engage: the hold point's true distance, as without the option
    torch.testing.assert_close(env.range_ref, env.clearance(env.hold_point), atol=2e-3, rtol=0)

    # Through the glass at the engage, 2 m long: that is latched. When the wall shows, it is
    # a surface change and the error stays where it was (surface_memory, since 2026-12-10);
    # without it the wall read as 2 m too close (clipped) and the vehicle backed off.
    take = torch.ones(2, dtype=torch.bool)
    env.range_latched[:] = False
    env.range_fresh[:] = True
    env.range_accepted[:] = math.nan
    env.range_pending[:] = math.nan
    wall = env.clearance()
    env._take_range(take, wall + 2.0)
    assert not env.range_input()[1].any()
    env._take_range(take, wall + 2.0)
    err, ok = env.range_input()
    assert ok.all() and torch.allclose(err, torch.zeros(2), atol=0.3)
    env._take_range(take, wall)
    env._take_range(take, wall)
    err, ok = env.range_input()
    assert ok.all() and torch.allclose(err, torch.zeros(2), atol=0.3)
    env.range_off[:] = 0.0  # as it was without the memory
    env.range_alt[:] = math.nan
    err, ok = env.range_input()
    assert ok.all() and torch.allclose(err, torch.full((2,), rc.obs_clip_m))
    with pytest.raises(ValueError, match="latch_reference"):
        RangeSensor(present_prob=1.0, latch_reference=True, spike_gate_m=0.0)


def test_step_pos_is_the_true_position_after_the_step_even_when_it_crashed():
    # step() resets a finished episode before it returns, so state.pos is then the next
    # episode's start; scorers read step_pos for the point the crash happened at.
    from envs.sims import QuadState

    env = StructureHoldEnv(still_air(), num_envs=3, seed=2)
    env.reset()
    st = env.sim.state
    pos = st.pos.clone()
    pos[1, 0] = -0.5 * env.cfg.contact_radius_m  # env 1 starts inside the contact radius
    env.sim.reset(torch.arange(3), QuadState(pos=pos, quat=st.quat.clone(), vel=st.vel.clone(),
                                             ang_vel=st.ang_vel.clone()))
    _, _, dones, _ = env.step(hover_action(env))
    assert dones.tolist() == [False, True, False]
    assert torch.allclose(env.step_pos[[0, 2]], env.state.pos[[0, 2]])
    assert env.clearance(env.step_pos)[1] <= env.cfg.contact_radius_m  # where it hit
    assert env.clearance()[1] >= 1.0  # the new episode's start, 1 to 3 m out


def test_the_first_range_sample_is_up_to_one_period_old():
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=10.0)
    env = StructureHoldEnv(still_air(range=rc), num_envs=64, seed=4)
    env.reset()
    age = env.range_age
    assert (age >= 0.0).all() and (age < 0.1).all() and float(age.max()) > 0.05
    assert torch.allclose(age + env.range_timer, torch.full_like(age, 0.1))


def test_a_beam_that_misses_the_wall_does_not_become_the_spike_gate_reference():
    rc = RangeSensor(present_prob=1.0, noise_std_m=0.0, noise_frac=0.0, rate_hz=100.0)
    env = StructureHoldEnv(still_air(range=rc), num_envs=2, seed=5)
    env.reset()
    env.step(hover_action(env))
    take = torch.ones(2, dtype=torch.bool)
    wall = env.clearance()
    env._take_range(take, torch.full((2,), math.inf))  # the beam missed: unusable, not a wall
    assert not env.range_input()[1].any() and torch.allclose(env.range_accepted, wall)
    env._take_range(take, wall + 5.0)  # the next outlier is still gated against the wall
    assert not env.range_input()[1].any()
    env._take_range(take, wall + 0.01)
    assert env.range_input()[1].all()


def test_pd_thrust_is_the_demanded_force_along_the_body_axis():
    """A tilted yardstick commands the full demanded force once its body axis is on the
    demanded direction; level, it commands the vertical part. Taking the vertical part in
    both cases under-thrusts a tilted hover by the cosine of the tilt (sagging in wind)."""
    from envs.sims.torch_quad import GRAVITY
    from envs.structure_hold.baseline import acceleration_to_action

    env = StructureHoldEnv(still_air(), num_envs=1, seed=0)
    env.reset()
    obs, _ = env.get_observations()
    quad = env.cfg.quad
    a, g = 3.0, GRAVITY
    acc = torch.tensor([[a, 0.0, 0.0]])  # 3 m/s2 toward the wall: a tilt of atan(a / g)
    f_total = quad.mass * math.sqrt(a * a + g * g)
    thrust = lambda act: 0.5 * (float(act[0, 3]) + 1.0) * quad.max_thrust  # noqa: E731

    level = acceleration_to_action(env, obs, acc.clone(), tilt=5.0, yaw=2.0)
    assert thrust(level) == pytest.approx(quad.mass * g, rel=1e-4)
    phi = math.atan2(a, g)
    env.sim.state.quat[:] = torch.tensor([math.cos(phi / 2), 0.0, math.sin(phi / 2), 0.0])
    tilted = acceleration_to_action(env, obs, acc.clone(), tilt=5.0, yaw=2.0)
    assert thrust(tilted) == pytest.approx(f_total, rel=1e-4)
    assert torch.allclose(tilted[0, :2], torch.zeros(2), atol=1e-5)  # on axis: no rate demand
