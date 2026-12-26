"""The mock's rangefinder in front of a warehouse rack (cfg.range.rack_prob)."""

import dataclasses

import pytest

torch = pytest.importorskip("torch")

from envs.structure_hold import RangeSensor, StructureHoldConfig, StructureHoldEnv  # noqa: E402
from envs.structure_hold.config import RACK_FACE, RACK_LENGTH_M  # noqa: E402
from sim2real.estimate_bridge.bridge import Rangefinder  # noqa: E402

CLEAN = RangeSensor(present_prob=1.0, rack_prob=1.0, noise_std_m=0.0, noise_frac=0.0)


def test_it_reads_what_the_gazebo_bridge_reads():
    n = 512
    env = StructureHoldEnv(StructureHoldConfig(range=CLEAN), num_envs=n, seed=3)
    env.reset()
    env.rack_at[:] = 0.0  # the bridge's rack is drawn once, its middle at the wall point
    state = env.sim.state
    yaw = torch.linspace(-0.3, 0.3, n, dtype=env.dtype)
    state.quat[:] = 0.0
    state.quat[:, 0], state.quat[:, 3] = torch.cos(yaw / 2), torch.sin(yaw / 2)
    # Within 3 m of its middle no beam passes the rack's end, where the bridge's stops and the
    # mock's goes on.
    order = torch.randperm(n, generator=torch.Generator().manual_seed(1))
    state.pos[:, 1] = torch.linspace(-3.0, 3.0, n, dtype=env.dtype)[order]
    wall = tuple(env.wall_point.tolist())
    rf = Rangefinder(wall, (1.0, 0.0, 0.0), recesses=RACK_FACE)
    got = env._range_reading()
    for k in range(n):
        expected = rf.range_m(state.pos[k].tolist(), state.quat[k].tolist())
        if expected is not None:
            assert float(got[k]) == pytest.approx(expected, abs=1e-4), k
    assert float(got.max()) > 4.0 and float(got.min()) < 3.2


def test_off_it_draws_nothing_and_reads_the_wall():
    off = StructureHoldEnv(StructureHoldConfig(range=dataclasses.replace(CLEAN, rack_prob=0.0)),
                           num_envs=64, seed=3)
    on = StructureHoldEnv(StructureHoldConfig(range=CLEAN), num_envs=64, seed=3)
    off.reset(), on.reset()
    assert not off.rack.any() and on.rack.all()
    torch.testing.assert_close(off.sim.state.pos, on.sim.state.pos)
    assert float(on.rack_at.max()) <= RACK_LENGTH_M
    assert bool((on._range_reading() >= off._range_reading() - 1e-6).all())
    with pytest.raises(ValueError, match="rack_prob"):
        RangeSensor(rack_prob=1.5)
