"""A recorded VIO error, from a rendered flight's Basalt output to the bridge that replays it."""

import numpy as np
import pytest

from eval.vio_fit import Trajectory
from eval.vio_render.tracks import error_track
from sim2real.estimate_bridge import field_faults
from sim2real.estimate_bridge.config import EstimateProfile
from sim2real.estimate_bridge.field_faults import FieldFault, FieldFaultInjector


def flight():
    """3 s on the floor, 6 s of approach, 20 s of hold: truth, and the same seen by a VIO
    whose frame is turned by 40 deg and which walks 1 cm/s along +x once the hold begins."""
    t = np.arange(0.0, 29.0, 0.05)
    s = np.clip((t - 3.0) / 6.0, 0.0, 1.0)
    truth = np.stack([-4.0 + 2.5 * s, 0.5 * s, 1.5 * s], axis=1)
    walk = 0.01 * np.clip(t - 9.0, 0.0, None)
    seen = truth + np.stack([walk, 0 * t, 0 * t], axis=1) - truth[0]
    a = np.deg2rad(-40.0)
    rot = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    vel = np.gradient(seen, t, axis=0)
    return Trajectory(t, seen @ rot.T, vel @ rot.T), Trajectory(t, truth)


def test_the_error_is_in_the_walls_frame_and_starts_at_zero():
    est, truth = flight()
    table, row = error_track(est, truth, ground_s=3.0, hold_start_s=9.0)
    assert table[0, 0] == 0.0 and np.allclose(table[0, 1:4], 0.0)
    at_10 = table[np.argmin(np.abs(table[:, 0] - 10.0))]
    assert at_10[1:4] == pytest.approx([0.10, 0.0, 0.0], abs=2e-3)
    assert at_10[4:7] == pytest.approx([0.01, 0.0, 0.0], abs=1e-3)
    assert row["toward_wall_max_m"] == pytest.approx(0.2, abs=3e-3)
    assert not row["ran_on_the_ground"]


@pytest.fixture
def track_file(tmp_path, monkeypatch):
    t = np.arange(0.0, 10.01, 0.05)
    table = np.column_stack([t, -0.02 * t, 0 * t, 0 * t, 0 * t - 0.02, 0 * t, 0 * t])
    np.savez_compressed(tmp_path / "made_up.npz", walk_s3=table.astype(np.float32))
    monkeypatch.setattr(field_faults, "TRACK_DIR", tmp_path)
    field_faults.load_track.cache_clear()
    yield
    field_faults.load_track.cache_clear()


def test_the_bridge_adds_the_recorded_error_and_holds_its_end(track_file):
    fault = FieldFault.from_dict({"kind": "replay", "at_s": 5.0, "track": "made_up/walk_s{seed}"})
    inj = FieldFaultInjector((fault,), seed=3)
    inj.start(np.zeros(3))
    pos, vel = np.array([1.0, 2.0, 3.0]), np.zeros(3)
    assert inj.apply(pos, vel, False, 4.0)[0] == pytest.approx(pos)
    p, v, stale = inj.apply(pos, vel, False, 9.0)
    assert p == pytest.approx([0.92, 2.0, 3.0], abs=1e-4) and not stale
    assert v == pytest.approx([-0.02, 0.0, 0.0], abs=1e-6)
    p, v, _ = inj.apply(pos, vel, False, 40.0)
    assert p == pytest.approx([0.80, 2.0, 3.0], abs=1e-3) and v == pytest.approx([0, 0, 0])


def test_a_replay_is_checked_and_survives_a_round_trip(track_file):
    with pytest.raises(ValueError, match="track"):
        FieldFault("replay", at_s=0.0)
    with pytest.raises(ValueError, match="track"):
        FieldFault("silence", at_s=0.0, duration_s=1.0, track="made_up/walk_s3")
    fault = FieldFault("replay", at_s=0.0, track="made_up/walk_s{seed}")
    prof = EstimateProfile(name="x", seed=3, field_faults=(fault,))
    assert EstimateProfile.from_dict(prof.to_dict()) == prof
    with pytest.raises(ValueError, match="no flight"):
        FieldFaultInjector((fault,), seed=4)
