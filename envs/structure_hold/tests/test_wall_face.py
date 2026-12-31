"""A structure that is not flat in the mock (cfg.wall_face, docs/uneven-faces.md): the beam, the
distance and the contact against the same line Gazebo is drawn and scored from."""

import numpy as np
import pytest
import torch

from envs.faces import FACES
from envs.structure_hold import StructureHoldEnv
from envs.structure_hold.config import StructureHoldConfig
from eval.metrics import Surface
from sim2real.estimate_bridge.bridge import Rangefinder

CFG = {"airframe": "gz_x500", "hold_distance": 1.0, "episode_length_s": 5.0,
       "range": {"present_prob": 1.0}, "surface_pass": {"prob": 1.0}, "wall_face_from_m": 2.5}


def env(face, n=64, **more):
    return StructureHoldEnv(StructureHoldConfig.from_dict({**CFG, "wall_face": face, **more}), n,
                            seed=3)


@pytest.mark.parametrize("face", sorted(FACES))
def test_beam_and_distance_are_gazebos(face):
    e = env(face)
    rng = np.random.default_rng(0)
    pos = np.column_stack([rng.uniform(-3.0, -1.0, 64), rng.uniform(-2.0, 2.0, 64),
                           np.full(64, 2.0)])
    yaw = rng.uniform(-0.4, 0.4, 64)
    s = e.sim.state
    s.pos[:] = torch.as_tensor(pos)
    s.quat[:] = torch.as_tensor(np.column_stack(
        [np.cos(yaw / 2), 0 * yaw, 0 * yaw, np.sin(yaw / 2)]))
    gap, beam, at = e.gap().numpy(), e._beam_to_face().numpy(), e.face_at.numpy()
    for i in range(64):
        point = (0.0, float(at[i]), 0.0)
        surface = Surface(np.array(point), np.array([1.0, 0.0, 0.0]), np.array(FACES[face]))
        assert gap[i] == pytest.approx(surface.distance(pos[i:i + 1])[0], abs=1e-4)
        r = Rangefinder(wall_point=point, normal_toward=(1.0, 0.0, 0.0), face=FACES[face])
        x = np.array([np.cos(yaw[i]), np.sin(yaw[i]), 0.0])
        want = r._to_face(pos[i], x, np.array([1.0, 0.0, 0.0]), -pos[i, 0])
        assert beam[i] == pytest.approx(np.inf if want is None else want, abs=1e-3)


def test_the_pass_crosses_the_middle_of_the_face():
    e = env("wall_column")
    start = -e.hold_point[:, 1] + e.face_at
    way = -e.passes.dir[:, 0, 1]
    assert torch.allclose(start * way, torch.full_like(way, -2.5), atol=0.7)  # start scatter
    end = start + 5.0 * way
    assert bool(((start * end) < 0).all())


def test_touching_a_column_is_a_contact_the_wall_plane_does_not_show():
    e = env("wall_column", wall_face_from_m=0.0, surface_pass={"prob": 0.0},
            hold_distance=0.8)
    # 0.8 m off the wall is 0.3 m off the column: every episode starts in contact.
    assert float(e.clearance().min()) > 0.4
    assert bool((e.gap() < 0.4).any())


def test_a_flat_wall_is_untouched():
    a = env(None, wall_face_from_m=0.0)
    assert a.face is None and torch.equal(a.gap(), a.clearance())


def test_an_unknown_face_is_refused():
    with pytest.raises(ValueError):
        StructureHoldConfig.from_dict({"wall_face": "round"})
