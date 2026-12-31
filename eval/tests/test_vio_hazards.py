"""The camera hazards (eval/vio_render/hazards.py): each does what it says to the picture, where it
says, and leaves the rest of the clean frame alone."""

from __future__ import annotations

import numpy as np
import pytest

from eval.vio_render import degrade
from eval.vio_render.camera import RigConfig, world_from_cam
from eval.vio_render.hazards import Hazards
from eval.vio_render.raster import RasterRenderer
from eval.vio_render.scene import wall_scene

RIG = RigConfig(width=160, height=120)


@pytest.fixture(scope="module")
def frame():
    scene = wall_scene(texels_per_m=64.0)
    render = RasterRenderer(scene, RIG)

    def at(y: float = 0.0):
        rot, centre = world_from_cam(RIG, 0, np.array([-1.5, y, 0.0]), np.eye(3))
        return (*render.render(rot, centre), rot, centre)

    return scene.shade(scene.quads[0]), at


def _hazards(shade: float, **cond) -> Hazards:
    c = degrade.Condition(name="x", **cond)
    assert c.has_hazards
    return Hazards(c, RIG, shade, seed=5)


def test_a_plain_condition_has_none():
    assert not degrade.Condition(name="clear").has_hazards
    assert not degrade.Condition(name="dust", dust_per_m3=2000.0).has_hazards


def test_tiles_are_blank_between_their_joints(frame):
    shade, at = frame
    rad, rng, rot, centre = at()
    out, _ = _hazards(shade, tile_m=0.2).surfaces(rad, rng, rot, centre, 0.0)
    row = out[60]
    assert np.median(np.abs(np.diff(row))) < 0.1 * np.median(np.abs(np.diff(rad[60])))
    # A joint shows, thin as it is beside a pixel of this small picture (9 mm).
    assert row.min() < 0.95 * np.median(row)


def test_water_runs_down(frame):
    shade, at = frame
    rad, rng, rot, centre = at()
    h = _hazards(shade, wet=1.0, wet_mps=(0.3,))
    dry = rad * 0.6
    a = h.surfaces(rad, rng, rot, centre, 1.0)[0] - dry
    b = h.surfaces(rad, rng, rot, centre, 1.1)[0] - dry
    # 3 cm down in 0.1 s: about 1.6 pixels at 1.5 m, and image rows count downward.
    px = 0.03 / 1.4 * RIG.fx
    shifts = range(-4, 5)
    fit = [float((a[20:80, 40:120] * b[20 + s : 80 + s, 40:120]).sum()) for s in shifts]
    assert abs(list(shifts)[int(np.argmax(fit))] - px) <= 1.0


def test_a_lamp_on_the_drone_stays_put_and_a_lamp_in_the_hall_slides(frame):
    shade, at = frame

    def peak(h, y):
        rad, rng, rot, centre = at(y)
        out, _ = h.surfaces(rad * 0, rng, rot, centre, 0.0)
        return np.unravel_index(int(np.argmax(out)), out.shape)

    own = _hazards(shade, glare=8.0, lamp_on_drone=True, lamp_m=(0.0, 0.0, 0.1))
    hall = _hazards(shade, glare=8.0, lamp_m=(-4.0, 0.0, 0.5))
    assert peak(own, 0.0) == peak(own, 0.3)
    # The drone 0.3 m to the left: the mirror image, 4 m behind the wall, moves right.
    moved = peak(hall, 0.3)[1] - peak(hall, 0.0)[1]
    assert moved == pytest.approx(0.3 / 5.4 * RIG.fx, abs=1.5)


def test_flicker_drops_the_light_and_the_exposure_follows_a_frame_late(frame):
    shade, _ = frame
    h = _hazards(shade, flicker_hz=1.0)
    start, end, share = h.drops[0]
    before, after = start - 1e-6, start + 1e-6
    assert h.light(before) == 1.0 and h.light(after) == pytest.approx(share)
    assert h.metered(after, 0.05) == pytest.approx(1.0 / share)  # set for the light just gone
    assert 0.5 < np.mean(h.drops[:, 1] - h.drops[:, 0]) / 0.225 < 1.5
    assert end > start


def test_a_person_hides_the_wall_and_walks_on(frame):
    shade, at = frame
    rad, rng, rot, centre = at()
    h = _hazards(shade, people_every_s=20.0)
    who = h.people[0]
    in_front = who["t"] + 6.0 / who["speed"]

    def seen(t):
        out, near = h.surfaces(rad, rng, rot, centre, t)
        hit = near < rng
        assert np.array_equal(out[~hit], rad[~hit])
        return np.nonzero(hit.any(0))[0], near[hit]

    cols, near = seen(in_front)
    assert cols.size > 20 and near.min() == pytest.approx(0.95, abs=0.1)  # 0.45 m off the wall
    later, _ = seen(in_front + 0.4)
    # Walking along +y is to the left in the picture.
    assert np.sign(later.mean() - cols.mean()) == -who["way"]
    assert seen(in_front + 30.0)[0].size == 0 or len(h.people) > 1


def test_smoke_is_patchy_and_drifts(frame):
    shade, at = frame
    _, rng, rot, centre = at()
    h = _hazards(shade, smoke_visibility_m=2.0)
    a = h.smoke_depth(rng, rot, centre, 0.0)
    assert a.shape == rng.shape and (a >= 0).all()
    assert a.max() <= 3.912 / 2.0 * rng.max() + 1e-3
    assert a.std() > 0.1 * a.mean()
    assert np.abs(h.smoke_depth(rng, rot, centre, 1.0) - a).mean() > 0.05 * a.mean()


def test_the_same_seed_makes_the_same_scene(frame):
    shade, at = frame
    rad, rng, rot, centre = at()
    for cond in ({"wet": 1.0}, {"people_every_s": 3.0}, {"tile_m": 0.2}):
        a, b = (_hazards(shade, **cond).surfaces(rad, rng, rot, centre, 7.0)[0] for _ in range(2))
        assert np.array_equal(a, b)
