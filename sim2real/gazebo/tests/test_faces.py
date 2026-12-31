"""Walls that are not flat (sim2real/gazebo/faces.py): one line for the world, the beam and the
score."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from eval.metrics import Surface, Trace
from eval.pass_score import pass_numbers
from sim2real.estimate_bridge.bridge import Rangefinder
from sim2real.estimate_bridge.run_estimate import first_surface
from sim2real.gazebo.faces import FACES, world_path, world_sdf
from sim2real.gazebo.scenario import load_scenario

SCENARIOS = {"pier_round_pass": "pier_round", "tank_inside_pass": "tank_inside",
             "wall_column_pass": "wall_column", "wall_ribs_pass": "wall_ribs"}


def yaw_quat(yaw: float) -> tuple[float, float, float, float]:
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def drawn(name: str) -> list[tuple[np.ndarray, float, np.ndarray]]:
    """(centre, yaw, half size) of every plate of the world on disk, seen from above."""
    links = ET.fromstring(world_path(name).read_text()).find("world").find(
        "model[@name='structure']").findall("link")
    out = []
    for link in links:
        pose = [float(v) for v in link.find("pose").text.split()]
        size = [float(v) for v in link.find("collision/geometry/box/size").text.split()]
        out.append((np.array(pose[:2]), pose[5], np.array(size[:2]) / 2))
    return out


@pytest.mark.parametrize("name", sorted(FACES))
def test_the_world_on_disk_is_the_face(name):
    assert world_path(name).read_text() == world_sdf(name), "run python -m sim2real.gazebo.faces"
    world = ET.fromstring(world_sdf(name)).find("world")
    assert world.get("name") == name
    assert "structure_hold::WindAdapter" in [p.get("name") for p in world.findall("plugin")]


@pytest.mark.parametrize("scenario", sorted(SCENARIOS))
@pytest.mark.parametrize("yaw_deg", [0.0, 7.0, -7.0])
def test_the_beam_ends_on_the_drawn_plates(scenario, yaw_deg):
    """Every reading along the pass is the distance to the nearest solid that was drawn."""
    sc = load_scenario(scenario)
    assert sc.world == SCENARIOS[scenario]
    rf = Rangefinder.for_scenario(sc)
    beam = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
    plates = drawn(sc.world)
    for y in np.arange(-3.0, 3.0, 0.0373):
        start, hits = np.array([sc.spawn.x, y]), []
        for centre, yaw, half in plates:
            turn = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
            o, d = turn @ (start - centre), turn @ beam
            with np.errstate(divide="ignore"):
                t = np.sort([(-half - o) / d, (half - o) / d], axis=0)
            if t[0].max() <= t[1].min() and t[0].max() > 0:
                hits.append(t[0].max())
        got = rf.range_m((*start, 2.5), yaw_quat(math.radians(yaw_deg)))
        if got is None:  # past the edge of the curve, where the scenario never flies
            assert not hits
        else:
            assert got == pytest.approx(min(hits), abs=2e-3), y


def test_the_distance_scored_is_to_the_nearest_piece():
    pier = first_surface(load_scenario("pier_round_pass"))
    at = np.array([[-1.0, 2.5, 2.5], [-1.0, 0.0, 2.5], [0.2, 0.0, 2.5]])
    centre = np.array([5.0, 0.0])
    want = np.linalg.norm(at[:, :2] - centre, axis=1) - 5.0
    assert pier.distance(at) == pytest.approx(want, abs=3e-3)  # the last one is inside it
    tank = first_surface(load_scenario("tank_inside_pass"))
    end = np.array([[-1.0, -3.0, 2.5]])
    assert tank.distance(end)[0] == pytest.approx(6.0 - math.hypot(5.0, 3.0), abs=3e-3)
    column = first_surface(load_scenario("wall_column_pass"))
    # Beside the column: its corner is nearer than the wall.
    assert column.distance(np.array([[-0.8, 0.9, 2.5]]))[0] == pytest.approx(math.hypot(0.3, 0.3))
    flat = first_surface(load_scenario("wall1m_wind_4ms"))
    assert flat.face is None
    assert flat.distance(at) == pytest.approx([1.0, 1.0, -0.2])


def test_a_pass_that_follows_the_face_keeps_its_distance():
    """wall_p95_m is about the face: a drone that keeps 1.5 m off a round pier scores 0 there,
    one that flies the straight line scores what the curve takes away."""
    surface = first_surface(load_scenario("pier_round_pass"))
    t = np.linspace(0.0, 10.0, 501)
    y = 2.5 - 0.5 * t
    straight = np.stack([np.full_like(t, -1.0), y, np.full_like(t, 2.5)], axis=1)
    r = 5.0 + float(surface.distance(straight[:1])[0])
    follow = np.stack([5.0 - np.sqrt(r**2 - y**2), y, np.full_like(t, 2.5)], axis=1)
    n = (1.0, 0.0, 0.0)
    flown = pass_numbers(Trace(t=t, pos=straight, pos_sp=straight), (0.0, 10.0), n, surface)
    assert flown["wall_p95_m"] == pytest.approx(0.52, abs=0.03)
    assert flown["face_min_m"] == pytest.approx(1.0, abs=0.01)
    kept = pass_numbers(Trace(t=t, pos=follow, pos_sp=straight), (0.0, 10.0), n, surface)
    assert kept["wall_p95_m"] < 0.01
    plain = pass_numbers(Trace(t=t, pos=follow, pos_sp=straight), (0.0, 10.0), n,
                         Surface((0.0, 0.0, 0.0), n))
    assert "face_min_m" not in plain


def test_the_face_survives_the_profile_s_yaml():
    rf = Rangefinder.for_scenario(load_scenario("wall_ribs_pass"))
    assert Rangefinder.from_dict(rf.to_dict()) == rf
    assert Rangefinder.for_scenario(load_scenario("wall1m_wind_4ms")).face == ()
    with pytest.raises(ValueError, match="face"):
        Rangefinder((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), face=((0.0, 0.0),))
