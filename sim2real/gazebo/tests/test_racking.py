"""The warehouse rack (sim2real/gazebo/racking.py): one pattern for the beam and for the world."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from sim2real.estimate_bridge.bridge import Rangefinder
from sim2real.gazebo.racking import FACE, WORLD, boxes, world_sdf
from sim2real.gazebo.scenario import load_scenario


def yaw_quat(yaw: float) -> tuple[float, float, float, float]:
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def test_the_world_on_disk_is_the_pattern():
    assert WORLD.read_text() == world_sdf(), "run python -m sim2real.gazebo.racking"
    world = ET.fromstring(world_sdf()).find("world")
    assert world.get("name") == "racking"
    links = world.find("model[@name='structure']").findall("link")
    assert len(links) == len(boxes())
    assert "structure_hold::WindAdapter" in [p.get("name") for p in world.findall("plugin")]


@pytest.mark.parametrize("name", ["rack_pass", "rack_pass_from_gap", "rack_hold_edge"])
@pytest.mark.parametrize("yaw_deg", [0.0, 8.0, -8.0])
def test_the_beam_ends_on_the_world_s_boxes(name, yaw_deg):
    """Every reading along the rack equals the distance to the nearest drawn solid."""
    rf = Rangefinder.for_scenario(load_scenario(name))
    assert rf.recesses == FACE
    yaw = math.radians(yaw_deg)
    beam = np.array([math.cos(yaw), math.sin(yaw)])
    solids = [((front, -b), (back, -a)) for _, a, b, front, back in boxes()]
    seen = set()
    for y in np.arange(-3.7, 3.7, 0.0137):
        start = np.array([-1.0, y])
        hits = []
        for low, high in solids:
            with np.errstate(divide="ignore"):
                t = np.sort([(np.array(low) - start) / beam, (np.array(high) - start) / beam],
                            axis=0)
            if t[0].max() <= t[1].min() and t[0].max() > 0:
                hits.append(t[0].max())
        got = rf.range_m((*start, 2.5), yaw_quat(yaw))
        if hits and min(hits) < 3.0:
            assert got == pytest.approx(min(hits), abs=1e-6), y
        else:  # through the empty bay: nothing drawn there, the beam ends 3.5 m behind
            assert got > 3.0
        seen.add(round(got, 1))
    assert len(seen) > 4


def test_the_pattern_survives_the_profile_s_yaml():
    rf = Rangefinder.for_scenario(load_scenario("rack_pass"))
    assert Rangefinder.from_dict(rf.to_dict()) == rf
    assert Rangefinder.for_scenario(load_scenario("wall1m_wind_4ms")).recesses == ()
    with pytest.raises(ValueError, match="recess"):
        Rangefinder((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), recesses=((1.0, 0.5, 1.0),))
