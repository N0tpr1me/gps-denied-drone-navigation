"""The places made of boxes (scenes.py) and the route files that fly through them."""

from __future__ import annotations

import numpy as np
import pytest

from sim2real.route_follow.observe import pack, unpack
from sim2real.route_follow.scenes import SCENES, Boxes, stair_route
from sim2real.route_follow.walls import turn_dwell
from sim2real.route_follow.world import load_route_world, route_world_from_dict

PLACES = ("warehouse_aisles", "under_bridge", "stairwell")


def test_distance_to_a_box_and_to_a_ramp() -> None:
    b = Boxes()
    b.span((0.0, 2.0), (-1.0, 1.0), (0.0, 1.0))
    s = b.solids()
    np.testing.assert_allclose(
        s.distance(np.array([[3.0, 0.0, 0.5], [5.0, 5.0, 0.5], [1.0, 0.0, 0.9]])),
        [1.0, 5.0, -0.1])
    b = Boxes()
    b.ramp((0.0, 0.0, 0.0), (4.0, 0.0, 3.0), 2.0, 0.2)
    top = np.array([2.0, 0.0, 1.5])
    up = np.array([-0.6, 0.0, 0.8])
    d = b.solids().distance(np.stack([top + 0.5 * up, top - 0.7 * up, top - 0.05 * up]))
    np.testing.assert_allclose(d, [0.5, 0.5, -0.05], atol=1e-9)


@pytest.mark.parametrize("name", PLACES)
def test_the_whole_line_has_room(name: str) -> None:
    """The drawn line itself keeps 0.7 m from everything: the drone has something to lose."""
    w = load_route_world(name).walls
    s = np.linspace(0.0, w.length, 400)
    assert w.clearance(w.point_at(s)).min() > 0.7


def test_an_empty_bay_shows_the_next_aisle() -> None:
    w = load_route_world("warehouse_aisles").walls
    # Beside the drone the shelf is full or empty; the walls are its goods, or nothing.
    sides = np.array([w.clearance(np.array([x, 1.2, 2.7])) for x in np.arange(3.0, 18.0, 0.3)])
    assert sides.max() > 0.2 and sides.min() < 0


def test_the_stairwell_file_is_the_stairs() -> None:
    rw = load_route_world("stairwell")
    np.testing.assert_allclose(rw.waypoints, stair_route())
    # The turns on the landings are made at rest: the legs beside them are under 2 m.
    rest = turn_dwell(rw.waypoints)
    np.testing.assert_allclose(rest[[3, 4]], 2.0)


def test_solids_reach_the_policy_file(tmp_path) -> None:
    rw = load_route_world("under_bridge")
    path = tmp_path / "policy.npz"
    net = {"mean": np.zeros(1), "std": np.ones(1), "layers": []}
    pack(path, rw.routes, net, {}, rw.open_from, rw.solids)
    walls = unpack(path)[0]
    pos = np.array([[5.0, 1.0, 6.0], [22.0, -3.0, 3.0], [30.0, -9.0, 4.0]])
    np.testing.assert_allclose(walls.clearance(pos), rw.walls.clearance(pos))


def test_a_scene_goes_with_kind_open() -> None:
    line = [[0, 0, 2.0], [5, 0, 2.0]]
    with pytest.raises(ValueError, match="scene"):
        route_world_from_dict({"name": "x", "kind": "open", "waypoints": line})
    with pytest.raises(ValueError, match="scene"):
        route_world_from_dict({"name": "x", "kind": "tunnel", "scene": "bridge",
                               "waypoints": line})
    assert set(SCENES) == {"warehouse", "bridge", "stairwell"}


def test_events_in_a_route_file() -> None:
    fog = load_route_world("pipe_steep").events.listed()
    assert [e["kind"] for e in fog] == ["fog"] and fog[0]["size"] == pytest.approx(0.25)
    with pytest.raises(ValueError, match="event"):
        route_world_from_dict({"name": "x", "waypoints": [[0, 0, 2.0], [5, 0, 2.0]],
                               "events": [{"kind": "fog", "when": 3}]})
