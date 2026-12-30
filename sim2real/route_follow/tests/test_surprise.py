"""Random flights: the same draws as the mock's, handed to Gazebo's own faults."""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from envs.route_follow.surprise import NAMES, SurpriseConfig
from sim2real.estimate_bridge.config import EstimateProfile, load_profile
from sim2real.estimate_bridge.field_faults import FieldFaultInjector
from sim2real.route_follow import observe
from sim2real.route_follow.surprise import (
    ROUTE_AFTER_ANCHOR_S,
    ROUTE_AFTER_WORLD_S,
    load_settings,
    random_world,
    with_faults,
    with_gusts,
)
from sim2real.route_follow.world import world_sdf

V3 = Path(__file__).resolve().parents[3] / "training/policies/route_follow_v3.json"


def event(kind: str, at: float = 3.0, seconds: float = 2.0, size: float = 1.0, beam: int = 1,
          way=(0.0, 1.0, 0.0)) -> dict:
    return {"kind": kind, "at_s": at, "duration_s": seconds, "size": size,
            "direction": list(way), "beam": beam}


@pytest.mark.parametrize("seed", range(1, 25))
def test_a_random_world_can_be_flown(seed: int) -> None:
    rw = random_world(seed)
    w = rw.walls
    half = w.radius if rw.kind == "tunnel" else w.half_height
    floor = np.minimum(rw.waypoints[:-1, 2], rw.waypoints[1:, 2]) - half * w.piece_scale[
        :len(w.seg_len)]
    assert floor.min() == pytest.approx(0.0, abs=1e-9)  # the lowest floor is the ground
    line = w.point_at(np.linspace(0.0, w.length, 200))
    assert w.clearance(line).min() > 0.42  # the line itself never touches
    assert rw.takeoff_alt_m == rw.waypoints[0, 2] and w.duration < 40.05
    events = rw.events.listed()
    assert 4 <= len(events) <= 5 and {e["kind"] for e in events} <= set(NAMES)
    assert all(2.0 <= e["at_s"] <= w.duration for e in events)
    ET.fromstring(world_sdf(rw))
    again = random_world(seed)
    np.testing.assert_array_equal(again.waypoints, rw.waypoints)
    assert again.events.listed() == events


def test_the_bridge_gets_the_cameras_and_the_doors() -> None:
    base = load_profile("route_vio")
    prof = with_faults(base, [event("jump", 3.0, math.inf, 1.5), event("slide", 6.0, 4.0, 0.2),
                              event("silence", 20.0, 5.0), event("freeze", 30.0, 2.0),
                              event("door", 8.0, 5.0, 0.6, way=(-0.5, 0.8, 0.0)),
                              event("blast"), event("fog")])
    assert [f.kind for f in prof.field_faults] == ["drift", "runaway", "silence", "freeze"]
    assert EstimateProfile.from_dict(json.loads(json.dumps(prof.to_dict()))) == prof
    inj = FieldFaultInjector(prof.field_faults)
    inj.start(np.zeros(3))
    seen = lambda t: inj.apply(np.zeros(3), np.ones(3), False,  # noqa: E731
                               ROUTE_AFTER_ANCHOR_S + t)
    assert np.allclose(seen(2.9)[0], 0.0)
    assert np.allclose(seen(3.2)[0], [0.0, 1.5, 0.0])
    assert np.allclose(seen(8.0)[1], [1.0, 1.2, 1.0])  # it sees itself slide, too
    assert np.allclose(seen(12.0)[0], [0.0, 2.3, 0.0], atol=0.01)
    assert seen(21.0)[2] and not seen(26.0)[2]
    doors = prof.doors.building(1)
    high = lambda t: doors.height_error_m(ROUTE_AFTER_ANCHOR_S + t)  # noqa: E731
    assert high(7.9) == 0.0
    assert high(12.0) == pytest.approx(-0.6, abs=0.01)
    assert high(20.0) == pytest.approx(0.0, abs=0.01)


def test_blasts_and_knocks_are_gusts_on_the_worlds_clock() -> None:
    rw = next(w for w in map(random_world, range(1, 60))
              if {"blast", "knock"} <= {e["kind"] for e in w.events.listed()})
    calm = rw.wind()
    air = with_gusts(calm, rw.events)
    hits = [e for e in rw.events.listed() if e["kind"] in ("blast", "knock")]
    n = calm.gust_start.shape[1]
    assert air.gust_start.shape == (1, n + len(hits)) == air.gust_wind.shape[:2]
    np.testing.assert_allclose(sorted(air.gust_start[0, n:]),
                               [ROUTE_AFTER_WORLD_S + e["at_s"] for e in hits])
    np.testing.assert_array_equal(air.gust_wind[:, :n], calm.gust_wind)
    lo, hi = load_settings().disturbance.gust_start
    assert np.all(calm.gust_start >= ROUTE_AFTER_WORLD_S + lo)
    assert np.all(calm.gust_start <= ROUTE_AFTER_WORLD_S + hi)


def test_the_rangefinders_fail_as_in_the_mock() -> None:
    torch = pytest.importorskip("torch")
    from envs.route_follow.surprise import Surprises

    events = [event("beam_dead", 1.0, math.inf, 1.0, 0), event("beam_stuck", 2.0, 6.0, 1.0, 1),
              event("beam_block", 3.0, 3.0, 0.4, 2), event("beam_long", 2.5, 4.0, 1.3, 2),
              event("beam_long", 4.0, 5.0, 0.7, 3)]
    s = Surprises(SurpriseConfig(events=(5, 5)), 1, 1, torch.device("cpu"), torch.float64)
    for j, e in enumerate(events):
        s.kind[0, j], s.beam[0, j] = NAMES.index(e["kind"]), e["beam"]
        s.at[0, j], s.duration[0, j], s.size[0, j] = e["at_s"], e["duration_s"], e["size"]
    ours = observe.BeamFaults(events)
    rng = np.random.default_rng(0)
    for t in np.arange(0.0, 11.0, 0.05):
        r = rng.uniform(0.5, 4.0, 5)
        want = s.beams(torch.as_tensor(r)[None], torch.tensor([t], dtype=torch.float64))[0]
        np.testing.assert_allclose(ours(r, t), want.numpy())
    assert ours(np.ones(5), 0.5).tolist() == [1.0] * 5


def test_a_beam_that_hangs_is_not_used() -> None:
    cfg = json.loads(V3.read_text())["env_cfg"]["ranges"] | {"outlier_prob": 0.0}
    world = random_world(101)
    beams = observe.Beams(world.walls, cfg, 1, events=[event("beam_stuck", 1.0, 2.0, 1.0, 1)])
    at = world.walls.point_at(1.0)
    ok = {round(t, 2): beams.sample(at, np.array([1.0, 0.0, 0.0, 0.0]), t)[1].tolist()
          for t in np.arange(0.0, 4.0, 0.05)}
    hung = [t for t, good in ok.items() if not good[1]]
    assert 1.25 < min(hung) < 1.45 and 2.9 < max(hung) < 3.05
    assert all(good[2] for good in ok.values())


def test_fog_loses_as_many_readings_as_it_says() -> None:
    fog = observe.BeamFaults([event("fog", 0.0, 1e9, 0.6)])
    r = np.array([fog(np.full(5, 2.0), t) for t in range(1000)])
    assert np.isinf(r).mean() == pytest.approx(0.6, abs=0.03)
    seen = r[np.isfinite(r)]
    assert (seen < 2.0).mean() == pytest.approx(observe.FOG_SHORT, abs=0.03)
