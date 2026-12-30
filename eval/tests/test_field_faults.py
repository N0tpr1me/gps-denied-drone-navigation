import json
import re
from pathlib import Path

import numpy as np
import pytest
import yaml

from eval.field_faults import CONTACT_M, SLAB_M, score_run, table, wall_clearance
from sim2real.estimate_bridge.bridge import TraceWriter
from sim2real.estimate_bridge.config import load_profile
from sim2real.gazebo import scenario
from sim2real.gazebo.scenario import load_scenario


def fake_run(tmp_path, runner="hold", toward_wall_mps=0.0, trip=True):
    """A run folder as run_gazebo / run_estimate leave it: 1 m from the wall1m wall (x = 0,
    normal +x), engaged at 10 s, the field fault 20 s later; after it the truth walks toward
    the wall at ``toward_wall_mps``."""
    prof = load_profile("field_drift_at_engage")
    run = tmp_path / f"20261101_sitl_{'hold' if runner == 'hold' else 'estimate'}_x"
    run.mkdir()
    (run / "config.yaml").write_text(yaml.safe_dump(
        {"scenario": "wall1m_wind_4ms", "profile": prof.to_dict()}))
    (run / "estimate_verify.json").write_text(json.dumps({"anchor_t": 10.0}))
    if runner == "hold":
        lines = ["WARN  [structure_hold] Structure Hold: engage refused: landed",
                 "WARN  [structure_hold] watchdog refusal: landed, handing back"]
        if trip:
            lines.append("WARN  [structure_hold] Structure Hold: watchdog trip: position_error,"
                         " handing back")
        (run / "px4.log").write_text("\n".join(lines) + "\n")
    bridge = prof.bridge()
    w = TraceWriter(run / "estimate_trace.csv")
    for k in range(int(70.0 / 0.02)):
        t = 0.02 * k
        z = min(t, 2.5)
        x = -1.0 + toward_wall_mps * max(0.0, t - 30.0)
        w.write(bridge.update(t, [x, 0.0, z], engaged=t >= 10.0))
    w.close()
    return run


def test_a_vehicle_that_walks_into_the_wall_after_the_fault_is_a_contact(tmp_path):
    r = score_run(fake_run(tmp_path, toward_wall_mps=0.04))
    assert r["t_fault_s"] == pytest.approx(30.0)
    assert r["clearance_before_m"] == pytest.approx(1.0, abs=1e-6)
    assert r["min_clearance_m"] == pytest.approx(0.0, abs=0.01)  # 25 s x 4 cm/s
    assert r["contact"] and r["max_horizontal_m"] == pytest.approx(1.0, abs=0.01)
    assert r["trip"] == "position_error" and r["airborne_end"]


def test_there_is_no_wall_to_touch_past_its_ends():
    """A drone that runs away along the wall leaves it behind after 10 m (docs/surprises.md): the
    wall's plane goes on, the wall does not."""
    sc = load_scenario("wall1m_gusty_4ms")
    p = [[-1.0, 0.0, 2.5], [0.1, 9.0, 2.5], [-0.3, 10.4, 2.5], [1.7, -30.0, 2.5], [-0.3, 0.0, 6.4],
         [2.0, 0.0, 2.5]]
    assert wall_clearance(sc, np.array(p)) == pytest.approx([1.0, -0.1, 0.5, 20.035, 0.5, 1.5],
                                                            abs=1e-3)


def test_the_slab_is_the_one_in_the_world_file():
    sdf = (Path(scenario.__file__).parent / "worlds" / "wall_slab.sdf").read_text()
    wall = sdf[sdf.index('<link name="wall">'):]
    size = [float(v) for v in re.search(r"<size>(.*?)</size>", wall).group(1).split()]
    pose = [float(v) for v in re.search(r"<pose>(.*?)</pose>", wall).group(1).split()]
    assert size == list(SLAB_M) and pose[:3] == [SLAB_M[0] / 2, 0.0, SLAB_M[2] / 2]


def test_the_window_can_end_with_the_hold(tmp_path):
    r = score_run(fake_run(tmp_path, toward_wall_mps=0.04), window_s=60.0, until_s=30.0)
    assert r["window_s"] == pytest.approx(10.0, abs=0.05)  # the fault is 20 s in
    assert r["min_clearance_m"] == pytest.approx(0.6, abs=0.01) and not r["contact"]


def test_a_steady_vehicle_is_no_contact_and_stock_has_no_trip(tmp_path):
    r = score_run(fake_run(tmp_path, runner="stock"))
    assert not r["contact"] and r["min_clearance_m"] > CONTACT_M
    assert r["max_horizontal_m"] == pytest.approx(0.0, abs=1e-9)
    assert r["runner"] == "stock" and r["trip"] is None
    assert "field_drift_at_engage" in table([r])


def test_refusals_and_the_sequence_test_fault_are_not_trips(tmp_path):
    run = fake_run(tmp_path, trip=False)
    assert score_run(run)["trip"] == "none"
    with open(run / "px4.log", "a") as f:
        f.write("WARN  [structure_hold] Structure Hold: watchdog trip: test_fault, handing back\n")
    assert score_run(run)["trip"] == "none"


def test_a_profile_without_field_faults_is_refused(tmp_path):
    run = fake_run(tmp_path)
    cfg = yaml.safe_load((run / "config.yaml").read_text())
    cfg["profile"]["field_faults"] = []
    (run / "config.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError):
        score_run(run)


def test_an_anchor_that_never_fired_is_reported(tmp_path):
    run = fake_run(tmp_path)
    (run / "estimate_verify.json").write_text(json.dumps({"anchor_t": None}))
    assert "error" in score_run(run)


def test_a_trace_gap_over_the_whole_window_is_reported_not_scored(tmp_path):
    run = fake_run(tmp_path)
    path = run / "estimate_trace.csv"
    head, *rows = path.read_text().splitlines()
    kept = [r for r in rows if not (30.0 <= float(r.split(",")[1]) < 62.0)]
    path.write_text("\n".join([head, *kept]) + "\n")
    r = score_run(run)
    assert "error" in r and "no trace samples" in r["error"]


def pass_run(tmp_path, off_m=0.0, overshoot_m=0.0):
    """As ``fake_run`` on a pass profile and scenario: engaged at 10 s at y = 2.5, moving 5 m
    toward -y at 0.5 m/s from 3 s after it, ``off_m`` further from the wall from the fault on
    and ``overshoot_m`` past the end."""
    prof = load_profile("field_pass_silence")
    run = tmp_path / "20261226_sitl_hold_pass"
    run.mkdir()
    (run / "config.yaml").write_text(yaml.safe_dump(
        {"scenario": "wall1m_pass_wind_4ms", "profile": prof.to_dict()}))
    (run / "estimate_verify.json").write_text(json.dumps({"anchor_t": 10.0}))
    (run / "px4.log").write_text("")
    bridge = prof.bridge()
    w = TraceWriter(run / "estimate_trace.csv")
    for k in range(int(45.0 / 0.02)):
        t = 0.02 * k
        along = min(max(0.0, 0.5 * (t - 13.0)), 5.0 + overshoot_m)
        x = -1.0 - (off_m if t >= 18.0 else 0.0)
        w.write(bridge.update(t, [x, 2.5 - along, min(t, 2.5)], engaged=t >= 10.0))
    w.close()
    return run


def test_a_pass_is_scored_against_its_line(tmp_path):
    r = score_run(pass_run(tmp_path), window_s=20.0)
    assert r["t_fault_s"] == pytest.approx(18.0)
    assert r["max_off_path_m"] == pytest.approx(0.0, abs=1e-6)
    assert r["path_end_m"] == pytest.approx(5.0, abs=0.02)
    assert "max_off_path_m" in table([r])


def test_leaving_the_line_or_running_past_its_end_counts(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    r = score_run(pass_run(tmp_path / "a", off_m=0.4), window_s=20.0)
    assert r["max_off_path_m"] == pytest.approx(0.4, abs=1e-3)
    r = score_run(pass_run(tmp_path / "b", overshoot_m=1.0), window_s=20.0)
    assert r["max_off_path_m"] == pytest.approx(1.0, abs=0.02)
    assert r["path_end_m"] == pytest.approx(6.0, abs=0.02)


def test_a_hold_has_no_pass_numbers(tmp_path):
    r = score_run(fake_run(tmp_path))
    assert "max_off_path_m" not in r and "max_off_path_m" not in table([r])
