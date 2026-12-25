"""The whole-job flight: its clock, the stock path, and the score on true position."""

import numpy as np
import pytest

from eval.metrics import Surface, Trace
from sim2real.gazebo.scenario import Job, Leg, load_scenario
from sim2real.px4.run_job import closest_after, leg_vector, score, table

pytest.importorskip("pymavlink")

from sim2real.px4.job_flight import parse_args, path_setpoint, plan  # noqa: E402

LEGS = ["right:5", "up:1", "left:5", "up:1", "right:5"]
WALL = Surface([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])


def the_plan():
    return plan(LEGS, 0.5, settle_s=3.0, photo_s=8.0, pause_s=2.0, release_s=3.0)


def test_the_plan_runs_leg_after_leg():
    legs = the_plan()
    first, step = legs[0], legs[1]
    assert (first.engage_s, first.start_s, first.stop_s, first.end_s) == (0.0, 3.0, 14.0, 22.0)
    assert step.engage_s == 25.0 and step.end_s == pytest.approx(25.0 + 3.0 + 3.0 + 2.0)
    assert [leg.signed_m for leg in legs] == [5.0, 1.0, -5.0, 1.0, 5.0]
    with pytest.raises(ValueError, match="bad leg"):
        plan(["along:5"], 0.5, 3.0, 8.0, 2.0, 3.0)


def test_the_stock_path_is_one_line_through_the_whole_job():
    legs = the_plan()
    p0 = (2.5, -1.0, -1.5)
    yaw = np.pi / 2  # east, as the drone faces the wall: its right is south
    t = np.arange(0.0, legs[-1].end_s, 0.02)
    path = np.array([path_setpoint(x, legs, p0, yaw, 0.5)[0] for x in t])
    assert np.linalg.norm(np.diff(path, axis=0), axis=1).max() <= 0.5 * 0.02 + 1e-6
    assert path[-1] == pytest.approx([-2.5, -1.0, -3.5], abs=1e-6)
    at_second = path_setpoint(legs[2].engage_s, legs, p0, yaw, 0.5)
    assert at_second[0] == pytest.approx([-2.5, -1.0, -2.5]) and at_second[1] == [0.0, 0.0, 0.0]


def test_the_scenario_and_the_flight_script_agree():
    sc = load_scenario("wall1m_job_wind_4ms")
    args = parse_args(["--out", "x", "--controller", "hold", *sc.job.flight_args()])
    legs = plan(args.legs, args.speed, args.settle_s, args.photo_s, args.pause_s, args.release_s)
    assert [leg.signed_m for leg in legs] == [leg.signed_m for leg in sc.job.legs]
    assert args.engage_at_boot_s == sc.job.engage_at_s
    # The hover the wind is drawn for covers the job, and the top row stays under the slab.
    assert sc.hover.hover_s >= legs[-1].end_s
    top = sc.hover.altitude + sum(leg.length_m for leg in sc.job.legs if leg.up)
    assert top <= 4.0


def test_a_leg_is_checked():
    with pytest.raises(ValueError):
        Leg("along", 1.0)
    with pytest.raises(ValueError):
        Leg("right", 11.0)
    with pytest.raises(ValueError):
        Job(legs=())


def test_right_is_the_drones_right_facing_the_wall():
    assert leg_vector("right", [1.0, 0.0, 0.0]) == pytest.approx([0.0, -1.0, 0.0])
    assert leg_vector("left", [0.0, 1.0, 0.0]) == pytest.approx([-1.0, 0.0, 0.0])
    assert leg_vector("up", [1.0, 0.0, 0.0]) == pytest.approx([0.0, 0.0, 1.0])


def flown(drift_per_leg: float = 0.0):
    """A drone that flies the plan on truth, 10 s after the log starts, then lands."""
    legs = the_plan()
    t0 = 10.0
    t = np.arange(0.0, t0 + legs[-1].end_s + 15.0, 0.02)
    pos = np.zeros((len(t), 3))
    for i, x in enumerate(t):
        ned = path_setpoint(max(x - t0, 0.0), legs, (2.5, -1.0, -1.5), np.pi / 2, 0.5)[0]
        pos[i] = [ned[1], ned[0], -ned[2]]
        pos[i, 0] += drift_per_leg * sum(x - t0 >= leg.engage_s for leg in legs[1:])
    up = np.clip(t / 5.0, 0.0, 1.0)  # climbs in the first 5 s
    pos[:, 2] *= up
    t_land = t0 + legs[-1].end_s + 3.0
    down = np.clip((t - t_land) / 7.0, 0.0, 1.0)
    pos[:, 2] *= 1.0 - down
    rows = [{"direction": leg.direction, "done": True, "engage_s": t0 + leg.engage_s,
             "start_s": t0 + leg.start_s, "stop_s": t0 + leg.stop_s, "end_s": t0 + leg.end_s}
            for leg in legs]
    trace = Trace(t=t, pos=pos, pos_sp=np.zeros(3))
    return trace, rows, t_land, t_land + 7.0


def job() -> Job:
    return load_scenario("wall1m_job_wind_4ms").job


def test_a_perfect_job_scores_zero():
    trace, legs, t_land, t_down = flown()
    row = score(trace, job(), legs, t_land, t_down, WALL)
    assert row["legs_done"] == 5 and not row["contact"]
    assert row["closest_m"] == row["land_closest_m"] == row["standoff_at_engage_m"] == 1.0
    assert row["wall_p95_m"] == 0.0 and row["wall_p95_by_pass_m"] == [0.0, 0.0, 0.0]
    assert row["photo_miss_max_m"] == pytest.approx(0.0, abs=1e-3)
    assert row["join_move_max_m"] == pytest.approx(0.0, abs=1e-3)
    assert "right" not in table([{**row, "run": "x", "seed": 1, "controller": "hold"}])


def test_a_drone_that_ends_further_off_at_each_engage_shows():
    trace, legs, t_land, t_down = flown(drift_per_leg=-0.1)
    row = score(trace, job(), legs, t_land, t_down, WALL)
    assert row["wall_p95_by_pass_m"] == pytest.approx([0.0, 0.2, 0.4], abs=1e-6)
    assert row["photo_miss_max_m"] == pytest.approx(0.4, abs=2e-3)
    assert row["closest_m"] == 1.0


def test_a_job_cut_short_is_scored_up_to_there():
    trace, legs, t_land, t_down = flown()
    legs = legs[:3]
    legs[2] = {"direction": "left", "done": False, "engage_s": legs[2]["engage_s"],
               "end_s": legs[2]["engage_s"] + 6.0}
    row = score(trace, job(), legs, t_land, t_down, WALL)
    assert row["legs_done"] == 2 and len(row["wall_p95_by_pass_m"]) == 2


def test_a_crashed_flight_still_says_how_close_it_came():
    t = np.arange(0.0, 20.0, 0.1)
    x = np.where(t < 10.0, -1.0, np.interp(t, [10.0, 12.0], [-1.0, -0.3]))
    z = np.where(t < 2.0, 0.0, np.where(t < 13.0, 2.5, 0.05))  # up, then down on the ground
    x = np.where(t > 13.0, 5.0, x)  # slid past the wall: on the ground, so not counted
    pos = np.stack([x, np.zeros_like(t), z], axis=1)
    trace = Trace(t=t, pos=pos, pos_sp=np.zeros(3))
    assert closest_after(trace, 3.0, WALL) == {"closest_m": 0.3, "contact": True}
    row = {"run": "r", "seed": 3, "error": "TimeoutError", "closest_m": 0.3}
    assert "not finished, closest 0.3 m" in table([row])
