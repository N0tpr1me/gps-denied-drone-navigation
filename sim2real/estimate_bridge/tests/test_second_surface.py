"""What a hold is scored against besides the wall: a deck is a surface, a wake is not."""

from sim2real.estimate_bridge.run_estimate import second_surface
from sim2real.gazebo.scenario import load_scenario
from sim2real.px4 import run_gazebo


def test_a_wake_is_not_a_surface_to_touch() -> None:
    assert second_surface(load_scenario("bridge_gap_7ms")) is None
    assert second_surface(load_scenario("wall1m_wind_4ms")) is None


def test_a_deck_is_one() -> None:
    deck = second_surface(load_scenario("deck_open_8ms_flow"))
    assert deck is not None and deck.normal[2] > 0.0  # overhead


def test_the_hold_runner_scores_the_same_way() -> None:
    # It built its own until 2026-12-26, and called every hold between two bridges a crash.
    assert run_gazebo.second_surface is second_surface
