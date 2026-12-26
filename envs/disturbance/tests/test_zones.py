"""Wind zones along the surface (a building corner, a gap): absent by default and exactly as
before, and a zone changes the wind only inside its own stretch."""

import numpy as np
import pytest

from envs.disturbance import (
    DisturbanceConfig,
    air_velocity,
    disturbance_force,
    sample_params,
    wind_velocity,
)

# The drone stands at negative x and faces the wall along +x: its right is -y.
WALL = dict(wall_point=(0.0, 0.0, 0.0), wall_normal=(-1.0, 0.0, 0.0))
STEADY = dict(num_gusts=0, turb_sigma=0.0, mean_speed=8.0, mean_heading_deg=0.0,
              wall_floor=0.5, wall_decay=1.0)
CORNER = dict(from_m=1.0, to_m=6.0, gain=1.5, open=1.0, along=0.6, edge_m=0.1)


def air_at(right_m: float, *zones: dict) -> tuple[np.ndarray, np.ndarray]:
    p = sample_params(DisturbanceConfig(**STEADY, zones=zones), 1, seed=1, **WALL)
    pos = np.array([[-1.0, -right_m, 2.5]])
    return air_velocity(p, 2.0, pos)[0], wind_velocity(p, 2.0)[0]


def test_no_zones_draw_nothing_and_fly_the_same_air():
    cfg = DisturbanceConfig()
    with_zones = DisturbanceConfig(zones=[CORNER])
    rng_a, rng_b = np.random.default_rng(3), np.random.default_rng(3)
    a = sample_params(cfg, 16, rng_a, **WALL)
    b = sample_params(with_zones, 16, rng_b, **WALL)
    assert rng_a.bit_generator.state == rng_b.bit_generator.state
    assert a.zone_from.shape == (16, 0) and b.zone_from.shape == (16, 1)
    # 20 m to the left of the corner the wall is as it was.
    pos = np.tile([-1.0, 20.0, 2.5], (16, 1))
    np.testing.assert_allclose(disturbance_force(a, 7.5, pos, 0 * pos),
                               disturbance_force(b, 7.5, pos, 0 * pos), atol=1e-12)


def test_a_corner_opens_the_shelter_and_blows_along_the_wall():
    sheltered, wind = air_at(-3.0, CORNER)
    plain, _ = air_at(-3.0)
    np.testing.assert_allclose(sheltered, plain, atol=1e-9)
    assert sheltered[0] < 0.9 * wind[0]
    open_air, wind = air_at(3.5, CORNER)
    # 1.5 times the free wind into the wall, and 0.6 of it to the drone's right (-y).
    np.testing.assert_allclose(open_air, [1.5 * 8.0, -0.6 * 8.0, 0.0], atol=1e-9)


def test_a_gap_is_felt_between_its_edges_only():
    gap = dict(from_m=-1.0, to_m=1.0, gain=1.5, open=1.0, edge_m=0.1)
    for right_m, inside in ((-2.0, False), (0.0, True), (2.0, False)):
        air, wind = air_at(right_m, gap)
        plain, _ = air_at(right_m)
        np.testing.assert_allclose(air, 1.5 * wind if inside else plain, atol=1e-6)


def test_bad_zones_are_refused():
    with pytest.raises(ValueError, match="overlap"):
        DisturbanceConfig(zones=[CORNER, dict(from_m=5.0, to_m=7.0)])
    with pytest.raises(ValueError, match="from_m < to_m"):
        DisturbanceConfig(zones=[dict(from_m=2.0, to_m=1.0)])
    with pytest.raises(ValueError, match="open"):
        DisturbanceConfig(zones=[dict(from_m=0.0, to_m=1.0, open=1.5)])
    with pytest.raises(ValueError, match="surface"):
        sample_params(DisturbanceConfig(zones=[CORNER]), 1, seed=1)
