"""The centre filter (envs/route_follow/centre.py): what it takes out, and what must not move it."""

from __future__ import annotations

import math

import pytest

torch = pytest.importorskip("torch")

from envs.route_follow import OBS, RouteFollowConfig, RouteFollowEnv  # noqa: E402
from envs.route_follow.centre import CentreFilter  # noqa: E402
from envs.route_follow.config import CentreInput  # noqa: E402

DT = 0.05
HALF = 1.5  # half the passage's width and height


class Passage:
    """One drone in a straight passage along x, read by perfect beams."""

    def __init__(self, turn: float = math.pi, left: float = 100.0, half: float = math.inf):
        self.f = CentreFilter(CentreInput(enabled=True), 1, torch.device("cpu"), torch.float32)
        self.true, self.drift = torch.zeros(3), torch.zeros(3)
        self.turn, self.left, self.half = turn, left, half

    def fly(self, seconds: float, speed: float = 1.0, **beams: float) -> torch.Tensor:
        """Fly on and return the error left in the corrected position. ``beams`` replace a
        reading (forward, left, right, up, down)."""
        names = ("forward", "left", "right", "up", "down")
        for _ in range(round(seconds / DT)):
            self.true[0] += speed * DT
            y, z = float(self.true[1]), float(self.true[2])
            r = dict(zip(names, (math.inf, HALF - y, HALF + y, HALF - z, HALF + z), strict=True))
            r |= beams
            est = self.true + self.drift
            line = torch.tensor([float(self.true[0]), 0.0, 0.0])
            reading = torch.tensor([[r[k] for k in names]])
            self.f.update(DT, torch.tensor([speed * DT]), est[None], line[None],
                          torch.eye(3)[None], torch.tensor([self.half]),
                          torch.tensor([self.left]), torch.tensor([self.turn]),
                          torch.eye(3)[None], reading, reading < 8.0)
        return self.drift + self.f.offset[0]


def test_a_drifted_estimate_comes_back_to_the_middle():
    p = Passage()
    p.fly(3.0)
    p.drift = torch.tensor([0.0, 1.2, -0.3])
    left = p.fly(5.0)
    assert left[1:].abs().max() < 0.02
    assert left[0] == 0.0  # how far along it is, two side walls cannot say


def test_where_the_drone_is_does_not_matter():
    p = Passage()
    p.true = torch.tensor([0.0, 0.6, 0.0])
    p.fly(3.0)
    p.drift = torch.tensor([0.0, -0.8, 0.0])
    assert p.fly(5.0)[1:].abs().max() < 0.02


def test_an_estimate_that_starts_off_is_put_right_at_once():
    p = Passage()
    p.drift = torch.tensor([0.0, 0.2, 0.45])  # EKF2's height after a take-off in Gazebo
    assert p.fly(3.0, speed=0.0)[1:].abs().max() < 0.02
    p = Passage()  # in the mouth of a side passage: the near wall is the one to keep to
    assert p.fly(3.0, speed=0.0, left=5.0).abs().max() < 0.02


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_side_passage_moves_nothing(side):
    p = Passage()
    p.fly(3.0)
    # As long as a side passage is wide, whether its end is seen or not.
    assert p.fly(1.5, **{side: 6.0}).abs().max() < 0.02
    assert p.fly(1.5, **{side: math.inf}).abs().max() < 0.02
    # And drift the other wall shows is still taken out, on the side it is safe to.
    p.drift = torch.tensor([0.0, 0.5 if side == "left" else -0.5, 0.0])
    assert p.fly(3.0, **{side: 6.0})[1].abs() < 0.05


def test_something_standing_on_one_side_moves_nothing_at_first():
    p = Passage()
    p.fly(3.0)
    assert p.fly(0.8, left=0.8).abs().max() < 0.02


def test_a_passage_that_stays_wider_is_believed():
    p = Passage()
    p.fly(20.0)
    p.fly(4.5, left=2.5, right=2.5)  # a chamber: not yet
    assert float(p.f.width[0, 0]) == pytest.approx(3.0)
    p.fly(1.0, left=2.5, right=2.5)
    assert float(p.f.width[0, 0]) == pytest.approx(5.0, abs=0.05)


def test_one_stray_reading_moves_nothing():
    p = Passage()
    p.fly(3.0)
    for _ in range(5):
        p.fly(DT, left=0.3, right=0.2, forward=0.4)
        assert p.fly(0.3).abs().max() < 1e-3


def test_the_end_wall_comes_no_nearer_than_the_route_allows():
    # The route ends 2 m on by the estimate; the wall is 2.3 m ahead, where 3.5 m are due.
    p = Passage(left=100.0)
    p.fly(3.0)
    p.left = 2.0
    along = float(p.fly(4.0, speed=0.0, forward=2.3)[0])
    assert along == pytest.approx(1.2 - 0.2, abs=0.03)  # less the slack
    # A wall further off than that says nothing.
    p = Passage()
    p.fly(3.0)
    p.left = 2.0
    assert float(p.fly(4.0, speed=0.0, forward=5.0)[0]) == 0.0


@pytest.mark.parametrize("turn,beside", [(90.0, "left"), (-90.0, "right")])
def test_a_turn_that_has_not_opened_yet_is_still_ahead(turn, beside):
    p = Passage()
    p.fly(3.0)
    p.turn, p.left, p.half = math.radians(turn), 0.5, 0.0
    # Half a metre short of a square turn the passage has been open for a metre.
    assert float(p.fly(3.0, speed=0.0)[0]) == pytest.approx(-(1.0 - 0.2), abs=0.03)
    p.fly(0.2, speed=0.0, **{beside: 6.0})
    p.f.offset[:] = 0.0
    assert float(p.fly(3.0, speed=0.0, **{beside: 6.0})[0]) == 0.0


def test_out_in_the_open_it_lets_go():
    p = Passage()
    p.fly(3.0)
    p.drift = torch.tensor([0.0, 1.0, 0.0])
    p.fly(5.0)
    nothing = dict(left=math.inf, right=math.inf, up=math.inf)
    assert p.fly(1.0, **nothing)[1].abs() < 0.05
    assert p.fly(30.0, **nothing)[1] > 0.9
    # Beams that are all silent are a fault, not the sky: it holds what it had.
    p = Passage()
    p.fly(3.0)
    p.drift = torch.tensor([0.0, 1.0, 0.0])
    p.fly(5.0)
    assert p.fly(30.0, **nothing, down=math.inf)[1].abs() < 0.02


def test_out_in_the_open_the_ground_comes_no_nearer_than_the_floor_did():
    outside = {"left": math.inf, "right": math.inf, "up": math.inf}
    p = Passage()
    p.fly(5.0)
    p.fly(2.0, **outside)
    # The estimate steps 0.9 m up, and the drone that follows it is 0.9 m too low.
    p.true, p.drift = p.true - torch.tensor([0.0, 0.0, 0.9]), torch.tensor([0.0, 0.0, 0.9])
    assert 0.1 < float(p.fly(3.0, **outside)[2]) < 0.3
    # The other way it only flies higher, and ground that falls away looks the same.
    p = Passage()
    p.fly(5.0)
    assert p.fly(5.0, **outside, down=3.0).abs().max() < 0.02


def test_the_env_feeds_it_and_the_policy_sees_it():
    base = {"airframe": "gz_x500_sitl", "episode_length_s": 12.0,
            "ranges": {"present_prob": 1.0}, "route": {"tunnel_prob": 1.0}}
    env = RouteFollowEnv(RouteFollowConfig.from_dict({**base, "centre": {"enabled": True}}), 4)
    env.centre.offset[:] = torch.tensor([0.1, 0.2, 0.3])
    env._observe()
    seen = env.from_route(env.obs_buf[:, OBS["pos_err"]])
    want = env.estimate_pos + env.centre.offset - env.target_pos
    torch.testing.assert_close(seen, want, atol=1e-5, rtol=0)
    env.reset_envs(torch.arange(4))
    assert float(env.centre.offset.abs().max()) == 0.0
    assert RouteFollowEnv(RouteFollowConfig.from_dict(base), 4).centre is None
    # Without rangefinders there is nothing for it to read.
    none = {**base, "ranges": {"present_prob": 0.0}, "centre": {"enabled": True}}
    assert RouteFollowEnv(RouteFollowConfig.from_dict(none), 4).centre is None
