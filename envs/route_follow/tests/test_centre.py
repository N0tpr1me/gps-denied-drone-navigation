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
        self.turn, self.left, self.half, self.silent = turn, left, half, False
        self.wall, self.end = math.inf, math.nan  # where a wall ahead and the segment's end are
        self.nose = 0.0  # up, rad

    def fly(self, seconds: float, speed: float = 1.0, **beams: float) -> torch.Tensor:
        """Fly on and return the error left in the corrected position. ``beams`` replace a
        reading (forward, left, right, up, down)."""
        names = ("forward", "left", "right", "up", "down")
        for _ in range(round(seconds / DT)):
            self.true[0] += speed * DT
            y, z = float(self.true[1]), float(self.true[2])
            sin, cos = math.sin(self.nose), math.cos(self.nose)
            roof = (HALF - z if sin > 0 else HALF + z) / max(abs(sin), 1e-6)
            r = dict(zip(names, (min((self.wall - float(self.true[0])) / cos, roof), HALF - y,
                                 HALF + y, (HALF - z) / cos, (HALF + z) / cos), strict=True))
            r |= beams
            body = torch.tensor([[cos, 0.0, -sin], [0.0, 1.0, 0.0], [sin, 0.0, cos]])
            est = self.true + self.drift
            line = torch.tensor([float(self.true[0]), 0.0, 0.0])
            reading = torch.tensor([[r[k] for k in names]])
            left = self.left if math.isnan(self.end) else self.end - float(self.true[0])
            self.f.update(DT, torch.tensor([speed * DT]), est[None], line[None],
                          torch.eye(3)[None], torch.tensor([[self.half, math.inf]]),
                          torch.tensor([left]), torch.tensor([self.turn]),
                          body[None], reading, reading < 8.0,
                          torch.tensor([self.silent]))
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


@pytest.mark.parametrize("empty", ["left", "right"])
def test_an_aisle_entered_beside_an_empty_bay(empty):
    """From an open floor, where only the nearer wall gives a width, into an aisle 1.7 m wide
    whose rack has an empty bay on one side: the wall the drone does see is the aisle's, not
    a hall's a metre out of place (Gazebo, warehouse seed 7: 0.9 m off, into the rack)."""
    full = "left" if empty == "right" else "right"
    p = Passage()
    p.fly(3.0, **{empty: 6.4, full: 2.2})
    assert p.fly(1.5, **{empty: 5.0, full: 0.85}).abs().max() < 0.02
    p.fly(6.0, left=0.85, right=0.85)
    assert float(p.f.width[0, 0]) == pytest.approx(1.7, abs=0.05)
    p.drift = torch.tensor([0.0, 0.4, 0.0])  # and drift is still taken out in there
    assert p.fly(5.0, left=0.85, right=0.85)[1].abs() < 0.02


@pytest.mark.parametrize("beam", ["right", "up", "down"])
def test_a_passage_that_opens_to_one_side_only_moves_nothing(beam):
    """The route runs down the middle: a long chamber on one side, or a beam that reads too far
    for a while (glass, water), is no reason to go and fly in the middle of the two."""
    p = Passage()
    p.fly(3.0)
    assert p.fly(9.0, **{beam: HALF + 2.3}).abs().max() < 0.02
    # Right again only when the drone has come to rest: what was seen before is not believed on
    # the strength of readings that say otherwise (Gazebo, random seed 3: 1 m short of the end).
    p.fly(1.0, speed=0.0, **{beam: HALF + 2.3})
    assert p.fly(3.0, speed=0.0).abs().max() < 0.02
    assert p.f.width[0].tolist() == pytest.approx([2 * HALF] * 2, abs=0.05)


def test_one_stray_reading_moves_nothing():
    p = Passage()
    p.fly(3.0)
    for _ in range(5):
        p.fly(DT, left=0.3, right=0.2, forward=0.4)
        assert p.fly(0.3).abs().max() < 1e-3


def test_the_end_wall_comes_no_nearer_than_the_route_allows():
    # The route ends 5 m on by the estimate; the wall is 5.3 m ahead, where 6.5 m are due.
    p = Passage()
    p.fly(3.0)
    p.end, p.wall = 8.0, 8.3
    along = float(p.fly(3.0)[0])
    assert along == pytest.approx(1.2 - 0.2, abs=0.06)  # less the slack
    # A wall further off than that says nothing: the tunnel may go on.
    p = Passage()
    p.fly(3.0)
    p.end, p.wall = 8.0, 10.5
    assert float(p.fly(3.0)[0]) == 0.0


def test_a_turn_whose_far_wall_is_too_far_off_is_further_on():
    p = Passage(turn=math.pi / 2)
    p.fly(3.0)
    p.end, p.wall = 8.0, 10.5  # due at 9.5
    assert float(p.fly(3.0)[0]) == pytest.approx(-(1.0 - 0.2), abs=0.06)


def test_a_turn_at_the_end_of_a_narrow_stretch_is_no_further_on():
    """Its far wall stands as far out as the passage was wide before (found in Gazebo, a mine
    drift: the drone turned 0.4 m late, docs/surprises.md)."""
    p = Passage(turn=math.radians(60.0))
    p.end = 20.0
    p.wall = p.end + HALF / math.sin(p.turn)
    p.fly(8.0)
    assert abs(float(p.fly(8.0, left=0.7 * HALF, right=0.7 * HALF)[0])) < 0.02


def test_a_forward_beam_that_hangs_moves_nothing():
    p = Passage()
    p.fly(3.0)
    p.end = 8.0
    assert p.fly(4.0, forward=1.0).abs().max() < 1e-3
    p = Passage()  # nor does one with something half way in front of it
    p.fly(3.0)
    p.end = 12.5
    for _ in range(120):
        p.fly(DT, forward=0.5 * (14.0 - float(p.true[0])))
    assert p.fly(DT, forward=2.0).abs().max() < 1e-3


def test_with_a_camera_that_slides_away_the_speed_is_put_right_too():
    """0.24 m/s for eight seconds (Gazebo, random seed 10), and then it holds still again."""
    p = Passage()
    p.fly(3.0)
    slide = torch.tensor([0.0, 0.24, 0.0])
    for _ in range(round(8.0 / DT)):
        p.drift += slide * DT
        p.fly(DT)
    assert p.f.rate[0, 1] == pytest.approx(-0.24, abs=0.03)
    assert p.fly(DT).abs().max() < 0.06
    p.fly(3.0)
    assert p.f.rate.abs().max() < 0.02 and p.fly(DT).abs().max() < 0.02
    # A correction of the place alone is no speed, or only a short one.
    p.drift += torch.tensor([0.0, 0.3, 0.0])
    fastest = max(float((p.fly(DT), p.f.rate.abs().max())[1]) for _ in range(round(3.0 / DT)))
    assert fastest < 0.2 and p.f.rate.abs().max() < 0.04


def test_with_the_camera_silent_the_walls_put_the_speed_right():
    p = Passage()
    p.fly(3.0)
    p.wall = 12.0
    p.silent = True
    for i in range(round(4.0 / DT)):  # the accelerometer 0.15 m/s^2 off, along and across
        p.drift += torch.tensor([0.15, -0.15, 0.0]) * i * DT * DT
        left = p.fly(DT)
    assert p.drift[0] > 1.1 and left.abs().max() < 0.2
    # 0.6 m/s too fast by now; on an error that grows, critically damped, the rest of it (4 tau
    # times 0.15 m/s^2) is in the offset.
    assert p.f.rate[0].tolist() == pytest.approx([-0.36, 0.36, 0.0], abs=0.04)
    # The camera is back and the estimate is right again: what was learned goes.
    p.silent, p.drift = False, torch.zeros(3)
    assert p.fly(DT).abs().max() < 1e-3 and p.f.rate.abs().max() < 1e-3


def test_a_silent_camera_and_a_beam_that_hangs():
    p = Passage()
    p.fly(3.0)
    p.silent = True
    # The beam says the drone stands still; the accelerometer cannot be that wrong.
    assert float(p.fly(2.0, forward=3.0)[0]) > -0.8
    p.fly(DT)
    assert float(p.f.offset[0, 1]) == 0.0


def test_a_nose_that_goes_up_to_brake_is_no_wall_ahead():
    """Braking, the forward beam ends on the roof, and its end comes nearer and goes away as the
    nose goes up and down. Taken for a wall ahead that moves (Gazebo, 2026-12-30) it took the
    estimate metres along."""
    p = Passage()
    p.fly(3.0)
    p.silent = True
    for k in range(120):
        p.nose = 0.45 * math.sin(math.pi * k / 120)
        p.fly(DT, speed=0.0)
    assert p.fly(1.0, speed=0.0)[0].abs() < 0.02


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
    # Beams that are all silent are a fault, not the sky: it holds what it had (the last of the
    # speed the 1 m step looked like fades first).
    p = Passage()
    p.fly(3.0)
    p.drift = torch.tensor([0.0, 1.0, 0.0])
    p.fly(5.0)
    assert p.fly(30.0, **nothing, down=math.inf)[1].abs() < 0.05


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
