"""Left and right swapped, for Route Follow's inputs and actions.

Nothing in the task tells left from right: a route, its walls, the wind and the drone seen in a
mirror are another route of the same kind, and the right command there is the mirrored command.
A policy trained without being told can still end up treating the two sides differently: the v3
candidate steered back when the position jumped a metre to the right and further out when it
jumped to the left (``docs/route-turns-exits.md``). ``training/mirror_policy.py`` builds the
symmetry into an exported policy.

The mirror is the route frame's x-z plane, so y (left) changes sign, and so do roll and yaw, which
turn about axes in that plane; the left and right rangefinders swap.
"""

from __future__ import annotations

import torch

from envs.route_follow.env import NUM_OBS, OBS, PUSH

_FLIPPED = {  # the entries of each input that change sign
    "pos_err": (1,), "vel": (1,), "preview": (1, 4), "gravity_body": (1,), "heading": (1,),
    "ang_vel": (0, 2), "last_action": (0, 2)}
_LEFT, _RIGHT = 1, 2  # RANGE_DIRS


def _step_mirror(num_obs: int) -> tuple[torch.Tensor, torch.Tensor]:
    order, sign = torch.arange(num_obs), torch.ones(num_obs)
    for name, entries in _FLIPPED.items():
        for i in entries:
            sign[OBS[name].start + i] = -1.0
    for name in ("ranges", "range_ok"):
        a, b = OBS[name].start + _LEFT, OBS[name].start + _RIGHT
        order[a], order[b] = b, a
    if num_obs > NUM_OBS:
        sign[PUSH.start + 1] = -1.0
    return order, sign


def mirror_obs(obs: torch.Tensor, num_obs: int) -> torch.Tensor:
    """(..., k * num_obs) observations, one step or a stacked history, seen in the mirror."""
    steps = obs.shape[-1] // num_obs
    if steps * num_obs != obs.shape[-1]:
        raise ValueError(f"{obs.shape[-1]} inputs are not whole steps of {num_obs}")
    order, sign = _step_mirror(num_obs)
    order = torch.cat([order + i * num_obs for i in range(steps)]).to(obs.device)
    return obs[..., order] * sign.repeat(steps).to(obs)


def mirror_action(action: torch.Tensor) -> torch.Tensor:
    """(..., 4) roll, pitch, yaw rate and thrust, seen in the mirror."""
    return action * action.new_tensor([-1.0, 1.0, -1.0, 1.0])
