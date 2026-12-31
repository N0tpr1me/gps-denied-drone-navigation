"""Walls that are not flat, for the Gazebo holds and passes (docs/uneven-faces.md).

    python -m sim2real.gazebo.faces          # writes worlds/<face>.sdf for every face

A face is one line seen from above, the same at every height: points ``(along, depth)``, metres
to the right of someone facing it and behind the scenario's wall plane (``wall.point``); a point
that stands out toward the drone has a negative depth. The line is the one description of the
structure: the world is drawn from it, the estimate bridge's rangefinder reads it
(``bridge.Rangefinder.face``) and the scorer measures the drone's distance to it
(``eval.metrics.Surface.face``). The wind's shelter and edge flow still see the flat wall plane.
"""

from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TEMPLATE = HERE / "worlds" / "wall_slab.sdf"
HEIGHT_M = 6.0
THICK_M = 0.1  # of the plates the face is drawn with, on the structure's side of the line
FACET_M = 0.25  # a round face is drawn, read and scored as flat pieces this long (2 mm off)
HALF_LENGTH_M = 10.0  # of a straight face, as wall_slab's


def _round(radius_m: float, reach_m: float) -> tuple[tuple[float, float], ...]:
    """Part of a round pier or tank, nearest (positive radius: seen from outside) or furthest
    (negative: from inside) at 0, as far as ``reach_m`` to either side."""
    r = abs(radius_m)
    n = max(2, math.ceil(2 * r * math.asin(min(reach_m / r, 1.0)) / FACET_M))
    angle = np.linspace(-1.0, 1.0, n + 1) * math.asin(min(reach_m / r, 1.0))
    depth = (1.0 - np.cos(angle)) * r * math.copysign(1.0, radius_m)
    return tuple((round(float(r * math.sin(a)), 4), round(float(d), 4))
                 for a, d in zip(angle, depth, strict=True))


def _proud(blocks: list[tuple[float, float, float]]) -> tuple[tuple[float, float], ...]:
    """A flat wall with ``(from, to, proud)`` blocks standing out of it."""
    points = [(-HALF_LENGTH_M, 0.0)]
    for a, b, proud in blocks:
        points += [(a, 0.0), (a, -proud), (b, -proud), (b, 0.0)]
    return (*points, (HALF_LENGTH_M, 0.0))


FACES: dict[str, tuple[tuple[float, float], ...]] = {
    # A round bridge pier or a storage tank from outside, 10 m across.
    "pier_round": _round(5.0, 4.9),
    # The inside of a tank or a silo, 12 m across: whoever flies straight on flies into it.
    "tank_inside": _round(-6.0, 5.9),
    # A flat wall with a column 1.2 m wide that stands out by half a metre.
    "wall_column": _proud([(-0.6, 0.6, 0.5)]),
    # Ribs (sheet piles, stiffeners, formwork beams): 12 cm wide, 25 cm deep, one a metre.
    "wall_ribs": _proud([(k - 0.06, k + 0.06, 0.25) for k in range(-9, 10)]),
}


def world_path(name: str) -> Path:
    return HERE / "worlds" / f"{name}.sdf"


def _plate(k: int, a: tuple[float, float], b: tuple[float, float]) -> str:
    """One flat piece from ``a`` to ``b``, its front on the line. Someone facing the wall looks
    along +x, so their right is -y."""
    along, depth = np.array(b) - np.array(a)
    length = math.hypot(along, depth)
    back = np.array([-depth, along]) / length * THICK_M / 2  # into the structure
    mid = (np.array(a) + np.array(b)) / 2 + back
    yaw = -math.atan2(along, depth)
    geometry = f"<geometry><box><size>{length:.5g} {THICK_M:g} {HEIGHT_M:g}</size></box></geometry>"
    return f"""      <link name="piece_{k}">
        <pose>{mid[1]:.5f} {-mid[0]:.5f} {HEIGHT_M / 2:g} 0 0 {yaw:.6f}</pose>
        <collision name="collision">{geometry}</collision>
        <visual name="visual">
          {geometry}
          <material><ambient>0.5 0.5 0.55 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
        </visual>
        <enable_wind>false</enable_wind>
      </link>
"""


def world_sdf(name: str) -> str:
    """The wall world with the face in place of the wall and the slab."""
    text = TEMPLATE.read_text()
    head = f"""<!--
  {name}: a wall that is not flat (docs/uneven-faces.md). Written by sim2real/gazebo/faces.py:
  change the face there, not here. Everything else is wall_slab.sdf.
-->"""
    text = re.sub(r"<!--.*?-->", lambda _: head, text, count=1, flags=re.DOTALL)
    text = text.replace('<world name="wall_slab">', f'<world name="{name}">')
    face = FACES[name]
    model = ("    <!-- The structure, piece by piece. -->\n"
             '    <model name="structure">\n      <static>true</static>\n'
             + "".join(_plate(k, a, b) for k, (a, b) in enumerate(zip(face, face[1:],
                                                                      strict=False)))
             + "    </model>\n")
    text, n = re.subn(r"    <!-- The structure:.*?-->\n    <model name=\"structure\">.*?</model>\n",
                      lambda _: model, text, count=1, flags=re.DOTALL)
    if n != 1:
        raise ValueError("wall_slab.sdf has no structure to replace")
    return text


if __name__ == "__main__":
    for face_name in FACES:
        world_path(face_name).write_text(world_sdf(face_name))
        print(world_path(face_name))
