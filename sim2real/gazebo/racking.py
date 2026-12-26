"""A warehouse rack: what a forward rangefinder reads along it, and its Gazebo world.

    python -m sim2real.gazebo.racking          # writes worlds/racking.sdf from FACE

The rack's front, the plane the uprights and the furthest-out boxes share, is the wall of every
scenario in this world, so a hold keeps its distance to that. Behind it the beam of the
rangefinder meets boxes pushed back by a few centimetres to 30, the back of the rack's other half
through the gaps between pallets and the empty slots, and through one empty bay the next aisle
(docs/racking.md). ``FACE`` is the one description: the estimate bridge's rangefinder reads it
(``bridge.Rangefinder.recesses``), the world is drawn from it, and the mock flies the same pattern
(``envs/structure_hold/config.py`` ``RACK_FACE``, held equal by a test).

The pattern is the same at every height. Shelf beams and the edges of a pallet's height are not in
it: a hold at one height would only meet them on a height error.
"""

from __future__ import annotations

import re
from pathlib import Path

from envs.structure_hold.config import RACK_FACE, RACK_LENGTH_M

HERE = Path(__file__).resolve().parent
FACE = RACK_FACE
WORLD = HERE / "worlds" / "racking.sdf"
TEMPLATE = HERE / "worlds" / "wall_slab.sdf"
DEPTH_M = 2.4  # both halves of the rack and the flue between them, front to back
HEIGHT_M = 4.5
UPRIGHT_M = 0.1
SPAN_M = RACK_LENGTH_M / 2  # to the middle of the outermost uprights
THROUGH_M = 2.0  # deeper than this nothing stands behind: the next aisle


def boxes() -> list[tuple[str, float, float, float, float]]:
    """(name, from, to, front, back) of every solid along the rack, metres: along it to the
    right of someone facing it, and behind its front."""
    edges = [-SPAN_M - UPRIGHT_M / 2, *[e for a, b, _ in FACE for e in (a, b)],
             SPAN_M + UPRIGHT_M / 2]
    out = [(f"upright_{k}", a, b, 0.0, DEPTH_M)
           for k, (a, b) in enumerate(zip(edges[::2], edges[1::2], strict=True)) if b - a > 1e-6]
    for k, (a, b, depth) in enumerate(FACE):
        front = depth
        if depth < DEPTH_M:
            out.append((f"box_{k}", a, b, front, DEPTH_M))
        elif depth < THROUGH_M:  # through a gap: the boxes of the rack's other half
            out.append((f"back_{k}", a, b, front, DEPTH_M))
    return out


def _box(name: str, a: float, b: float, front: float, back: float) -> str:
    # Someone facing the rack looks along +x, so their right is -y.
    pose = f"{(front + back) / 2:.4g} {-(a + b) / 2:.5g} {HEIGHT_M / 2:.4g} 0 0 0"
    geometry = (f"<geometry><box><size>{back - front:.4g} {b - a:.5g} {HEIGHT_M:.4g}</size></box>"
                "</geometry>")
    colour = "0.2 0.3 0.6 1" if name.startswith("upright") else "0.6 0.45 0.3 1"
    return f"""      <link name="{name}">
        <pose>{pose}</pose>
        <collision name="collision">{geometry}</collision>
        <visual name="visual">
          {geometry}
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>
        <enable_wind>false</enable_wind>
      </link>
"""


def world_sdf() -> str:
    """The wall world with the rack in place of the wall and the slab."""
    text = TEMPLATE.read_text()
    head = """<!--
  A warehouse rack in place of the wall (docs/racking.md), its front at x = 0. Written by
  sim2real/gazebo/racking.py: change the pattern there, not here. Everything else is wall_slab.sdf.
-->"""
    text = re.sub(r"<!--.*?-->", lambda _: head, text, count=1, flags=re.DOTALL)
    text = text.replace('<world name="wall_slab">', '<world name="racking">')
    rack = ("    <!-- The rack: uprights, boxes and what stands behind the gaps. -->\n"
            '    <model name="structure">\n      <static>true</static>\n'
            + "".join(_box(*b) for b in boxes()) + "    </model>\n")
    text, n = re.subn(r"    <!-- The structure:.*?-->\n    <model name=\"structure\">.*?</model>\n",
                      lambda _: rack, text, count=1, flags=re.DOTALL)
    if n != 1:
        raise ValueError("wall_slab.sdf has no structure to replace")
    return text


if __name__ == "__main__":
    WORLD.write_text(world_sdf())
    print(WORLD)
