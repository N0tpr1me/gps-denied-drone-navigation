"""Damage one propeller of the x500 in its Gazebo model, before PX4 spawns it.

    python3 damage_prop.py MODEL_SDF --rotor 0 --thrust-loss 0.10 [--imbalance-gcm 1.8]

The entrypoint (``entrypoint.sh``) runs this when ``STRUCTURE_HOLD_PROP_ROTOR`` is set, so a
scenario's ``prop`` block (``sim2real/gazebo/scenario.py``) flies an x500 whose rotor pulls less
(``motorConstant`` down by the thrust loss; its drag torque goes down with it) and, for a chipped
blade, shakes the airframe once per turn (``plugin/RotorImbalance.cc``). Rotors are numbered from
0 as in the model: 0 front right, 1 rear left, 2 front left, 3 rear right. Each flight is its own
``docker run --rm``, so the edited model dies with the container. Standard library only.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

MARKER = "<!-- structure_hold prop -->"
GCM_TO_KGM = 1e-5


def damage_prop(sdf: str, rotor: int, thrust_loss: float, imbalance_gcm: float) -> str:
    """``sdf`` with one rotor weakened and, with an imbalance, the shaking system added."""
    if not 0.0 <= thrust_loss < 1.0 or imbalance_gcm < 0:
        raise ValueError("a prop needs 0 <= thrust loss < 1 and imbalance >= 0")
    if MARKER in sdf:
        raise ValueError("the model already has a damaged prop")
    changed = 0

    def weaken(plugin: re.Match[str]) -> str:
        nonlocal changed
        text = plugin.group(0)
        if not re.search(rf"<motorNumber>\s*{rotor}\s*</motorNumber>", text):
            return text
        text, n = re.subn(
            r"(<motorConstant>)([^<]+)(</motorConstant>)",
            lambda m: f"{m[1]}{float(m[2]) * (1.0 - thrust_loss):.6g}{m[3]}", text)
        changed += n
        return text

    sdf = re.sub(r"<plugin\b.*?</plugin>", weaken, sdf, flags=re.DOTALL)
    end = sdf.rfind("</model>")
    if changed != 1 or end < 0:
        raise ValueError(f"found {changed} motors number {rotor} in the SDF, not one")
    shake = f"""    {MARKER}
"""
    if imbalance_gcm > 0:
        shake += f"""    <plugin filename="StructureHoldWind" name="structure_hold::RotorImbalance">
      <rotor>{rotor}</rotor>
      <imbalance_kgm>{imbalance_gcm * GCM_TO_KGM:.6g}</imbalance_kgm>
    </plugin>
"""
    return sdf[:end] + shake + "  " + sdf[end:]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("model_sdf", type=Path)
    ap.add_argument("--rotor", type=int, required=True)
    ap.add_argument("--thrust-loss", type=float, default=0.0)
    ap.add_argument("--imbalance-gcm", type=float, default=0.0, help="g cm, mass times radius")
    args = ap.parse_args(argv)
    text = damage_prop(args.model_sdf.read_text(), args.rotor, args.thrust_loss,
                       args.imbalance_gcm)
    args.model_sdf.write_text(text)
    print(f"prop: rotor {args.rotor}, {100 * args.thrust_loss:.0f} % less thrust, "
          f"{args.imbalance_gcm} g cm off centre", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
