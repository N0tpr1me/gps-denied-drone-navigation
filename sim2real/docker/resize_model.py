"""Turn the Gazebo x500 into a quadrotor of another size, before PX4 spawns it.

    python3 resize_model.py MODELS_DIR --spec '{"scale": 0.47, "base_mass": 0.273, ...}'

The entrypoint (``entrypoint.sh``) runs this when ``STRUCTURE_HOLD_AIRFRAME`` is set, so a
scenario's ``airframe:`` flies another drone under the x500's model name, which the wind plugin, the
estimate bridge and the scorers look up. The numbers come from ``sim2real/gazebo/airframe.py``
(``model_spec``), the same ones the mock's airframe presets are built from. Every length of the
frame, its legs and its collision shapes is scaled by ``scale``, the propellers by ``prop_scale``;
masses, inertias and the motor model are set, the sensors left as they are. Each flight is its own
``docker run --rm``, so the edited model dies with the container. Standard library only.
"""

from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any


def _scale(el: ET.Element | None, k: float, n: int = 3) -> None:
    """The first ``n`` numbers of an element's text times ``k``."""
    if el is not None and el.text and el.text.strip():
        v = [float(x) for x in el.text.split()]
        el.text = " ".join(f"{x * k if i < n else x:.8g}" for i, x in enumerate(v))


def _inertial(link: ET.Element, mass: float, inertia: list[float]) -> None:
    link.find("inertial/mass").text = f"{mass:.8g}"
    for name, value in zip(("ixx", "iyy", "izz"), inertia, strict=True):
        link.find(f"inertial/inertia/{name}").text = f"{value:.8g}"


def resize_base(sdf: str, spec: dict[str, Any]) -> str:
    """``x500_base/model.sdf`` at the size of ``spec``."""
    root = ET.fromstring(sdf)
    model = root.find("model")
    k, prop = spec["scale"], spec["prop_scale"]
    _scale(model.find("pose"), k)
    for link in model.findall("link"):
        rotor = link.get("name", "").startswith("rotor_")
        if rotor:
            pose = [float(x) for x in link.find("pose").text.split()]
            arm = spec["arm"]
            xy = [arm if v > 0 else -arm for v in pose[:2]]
            link.find("pose").text = f"{xy[0]:.8g} {xy[1]:.8g} {pose[2] * k:.8g} 0 0 0"
            _inertial(link, spec["rotor_mass"], spec["rotor_inertia"])
        else:
            _inertial(link, spec["base_mass"], spec["base_inertia"])
        for shape in link.findall("visual") + link.findall("collision"):
            size = prop if rotor else k
            _scale(shape.find("pose"), size)
            for tag in ("geometry/mesh/scale", "geometry/box/size", "geometry/plane/size"):
                _scale(shape.find(tag), size)
    return ET.tostring(root, encoding="unicode")


def resize_motors(sdf: str, spec: dict[str, Any]) -> str:
    """``x500/model.sdf`` with the motor model of ``spec``."""
    root = ET.fromstring(sdf)
    motors = [p for p in root.iter("plugin") if p.find("motorNumber") is not None]
    if len(motors) != 4:
        raise ValueError(f"expected four motors, found {len(motors)}")
    for motor in motors:
        for name in ("timeConstantUp", "timeConstantDown", "maxRotVelocity", "motorConstant",
                     "momentConstant", "rotorDragCoefficient", "rollingMomentCoefficient"):
            motor.find(name).text = f"{spec[name]:.8g}"
    return ET.tostring(root, encoding="unicode")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("models_dir", type=Path)
    ap.add_argument("--spec", type=json.loads, required=True)
    args = ap.parse_args(argv)
    for name, change in (("x500_base", resize_base), ("x500", resize_motors)):
        path = args.models_dir / name / "model.sdf"
        path.write_text(change(path.read_text(), args.spec))
    print(f"airframe: {args.spec['name']}, {args.spec['base_mass']:.3g} kg without rotors, "
          f"{2.8284 * args.spec['arm']:.3g} m motor to motor", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
