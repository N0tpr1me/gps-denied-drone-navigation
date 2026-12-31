"""Another drone than the x500 in Gazebo: its model, its PX4 set-up and its share of the wind.

    python -m sim2real.gazebo.airframe small_300g > eval/baselines/px4_small_300g_start.params

A scenario with ``airframe: small_300g`` (``envs/structure_hold/airframes.py`` ``SIZES``) flies the
drone the mock scores under that name (``docs/airframe-sizes.md``), built from the same numbers:

- ``model_spec``: the masses, inertias, arm, legs and motor model that ``resize_model.py`` writes
  into the x500's model files inside the flight's own container;
- ``px4_vehicle``: what PX4 is told about any vehicle, its rotor positions, the ESC range and the
  hover throttle; laid over whatever ``.params`` file is flown;
- ``drag_scale``: the wind's grip on it, by frontal area, as in the mock.

The rate gains are not part of that. They belong to the tuned set each size gets of its own
(``eval/baselines/px4_tuned_small_300g.params``); ``start_params`` is where its tuning starts, the
x500's tuned gains at the same loop gain (``scaled_quad``).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any

from envs.sims.torch_quad import GRAVITY
from envs.structure_hold.airframes import (
    SIZES,
    X500_DIAGONAL,
    X500_MOTOR_CONSTANT,
    X500_PROP_RADIUS,
    airframe_config,
    gz_x500,
    rotor_model,
)
from sim2real.estimate_bridge.params import FLOAT, INT32, read_params

BASE_PARAMS = Path(__file__).resolve().parents[2] / "eval/baselines/px4_tuned_v2.params"
X500_ROTOR_DRAG = 8.06428e-05  # x500/model.sdf rotorDragCoefficient, N per (m/s)(rad/s)
X500_ROLLING_MOMENT = 1.0e-06


def _hover_rad_s(mass: float, motor_constant: float) -> float:
    return math.sqrt(mass * GRAVITY / 4 / motor_constant)


def model_spec(name: str) -> dict[str, Any]:
    """What ``resize_model.py`` needs. The propellers' own drag is not published for any of the
    sizes: it is the x500's share of the weight at hover."""
    size = SIZES[name]
    m = rotor_model(**size)
    x500 = gz_x500()["quad"]["mass"]
    ratio = (size["mass"] / x500 * _hover_rad_s(x500, X500_MOTOR_CONSTANT)
             / _hover_rad_s(size["mass"], m["motor_constant"]))
    prop = size["prop_radius"] / X500_PROP_RADIUS
    return {"name": name, "scale": size["diagonal"] / X500_DIAGONAL, "prop_scale": prop,
            "arm": m["rotors"][0][0], "base_mass": m["base_mass"],
            "base_inertia": list(m["base_inertia"]), "rotor_mass": m["rotor_mass"],
            "rotor_inertia": list(m["rotor_inertia"]), "timeConstantUp": m["tau_up"],
            "timeConstantDown": m["tau_down"], "maxRotVelocity": m["esc_rad_s"][1],
            "motorConstant": m["motor_constant"], "momentConstant": m["moment_constant"],
            "rotorDragCoefficient": X500_ROTOR_DRAG * ratio,
            "rollingMomentCoefficient": X500_ROLLING_MOMENT * ratio * prop}


def drag_scale(name: str) -> float:
    return (SIZES[name]["diagonal"] / X500_DIAGONAL) ** 2


def reach(name: str) -> float:
    """Centre to wall when a propeller touches it, m, with the drone turned the worst way:
    what 0.40 m is for the x500 (``eval.field_faults.CONTACT_M``), to its margin of 3 cm."""
    return round(SIZES[name]["diagonal"] / 2 + SIZES[name]["prop_radius"] + 0.03, 2)


def px4_vehicle(name: str) -> dict[str, int | float]:
    m = rotor_model(**SIZES[name])
    lo, hi = m["esc_rad_s"]
    out: dict[str, int | float] = {}
    for i, (x, y, km) in enumerate(m["ca_rotors"]):
        out |= {f"CA_ROTOR{i}_PX": x, f"CA_ROTOR{i}_PY": y, f"CA_ROTOR{i}_KM": km}
        out |= {f"SIM_GZ_EC_MIN{i + 1}": int(lo), f"SIM_GZ_EC_MAX{i + 1}": int(hi)}
    w = _hover_rad_s(SIZES[name]["mass"], m["motor_constant"])
    out["MPC_THR_HOVER"] = round((w - lo) / (hi - lo), 3)
    return out


def start_params(name: str) -> dict[str, int | float]:
    """The benchmark's PX4 set with this size's rate gains, before its own tuning."""
    out = read_params(BASE_PARAMS)
    cfg = airframe_config(name)
    pid = cfg["rate_pid"]
    for term in "pid":
        for axis, gain in zip(("ROLL", "PITCH", "YAW"), pid[term], strict=True):
            out[f"MC_{axis}RATE_{term.upper()}"] = float(f"{gain:.4g}")
    slower = min(1.0, gz_x500()["quad"]["motor_tau"] / cfg["quad"]["motor_tau"])
    for gain in ("MC_ROLL_P", "MC_PITCH_P"):  # the attitude loop on a slower rate loop
        out[gain] = float(f"{out[gain] * slower:.4g}")
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("name", choices=sorted(SIZES))
    args = ap.parse_args(argv)
    print(f"# Where the tuning of {args.name} starts: {BASE_PARAMS.name} with the rate gains of\n"
          "# envs/structure_hold/airframes.py (python -m sim2real.gazebo.airframe).")
    for k, v in start_params(args.name).items():
        print(f"1\t1\t{k}\t{v}\t{FLOAT if isinstance(v, float) else INT32}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
