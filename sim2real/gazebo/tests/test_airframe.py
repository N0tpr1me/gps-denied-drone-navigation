"""Another drone than the x500 in Gazebo: the model edit, PX4's set-up and the wind's grip."""

import importlib.util
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from envs.sims.torch_quad import GRAVITY
from envs.structure_hold.airframes import SIZES, airframe_config
from sim2real.gazebo.airframe import drag_scale, model_spec, px4_vehicle, reach, start_params
from sim2real.gazebo.scenario import (
    load_scenario,
    model_environment,
    sample_scenario,
    vehicle_params,
)
from sim2real.gazebo.tests.test_damage_prop import X500, motor

SCRIPT = Path(__file__).resolve().parents[2] / "docker" / "resize_model.py"
_spec = importlib.util.spec_from_file_location("resize_model", SCRIPT)
resize_model = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(resize_model)

INERTIA = "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia>"
ROTOR = """<link name="rotor_{i}"><pose>{x} {y} 0.06 0 0 0</pose>
<inertial><mass>0.016</mass>""" + INERTIA + """</inertial>
<collision name="c"><geometry><box><size>0.28 0.017 0.001</size></box></geometry></collision>
</link>"""
BASE = ("""<sdf version="1.9"><model name="x500_base"><pose>0 0 .24 0 0 0</pose>
<link name="base_link"><inertial><mass>2.0</mass>""" + INERTIA + """</inertial>
<collision name="leg"><pose>0 -0.1 -0.2 0.4 0 0</pose><geometry><box><size>0.25 0.015 0.015</size>
</box></geometry></collision></link>"""
        + "".join(ROTOR.format(i=i, x=x, y=y) for i, (x, y) in enumerate(
            [(0.174, -0.174), (-0.174, 0.174), (0.174, 0.174), (-0.174, -0.174)]))
        + "</model></sdf>")
MOTOR_MORE = ("<timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>"
              "<maxRotVelocity>1000</maxRotVelocity><rotorDragCoefficient>1</rotorDragCoefficient>"
              "<rollingMomentCoefficient>1</rollingMomentCoefficient>")


@pytest.mark.parametrize("name", sorted(SIZES))
def test_the_gazebo_drone_is_the_mocks(name):
    spec, quad = model_spec(name), airframe_config(name)["quad"]
    base = ET.fromstring(resize_model.resize_base(BASE, spec)).find("model")
    mass = sum(float(link.find("inertial/mass").text) for link in base.findall("link"))
    assert mass == pytest.approx(quad["mass"], rel=1e-6)
    rotor = base.findall("link")[1]
    x, y, *_ = (float(v) for v in rotor.find("pose").text.split())
    assert 2 * math.hypot(x, y) == pytest.approx(SIZES[name]["diagonal"], rel=1e-6)
    assert (x > 0, y > 0) == (True, False)  # each rotor stays in its own corner
    motors = ET.fromstring(resize_model.resize_motors(
        X500.replace("<motorNumber>", MOTOR_MORE + "<motorNumber>").split("?>", 1)[1], spec))
    m = motors.find("model").find("plugin")
    full = 4 * float(m.find("motorConstant").text) * float(m.find("maxRotVelocity").text) ** 2
    assert full == pytest.approx(quad["max_thrust"], rel=1e-6)
    assert float(m.find("timeConstantUp").text) == SIZES[name]["tau_up"]


def test_the_legs_shrink_and_keep_their_lean():
    leg = ET.fromstring(resize_model.resize_base(BASE, model_spec("small_300g"))).find(
        "model/link/collision")
    k = model_spec("small_300g")["scale"]
    pose = [float(v) for v in leg.find("pose").text.split()]
    assert pose[1:4] == pytest.approx([-0.1 * k, -0.2 * k, 0.4])
    assert float(leg.find("geometry/box/size").text.split()[0]) == pytest.approx(0.25 * k)


def test_a_model_without_four_motors_is_refused():
    with pytest.raises(ValueError):
        resize_model.resize_motors(f"<sdf><model>{motor(0)}</model></sdf>",
                                   model_spec("mid_3kg"))


@pytest.mark.parametrize("name", ["small_300g", "mid_3kg"])
def test_a_scenario_carries_its_drone_to_gazebo_px4_and_the_wind(name):
    stock, sc = load_scenario("wall1m_wind_8ms"), load_scenario(f"wall1m_wind_8ms_{name}")
    assert json.loads(model_environment(sc)["STRUCTURE_HOLD_AIRFRAME"]) == model_spec(name)
    assert model_environment(stock) == {} and vehicle_params(stock) == {}
    p, q = sample_scenario(stock), sample_scenario(sc)
    assert float(q.k_quad[0] / p.k_quad[0]) == pytest.approx(drag_scale(name))
    assert q.mean_wind == pytest.approx(p.mean_wind)  # the same wind, another grip


def test_px4_is_told_what_hovers():
    for name, size in SIZES.items():
        p = px4_vehicle(name)
        lo, hi = p["SIM_GZ_EC_MIN1"], p["SIM_GZ_EC_MAX1"]
        w = lo + p["MPC_THR_HOVER"] * (hi - lo)
        k = size["rotor_thrust"] / hi**2
        assert 4 * k * w**2 == pytest.approx(size["mass"] * GRAVITY, rel=0.01)


def test_the_start_of_a_tune_and_the_reach():
    p = start_params("mid_3kg")
    assert p["MC_ROLL_P"] == pytest.approx(3.25)  # rotors twice as slow, loop half as fast
    assert p["MPC_XY_P"] == 1.5  # the rest is the benchmark's
    assert 0.17 < reach("small_300g") < 0.25 and 0.5 < reach("mid_3kg") < 0.6
