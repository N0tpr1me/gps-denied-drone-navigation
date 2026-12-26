"""The SITL image's propeller edit (sim2real/docker/damage_prop.py) on an x500-shaped model."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[2] / "docker" / "damage_prop.py"
_spec = importlib.util.spec_from_file_location("damage_prop", SCRIPT)
damage_prop = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(damage_prop)


def motor(number: int) -> str:
    return f"""    <plugin filename="gz-sim-multicopter-motor-model-system"
      name="gz::sim::systems::MulticopterMotorModel">
      <motorConstant>8.54858e-06</motorConstant>
      <momentConstant>0.016</momentConstant>
      <motorNumber>{number}</motorNumber>
    </plugin>
"""


X500 = f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version='1.9'>
  <model name='x500'>
{"".join(motor(k) for k in range(4))}  </model>
</sdf>
"""


def plugins(sdf: str) -> list[ET.Element]:
    return ET.fromstring(sdf.split("?>", 1)[1]).find("model").findall("plugin")


def test_one_rotor_pulls_less_and_shakes():
    *motors, shake = plugins(damage_prop.damage_prop(X500, 2, 0.10, 1.8))
    pull = [float(m.find("motorConstant").text) for m in motors]
    assert pull == pytest.approx([8.54858e-06, 8.54858e-06, 0.9 * 8.54858e-06, 8.54858e-06])
    assert shake.get("name") == "structure_hold::RotorImbalance"
    assert shake.find("rotor").text == "2"
    assert float(shake.find("imbalance_kgm").text) == pytest.approx(1.8e-5)


def test_a_weak_motor_does_not_shake():
    assert len(plugins(damage_prop.damage_prop(X500, 0, 0.15, 0.0))) == 4


def test_bad_values_and_a_second_edit_are_refused(tmp_path):
    for rotor, loss, imbalance in ((0, 1.0, 0.0), (0, -0.1, 0.0), (0, 0.1, -1.0), (4, 0.1, 0.0)):
        with pytest.raises(ValueError):
            damage_prop.damage_prop(X500, rotor, loss, imbalance)
    once = damage_prop.damage_prop(X500, 0, 0.1, 0.0)
    with pytest.raises(ValueError, match="already"):
        damage_prop.damage_prop(once, 1, 0.1, 0.0)
    f = tmp_path / "model.sdf"
    f.write_text(X500)
    assert damage_prop.main([str(f), "--rotor", "0", "--thrust-loss", "0.5"]) == 0
    assert "<motorConstant>4.27429e-06</motorConstant>" in f.read_text()
