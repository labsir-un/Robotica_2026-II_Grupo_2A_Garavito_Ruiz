"""Correspondencia entre el cero del servo (512) y el modelo de la estacion en el robot real."""
import importlib.util
from math import degrees, pi, radians
from pathlib import Path

import pytest

from pincher_p2.cinematica import directa

RUTA = Path(__file__).resolve().parents[2] / "pincher_control" / "pincher_control" / "dynamixel_profiles.py"

if not RUTA.exists():
    pytest.skip("pincher_control no esta junto a pincher_p2", allow_module_level=True)

spec = importlib.util.spec_from_file_location("dynamixel_profiles", RUTA)
perfiles = importlib.util.module_from_spec(spec)
spec.loader.exec_module(perfiles)

SIGNOS = [1, -1, -1, -1, 1]
AX = perfiles.MOTOR_PROFILES["ax12a"]


def a_urdf(raw):
    return [AX.raw_to_radians(r) * s + o for r, s, o in zip(raw, SIGNOS, AX.joint_offsets_rad)]


def a_raw(q):
    return [AX.radians_to_raw((v - o) / s) for v, s, o in zip(q, SIGNOS, AX.joint_offsets_rad)]


def test_servos_centrados_dejan_el_brazo_vertical():
    q = a_urdf([512] * 5)
    d = directa(q[:4])
    assert (d.x, d.y, d.z) == pytest.approx((0.0, 0.0, 0.415), abs=1e-3)
    assert d.phi == pytest.approx(0.0, abs=1e-3)
    assert degrees(q[1]) == pytest.approx(-17.32, abs=0.01)
    assert degrees(q[2]) == pytest.approx(-72.68, abs=0.01)


def test_home_de_la_estacion_en_crudo():
    # HOME de la estacion = q 0 del modelo = forma de L en el robot real
    assert a_raw([0.0] * 5) == [512, 453, 264, 512, 512]


def test_ida_y_vuelta_del_puesto():
    q = [radians(-20.0), radians(18.0), radians(52.0), radians(20.0), 0.0]
    q2 = a_urdf(a_raw(q))
    assert q2 == pytest.approx(q, abs=radians(0.3))


def test_xl430_sin_offsets():
    assert not perfiles.MOTOR_PROFILES["xl430"].joint_offsets_rad
