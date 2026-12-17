"""Correspondencia entre el cero del servo (512) y el modelo del URDF en el robot real."""
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from pincher_lab5 import kinematics as K

RUTA = Path(__file__).resolve().parents[2] / 'pincher_control' / 'pincher_control' / 'dynamixel_profiles.py'

if not RUTA.exists():
    pytest.skip('pincher_control no esta junto a pincher_lab5', allow_module_level=True)

spec = importlib.util.spec_from_file_location('dynamixel_profiles', RUTA)
perfiles = importlib.util.module_from_spec(spec)
spec.loader.exec_module(perfiles)

SIGNOS = [1, -1, -1, -1, 1]
AX = perfiles.MOTOR_PROFILES['ax12a']


def a_urdf(raw):
    return [AX.raw_to_radians(r) * s + o for r, s, o in zip(raw, SIGNOS, AX.joint_offsets_rad)]


def a_raw(q):
    return [AX.radians_to_raw((v - o) / s) for v, s, o in zip(q, SIGNOS, AX.joint_offsets_rad)]


def test_servos_centrados_dejan_el_brazo_vertical():
    q = a_urdf([512] * 5)
    p = K.fk(q[:4])
    assert abs(p.x) < 1e-3 and abs(p.y) < 1e-9
    assert abs(p.z - 0.415) < 1e-3
    assert abs(math.degrees(q[1]) + 17.32) < 0.01 and abs(math.degrees(q[2]) + 72.68) < 0.01


def test_cero_del_urdf_en_crudo():
    raw = a_raw([0.0] * 5)
    assert raw[0] == 512 and raw[1] == 453 and raw[2] == 264 and raw[3] == 512


def test_ida_y_vuelta():
    q = np.radians([25.0, 25.0, 20.0, -20.0, 0.0])
    q2 = a_urdf(a_raw(q))
    assert np.allclose(q2, q, atol=math.radians(0.3))


def test_xl430_sin_offsets():
    assert not perfiles.MOTOR_PROFILES['xl430'].joint_offsets_rad
