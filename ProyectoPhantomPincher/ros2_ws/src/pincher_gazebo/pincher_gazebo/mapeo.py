"""Conversión de /pincher/command (URDF, radianes) a comandos de las articulaciones de Gazebo.

Sin dependencias de ROS, para poder probarlo con pytest.
"""
import math
from typing import Dict, Iterable

# Articulaciones que recibe el controlador real y límites del URDF (rad)
BRAZO = ['waist', 'shoulder', 'elbow', 'wrist']
LIMITE_BRAZO = math.radians(150.0)
LIMITE_PINZA = math.pi / 2

# Dedos: en el URDF son articulaciones mimic de 'gripper'
#   joint6 = -0.0265 - 0.008 * gripper       (límites -0.04 .. -0.015 m)
#   joint7 = joint6
DEDO_OFFSET = -0.0265
DEDO_GANANCIA = -0.008
DEDO_MIN, DEDO_MAX = -0.04, -0.015

TODAS = BRAZO + ['gripper', 'joint6', 'joint7']


def topico(joint: str) -> str:
    return f'/pincher/gz/{joint}'


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def posicion_dedos(gripper: float) -> float:
    return _clamp(DEDO_OFFSET + DEDO_GANANCIA * gripper, DEDO_MIN, DEDO_MAX)


def comandos(nombres: Iterable[str], posiciones: Iterable[float]) -> Dict[str, float]:
    """Devuelve {articulación_gz: valor} para un mensaje JointState parcial."""
    out: Dict[str, float] = {}
    for n, p in zip(nombres, posiciones):
        p = float(p)
        if not math.isfinite(p):
            continue
        if n in BRAZO:
            out[n] = _clamp(p, -LIMITE_BRAZO, LIMITE_BRAZO)
        elif n == 'gripper':
            g = _clamp(p, -LIMITE_PINZA, LIMITE_PINZA)
            out['gripper'] = g
            out['joint6'] = out['joint7'] = posicion_dedos(g)
    return out
