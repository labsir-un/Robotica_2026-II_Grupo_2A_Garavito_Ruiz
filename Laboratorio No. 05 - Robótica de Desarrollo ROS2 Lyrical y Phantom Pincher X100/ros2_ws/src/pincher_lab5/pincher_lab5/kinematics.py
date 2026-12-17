"""Cinemática directa e inversa del PhantomX Pincher X100 (4 GDL + pinza).

Todas las longitudes están en metros y los ángulos en radianes.
Las dimensiones son las del modelo ``robot.xacro`` del paquete
``pincher_description``. La convención de signo de cada articulación es la del
URDF (la misma que se envía en ``/pincher/command``): positivo = el brazo
baja (giro horario visto desde el lado en el plano x-z).
"""

from dataclasses import dataclass
import math
from typing import List, Optional

import numpy as np

JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

# Dimensiones del xacro
D1 = 0.08945            # altura del eje del hombro sobre la base
LM = 0.0315             # desplazamiento del codo respecto al hombro
L2X = 0.1010            # componente vertical del brazo superior
L2 = math.hypot(LM, L2X)         # longitud real del brazo superior (0.1058)
A_OFF = math.atan2(L2X, LM)      # inclinación del brazo superior en q=0 (72.68 grados)
L3 = 0.1010             # antebrazo
L4 = 0.1190             # muñeca hasta el TCP (origen de la pinza)

# Parámetros de Denavit-Hartenberg clásicos: (theta_offset, d, a, alpha)
DH_TABLE = [
    (0.0, D1, 0.0, -math.pi / 2),
    (-A_OFF, 0.0, L2, 0.0),
    (A_OFF, 0.0, L3, 0.0),
    (0.0, 0.0, L4, 0.0),
]


def dh_matrix(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Matriz de transformación homogénea DH clásica."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def dh_chain(q4: np.ndarray) -> List[np.ndarray]:
    """Devuelve las transformaciones acumuladas T01, T02, T03, T04."""
    chain = []
    acc = np.eye(4)
    for qi, (off, d, a, alpha) in zip(q4, DH_TABLE):
        acc = acc @ dh_matrix(qi + off, d, a, alpha)
        chain.append(acc.copy())
    return chain


def fk_position(q) -> np.ndarray:
    """Posición (x, y, z) del TCP en metros para q = [q1, q2, q3, q4, ...]."""
    return dh_chain(np.asarray(q, dtype=float)[:4])[-1][:3, 3]


def fk_points(q) -> np.ndarray:
    """Puntos de interés: hombro, codo, muñeca y TCP (4 x 3)."""
    chain = dh_chain(np.asarray(q, dtype=float)[:4])
    return np.array([chain[0][:3, 3], chain[1][:3, 3], chain[2][:3, 3], chain[3][:3, 3]])


@dataclass
class Pose:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float

    def as_list(self) -> List[float]:
        return [self.x, self.y, self.z, self.roll, self.pitch, self.yaw]


def fk(q) -> Pose:
    """Cinemática directa: x, y, z, roll, pitch, yaw del TCP.

    El brazo tiene un solo eje de cabeceo después de la cintura, por lo que
    roll = 0 siempre, pitch = q2 + q3 + q4 (positivo = herramienta apunta hacia
    abajo) y yaw = q1.
    """
    q = np.asarray(q, dtype=float)
    p = fk_position(q)
    return Pose(float(p[0]), float(p[1]), float(p[2]), 0.0,
                float(q[1] + q[2] + q[3]), float(q[0]))


@dataclass
class IKSolution:
    q: np.ndarray        # [q1, q2, q3, q4]
    elbow: str           # 'up' o 'down'


def ik(x: float, y: float, z: float, phi: float, elbow: str) -> Optional[IKSolution]:
    """Cinemática inversa analítica.

    phi es la inclinación de la herramienta (q2 + q3 + q4): 0 = horizontal,
    positivo = apunta hacia abajo, pi/2 = vertical hacia abajo.
    Devuelve None si el punto es inalcanzable.
    """
    if elbow not in ('up', 'down'):
        raise ValueError("elbow debe ser 'up' o 'down'")
    q1 = math.atan2(y, x) if (abs(x) > 1e-9 or abs(y) > 1e-9) else 0.0
    r = math.hypot(x, y)
    wr = r - L4 * math.cos(phi)
    wz = z + L4 * math.sin(phi)
    dz = wz - D1
    d = math.hypot(wr, dz)
    if d > L2 + L3 - 1e-9 or d < abs(L2 - L3) + 1e-9 or d < 1e-9:
        return None
    gamma = math.atan2(dz, wr)
    cos_delta = (L2 ** 2 + d ** 2 - L3 ** 2) / (2.0 * L2 * d)
    delta = math.acos(max(-1.0, min(1.0, cos_delta)))
    th2 = gamma + delta if elbow == 'up' else gamma - delta
    er = L2 * math.cos(th2)
    ez = D1 + L2 * math.sin(th2)
    th3 = math.atan2(wz - ez, wr - er)
    q2 = A_OFF - th2
    q3 = -th3 - q2
    q4 = phi - q2 - q3
    return IKSolution(np.array([q1, _wrap(q2), _wrap(q3), _wrap(q4)]), elbow)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_all(x: float, y: float, z: float, phi: float) -> List[IKSolution]:
    """Las dos soluciones (codo arriba y codo abajo) cuando existen."""
    sols = []
    for e in ('up', 'down'):
        s = ik(x, y, z, phi, e)
        if s is not None:
            sols.append(s)
    return sols


# ------------------------------------------------------------------ autocolisión
AUTOCOLISION_M = 0.03     # separación mínima entre ejes de eslabones no adyacentes (m)
BASE_RADIO_M = 0.045      # columna de la base (eje vertical, z de 0 a d1) frente al antebrazo y la herramienta


def _dist_segmentos(p1, q1, p2, q2):
    """Distancia mínima entre los segmentos p1-q1 y p2-q2 (tuplas de 3 números)."""
    d1 = [q1[i] - p1[i] for i in range(3)]
    d2 = [q2[i] - p2[i] for i in range(3)]
    r = [p1[i] - p2[i] for i in range(3)]
    dot = lambda u, v: u[0] * v[0] + u[1] * v[1] + u[2] * v[2]
    cl = lambda x: 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    eps = 1e-12
    if a <= eps and e <= eps:
        s = t = 0.0
    elif a <= eps:
        s, t = 0.0, cl(f / e)
    else:
        c = dot(d1, r)
        if e <= eps:
            s, t = cl(-c / a), 0.0
        else:
            b = dot(d1, d2)
            den = a * e - b * b
            s = cl((b * f - c * e) / den) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, cl(-c / a)
            elif t > 1.0:
                t, s = 1.0, cl((b - c) / a)
    dif = [r[i] + d1[i] * s - d2[i] * t for i in range(3)]
    return dot(dif, dif) ** 0.5


def autocolision(pts):
    """Problemas de autocolisión de una pose.

    pts = [hombro, codo, muñeca, TCP] (x, y, z). Se comparan los ejes de los
    eslabones no adyacentes: brazo superior contra herramienta, y la columna de
    la base contra antebrazo y herramienta. Lista vacía si no hay problema.
    """
    hombro, codo, muneca, tcp = [tuple(float(v) for v in p) for p in pts[:4]]
    problemas = []
    d = _dist_segmentos(hombro, codo, muneca, tcp)
    if d < AUTOCOLISION_M:
        problemas.append(f'herramienta a {d * 1000:.0f} mm del brazo superior (autocolision)')
    base_a, base_b = (hombro[0], hombro[1], 0.0), hombro
    for nombre, (a, b) in (('antebrazo', (codo, muneca)), ('herramienta', (muneca, tcp))):
        d = _dist_segmentos(base_a, base_b, a, b)
        if d < BASE_RADIO_M:
            problemas.append(f'{nombre} a {d * 1000:.0f} mm de la base (autocolision)')
    return problemas
