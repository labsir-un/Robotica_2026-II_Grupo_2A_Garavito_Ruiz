"""Cinemática analítica del PhantomX Pincher X100 (URDF de la guía 06).

Marco ``world``: origen en el centro de la base, z hacia arriba (metros).
Articulaciones (rad), con el signo del URDF y de ``/pincher/command``:
q1 ``waist`` (giro de base), q2 ``shoulder``, q3 ``elbow``, q4 ``wrist``.
Positivo en q2, q3 y q4 = el brazo baja.

``Pose.phi`` es la inclinación de la herramienta medida como en la estación:
pi/2 = horizontal, pi = herramienta hacia abajo, 0 = hacia arriba.
Equivale a ``phi = pi/2 + (q2 + q3 + q4)``.

Las dimensiones salen del xacro de ``pincher_description``. Este módulo no depende de ROS.
"""
from dataclasses import dataclass
from math import acos, atan2, cos, hypot, pi, radians, sin

X_HOMBRO = 0.0            # el eje 1 pasa por el origen del marco world
D1 = 0.08945              # altura del eje del hombro
LM = 0.0315               # desplazamiento del codo respecto al eje del brazo
L2X = 0.1010
L2 = hypot(LM, L2X)       # hombro -> codo (0,1058 m)
A_OFF = atan2(L2X, LM)    # inclinación del brazo superior con q2 = 0 (72,68 grados)
L3 = 0.1010               # codo -> muñeca
L4 = 0.1190               # muñeca -> TCP (marco gripper_bar)
ALCANCE_MUNECA = L2 + L3

LIMITES = (               # los de pincher_lab5/config/limites.yaml
    (radians(-120), radians(120)),
    (radians(-100), radians(100)),
    (radians(-100), radians(100)),
    (radians(-100), radians(100)),
)
NOMBRES_BRAZO = ("waist", "shoulder", "elbow", "wrist")
NOMBRES_PINZA = ("gripper",)

# Dedos: posición de cada dedo = DEDO_OFFSET + DEDO_GANANCIA * gripper (m), límites del URDF
DEDO_OFFSET, DEDO_GANANCIA = -0.0265, -0.008
DEDO_MIN, DEDO_MAX = -0.04, -0.015
PINZA_MIN = (DEDO_MAX - DEDO_OFFSET) / DEDO_GANANCIA     # dedos más juntos (cerrada)
PINZA_MAX = pi / 2


class SinSolucion(ValueError):
    """La pose pedida está fuera del alcance o de los límites articulares."""


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    phi: float


def _plano(q):
    """Puntos (r, z) en el plano vertical de la base: codo, muñeca y TCP."""
    _, q2, q3, q4 = q
    th2 = A_OFF - q2
    th3 = -(q2 + q3)
    cab = q2 + q3 + q4
    r_c, z_c = L2 * cos(th2), D1 + L2 * sin(th2)
    r_m, z_m = r_c + L3 * cos(th3), z_c + L3 * sin(th3)
    return (r_c, z_c), (r_m, z_m), (r_m + L4 * cos(cab), z_m - L4 * sin(cab))


def puntos(q):
    """Posiciones (x, y, z) de hombro, codo, muñeca y TCP."""
    q1 = q[0]
    c, m, t = _plano(q)
    salida = [(X_HOMBRO, 0.0, D1)]
    for r, z in (c, m, t):
        salida.append((X_HOMBRO + r * cos(q1), r * sin(q1), z))
    return salida


def directa(q) -> Pose:
    """Pose del TCP (marco gripper_bar)."""
    x, y, z = puntos(q)[-1]
    return Pose(x, y, z, _envolver(pi / 2 + q[1] + q[2] + q[3]))


def dentro_de_limites(q, margen=0.0):
    return all(lo + margen <= v <= hi - margen for v, (lo, hi) in zip(q, LIMITES))


def _envolver(a):
    return atan2(sin(a), cos(a))


def _soluciones(pose: Pose):
    """[(q, codo)] dentro de límites; codo 'arriba' primero."""
    q1 = atan2(pose.y, pose.x - X_HOMBRO) if hypot(pose.x - X_HOMBRO, pose.y) > 1e-9 else 0.0
    r = hypot(pose.x - X_HOMBRO, pose.y)
    cab = pose.phi - pi / 2
    rw = r - L4 * cos(cab)
    zw = pose.z + L4 * sin(cab)
    dz = zw - D1
    d = hypot(rw, dz)
    if d > ALCANCE_MUNECA - 1e-9 or d < abs(L2 - L3) + 1e-9:
        return []
    gamma = atan2(dz, rw)
    cd = max(-1.0, min(1.0, (L2 * L2 + d * d - L3 * L3) / (2 * L2 * d)))
    delta = acos(cd)
    salida = []
    for codo, th2 in (("arriba", gamma + delta), ("abajo", gamma - delta)):
        ec, ez = L2 * cos(th2), D1 + L2 * sin(th2)
        th3 = atan2(zw - ez, rw - ec)
        q2 = A_OFF - th2
        q3 = -th3 - q2
        q4 = cab - q2 - q3
        q = (q1, _envolver(q2), _envolver(q3), _envolver(q4))
        if dentro_de_limites(q) and not autocolision(puntos(q)):
            salida.append((q, codo))
    return salida


def inversa_todas(pose: Pose):
    """Soluciones dentro de límites (hasta 2: codo arriba y codo abajo)."""
    return [q for q, _ in _soluciones(pose)]


def inversa(pose: Pose, semilla=(0.0, 0.0, 0.0, 0.0)):
    """Solución más cercana a ``semilla``, prefiriendo el codo arriba."""
    sols = _soluciones(pose)
    if not sols:
        raise SinSolucion(f"Sin solución para {pose}")

    def costo(par):
        q, codo = par
        return sum((a - b) ** 2 for a, b in zip(q, semilla)) + (10.0 if codo == "abajo" else 0.0)

    return min(sols, key=costo)[0]


def pose_polar(radio, azimut_deg, z, phi_deg) -> Pose:
    """Pose a partir de coordenadas cilíndricas alrededor del eje 1."""
    a = radians(azimut_deg)
    return Pose(X_HOMBRO + radio * cos(a), radio * sin(a), z, radians(phi_deg))


def pinza_de_dedo(pos_dedo):
    """Valor de ``gripper`` (rad) que deja cada dedo en ``pos_dedo`` (m, negativo)."""
    return (pos_dedo - DEDO_OFFSET) / DEDO_GANANCIA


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
