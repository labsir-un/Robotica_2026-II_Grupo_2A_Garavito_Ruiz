"""Generación de trayectorias articulares y cartesianas (sin ROS)."""
from math import atan2, ceil, cos, sin

from .cinematica import Pose, autocolision, directa, inversa, puntos, SinSolucion

V_MAX = 0.7          # rad/s de diseño (menor que el máximo de lab5/limites.yaml: 0,8 rad/s en hombro y codo)
DT = 0.1             # s entre puntos enviados al controlador
T_MIN = 0.4          # s


def _quintica(s):
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def duracion(q0, qf, v_max=V_MAX):
    # el perfil de quinto orden tiene velocidad pico 1,875 * delta / T
    delta = max(abs(b - a) for a, b in zip(q0, qf))
    return max(T_MIN, 1.875 * delta / v_max)


def articular(q0, qf, v_max=V_MAX, dt=DT):
    """Lista de (t, q) desde q0 (t=0) hasta qf con velocidad y aceleración nulas en los extremos."""
    total = duracion(q0, qf, v_max)
    n = int(ceil(total / dt - 1e-9))
    total = n * dt
    salida = []
    for k in range(n + 1):
        s = _quintica(k / n)
        salida.append((k * dt, tuple(a + s * (b - a) for a, b in zip(q0, qf))))
    return salida


def lineal(q0, destino: Pose, v_lin=0.04, dt=DT):
    """Línea recta del TCP desde la pose de q0 hasta ``destino`` (inclinación interpolada)."""
    origen = directa(q0)
    dist = ((destino.x - origen.x) ** 2 + (destino.y - origen.y) ** 2 + (destino.z - origen.z) ** 2) ** 0.5
    giro = atan2(sin(destino.phi - origen.phi), cos(destino.phi - origen.phi))   # camino angular corto
    total = max(T_MIN, 1.875 * max(dist / v_lin, abs(giro) / V_MAX))
    n = int(ceil(total / dt - 1e-9))
    salida = [(0.0, tuple(q0))]
    q = tuple(q0)
    for k in range(1, n + 1):
        s = _quintica(k / n)
        p = Pose(*(a + s * (b - a) for a, b in zip(
            (origen.x, origen.y, origen.z), (destino.x, destino.y, destino.z))), origen.phi + s * giro)
        q_nuevo = inversa(p, q)
        if max(abs(b - a) for a, b in zip(q, q_nuevo)) > 0.35:
            raise SinSolucion("salto articular en la línea recta (cambio de configuración)")
        q = q_nuevo
        salida.append((k * dt, q))
    return salida


def altura_minima(tray):
    """Menor altura (m) de codo, muñeca y TCP a lo largo de la trayectoria."""
    return min(p[2] for _, q in tray for p in puntos(q)[1:])


def autocolision_trayectoria(tray):
    """Primer problema de autocolisión de la trayectoria (texto) o None."""
    for _, q in tray:
        problemas = autocolision(puntos(q))
        if problemas:
            return problemas[0]
    return None


def trocear(tray, t_trozo=0.5):
    """Divide en tramos cortos (con tiempos relativos) para poder detener entre tramos."""
    trozos, i = [], 0
    while i < len(tray) - 1:
        t0 = tray[i][0]
        j = i + 1
        while j < len(tray) - 1 and tray[j + 1][0] - t0 <= t_trozo + 1e-9:
            j += 1
        trozos.append([(t - t0, q) for t, q in tray[i:j + 1]])
        i = j
    return trozos


def interpolar(trozo, t):
    """Posición en el instante ``t`` de una lista [(t_i, q_i)] (interpolación lineal)."""
    if t <= trozo[0][0]:
        return trozo[0][1]
    for (ta, a), (tb, b) in zip(trozo, trozo[1:]):
        if t <= tb:
            s = (t - ta) / (tb - ta)
            return tuple(x + s * (y - x) for x, y in zip(a, b))
    return trozo[-1][1]
