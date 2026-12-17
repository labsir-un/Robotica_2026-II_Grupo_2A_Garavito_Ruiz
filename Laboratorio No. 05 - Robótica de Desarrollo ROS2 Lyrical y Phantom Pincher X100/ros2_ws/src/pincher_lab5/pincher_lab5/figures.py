"""Figuras para dibujar con el TCP: triángulo, cuadrado, círculo e iniciales."""

import math
from typing import Dict, List, Tuple

import numpy as np

from . import kinematics as K

# Trazos de letras en una caja de 0.6 x 1.0 (u hacia la derecha, v hacia arriba)
LETTERS: Dict[str, List[List[Tuple[float, float]]]] = {
    'D': [[(0, 0), (0, 1), (0.3, 1), (0.55, 0.8), (0.6, 0.5), (0.55, 0.2), (0.3, 0), (0, 0)]],
    'M': [[(0, 0), (0, 1), (0.3, 0.45), (0.6, 1), (0.6, 0)]],
    'R': [[(0, 0), (0, 1), (0.4, 1), (0.58, 0.88), (0.6, 0.75), (0.58, 0.62), (0.4, 0.5), (0, 0.5)],
          [(0.35, 0.5), (0.6, 0)]],
    'G': [[(0.6, 0.85), (0.45, 1), (0.15, 1), (0, 0.8), (0, 0.2), (0.15, 0), (0.45, 0),
           (0.6, 0.15), (0.6, 0.45), (0.35, 0.45)]],
    'F': [[(0, 0), (0, 1), (0.6, 1)], [(0, 0.5), (0.45, 0.5)]],
    'C': [[(0.6, 0.85), (0.45, 1), (0.15, 1), (0, 0.8), (0, 0.2), (0.15, 0), (0.45, 0), (0.6, 0.15)]],
}


def shape_strokes(name: str, size: float, text: str = 'DM') -> List[np.ndarray]:
    """Trazos (lista de arreglos N x 2) en metros, centrados en el origen.

    Cada trazo se dibuja con la herramienta abajo; entre trazos se levanta.
    Coordenadas (u, v): u hacia la derecha, v hacia arriba, vistas desde arriba
    con la base del robot abajo.
    """
    if name == 'triangulo':
        h = size * math.sqrt(3) / 2
        pts = [(-size / 2, -h / 3), (size / 2, -h / 3), (0, 2 * h / 3), (-size / 2, -h / 3)]
        return [np.array(pts)]
    if name == 'cuadrado':
        s = size / 2
        return [np.array([(-s, -s), (s, -s), (s, s), (-s, s), (-s, -s)])]
    if name == 'circulo':
        a = np.linspace(0, 2 * math.pi, 73)
        return [np.column_stack([size / 2 * np.cos(a), size / 2 * np.sin(a)])]
    if name == 'iniciales':
        text = text.upper()
        gap = 0.25
        width = len(text) * 0.6 + (len(text) - 1) * gap
        strokes = []
        for i, ch in enumerate(text):
            if ch not in LETTERS:
                raise ValueError(f'Letra sin definir: {ch}')
            u0 = i * (0.6 + gap) - width / 2
            for stroke in LETTERS[ch]:
                pts = np.array([(u0 + u, v - 0.5) for u, v in stroke])
                strokes.append(pts * size)
        return strokes
    raise ValueError(f'Figura desconocida: {name}')


def to_cartesian(strokes: List[np.ndarray], center_x: float, center_y: float) -> List[np.ndarray]:
    """Lleva (u, v) al plano de la mesa: v -> +x del robot (adelante), u -> -y (derecha)."""
    out = []
    for s in strokes:
        out.append(np.column_stack([center_x + s[:, 1], center_y - s[:, 0]]))
    return out


def densify(points: np.ndarray, step: float) -> np.ndarray:
    """Subdivide una polilínea en tramos de a lo sumo ``step`` metros."""
    out = [points[0]]
    for a, b in zip(points[:-1], points[1:]):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * k / n)
    return np.array(out)


def plan_drawing(strokes_xy: List[np.ndarray], z_draw: float, z_lift: float, phi: float,
                 elbow: str, speed_draw: float = 0.02, speed_travel: float = 0.05,
                 step: float = 0.002, rate: float = 50.0):
    """Convierte trazos cartesianos en una trayectoria articular.

    Devuelve (t, Q, pen_down) con Q de N x 4 y pen_down booleano por muestra.
    Lanza ValueError si algún punto es inalcanzable.
    """
    pts, times, down = [], [], []
    t_acc = 0.0
    prev = None

    def add(p3, speed, pen):
        nonlocal t_acc, prev
        if prev is not None:
            dist = float(np.linalg.norm(p3 - prev))
            t_acc += dist / speed
        pts.append(p3)
        times.append(t_acc)
        down.append(pen)
        prev = p3

    for s in strokes_xy:
        start = np.array([s[0][0], s[0][1], z_lift])
        add(start, speed_travel, False)
        first = np.array([s[0][0], s[0][1], z_draw])
        for p in densify(np.array([start, first]), step)[1:]:
            add(p, speed_draw, False)
        for p in densify(s, step)[1:]:
            add(np.array([p[0], p[1], z_draw]), speed_draw, True)
        last = pts[-1]
        for p in densify(np.array([last, [last[0], last[1], z_lift]]), step)[1:]:
            add(p, speed_draw, False)
    P = np.array(pts)
    Q = []
    for k, p in enumerate(P):
        sol = K.ik(p[0], p[1], p[2], phi, elbow)
        if sol is None:
            raise ValueError(f'Punto inalcanzable: x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f}')
        Q.append(sol.q)
    t = np.array(times)
    # remuestreo uniforme
    n = int(round(t[-1] * rate)) + 1
    tn = np.linspace(0, t[-1], n)
    Qn = np.column_stack([np.interp(tn, t, np.array(Q)[:, j]) for j in range(4)])
    Pn = np.column_stack([np.interp(tn, t, P[:, j]) for j in range(3)])
    dn = np.interp(tn, t, np.array(down, float)) > 0.5
    return tn, Qn, Pn, dn
