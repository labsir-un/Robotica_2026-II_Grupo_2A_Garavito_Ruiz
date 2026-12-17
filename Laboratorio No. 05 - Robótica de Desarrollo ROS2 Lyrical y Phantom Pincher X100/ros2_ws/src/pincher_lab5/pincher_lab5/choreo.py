"""Coreografía sincronizada por pulsos (beats) con la canción elegida.

La coreografía se define en pulsos, no en segundos. Al fijar el tempo (BPM) de
la canción, cada pulso dura 60/BPM segundos y todo el movimiento queda
sincronizado con la música. Las poses están en grados:
[waist, shoulder, elbow, wrist, gripper].
"""

from typing import List, Tuple

import numpy as np

# Poses clave (grados). Todas verificadas contra límites y altura mínima.
POSES = {
    'reposo':    [0, 0, 0, 0, 0],
    'saludo':    [0, -15, 25, -15, 25],
    'izq':       [35, -5, 30, -20, 0],
    'der':       [-35, -5, 30, -20, 0],
    'alto':      [0, -25, 15, 5, 30],
    'bajo':      [0, 10, 30, -20, 0],
    'ola_a':     [15, 0, 35, -25, 25],
    'ola_b':     [-15, 0, 20, -10, -10],
    'giro_izq':  [50, 5, 25, -15, 25],
    'giro_der':  [-50, 5, 25, -15, -10],
    'pose_final': [0, 10, 30, -20, 0],
}

# (pulsos desde el inicio de la sección, pose). Cada sección dura un número entero de pulsos.
INTRO: List[Tuple[int, str]] = [(0, 'reposo'), (4, 'saludo'), (8, 'alto')]
SECCION_CINTURA: List[Tuple[int, str]] = [
    (4, 'izq'), (8, 'der'), (12, 'izq'), (16, 'der'), (20, 'saludo'),
]
SECCION_OLA: List[Tuple[int, str]] = [
    (2, 'ola_a'), (4, 'ola_b'), (6, 'ola_a'), (8, 'ola_b'),
    (10, 'ola_a'), (12, 'ola_b'), (14, 'bajo'), (16, 'alto'),
]
SECCION_GIRO: List[Tuple[int, str]] = [
    (4, 'giro_izq'), (8, 'giro_der'), (12, 'giro_izq'), (16, 'giro_der'), (20, 'saludo'),
]
CIERRE: List[Tuple[int, str]] = [(4, 'pose_final'), (8, 'reposo')]


def keyframes(bpm: float, min_duration: float = 45.0, lead_in: float = 2.0, lead_out: float = 2.0,
              half_time: bool = False):
    """Devuelve (t_s, Q_deg) de las claves, repitiendo la parte central si hace falta."""
    beat = 60.0 / bpm * (2.0 if half_time else 1.0)   # medio tiempo: cada movimiento dura 2 pulsos
    sections = [INTRO, SECCION_CINTURA, SECCION_OLA, SECCION_GIRO]
    # Se agregan secciones hasta cumplir la duración mínima (sin contar reposo inicial/final)
    seq = list(sections)
    extra = [SECCION_OLA, SECCION_CINTURA, SECCION_GIRO]
    i = 0

    def total(secs):
        return sum(s[-1][0] for s in secs) + CIERRE[-1][0]

    while total(seq) * beat + lead_in + lead_out < min_duration:
        seq.append(extra[i % len(extra)])
        i += 1
    keys = [(0.0, 'reposo')]
    t = lead_in
    keys.append((t, 'reposo'))
    for sec in seq:
        for pulses, name in sec:
            keys.append((t + pulses * beat, name))
        t += sec[-1][0] * beat
    for pulses, name in CIERRE:
        keys.append((t + pulses * beat, name))
    t += CIERRE[-1][0] * beat
    keys.append((t + lead_out, 'reposo'))
    # quitar claves repetidas en el mismo instante
    clean = []
    for tk, nm in keys:
        if clean and abs(clean[-1][0] - tk) < 1e-9:
            continue
        clean.append((tk, nm))
    ts = np.array([c[0] for c in clean])
    Qd = np.array([POSES[c[1]] for c in clean], float)
    return ts, Qd, [c[1] for c in clean]


def sample(ts: np.ndarray, Qd: np.ndarray, rate: float = 50.0):
    """Interpola con Hermite cúbico (tangentes de Catmull-Rom) y devuelve (t, Q_rad)."""
    n = len(ts)
    m = np.zeros_like(Qd)
    for k in range(n):
        if k == 0 or k == n - 1:
            m[k] = 0.0
        else:
            m[k] = (Qd[k + 1] - Qd[k - 1]) / (ts[k + 1] - ts[k - 1])
    t = np.linspace(0.0, ts[-1], int(round(ts[-1] * rate)) + 1)
    Q = np.zeros((len(t), Qd.shape[1]))
    seg = np.clip(np.searchsorted(ts, t, side='right') - 1, 0, n - 2)
    h = ts[seg + 1] - ts[seg]
    s = (t - ts[seg]) / h
    h00 = 2 * s ** 3 - 3 * s ** 2 + 1
    h10 = s ** 3 - 2 * s ** 2 + s
    h01 = -2 * s ** 3 + 3 * s ** 2
    h11 = s ** 3 - s ** 2
    for j in range(Qd.shape[1]):
        Q[:, j] = (h00 * Qd[seg, j] + h10 * h * m[seg, j]
                   + h01 * Qd[seg + 1, j] + h11 * h * m[seg + 1, j])
    return t, np.radians(Q)


def build(bpm: float, rate: float = 50.0, min_duration: float = 45.0, half_time: bool = False):
    ts, Qd, names = keyframes(bpm, min_duration, half_time=half_time)
    t, Q = sample(ts, Qd, rate)
    return t, Q, ts, names
