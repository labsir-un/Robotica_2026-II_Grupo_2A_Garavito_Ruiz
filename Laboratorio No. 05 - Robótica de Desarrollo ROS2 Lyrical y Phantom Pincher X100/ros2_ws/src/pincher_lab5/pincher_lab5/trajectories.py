"""Generación de trayectorias articulares (radianes y segundos)."""

import math
from typing import Tuple

import numpy as np

# Pico de velocidad de cada perfil respecto a la velocidad media (delta / T)
PEAK_FACTOR = {'lineal': 1.0, 'cubica': 1.5, 'quintica': 1.875}


def blend(kind: str, tau: np.ndarray) -> np.ndarray:
    """Función de mezcla s(tau) con tau en [0, 1]."""
    tau = np.clip(tau, 0.0, 1.0)
    if kind == 'lineal':
        return tau
    if kind == 'cubica':
        return 3.0 * tau ** 2 - 2.0 * tau ** 3
    if kind == 'quintica':
        return 10.0 * tau ** 3 - 15.0 * tau ** 4 + 6.0 * tau ** 5
    raise ValueError(f'Perfil desconocido: {kind}')


def min_duration(q0, q1, vmax: float, kind: str = 'quintica', t_min: float = 0.5) -> float:
    """Duración mínima para no superar vmax (rad/s) en ninguna articulación."""
    delta = np.max(np.abs(np.asarray(q1, float) - np.asarray(q0, float)))
    return max(t_min, PEAK_FACTOR[kind] * delta / vmax)


def interpolate(q0, q1, duration: float, rate: float = 50.0,
                kind: str = 'quintica') -> Tuple[np.ndarray, np.ndarray]:
    """Trayectoria punto a punto. Devuelve (t, Q) con Q de forma N x n."""
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    n = max(2, int(round(duration * rate)) + 1)
    t = np.linspace(0.0, duration, n)
    s = blend(kind, t / duration)
    return t, q0 + np.outer(s, q1 - q0)


def sequential(q0, q1, order, vmax: float, rate: float = 50.0,
               kind: str = 'quintica', t_min: float = 0.5):
    """Mueve una articulación a la vez en el orden dado (lista de índices)."""
    q = np.asarray(q0, float).copy()
    q1 = np.asarray(q1, float)
    ts, Qs = [], []
    t_off = 0.0
    for j in order:
        if abs(q1[j] - q[j]) < 1e-9:
            continue
        goal = q.copy()
        goal[j] = q1[j]
        dur = max(t_min, PEAK_FACTOR[kind] * abs(q1[j] - q[j]) / vmax)
        t, Q = interpolate(q, goal, dur, rate, kind)
        ts.append(t + t_off)
        Qs.append(Q)
        t_off += dur
        q = goal
    if not ts:
        return np.array([0.0]), q[None, :]
    return np.concatenate(ts), np.vstack(Qs)


def sinusoid(q0, joint: int, amplitude: float, freq: float, cycles: float = 3.0,
             rate: float = 50.0, ramp: float = 0.0):
    """q(t) = q0 + A sin(2 pi f t) en una articulación; el resto queda fijo."""
    q0 = np.asarray(q0, float)
    duration = cycles / freq
    n = int(round(duration * rate)) + 1
    t = np.linspace(0.0, duration, n)
    Q = np.tile(q0, (n, 1))
    Q[:, joint] = q0[joint] + amplitude * np.sin(2.0 * math.pi * freq * t)
    return t, Q


def smoothness(t: np.ndarray, Q: np.ndarray) -> dict:
    """Velocidad pico, aceleración RMS y jerk RMS (rad/s, rad/s^2, rad/s^3)."""
    if len(t) < 4:
        return {'vel_max': 0.0, 'acc_rms': 0.0, 'jerk_rms': 0.0}
    dt = np.gradient(t)
    v = np.gradient(Q, axis=0) / dt[:, None]
    a = np.gradient(v, axis=0) / dt[:, None]
    j = np.gradient(a, axis=0) / dt[:, None]
    return {
        'vel_max': float(np.max(np.abs(v))),
        'acc_rms': float(np.sqrt(np.mean(a ** 2))),
        'jerk_rms': float(np.sqrt(np.mean(j ** 2))),
    }


def resample(t: np.ndarray, Q: np.ndarray, rate: float):
    """Remuestrea a una tasa fija por interpolación lineal."""
    n = max(2, int(round(t[-1] * rate)) + 1)
    tn = np.linspace(0.0, t[-1], n)
    return tn, np.column_stack([np.interp(tn, t, Q[:, k]) for k in range(Q.shape[1])])
