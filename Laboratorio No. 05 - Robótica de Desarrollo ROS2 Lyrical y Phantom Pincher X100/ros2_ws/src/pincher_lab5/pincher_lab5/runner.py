"""Ejecución de trayectorias con verificación de seguridad y registro."""

from dataclasses import dataclass
import csv
import math
from pathlib import Path
from typing import Optional

import numpy as np

from . import kinematics as K
from . import trajectories as TR
from .limits import Limits, SafetyError


class Interrupted(Exception):
    """El usuario detuvo la ejecución (Ctrl+C)."""


@dataclass
class Log:
    t: np.ndarray
    q_des: np.ndarray       # trayectoria deseada (radianes)
    q_meas: np.ndarray      # posición medida corregida por offset (radianes)

    def save_csv(self, path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, 'w', newline='', encoding='utf-8') as fh:
            w = csv.writer(fh)
            w.writerow(['t_s'] + [f'{n}_des_deg' for n in K.JOINT_NAMES]
                       + [f'{n}_med_deg' for n in K.JOINT_NAMES])
            for k in range(len(self.t)):
                w.writerow([f'{self.t[k]:.4f}']
                           + [f'{math.degrees(v):.4f}' for v in self.q_des[k]]
                           + [f'{math.degrees(v):.4f}' for v in self.q_meas[k]])

    @staticmethod
    def load_csv(path) -> 'Log':
        data = np.genfromtxt(path, delimiter=',', skip_header=1)
        return Log(data[:, 0], np.radians(data[:, 1:6]), np.radians(data[:, 6:11]))

    def error(self) -> np.ndarray:
        return self.q_des - self.q_meas


def stretch_to_limits(t: np.ndarray, Q: np.ndarray, limits: Limits, margin: float = 0.85):
    """Alarga el tiempo de la trayectoria si alguna articulación excede vmax."""
    if len(t) < 3:
        return t
    v = np.abs(np.gradient(Q, axis=0) / np.gradient(t)[:, None])
    ratio = float(np.max(v / (limits.vmax * margin)))
    return t * ratio if ratio > 1.0 else t


def run_trajectory(client, limits: Limits, offsets: np.ndarray, t: np.ndarray, Q: np.ndarray,
                   rate: float = 50.0, check: bool = True, approach: bool = True,
                   desde_actual: bool = False) -> Log:
    """Envía Q(t) al robot y registra lo medido.

    Q está en coordenadas deseadas; al robot se envía Q + offsets. Antes de
    iniciar verifica toda la trayectoria. Si el robot está lejos de Q[0], se
    acerca con una trayectoria quíntica a velocidad reducida.
    """
    if check:
        limits.check_trajectory(Q, t, desde_actual=desde_actual)
    if approach:
        q_now = client.get_q() - offsets
        gap = float(np.max(np.abs(q_now - Q[0])))
        if gap > math.radians(1.0):
            dur = TR.min_duration(q_now, Q[0], 0.5 * float(np.min(limits.vmax)), 'quintica', 1.0)
            ta, Qa = TR.interpolate(q_now, Q[0], dur, rate, 'quintica')
            if check:
                limits.check_trajectory(Qa, ta, desde_actual=True)
            _play(client, offsets, ta, Qa, rate, record=False)
    return _play(client, offsets, t, Q, rate, record=True)


def _play(client, offsets, t, Q, rate, record: bool) -> Optional[Log]:
    t_log, q_log = [], []
    t_start = client.now()
    try:
        for k in range(len(t)):
            client.send(Q[k] + offsets)
            wait = t_start + (t[k + 1] if k + 1 < len(t) else t[k] + 1.0 / rate) - client.now()
            client.sleep(max(0.0, wait))
            if record:
                t_log.append(t[k])
                q_log.append(client.get_q() - offsets)
    except KeyboardInterrupt:
        client.send(client.get_q())
        raise Interrupted('Ejecución detenida por el usuario; el robot se mantiene en su posición actual.')
    if not record:
        return None
    return Log(np.array(t_log), np.array(Q), np.array(q_log))


def hold(client, offsets, q, seconds: float, rate: float = 50.0) -> None:
    n = max(1, int(seconds * rate))
    for _ in range(n):
        client.send(np.asarray(q) + offsets)
        client.sleep(1.0 / rate)


def go_to(client, limits: Limits, offsets, q_goal, rate: float = 50.0, kind: str = 'quintica',
          speed_frac: float = 0.5, settle: float = 0.8) -> Log:
    """Mueve a q_goal con interpolación y espera a que se asiente."""
    q_now = client.get_q() - offsets
    dur = TR.min_duration(q_now, q_goal, speed_frac * float(np.min(limits.vmax)), kind, 0.8)
    t, Q = TR.interpolate(q_now, q_goal, dur, rate, kind)
    log = run_trajectory(client, limits, offsets, t, Q, rate, approach=False, desde_actual=True)
    hold(client, offsets, q_goal, settle, rate)
    return log


def tcp_path(Q: np.ndarray) -> np.ndarray:
    return np.array([K.fk_position(q) for q in Q])


def path_length(P: np.ndarray) -> float:
    return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))) if len(P) > 1 else 0.0


def error_metrics(log: Log, joint: Optional[int] = None) -> dict:
    e = log.error()
    if joint is not None:
        e = e[:, joint]
    return {'max_deg': math.degrees(float(np.max(np.abs(e)))),
            'rmse_deg': math.degrees(float(np.sqrt(np.mean(e ** 2))))}
