"""Límites seguros del robot y verificación de poses y trayectorias."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml

from . import kinematics as K


class SafetyError(Exception):
    """Se lanza cuando un comando viola un límite seguro."""


def config_dir() -> Path:
    """Carpeta config del paquete (instalada o del repositorio)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('pincher_lab5')) / 'config'
    except Exception:  # noqa: BLE001 - ejecución fuera de ROS
        return Path(__file__).resolve().parent.parent / 'config'


@dataclass
class Limits:
    lower: np.ndarray            # rad
    upper: np.ndarray            # rad
    vmax: np.ndarray             # rad/s
    z_min: float                 # altura mínima de codo, muñeca y TCP (m)
    safe_pose: np.ndarray        # rad

    def margin(self) -> np.ndarray:
        return np.minimum(self.upper, 1e9) - self.lower

    def check_q(self, q, z_min: Optional[float] = None) -> List[str]:
        """Lista de violaciones de una pose (vacía si es segura).

        z_min permite usar un piso distinto del de la configuración (ver
        ``check_trajectory(..., desde_actual=True)``).
        """
        q = np.asarray(q, float)
        z_lim = self.z_min if z_min is None else z_min
        problems = []
        for i, name in enumerate(K.JOINT_NAMES):
            if q[i] < self.lower[i] - 1e-9 or q[i] > self.upper[i] + 1e-9:
                problems.append(
                    f'{name}={math.degrees(q[i]):.1f} grados fuera de '
                    f'[{math.degrees(self.lower[i]):.0f}, {math.degrees(self.upper[i]):.0f}]')
        pts = K.fk_points(q)
        for label, p in zip(('codo', 'muneca', 'TCP'), pts[1:]):
            if p[2] < z_lim - 1e-9:
                problems.append(f'{label} a z={p[2] * 1000:.0f} mm por debajo de {z_lim * 1000:.0f} mm')
        problems += K.autocolision(pts)
        return problems

    def check_trajectory(self, Q: np.ndarray, t: Optional[np.ndarray] = None,
                         desde_actual: bool = False) -> None:
        """Lanza SafetyError si alguna muestra viola límites o velocidades.

        desde_actual=True es para trayectorias cuya primera muestra es la pose
        MEDIDA del robot (acercamientos y go_to). Si el robot ya está por debajo
        de la altura mínima (por ejemplo, vencido por la gravedad en Gazebo), la
        trayectoria no queda bloqueada: se permite salir de ahí siempre que
        ningún punto quede más bajo que el de partida y la meta sea segura.
        """
        piso = None
        if desde_actual and len(Q):
            z0 = min(p[2] for p in K.fk_points(np.asarray(Q[0], float))[1:])
            if z0 < self.z_min - 1e-9:
                piso = z0 - 1e-3
                problemas_meta = self.check_q(Q[-1])
                if problemas_meta:
                    raise SafetyError('Meta: ' + '; '.join(problemas_meta))
        for k in range(len(Q)):
            problems = self.check_q(Q[k], z_min=piso)
            if problems:
                raise SafetyError(f'Muestra {k}: ' + '; '.join(problems))
        if t is not None and len(t) > 2:
            v = np.abs(np.gradient(Q, axis=0) / np.gradient(t)[:, None])
            over = np.where(v.max(axis=0) > self.vmax * 1.001)[0]
            if len(over):
                names = ', '.join(K.JOINT_NAMES[i] for i in over)
                raise SafetyError(f'Velocidad excedida en: {names}')


def load_limits(path: Optional[Path] = None) -> Limits:
    path = Path(path) if path else config_dir() / 'limites.yaml'
    with open(path, 'r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh)
    names = K.JOINT_NAMES
    lower = np.radians([data['articulaciones'][n]['inferior_deg'] for n in names])
    upper = np.radians([data['articulaciones'][n]['superior_deg'] for n in names])
    vmax = np.array([data['articulaciones'][n]['vel_max_rad_s'] for n in names])
    safe = np.radians(data['pose_segura_deg'])
    return Limits(lower, upper, vmax, float(data['z_min_m']), safe)


def load_offsets(path: Optional[Path] = None) -> np.ndarray:
    """Offsets de cero en radianes (q_cmd = q_deseado + offset)."""
    path = Path(path) if path else config_dir() / 'calibracion.yaml'
    if not Path(path).exists():
        return np.zeros(5)
    with open(path, 'r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh) or {}
    off = data.get('offset_cero_deg', {})
    return np.radians([float(off.get(n, 0.0)) for n in K.JOINT_NAMES])
