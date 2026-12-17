"""Gráficas del laboratorio (matplotlib, sin ventana)."""

import math
from pathlib import Path
from typing import Dict, List, Optional

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from . import kinematics as K  # noqa: E402

DEG = 180.0 / math.pi
ETIQ = {'waist': 'Base', 'shoulder': 'Hombro', 'elbow': 'Codo', 'wrist': 'Muñeca', 'gripper': 'Pinza'}


def _save(fig, path) -> str:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return str(path)


def plot_calibration(joint_name: str, q_des_deg, q_meas_deg, path, titulo_extra: str = '') -> str:
    q_des = np.asarray(q_des_deg)
    q_meas = np.asarray(q_meas_deg)
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    ax[0].plot(q_des, q_des, 'k--', label='ideal')
    ax[0].plot(q_des, q_meas, 'o-', label='medido')
    ax[0].set_xlabel('q deseado (grados)')
    ax[0].set_ylabel('q medido (grados)')
    ax[0].set_title(f'{ETIQ.get(joint_name, joint_name)}: deseado vs medido {titulo_extra}')
    ax[0].grid(True)
    ax[0].legend()
    ax[1].bar(range(len(q_des)), q_des - q_meas)
    ax[1].set_xticks(range(len(q_des)))
    ax[1].set_xticklabels([f'{v:.0f}' for v in q_des])
    ax[1].set_xlabel('posición deseada (grados)')
    ax[1].set_ylabel('error (grados)')
    ax[1].set_title('Error e = q deseado - q medido')
    ax[1].grid(True, axis='y')
    return _save(fig, path)


def plot_log(log, joints: List[int], path, titulo: str = '') -> str:
    fig, axes = plt.subplots(len(joints), 1, figsize=(8, 2.6 * len(joints)), sharex=True, squeeze=False)
    for ax, j in zip(axes[:, 0], joints):
        ax.plot(log.t, log.q_des[:, j] * DEG, 'k--', label='deseado')
        ax.plot(log.t, log.q_meas[:, j] * DEG, label='medido')
        ax.set_ylabel(f'{ETIQ[K.JOINT_NAMES[j]]} (grados)')
        ax.grid(True)
        ax.legend(loc='best')
    axes[0, 0].set_title(titulo)
    axes[-1, 0].set_xlabel('tiempo (s)')
    return _save(fig, path)


def plot_profiles(perfiles: Dict[str, tuple], path, joint: int = 1) -> str:
    """Posición, velocidad y aceleración de cada perfil de interpolación."""
    fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    for nombre, (t, Q) in perfiles.items():
        q = Q[:, joint] * DEG
        v = np.gradient(q, t)
        a = np.gradient(v, t)
        ax[0].plot(t, q, label=nombre)
        ax[1].plot(t, v, label=nombre)
        ax[2].plot(t, a, label=nombre)
    ax[0].set_ylabel('posición (grados)')
    ax[1].set_ylabel('velocidad (grados/s)')
    ax[2].set_ylabel('aceleración (grados/s²)')
    ax[2].set_xlabel('tiempo (s)')
    ax[0].set_title(f'Interpolación de {ETIQ[K.JOINT_NAMES[joint]]}: lineal, cúbica y quíntica')
    for a_ in ax:
        a_.grid(True)
        a_.legend(loc='best')
    return _save(fig, path)


def plot_tcp_paths(rutas: Dict[str, np.ndarray], path, titulo: str = '') -> str:
    """Trayectorias del TCP en los planos x-z y x-y."""
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for nombre, P in rutas.items():
        ax[0].plot(P[:, 0] * 1000, P[:, 2] * 1000, label=nombre)
        ax[1].plot(P[:, 0] * 1000, P[:, 1] * 1000, label=nombre)
    ax[0].set_xlabel('x (mm)')
    ax[0].set_ylabel('z (mm)')
    ax[0].set_title('Vista lateral')
    ax[1].set_xlabel('x (mm)')
    ax[1].set_ylabel('y (mm)')
    ax[1].set_title('Vista superior')
    for a_ in ax:
        a_.grid(True)
        a_.axis('equal')
        a_.legend(loc='best')
    fig.suptitle(titulo)
    return _save(fig, path)


def plot_figure(strokes_xy, P_real: Optional[np.ndarray], path, titulo: str) -> str:
    fig, ax = plt.subplots(figsize=(5, 5))
    for k, s in enumerate(strokes_xy):
        ax.plot(-s[:, 1] * 1000, s[:, 0] * 1000, 'k-', lw=2, label='trazo deseado' if k == 0 else None)
    if P_real is not None:
        ax.plot(-P_real[:, 1] * 1000, P_real[:, 0] * 1000, 'r.', ms=2, label='TCP (FK de lo medido)')
    ax.set_xlabel('derecha  (-y, mm)')
    ax.set_ylabel('adelante  (x, mm)')
    ax.set_title(titulo)
    ax.axis('equal')
    ax.grid(True)
    ax.legend(loc='best')
    return _save(fig, path)


def plot_choreo(t, Q, ts_keys, path) -> str:
    fig, ax = plt.subplots(figsize=(10, 4.2))
    for j in range(5):
        ax.plot(t, Q[:, j] * DEG, label=ETIQ[K.JOINT_NAMES[j]])
    for tk in ts_keys:
        ax.axvline(tk, color='0.85', lw=0.6, zorder=0)
    ax.set_xlabel('tiempo (s)')
    ax.set_ylabel('ángulo (grados)')
    ax.set_title('Coreografía: ángulos articulares (líneas verticales = poses clave)')
    ax.grid(True, axis='y')
    ax.legend(ncol=5, loc='upper center', bbox_to_anchor=(0.5, -0.15))
    return _save(fig, path)


def plot_workspace(path, limites) -> str:
    """Espacio de trabajo alcanzable en el plano x-z (cintura en 0)."""
    pts = []
    for q2 in np.radians(np.arange(-100, 101, 5)):
        for q3 in np.radians(np.arange(-100, 101, 5)):
            for q4 in np.radians(np.arange(-100, 101, 10)):
                q = np.array([0, q2, q3, q4])
                P = K.fk_points(q)
                if P[1][2] >= limites.z_min and P[2][2] >= limites.z_min and P[3][2] >= limites.z_min:
                    pts.append(P[3])
    pts = np.array(pts)
    fig, ax = plt.subplots(figsize=(6, 5))
    ax.plot(pts[:, 0] * 1000, pts[:, 2] * 1000, '.', ms=1.5, color='0.55')
    ax.plot(0, K.D1 * 1000, 'ro')
    ax.annotate('eje del hombro', (0, K.D1 * 1000), textcoords='offset points', xytext=(8, -4))
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('Espacio alcanzable del TCP (plano x-z, límites iniciales)')
    ax.axis('equal')
    ax.grid(True)
    return _save(fig, path)
