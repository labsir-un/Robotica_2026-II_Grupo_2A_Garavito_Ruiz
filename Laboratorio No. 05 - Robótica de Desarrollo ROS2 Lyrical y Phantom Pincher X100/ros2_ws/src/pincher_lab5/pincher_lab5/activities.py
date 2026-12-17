"""Actividades 4 a 15 del Laboratorio 5."""

from dataclasses import dataclass, field
import csv
import math
from pathlib import Path
import shutil
import subprocess
import time
from typing import Callable, List, Optional, Sequence

import numpy as np
import yaml

from . import choreo as CH
from . import figures as FG
from . import kinematics as K
from . import plots as PL
from . import runner as RN
from . import trajectories as TR
from .limits import Limits, SafetyError, config_dir

DEG = 180.0 / math.pi
RAD = math.pi / 180.0

# Configuraciones de la Actividad 7 (grados): base, hombro, codo, muñeca, pinza
CONFIGS_LAB = [
    [0, 0, 0, 0, 0],
    [25, 25, 20, -20, 0],
    [-35, 35, -30, 30, 0],
    [85, -20, 55, 25, 0],
    [80, -35, 55, -45, 0],
]

# Pose de apoyo para calibrar cada articulación: las demás se fijan (grados) de modo que
# todo el barrido de +-54 grados quede por encima de la altura mínima.
POSE_APOYO_CALIB = {
    0: [0, 0, 0, 0, 0],
    1: [0, 0, -40, 0, 0],
    2: [0, -30, 0, 0, 0],
    3: [0, -20, -10, 0, 0],
    4: [0, 0, 0, 0, 0],
}

TABLA_IDENT = [
    # Articulación, ID, referencia, sentido positivo, función
    ('Base (waist)', 1, 'centro del servo (512 en AX-12A, 2048 en XL430)', 'antihorario visto desde arriba (+z)', 'Gira todo el brazo alrededor del eje vertical'),
    ('Hombro (shoulder)', 2, 'centro del servo', 'el brazo baja hacia adelante (giro horario visto desde el lado)', 'Levanta o baja el brazo superior'),
    ('Codo (elbow)', 3, 'centro del servo', 'el antebrazo baja', 'Extiende o recoge el antebrazo'),
    ('Muñeca (wrist)', 4, 'centro del servo', 'la herramienta baja', 'Inclina la pinza (cabeceo)'),
    ('Pinza (gripper)', 5, 'centro del servo', 'verificar en el robot (abre o cierra)', 'Abre y cierra los dedos'),
]


@dataclass
class Ctx:
    client: object
    limits: Limits
    offsets: np.ndarray
    outdir: Path
    rate: float = 50.0
    say: Callable[[str], None] = print
    ask: Callable[[str], str] = input
    sim: bool = False
    cal_path: Optional[Path] = None

    def path(self, name: str) -> Path:
        self.outdir.mkdir(parents=True, exist_ok=True)
        return self.outdir / name


def _fmt(q) -> str:
    return '[' + ', '.join(f'{math.degrees(v):7.2f}' for v in q) + ']'


def _table(headers, rows) -> str:
    w = [max(len(str(h)), *(len(str(r[i])) for r in rows)) for i, h in enumerate(headers)]
    line = '| ' + ' | '.join(str(h).ljust(w[i]) for i, h in enumerate(headers)) + ' |'
    sep = '|' + '|'.join('-' * (x + 2) for x in w) + '|'
    body = ['| ' + ' | '.join(str(c).ljust(w[i]) for i, c in enumerate(r)) + ' |' for r in rows]
    return '\n'.join([line, sep] + body)


def _write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')


# ---------------------------------------------------------------- Actividad 2
def identificacion(ctx: Ctx) -> str:
    rows = [(n, i, r, s, f) for n, i, r, s, f in TABLA_IDENT]
    txt = _table(['Articulación', 'ID', 'Referencia', 'Sentido positivo', 'Función'], rows)
    _write_text(ctx.path('identificacion.md'), txt + '\n')
    ctx.say(txt)
    return txt


# ---------------------------------------------------------------- Actividad 4
def mover_articulacion(ctx: Ctx, joint: int, angles_deg: Sequence[float]) -> RN.Log:
    lim = ctx.limits
    q_ref = ctx.client.get_q() - ctx.offsets
    logs = []
    rows = []
    for ang in angles_deg:
        q_goal = q_ref.copy()
        q_goal[joint] = ang * RAD
        problems = lim.check_q(q_goal)
        if problems:
            raise SafetyError('; '.join(problems))
        log = RN.go_to(ctx.client, lim, ctx.offsets, q_goal, ctx.rate, settle=1.2)
        meas = (ctx.client.get_q() - ctx.offsets)[joint] * DEG
        rows.append((f'{ang:.1f}', f'{meas:.2f}', f'{ang - meas:.2f}'))
        logs.append(log)
    logs.append(RN.go_to(ctx.client, lim, ctx.offsets, q_ref, ctx.rate, settle=1.2))
    big = _merge(logs)
    name = K.JOINT_NAMES[joint]
    big.save_csv(ctx.path(f'a4_{name}.csv'))
    PL.plot_log(big, [joint], ctx.path(f'a4_{name}.png'), f'Actividad 4: {name}')
    ctx.say(_table(['q deseado (°)', 'q medido (°)', 'error (°)'], rows))
    return big


def _merge(logs: List[RN.Log]) -> RN.Log:
    t, qd, qm = [], [], []
    off = 0.0
    for lg in logs:
        t.append(lg.t + off)
        off += lg.t[-1] + 1.0 / 50.0
        qd.append(lg.q_des)
        qm.append(lg.q_meas)
    return RN.Log(np.concatenate(t), np.vstack(qd), np.vstack(qm))


# ---------------------------------------------------------------- Actividad 5
def calibrar(ctx: Ctx, joint: int, positions_deg: Optional[Sequence[float]] = None,
             manual: bool = False, guardar: bool = False) -> dict:
    """Mide el error articular en 5 posiciones y calcula el offset de cero.

    Con ``manual`` se pide por teclado el ángulo medido con un instrumento
    externo (transportador o inclinómetro). Sin él se usa la lectura del encoder.
    """
    lim = ctx.limits
    zero = np.zeros(5)
    name = K.JOINT_NAMES[joint]
    if positions_deg is None:
        lo = max(math.degrees(lim.lower[joint]), -60.0) * 0.9
        hi = min(math.degrees(lim.upper[joint]), 60.0) * 0.9
        positions_deg = list(np.round(np.linspace(lo, hi, 5), 1))
    q_apoyo = np.radians(POSE_APOYO_CALIB[joint])
    RN.go_to(ctx.client, lim, zero, q_apoyo, ctx.rate, settle=1.0)
    des, med = [], []
    for ang in positions_deg:
        q_goal = q_apoyo.copy()
        q_goal[joint] = ang * RAD
        problems = lim.check_q(q_goal)
        if problems:
            raise SafetyError('; '.join(problems))
        RN.go_to(ctx.client, lim, zero, q_goal, ctx.rate, settle=1.5)
        enc = ctx.client.get_q()[joint] * DEG
        if manual:
            txt = ctx.ask(f'  {name}: deseado {ang:.1f}°, encoder {enc:.2f}°. Ángulo medido con el instrumento (°): ')
            value = float(txt.replace(',', '.'))
        elif ctx.sim and hasattr(ctx.client, 'get_q_external'):
            value = ctx.client.get_q_external()[joint] * DEG
        else:
            value = enc
        des.append(ang)
        med.append(value)
    RN.go_to(ctx.client, lim, zero, q_apoyo, ctx.rate, settle=1.0)
    RN.go_to(ctx.client, lim, zero, lim.safe_pose, ctx.rate, settle=1.0)
    des_a, med_a = np.array(des), np.array(med)
    err = des_a - med_a
    result = {
        'articulacion': name,
        'q_deseado_deg': des_a.tolist(),
        'q_medido_deg': med_a.tolist(),
        'error_deg': err.tolist(),
        'error_max_deg': float(np.max(np.abs(err))),
        'error_medio_deg': float(np.mean(np.abs(err))),
        'offset_cero_deg': float(np.mean(err)),
    }
    with open(ctx.path(f'a5_calibracion_{name}.csv'), 'w', newline='', encoding='utf-8') as fh:
        w = csv.writer(fh)
        w.writerow(['q_deseado_deg', 'q_medido_deg', 'error_deg'])
        for a, b, e in zip(des_a, med_a, err):
            w.writerow([f'{a:.3f}', f'{b:.3f}', f'{e:.3f}'])
    PL.plot_calibration(name, des_a, med_a, ctx.path(f'a5_calibracion_{name}.png'))
    ctx.say(_table(['q deseado (°)', 'q medido (°)', 'e (°)'],
                   [(f'{a:.1f}', f'{b:.2f}', f'{e:.2f}') for a, b, e in zip(des_a, med_a, err)]))
    ctx.say(f'  error máximo {result["error_max_deg"]:.2f}°, error medio absoluto '
            f'{result["error_medio_deg"]:.2f}°, offset de cero {result["offset_cero_deg"]:.2f}°')
    if guardar:
        guardar_offset(name, result['offset_cero_deg'], ctx.cal_path)
        ctx.say(f'  Offset de {name} guardado en calibracion.yaml')
    return result


def guardar_offset(joint_name: str, valor_deg: float, path: Optional[Path] = None) -> None:
    path = Path(path) if path else config_dir() / 'calibracion.yaml'
    data = {'offset_cero_deg': {n: 0.0 for n in K.JOINT_NAMES}}
    if path.exists():
        data = yaml.safe_load(path.read_text(encoding='utf-8')) or data
    data.setdefault('offset_cero_deg', {})[joint_name] = round(float(valor_deg), 3)
    path.write_text('# Offsets de cero (grados): q_comando = q_deseado + offset\n'
                    + yaml.safe_dump(data, sort_keys=False), encoding='utf-8')


# ---------------------------------------------------------------- Actividad 7
def validar_configs(ctx: Ctx, configs=None, ajustar: bool = False):
    """Revisa cada configuración contra límites y altura mínima."""
    configs = configs or CONFIGS_LAB
    out = []
    for k, c in enumerate(configs, 1):
        q = np.radians(c)
        problems = ctx.limits.check_q(q)
        used = list(c)
        note = 'segura'
        if problems:
            if ajustar:
                q = np.clip(q, ctx.limits.lower, ctx.limits.upper)
                used = list(np.round(q * DEG, 1))
                problems = ctx.limits.check_q(q)
                note = 'ajustada a límites' if not problems else 'INSEGURA: ' + '; '.join(problems)
            else:
                note = 'INSEGURA: ' + '; '.join(problems)
        p = K.fk(q)
        out.append({'n': k, 'original': list(c), 'usada': used, 'nota': note, 'tcp_mm': [p.x * 1000, p.y * 1000, p.z * 1000]})
    return out


def configuraciones(ctx: Ctx, configs=None, ajustar: bool = False, pausa: float = 1.5) -> RN.Log:
    info = validar_configs(ctx, configs, ajustar)
    bad = [i for i in info if i['nota'].startswith('INSEGURA')]
    if bad:
        raise SafetyError('; '.join(f'config {i["n"]}: {i["nota"]}' for i in bad))
    logs = []
    lim = ctx.limits
    for i in info:
        q = np.radians(i['usada'])
        logs.append(RN.go_to(ctx.client, lim, ctx.offsets, q, ctx.rate, settle=pausa))
    logs.append(RN.go_to(ctx.client, lim, ctx.offsets, lim.safe_pose, ctx.rate, settle=pausa))
    big = _merge(logs)
    big.save_csv(ctx.path('a7_configuraciones.csv'))
    PL.plot_log(big, [0, 1, 2, 3], ctx.path('a7_configuraciones.png'), 'Actividad 7: movimiento simultáneo por configuraciones')
    rows = [(i['n'], i['usada'], f'({i["tcp_mm"][0]:.1f}, {i["tcp_mm"][1]:.1f}, {i["tcp_mm"][2]:.1f})', i['nota']) for i in info]
    ctx.say(_table(['#', 'q usada (°)', 'TCP x,y,z (mm)', 'estado'], rows))
    return big


# ---------------------------------------------------------------- Actividad 8
def secuencial_vs_simultaneo(ctx: Ctx, q0_deg=None, q1_deg=None, speed_frac: float = 0.5) -> dict:
    lim = ctx.limits
    q0 = np.radians(q0_deg if q0_deg is not None else CONFIGS_LAB[0])
    q1 = np.radians(q1_deg if q1_deg is not None else CONFIGS_LAB[3])
    vmax = speed_frac * float(np.min(lim.vmax))
    res = {}
    paths = {}
    for modo in ('simultaneo', 'secuencial'):
        RN.go_to(ctx.client, lim, ctx.offsets, q0, ctx.rate, settle=1.0)
        if modo == 'simultaneo':
            dur = TR.min_duration(q0, q1, vmax, 'quintica', 0.8)
            t, Q = TR.interpolate(q0, q1, dur, ctx.rate, 'quintica')
        else:
            t, Q = TR.sequential(q0, q1, [0, 1, 2, 3, 4], vmax, ctx.rate, 'quintica')
        log = RN.run_trajectory(ctx.client, lim, ctx.offsets, t, Q, ctx.rate, approach=False)
        P = RN.tcp_path(log.q_meas)
        sm = TR.smoothness(log.t, log.q_meas)
        res[modo] = {'tiempo_s': float(t[-1]), 'recorrido_tcp_mm': RN.path_length(P) * 1000,
                     'jerk_rms': sm['jerk_rms'], 'acc_rms': sm['acc_rms'], 'vel_max': sm['vel_max']}
        paths[modo] = P
        log.save_csv(ctx.path(f'a8_{modo}.csv'))
        PL.plot_log(log, [0, 1, 2, 3, 4], ctx.path(f'a8_{modo}.png'), f'Actividad 8: {modo}')
    PL.plot_tcp_paths(paths, ctx.path('a8_trayectoria_tcp.png'), 'Trayectoria del TCP: simultáneo vs secuencial')
    RN.go_to(ctx.client, lim, ctx.offsets, lim.safe_pose, ctx.rate)
    ctx.say(_table(['modo', 'tiempo (s)', 'recorrido TCP (mm)', 'acc RMS (rad/s²)', 'jerk RMS (rad/s³)'],
                   [(m, f'{r["tiempo_s"]:.2f}', f'{r["recorrido_tcp_mm"]:.0f}', f'{r["acc_rms"]:.2f}', f'{r["jerk_rms"]:.1f}')
                    for m, r in res.items()]))
    return res


# ---------------------------------------------------------------- Actividad 9
def interpolacion(ctx: Ctx, q0_deg=None, q1_deg=None, duracion: float = 3.0) -> dict:
    lim = ctx.limits
    q0 = np.radians(q0_deg if q0_deg is not None else [0, 0, 0, 0, 0])
    q1 = np.radians(q1_deg if q1_deg is not None else [40, 25, 30, -20, 0])
    out = {}
    perfiles = {}
    for kind in ('lineal', 'cubica', 'quintica'):
        RN.go_to(ctx.client, lim, ctx.offsets, q0, ctx.rate, settle=1.0)
        t, Q = TR.interpolate(q0, q1, duracion, ctx.rate, kind)
        log = RN.run_trajectory(ctx.client, lim, ctx.offsets, t, Q, ctx.rate, approach=False)
        perfiles[kind] = (log.t, log.q_des)
        out[kind] = {**TR.smoothness(log.t, log.q_des),
                     **{f'{k}_med': v for k, v in TR.smoothness(log.t, log.q_meas).items()},
                     **RN.error_metrics(log)}
        log.save_csv(ctx.path(f'a9_{kind}.csv'))
        PL.plot_log(log, [0, 1, 2, 3], ctx.path(f'a9_{kind}.png'), f'Actividad 9: perfil {kind}')
    PL.plot_profiles(perfiles, ctx.path('a9_perfiles.png'), joint=1)
    RN.go_to(ctx.client, lim, ctx.offsets, lim.safe_pose, ctx.rate)
    ctx.say(_table(['perfil', 'vel pico (rad/s)', 'acc RMS (rad/s²)', 'jerk RMS (rad/s³)', 'error máx (°)'],
                   [(k, f'{v["vel_max"]:.2f}', f'{v["acc_rms"]:.2f}', f'{v["jerk_rms"]:.1f}', f'{v["max_deg"]:.2f}')
                    for k, v in out.items()]))
    return out


# --------------------------------------------------------------- Actividad 10
def senoidal(ctx: Ctx, joint: int, amplitudes_deg=(10.0, 20.0), freqs_hz=(0.1, 0.25), ciclos: float = 3.0) -> list:
    lim = ctx.limits
    q0 = np.array(lim.safe_pose, float)
    q0[1:4] = np.radians([0.0, 20.0, -10.0])
    q0[joint] = 0.0 if joint == 0 else q0[joint]
    rows, results = [], []
    name = K.JOINT_NAMES[joint]
    for A in amplitudes_deg:
        for f in freqs_hz:
            t, Q = TR.sinusoid(q0, joint, A * RAD, f, ciclos, ctx.rate)
            RN.go_to(ctx.client, lim, ctx.offsets, Q[0], ctx.rate, settle=1.0)
            log = RN.run_trajectory(ctx.client, lim, ctx.offsets, t, Q, ctx.rate, approach=False)
            m = RN.error_metrics(log, joint)
            tag = f'A{A:g}_f{f:g}'
            log.save_csv(ctx.path(f'a10_{name}_{tag}.csv'))
            PL.plot_log(log, [joint], ctx.path(f'a10_{name}_{tag}.png'),
                        f'Actividad 10: {name}, A={A:g}°, f={f:g} Hz')
            results.append({'A_deg': A, 'f_hz': f, **m})
            rows.append((f'{A:g}', f'{f:g}', f'{m["max_deg"]:.2f}', f'{m["rmse_deg"]:.2f}'))
    RN.go_to(ctx.client, lim, ctx.offsets, lim.safe_pose, ctx.rate)
    ctx.say(_table(['A (°)', 'f (Hz)', 'error máx (°)', 'RMSE (°)'], rows))
    return results


# --------------------------------------------------------------- Actividad 11
def tabla_fk(ctx: Ctx, configs=None) -> str:
    configs = configs or CONFIGS_LAB
    rows = []
    for k, c in enumerate(configs, 1):
        p = K.fk(np.radians(c))
        rows.append((k, ', '.join(f'{v:g}' for v in c[:4]), f'{p.x * 1000:.1f}', f'{p.y * 1000:.1f}', f'{p.z * 1000:.1f}',
                     f'{p.roll * DEG:.1f}', f'{p.pitch * DEG:.1f}', f'{p.yaw * DEG:.1f}'))
    txt = _table(['#', 'q1..q4 (°)', 'x (mm)', 'y (mm)', 'z (mm)', 'roll (°)', 'pitch (°)', 'yaw (°)'], rows)
    _write_text(ctx.path('a11_fk_configs.md'), txt + '\n')
    ctx.say(txt)
    return txt


# --------------------------------------------------------------- Actividad 12
PUNTOS_IK = [  # x, y, z (m), phi (grados): phi > 0 = herramienta apunta hacia abajo
    (0.150, 0.000, 0.080, 45.0),
    (0.180, 0.060, 0.100, 30.0),
    (0.120, -0.080, 0.060, 60.0),
    (0.100, 0.100, 0.120, 20.0),
    (0.200, -0.040, 0.150, 0.0),
    (0.350, 0.000, 0.100, 0.0),     # inalcanzable a propósito
]


def cinematica_inversa(ctx: Ctx, puntos=None, codo: str = 'auto', ejecutar: bool = False) -> list:
    puntos = puntos or PUNTOS_IK
    results = []
    rows = []
    q_now = (ctx.client.get_q() - ctx.offsets) if ejecutar else np.zeros(5)
    for k, (x, y, z, phi) in enumerate(puntos, 1):
        sols = K.ik_all(x, y, z, phi * RAD)
        info = {'punto': (x, y, z, phi), 'soluciones': []}
        if not sols:
            rows.append((k, f'({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) θ={phi:.0f}°', '-', '-', 'INALCANZABLE'))
            results.append(info)
            continue
        valid = []
        for s in sols:
            q5 = np.append(s.q, 0.0)
            problems = ctx.limits.check_q(q5)
            if problems:
                rows.append((k, f'({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) θ={phi:.0f}°', s.elbow,
                             _fmt(s.q[:4]), 'DESCARTADA: ' + '; '.join(problems)))
            else:
                valid.append(s)
                rows.append((k, f'({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) θ={phi:.0f}°', s.elbow, _fmt(s.q[:4]), 'válida'))
        info['soluciones'] = [(s.elbow, s.q) for s in valid]
        if codo != 'auto':
            valid = [s for s in valid if s.elbow == codo]
        if valid:
            best = min(valid, key=lambda s: float(np.sum((s.q - q_now[:4]) ** 2)))
            info['elegida'] = best
            if ejecutar:
                goal = np.append(best.q, q_now[4])
                RN.go_to(ctx.client, ctx.limits, ctx.offsets, goal, ctx.rate, settle=1.0)
                q_meas = ctx.client.get_q() - ctx.offsets
                p = K.fk(q_meas)
                info['tcp_medido_mm'] = (p.x * 1000, p.y * 1000, p.z * 1000)
                q_now = q_meas
        results.append(info)
    ctx.say(_table(['#', 'objetivo (mm), θ', 'codo', 'q1..q4 (°)', 'estado'], rows))
    _write_text(ctx.path('a12_ik.md'), _table(['#', 'objetivo (mm), θ', 'codo', 'q1..q4 (°)', 'estado'], rows) + '\n')
    if ejecutar:
        RN.go_to(ctx.client, ctx.limits, ctx.offsets, ctx.limits.safe_pose, ctx.rate)
    return results


# --------------------------------------------------------------- Actividad 13
def _leer_poses(path: Path) -> List[dict]:
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    poses = data['poses']
    for p in poses:
        if len(p['q_deg']) != 5:
            raise ValueError(f'Pose {p.get("nombre")}: se esperan 5 ángulos')
    return poses


def teach(ctx: Ctx, path: Path, n_poses: int = 8) -> List[dict]:
    """Enseñanza: se libera el torque, el usuario mueve el brazo y guarda poses."""
    client = ctx.client
    ctx.say('Se deshabilitará el torque. SOSTÉN el brazo con la mano antes de continuar.')
    ctx.ask('Pulsa Enter cuando estés listo... ')
    client.set_torque(False)
    poses = []
    try:
        for k in range(1, n_poses + 1):
            nombre = ctx.ask(f'Pose {k}/{n_poses}: mueve el brazo a mano y escribe un nombre (Enter = pose{k}): ').strip() or f'pose{k}'
            tiempo = ctx.ask('  Tiempo de transición hacia esta pose en segundos (Enter = 2.0): ').strip()
            q = (client.get_q() - ctx.offsets) * DEG
            poses.append({'nombre': nombre, 't_s': float(tiempo.replace(',', '.')) if tiempo else 2.0,
                          'q_deg': [round(float(v), 2) for v in q]})
            ctx.say(f'  guardada {nombre}: {_fmt(np.radians(q))}')
    finally:
        q_now = client.get_q()
        client.set_speed(30)           # velocidad baja para que no salte a la meta anterior
        client.set_torque(True)
        client.send(q_now)
    Path(path).write_text('# Poses de teach and repeat (grados): base, hombro, codo, muñeca, pinza\n'
                          + yaml.safe_dump({'poses': poses}, sort_keys=False, allow_unicode=True), encoding='utf-8')
    ctx.say(f'Poses guardadas en {path}')
    return poses


def repetir(ctx: Ctx, path: Path, bucle: bool = False, escala_tiempo: float = 1.0) -> None:
    poses = _leer_poses(path)
    lim = ctx.limits
    for p in poses:
        problems = lim.check_q(np.radians(p['q_deg']))
        if problems:
            raise SafetyError(f'Pose {p["nombre"]}: ' + '; '.join(problems))
    ctx.say(f'Reproduciendo {len(poses)} poses ({"en bucle, Ctrl+C para detener" if bucle else "una vez"}).')
    RN.go_to(ctx.client, lim, ctx.offsets, np.radians(poses[0]['q_deg']), ctx.rate)
    ciclo = 0
    while True:
        ciclo += 1
        for prev, nxt in zip(poses[:-1], poses[1:]):
            q0, q1 = np.radians(prev['q_deg']), np.radians(nxt['q_deg'])
            dur = max(float(nxt.get('t_s', 2.0)) * escala_tiempo,
                      TR.min_duration(q0, q1, 0.8 * float(np.min(lim.vmax)), 'quintica', 0.5))
            t, Q = TR.interpolate(q0, q1, dur, ctx.rate, 'quintica')
            RN.run_trajectory(ctx.client, lim, ctx.offsets, t, Q, ctx.rate, approach=False)
            ctx.say(f'  ciclo {ciclo}: {prev["nombre"]} -> {nxt["nombre"]} ({dur:.1f} s)')
        if not bucle:
            break
    RN.go_to(ctx.client, lim, ctx.offsets, lim.safe_pose, ctx.rate)


# --------------------------------------------------------------- Actividad 14
def dibujar(ctx: Ctx, figura: str, tamano: float = 0.05, centro_x: float = 0.16, centro_y: float = 0.0,
            z_trazo: float = 0.05, z_levantar: float = 0.08, phi_deg: float = 70.0, codo: str = 'up',
            texto: str = 'DM', ejecutar: bool = True) -> dict:
    strokes = FG.to_cartesian(FG.shape_strokes(figura, tamano, texto), centro_x, centro_y)
    t, Q4, P, down = FG.plan_drawing(strokes, z_trazo, z_levantar, phi_deg * RAD, codo, rate=ctx.rate)
    Q = np.column_stack([Q4, np.zeros(len(Q4))])
    t = RN.stretch_to_limits(t, Q, ctx.limits)
    ctx.limits.check_trajectory(Q, t)
    resumen = {'figura': figura, 'duracion_s': float(t[-1]), 'puntos': len(t)}
    log = None
    if ejecutar:
        RN.go_to(ctx.client, ctx.limits, ctx.offsets, Q[0], ctx.rate)
        if hasattr(ctx.client, 'publish_path'):
            ctx.client.publish_path(P[down])
        log = RN.run_trajectory(ctx.client, ctx.limits, ctx.offsets, t, Q, ctx.rate, approach=False)
        RN.go_to(ctx.client, ctx.limits, ctx.offsets, ctx.limits.safe_pose, ctx.rate)
        log.save_csv(ctx.path(f'a14_{figura}.csv'))
        P_real = RN.tcp_path(log.q_meas)[down[:len(log.q_meas)]]
    else:
        P_real = None
    PL.plot_figure([np.column_stack([s[:, 0], s[:, 1]]) for s in strokes], P_real,
                   ctx.path(f'a14_{figura}.png'), f'Actividad 14: {figura}')
    ctx.say(f'Figura {figura}: {len(t)} puntos, {t[-1]:.1f} s, codo {codo}, θ={phi_deg:.0f}°')
    return resumen


# --------------------------------------------------------------- Actividad 15
def coreografia(ctx: Ctx, bpm: float, medio_tiempo: bool = False, audio: Optional[str] = None,
                ejecutar: bool = True, cuenta_atras: int = 3) -> dict:
    t, Q, ts_keys, names = CH.build(bpm, ctx.rate, 45.0, medio_tiempo)
    ctx.limits.check_trajectory(Q, t)
    mov = np.ptp(np.degrees(Q), axis=0)
    info = {'bpm': bpm, 'duracion_s': float(t[-1]), 'rango_deg': mov.tolist(), 'poses': len(names)}
    PL.plot_choreo(t, Q, ts_keys, ctx.path('a15_coreografia.png'))
    ctx.say(f'Coreografía: {t[-1]:.1f} s a {bpm:g} BPM{" (medio tiempo)" if medio_tiempo else ""}; '
            f'rango por articulación (°): {np.round(mov, 0).tolist()}')
    if t[-1] < 45.0:
        raise SafetyError('La coreografía dura menos de 45 s')
    if not ejecutar:
        return info
    RN.go_to(ctx.client, ctx.limits, ctx.offsets, Q[0], ctx.rate)
    for s in range(cuenta_atras, 0, -1):
        ctx.say(f'Inicio en {s}...')
        ctx.client.sleep(1.0)
    proc = None
    if audio:
        player = shutil.which('mpv') or shutil.which('ffplay')
        if player is None:
            ctx.say('No hay reproductor (mpv/ffplay): inicia la música manualmente al ver "YA".')
        else:
            args = [player, '--no-video', audio] if player.endswith('mpv') else [player, '-nodisp', '-autoexit', audio]
            proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ctx.say('YA')
    try:
        log = RN.run_trajectory(ctx.client, ctx.limits, ctx.offsets, t, Q, ctx.rate, approach=False)
    finally:
        if proc is not None:
            proc.terminate()
    log.save_csv(ctx.path('a15_coreografia.csv'))
    RN.go_to(ctx.client, ctx.limits, ctx.offsets, ctx.limits.safe_pose, ctx.rate)
    return info
