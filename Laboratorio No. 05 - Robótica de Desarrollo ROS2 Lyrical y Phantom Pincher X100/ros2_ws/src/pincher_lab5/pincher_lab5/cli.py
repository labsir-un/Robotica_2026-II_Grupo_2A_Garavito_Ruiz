"""Línea de comandos del Laboratorio 5: ``ros2 run pincher_lab5 lab5 <actividad>``."""

import argparse
import math
from pathlib import Path
import sys

import numpy as np

from . import activities as AC
from . import kinematics as K
from .clients import SPEED_UNIT_RAD_S, SimClient
from .limits import SafetyError, config_dir, load_limits, load_offsets
from .runner import Interrupted

JOINTS = {n: i for i, n in enumerate(K.JOINT_NAMES)}
ALIAS = {'base': 'waist', 'hombro': 'shoulder', 'codo': 'elbow', 'muneca': 'wrist', 'muñeca': 'wrist', 'pinza': 'gripper'}


def _joint(txt: str) -> int:
    txt = ALIAS.get(txt.lower(), txt.lower())
    if txt in JOINTS:
        return JOINTS[txt]
    if txt.isdigit() and 1 <= int(txt) <= 5:
        return int(txt) - 1
    raise argparse.ArgumentTypeError(f'Articulación desconocida: {txt}')


def _floats(txt: str):
    return [float(v) for v in txt.replace(';', ',').split(',') if v.strip()]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='lab5', description='Laboratorio 5: PhantomX Pincher X100 No. 2')
    p.add_argument('--sim', action='store_true', help='usa el robot simulado (no requiere ROS ni hardware)')
    p.add_argument('--salida', default='datos', help='carpeta de resultados (CSV y gráficas)')
    p.add_argument('--limites', default=None, help='archivo limites.yaml alternativo')
    p.add_argument('--calibracion', default=None, help='archivo calibracion.yaml alternativo')
    p.add_argument('--sin-offset', action='store_true', help='ignora los offsets de calibración')
    p.add_argument('--motor', choices=['ax12a', 'xl430'], default='ax12a', help='modelo de servo (unidad de velocidad)')
    p.add_argument('--vel-servo', type=int, default=None, help='velocidad del servo en unidades del registro')
    p.add_argument('--si', action='store_true', help='no pedir confirmación antes de mover el robot real')
    sub = p.add_subparsers(dest='cmd', required=True)

    sub.add_parser('identificacion', help='Actividad 2: tabla de identificación')
    sub.add_parser('estado', help='posición actual y cinemática directa')
    sub.add_parser('home', help='envía el robot a HOME (servicio /pincher/home)')
    sub.add_parser('stop', help='parada de software (servicio /pincher/software_stop)')

    s = sub.add_parser('articulacion', help='Actividad 4: mover una articulación')
    s.add_argument('joint', type=_joint)
    s.add_argument('--angulos', type=_floats, default=[-30.0, 0.0, 30.0], help='grados, mínimo 3')

    s = sub.add_parser('calib', help='Actividad 5: calibración de cero y error articular')
    s.add_argument('joint', help='articulación o "todas"')
    s.add_argument('--posiciones', type=_floats, default=None)
    s.add_argument('--manual', action='store_true', help='pedir el ángulo medido con instrumento externo')
    s.add_argument('--guardar', action='store_true', help='guardar el offset en calibracion.yaml')

    s = sub.add_parser('configs', help='Actividad 7: configuraciones simultáneas')
    s.add_argument('--ajustar', action='store_true', help='recortar a límites si alguna configuración los excede')
    s.add_argument('--solo-validar', action='store_true')

    s = sub.add_parser('secuencial', help='Actividad 8: secuencial vs simultáneo')
    s.add_argument('--desde', type=_floats, default=None)
    s.add_argument('--hasta', type=_floats, default=None)

    s = sub.add_parser('interpolacion', help='Actividad 9: lineal, cúbica y quíntica')
    s.add_argument('--desde', type=_floats, default=None)
    s.add_argument('--hasta', type=_floats, default=None)
    s.add_argument('--duracion', type=float, default=3.0)

    s = sub.add_parser('senoidal', help='Actividad 10: seguimiento senoidal (4 pruebas)')
    s.add_argument('joint', type=_joint)
    s.add_argument('--amplitudes', type=_floats, default=[10.0, 20.0])
    s.add_argument('--frecuencias', type=_floats, default=[0.1, 0.25])
    s.add_argument('--ciclos', type=float, default=3.0)

    s = sub.add_parser('fk', help='Actividad 11: cinemática directa')
    s.add_argument('--q', type=_floats, default=None, help='q1,q2,q3,q4 en grados; sin él, tabla de las 5 configuraciones')

    s = sub.add_parser('ik', help='Actividad 12: cinemática inversa')
    s.add_argument('--punto', type=_floats, action='append', help='x,y,z (mm) y theta (grados); repetible')
    s.add_argument('--codo', choices=['auto', 'up', 'down'], default='auto')
    s.add_argument('--ejecutar', action='store_true')

    s = sub.add_parser('teach', help='Actividad 13: enseñar poses')
    s.add_argument('--archivo', default=str(config_dir() / 'poses_teach.yaml'))
    s.add_argument('--n', type=int, default=8)

    s = sub.add_parser('play', help='Actividad 13: reproducir poses')
    s.add_argument('--archivo', default=str(config_dir() / 'poses_teach.yaml'))
    s.add_argument('--bucle', action='store_true')
    s.add_argument('--escala-tiempo', type=float, default=1.0)

    s = sub.add_parser('figura', help='Actividad 14: dibujar con el TCP')
    s.add_argument('nombre', choices=['triangulo', 'cuadrado', 'circulo', 'iniciales'])
    s.add_argument('--tamano', type=float, default=0.05, help='metros')
    s.add_argument('--centro', type=_floats, default=[0.16, 0.0], help='x,y en metros')
    s.add_argument('--z-trazo', type=float, default=0.05, help='altura del TCP al dibujar (m)')
    s.add_argument('--z-levantar', type=float, default=0.08)
    s.add_argument('--theta', type=float, default=70.0, help='inclinación de la herramienta (grados, 90 = vertical)')
    s.add_argument('--codo', choices=['up', 'down'], default='up')
    s.add_argument('--texto', default='DM')
    s.add_argument('--solo-planear', action='store_true')

    s = sub.add_parser('dance', help='Actividad 15: coreografía')
    s.add_argument('--bpm', type=float, default=90.0)
    s.add_argument('--medio-tiempo', action='store_true')
    s.add_argument('--audio', default=None)
    s.add_argument('--solo-planear', action='store_true')
    return p


def _confirm(args, ctx) -> None:
    if args.sim or args.si:
        return
    ans = ctx.ask('El robot REAL se moverá. ¿Zona despejada, torque listo y mano cerca del cable de alimentación? [s/N]: ')
    if ans.strip().lower() not in ('s', 'si', 'sí', 'y', 'yes'):
        raise SystemExit('Cancelado por el usuario.')


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    limits = load_limits(args.limites)
    offsets = np.zeros(5) if args.sin_offset else load_offsets(args.calibracion)

    if args.cmd == 'fk':
        ctx = AC.Ctx(None, limits, offsets, Path(args.salida), sim=True)
        if args.q:
            q = np.radians((args.q + [0, 0, 0, 0])[:4])
            p = K.fk(q)
            print(f'x={p.x * 1000:.2f} mm  y={p.y * 1000:.2f} mm  z={p.z * 1000:.2f} mm  '
                  f'roll={math.degrees(p.roll):.2f}  pitch={math.degrees(p.pitch):.2f}  yaw={math.degrees(p.yaw):.2f} grados')
        else:
            AC.tabla_fk(ctx)
        return 0

    if args.sim:
        client = SimClient()
    else:
        from .clients import RosClient
        try:
            client = RosClient()
        except RuntimeError as exc:
            print(f'ERROR: {exc}')
            return 2
    ctx = AC.Ctx(client, limits, offsets, Path(args.salida), sim=args.sim,
                 cal_path=Path(args.calibracion) if args.calibracion else None)

    try:
        if args.cmd in ('identificacion',):
            AC.identificacion(ctx)
            return 0
        if args.cmd == 'estado':
            q = client.get_q()
            p = K.fk(q)
            print('q (grados):', np.round(np.degrees(q), 2).tolist())
            print(f'TCP: x={p.x * 1000:.1f} y={p.y * 1000:.1f} z={p.z * 1000:.1f} mm, pitch={math.degrees(p.pitch):.1f} grados')
            print('problemas:', limits.check_q(q) or 'ninguno')
            return 0
        if args.cmd == 'stop':
            print('parada de software:', 'ok' if client.stop() else 'sin confirmación')
            return 0

        if args.cmd not in ('ik', 'configs') or getattr(args, 'ejecutar', False) or not getattr(args, 'solo_validar', False):
            _confirm(args, ctx)
        if not args.sim:
            raw = args.vel_servo or int(math.ceil(1.5 * float(np.max(limits.vmax)) / SPEED_UNIT_RAD_S[args.motor]))
            client.set_speed(raw)
            print(f'Velocidad del servo fijada en {raw} (unidades del registro, motor {args.motor}).')

        if args.cmd == 'home':
            print('HOME:', 'ok' if client.home() else 'falló')
        elif args.cmd == 'articulacion':
            if len(args.angulos) < 3:
                raise SafetyError('Se requieren al menos 3 posiciones')
            AC.mover_articulacion(ctx, args.joint, args.angulos)
        elif args.cmd == 'calib':
            joints = list(range(4)) if args.joint == 'todas' else [_joint(args.joint)]
            for j in joints:
                AC.calibrar(ctx, j, args.posiciones, args.manual, args.guardar)
        elif args.cmd == 'configs':
            if args.solo_validar:
                for i in AC.validar_configs(ctx, None, args.ajustar):
                    print(i['n'], i['usada'], [round(v, 1) for v in i['tcp_mm']], i['nota'])
            else:
                AC.configuraciones(ctx, None, args.ajustar)
        elif args.cmd == 'secuencial':
            AC.secuencial_vs_simultaneo(ctx, args.desde, args.hasta)
        elif args.cmd == 'interpolacion':
            AC.interpolacion(ctx, args.desde, args.hasta, args.duracion)
        elif args.cmd == 'senoidal':
            AC.senoidal(ctx, args.joint, args.amplitudes, args.frecuencias, args.ciclos)
        elif args.cmd == 'ik':
            pts = None
            if args.punto:
                pts = [(p[0] / 1000, p[1] / 1000, p[2] / 1000, p[3]) for p in args.punto]
            AC.cinematica_inversa(ctx, pts, args.codo, args.ejecutar)
        elif args.cmd == 'teach':
            AC.teach(ctx, Path(args.archivo), args.n)
        elif args.cmd == 'play':
            AC.repetir(ctx, Path(args.archivo), args.bucle, args.escala_tiempo)
        elif args.cmd == 'figura':
            AC.dibujar(ctx, args.nombre, args.tamano, args.centro[0], args.centro[1], args.z_trazo,
                       args.z_levantar, args.theta, args.codo, args.texto, not args.solo_planear)
        elif args.cmd == 'dance':
            AC.coreografia(ctx, args.bpm, args.medio_tiempo, args.audio, not args.solo_planear)
    except SafetyError as exc:
        print(f'BLOQUEADO POR SEGURIDAD: {exc}')
        return 3
    except Interrupted as exc:
        print(str(exc))
        return 130
    except KeyboardInterrupt:
        print('Interrumpido.')
        return 130
    finally:
        try:
            client.close()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
