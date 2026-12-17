"""Genera diagramas, plano de planta, figuras de dimensiones y resultados de simulación.

Uso (desde la carpeta scripts/):  python3 generar_docs.py
Requiere: graphviz (dot), matplotlib, numpy, pyyaml.
Los datos de datos/simulacion/ salen del robot SIMULADO, no del robot real.
"""
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ / 'ros2_ws' / 'src' / 'pincher_lab5'))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Arc, Circle, Rectangle  # noqa: E402
import numpy as np  # noqa: E402

from pincher_lab5 import kinematics as K  # noqa: E402
from pincher_lab5 import limits as L  # noqa: E402
from pincher_lab5 import plots as PL  # noqa: E402
from pincher_lab5.cli import main as lab5  # noqa: E402

IMG = RAIZ / 'docs' / 'img'
SRC = RAIZ / 'docs' / 'src'
SIM = RAIZ / 'datos' / 'simulacion'

# --------------------------------------------------------------- diagramas de flujo
ESTILO = ('graph [fontname="Helvetica", rankdir=TB, nodesep=0.35, ranksep=0.4, bgcolor="white"];\n'
          'node [fontname="Helvetica", fontsize=11, shape=box, style="rounded,filled", fillcolor="#eef3fa", color="#3a5a8c"];\n'
          'edge [fontname="Helvetica", fontsize=10, color="#444444"];\n')

DIAGRAMAS = {
    'flujo_general': '''digraph G {''' + ESTILO + '''
  ini [label="Inicio", shape=ellipse, fillcolor="#dff0d8"];
  prep [label="Preparación (Act. 1-3)\\nROS 2 Lyrical, workspace, identificación,\\nmedidas del robot"];
  seg [label="Robot en pose segura\\n(HOME) y zona despejada", shape=diamond, fillcolor="#fff6d6"];
  a4 [label="Act. 4  Movimiento individual\\nde cada articulación"];
  a5 [label="Act. 5  Calibración de cero\\nerror y offset"];
  a6 [label="Act. 6  Límites seguros\\n(limites.yaml)"];
  a78 [label="Act. 7-8  Movimiento simultáneo\\ny secuencial"];
  a910 [label="Act. 9-10  Interpolación\\ny seguimiento senoidal"];
  a1112 [label="Act. 11-12  Cinemática\\ndirecta e inversa"];
  a13 [label="Act. 13  Teach and repeat"];
  a14 [label="Act. 14  Dibujo de figuras"];
  a15 [label="Act. 15  Coreografía"];
  fin [label="Pose segura final\\ny torque deshabilitado", shape=ellipse, fillcolor="#dff0d8"];
  ini -> prep -> seg;
  seg -> a4 [label="sí"];
  seg -> seg [label="no: corregir"];
  a4 -> a5 -> a6 -> a78 -> a910 -> a1112 -> a13 -> a14 -> a15 -> fin;
}''',
    'arquitectura_ros': '''digraph G {''' + ESTILO.replace('rankdir=TB', 'rankdir=LR') + '''
  lab5 [label="lab5 (pincher_lab5)\\nactividades 4-15", fillcolor="#fde9d9"];
  ctrl [label="pincher_controller\\n(pincher_control)"];
  gui [label="pincher_gui\\n(opcional)"];
  rsp [label="robot_state_publisher\\n+ RViz"];
  usb [label="USB2Dynamixel\\n/dev/ttyUSB0", shape=box3d, fillcolor="#e7e7e7"];
  srv [label="Servos DYNAMIXEL\\nID 1 a 5", shape=box3d, fillcolor="#e7e7e7"];
  lab5 -> ctrl [label="/pincher/command\\n(JointState, rad)"];
  lab5 -> ctrl [label="/pincher/profile_velocity", style=dashed];
  lab5 -> ctrl [label="/pincher/home\\n/pincher/software_stop\\n/pincher/torque_enable", style=dashed];
  ctrl -> lab5 [label="/joint_states"];
  gui -> ctrl [style=dotted];
  ctrl -> rsp [label="/joint_states"];
  ctrl -> usb [label="DynamixelSDK"];
  usb -> srv [dir=both];
}''',
    'flujo_ejecucion': '''digraph G {''' + ESTILO + '''
  ini [label="Trayectoria q(t) deseada", shape=ellipse, fillcolor="#dff0d8"];
  chk [label="Verificar toda la trayectoria:\\nlímites articulares, altura mínima\\nde codo/muñeca/TCP, velocidad máxima", shape=box];
  ok [label="¿Segura?", shape=diamond, fillcolor="#fff6d6"];
  blk [label="Bloqueo: mensaje con la\\narticulación o muestra que falla", fillcolor="#f8d7da", color="#a94442"];
  lej [label="¿Robot lejos del punto inicial?", shape=diamond, fillcolor="#fff6d6"];
  acc [label="Acercamiento quíntico\\na velocidad reducida"];
  lazo [label="Cada 20 ms:\\nenviar q + offset a /pincher/command\\nleer /joint_states, registrar"];
  ctrlc [label="¿Ctrl+C?", shape=diamond, fillcolor="#fff6d6"];
  hold [label="Mantener la posición actual", fillcolor="#f8d7da", color="#a94442"];
  fin [label="Guardar CSV y gráficas", shape=ellipse, fillcolor="#dff0d8"];
  ini -> chk -> ok;
  ok -> blk [label="no"];
  ok -> lej [label="sí"];
  lej -> acc [label="sí"];
  lej -> lazo [label="no"];
  acc -> lazo;
  lazo -> ctrlc;
  ctrlc -> hold [label="sí"];
  ctrlc -> lazo [label="no, hay más muestras"];
  ctrlc -> fin [label="no, terminó"];
}''',
    'flujo_figura': '''digraph G {''' + ESTILO + '''
  ini [label="Figura, tamaño, centro y altura", shape=ellipse, fillcolor="#dff0d8"];
  tr [label="Trazos en el plano (u, v)\\ntriángulo, cuadrado, círculo, iniciales"];
  den [label="Subdividir cada tramo\\nen pasos de 2 mm"];
  ik [label="Cinemática inversa por punto\\n(x, y, z, θ fijo, codo arriba)"];
  alc [label="¿Alcanzable?", shape=diamond, fillcolor="#fff6d6"];
  err [label="Error: punto inalcanzable", fillcolor="#f8d7da", color="#a94442"];
  lim [label="Verificar límites y velocidades\\n(se alarga el tiempo si hace falta)"];
  ej [label="Ejecutar: levantar, ir al inicio,\\nbajar, trazar, levantar"];
  pub [label="Publicar el trazo en /lab5/trazo\\n(RViz)"];
  fin [label="Volver a pose segura", shape=ellipse, fillcolor="#dff0d8"];
  ini -> tr -> den -> ik -> alc;
  alc -> err [label="no"];
  alc -> lim [label="sí"];
  lim -> pub -> ej -> fin;
}''',
    'flujo_teach_repeat': '''digraph G {''' + ESTILO + '''
  subgraph cluster_t { label="lab5 teach"; fontname="Helvetica"; color="#999999";
    t1 [label="Sostener el brazo y\\ndeshabilitar el torque"];
    t2 [label="Mover el brazo a mano"];
    t3 [label="Guardar pose: nombre, tiempo,\\nángulos leídos de /joint_states"];
    t4 [label="¿Poses guardadas = n?", shape=diamond, fillcolor="#fff6d6"];
    t5 [label="Velocidad baja, habilitar torque\\ny enviar la posición actual"];
    t6 [label="Escribir poses_teach.yaml"];
    t1 -> t2 -> t3 -> t4; t4 -> t2 [label="no"]; t4 -> t5 [label="sí"]; t5 -> t6;
  }
  subgraph cluster_p { label="lab5 play"; fontname="Helvetica"; color="#999999";
    p1 [label="Leer YAML y validar\\ncada pose contra límites"];
    p2 [label="Ir a la primera pose"];
    p3 [label="Para cada par de poses:\\ntrayectoria quíntica con el\\ntiempo de transición del YAML"];
    p4 [label="¿Última pose?", shape=diamond, fillcolor="#fff6d6"];
    p5 [label="¿Modo bucle?", shape=diamond, fillcolor="#fff6d6"];
    p6 [label="Pose segura", shape=ellipse, fillcolor="#dff0d8"];
    p7 [label="Ctrl+C: mantener posición", fillcolor="#f8d7da", color="#a94442"];
    p1 -> p2 -> p3 -> p4; p4 -> p3 [label="no"]; p4 -> p5 [label="sí"]; p5 -> p3 [label="sí"]; p5 -> p6 [label="no"]; p3 -> p7 [style=dashed];
  }
  t6 -> p1 [style=dashed, label="archivo"];
}''',
    'flujo_coreografia': '''digraph G {''' + ESTILO + '''
  ini [label="Tempo de la canción (BPM)", shape=ellipse, fillcolor="#dff0d8"];
  kf [label="Poses clave por pulso:\\nintro, cintura, ola, giro, cierre\\n(se repiten secciones hasta ≥ 45 s)"];
  her [label="Interpolación Hermite cúbica\\n(tangentes de Catmull-Rom), 50 Hz"];
  chk [label="Verificar límites, altura mínima\\ny velocidad máxima", shape=box];
  ok [label="¿Segura?", shape=diamond, fillcolor="#fff6d6"];
  bajo [label="Bloqueo: usar medio tiempo\\no un tempo menor", fillcolor="#f8d7da", color="#a94442"];
  cnt [label="Ir a la pose segura\\ncuenta atrás 3, 2, 1"];
  go [label="Iniciar audio y trayectoria\\nal mismo tiempo (sin intervención)"];
  fin [label="Pose segura final", shape=ellipse, fillcolor="#dff0d8"];
  ini -> kf -> her -> chk -> ok;
  ok -> bajo [label="no"];
  ok -> cnt [label="sí"];
  cnt -> go -> fin;
}''',
}


def diagramas() -> None:
    SRC.mkdir(parents=True, exist_ok=True)
    IMG.mkdir(parents=True, exist_ok=True)
    for nombre, dot in DIAGRAMAS.items():
        (SRC / f'{nombre}.dot').write_text(dot, encoding='utf-8')
        subprocess.run(['dot', '-Tpng', '-Gdpi=130', str(SRC / f'{nombre}.dot'), '-o', str(IMG / f'{nombre}.png')], check=True)


# --------------------------------------------------------------- plano de planta
def plano_planta(lim) -> None:
    # Alcance horizontal máximo del TCP (cintura en 0, dentro de límites y z mínima)
    reach = 0.0
    for q2 in np.radians(np.arange(-100, 101, 4)):
        for q3 in np.radians(np.arange(-100, 101, 4)):
            for q4 in np.radians(np.arange(-100, 101, 10)):
                P = K.fk_points(np.array([0, q2, q3, q4]))
                if all(p[2] >= lim.z_min for p in P[1:]):
                    reach = max(reach, float(P[3][0]))
    fig, ax = plt.subplots(figsize=(9, 7.5))
    ax.add_patch(Rectangle((-0.60, -0.45), 1.20, 0.90, fill=False, ec='0.3', lw=1.5))
    ax.text(-0.58, 0.465, 'Mesa de trabajo (ancho × fondo por medir)', fontsize=9, color='0.3')
    ax.add_patch(Rectangle((-0.06, -0.095), 0.12, 0.19, fc='#c8d3e6', ec='#3a5a8c'))
    ax.plot(0, 0, 'k+', ms=10)
    ax.text(-0.058, -0.125, 'base PX100 (120 × 190 mm)', fontsize=8)
    ax.add_patch(Arc((0, 0), 2 * reach, 2 * reach, theta1=-90, theta2=90, color='#c0392b', lw=1.8, ls='--'))
    ax.text(0.215, 0.255, f'alcance máximo del TCP\n≈ {reach * 1000:.0f} mm', color='#c0392b', fontsize=9)
    ax.add_patch(Arc((0, 0), 2 * (reach + 0.10), 2 * (reach + 0.10), theta1=-90, theta2=90, color='#e67e22', lw=1.2, ls=':'))
    ax.text(0.10, 0.385, 'zona de seguridad: alcance + 100 mm', color='#e67e22', fontsize=8)
    ax.add_patch(Rectangle((0.16 - 0.04, -0.04), 0.08, 0.08, fc='#d5f0d5', ec='#2e7d32'))
    ax.text(0.16, 0.055, 'área de dibujo (Act. 14)', ha='center', fontsize=8, color='#2e7d32')
    ax.add_patch(Rectangle((-0.55, 0.15), 0.26, 0.15, fc='#f2f2f2', ec='0.4'))
    ax.text(-0.42, 0.225, 'Portátil\nUbuntu 26.04\nROS 2 Lyrical', ha='center', va='center', fontsize=8)
    ax.add_patch(Rectangle((-0.55, -0.12), 0.11, 0.09, fc='#f2f2f2', ec='0.4'))
    ax.text(-0.495, -0.075, 'Fuente\n12 V', ha='center', va='center', fontsize=8)
    ax.add_patch(Rectangle((-0.38, -0.12), 0.11, 0.09, fc='#f2f2f2', ec='0.4'))
    ax.text(-0.325, -0.075, 'USB2\nDynamixel', ha='center', va='center', fontsize=8)
    ax.plot([-0.27, -0.06], [-0.075, -0.05], '-', color='0.4')
    ax.plot([-0.325, -0.42], [-0.03, 0.15], '-', color='0.4')
    ax.plot([-0.44, -0.38], [-0.075, -0.075], '-', color='0.4')
    ax.annotate('desconectar la fuente =\nparada de emergencia', xy=(-0.495, -0.12), xytext=(-0.58, -0.30),
                fontsize=8, color='#a94442', arrowprops=dict(arrowstyle='->', color='#a94442'))
    ax.add_patch(Rectangle((0.45, -0.40), 0.10, 0.07, fc='#f2f2f2', ec='0.4'))
    ax.text(0.50, -0.365, 'Cámara', ha='center', va='center', fontsize=8)
    ax.annotate('', xy=(0.55, -0.12), xytext=(0.40, -0.12), arrowprops=dict(arrowstyle='->', color='0.4'))
    ax.text(0.50, -0.165, '+x', fontsize=9, color='0.3')
    ax.annotate('', xy=(0.40, -0.02), xytext=(0.40, -0.12), arrowprops=dict(arrowstyle='->', color='0.4'))
    ax.text(0.345, -0.07, '+y', fontsize=9, color='0.3')
    ax.set_xlim(-0.65, 0.65)
    ax.set_ylim(-0.5, 0.5)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Plano de planta de la estación (vista superior, esquemático)')
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(IMG / 'plano_planta.png', dpi=130)
    plt.close(fig)


# --------------------------------------------------------------- dimensiones y IK
def _plot_robot(ax, q, color, label=None, lw=3):
    P = np.vstack([[0, 0, 0], K.fk_points(q)])
    r = np.hypot(P[:, 0], P[:, 1])
    ax.plot(r * 1000, P[:, 2] * 1000, '-o', color=color, lw=lw, ms=5, label=label)
    return P


def diagrama_dimensiones() -> None:
    fig, ax = plt.subplots(figsize=(8, 6.5))
    q = np.zeros(4)
    P = _plot_robot(ax, q, '#3a5a8c')
    r = P[:, 0] * 1000
    z = P[:, 2] * 1000
    ax.add_patch(Rectangle((-60, 0), 120, 8, fc='0.7'))
    ax.annotate('', xy=(-30, 0), xytext=(-30, z[1]), arrowprops=dict(arrowstyle='<->'))
    ax.text(-25, z[1] / 2, f'd1 = {K.D1 * 1000:.2f} mm', fontsize=9)
    ax.annotate('cintura (q1, eje z)', (0, 40), textcoords='offset points', xytext=(10, 30), fontsize=9)
    lab = [(0.5 * (r[1] + r[2]), 0.5 * (z[1] + z[2]) + 8, f'L2 = {K.L2 * 1000:.1f} mm\n(Lm = {K.LM * 1000:.1f}, {K.L2X * 1000:.0f})', 'right'),
           (0.5 * (r[2] + r[3]), z[2] + 10, f'L3 = {K.L3 * 1000:.0f} mm', 'center'),
           (0.5 * (r[3] + r[4]), z[3] + 10, f'L4 = {K.L4 * 1000:.0f} mm', 'center')]
    for x, zz, txt, ha in lab:
        ax.text(x, zz, txt, fontsize=9, ha=ha)
    nombres = ['hombro (q2)', 'codo (q3)', 'muñeca (q4)', 'TCP']
    for k, nom in enumerate(nombres, 1):
        ax.annotate(nom, (r[k], z[k]), textcoords='offset points', xytext=(6, -14), fontsize=9)
    for k in range(1, 5):
        ax.annotate('', xy=(r[k] + 22, z[k]), xytext=(r[k], z[k]), arrowprops=dict(arrowstyle='->', color='#c0392b'))
        ax.annotate('', xy=(r[k], z[k] + 22), xytext=(r[k], z[k]), arrowprops=dict(arrowstyle='->', color='#2e7d32'))
    ax.text(r[1] + 24, z[1] - 10, 'x', color='#c0392b', fontsize=9)
    ax.text(r[1] + 3, z[1] + 24, 'z', color='#2e7d32', fontsize=9)
    ax.add_patch(Arc((r[1], z[1]), 70, 70, theta1=0, theta2=A_deg(), color='0.4'))
    ax.text(r[1] + 38, z[1] + 20, f'{math.degrees(K.A_OFF):.1f}°', fontsize=9)
    ax.set_title('Dimensiones del PX100 en la pose q = 0 (plano x-z, cintura en 0)\n'
                 'positivo en q2, q3, q4: el brazo baja')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('z (mm)')
    ax.axis('equal')
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(IMG / 'dimensiones_px100.png', dpi=130)
    plt.close(fig)


def A_deg() -> float:
    return math.degrees(K.A_OFF)


def diagrama_ik() -> None:
    x, y, z, phi = 0.15, 0.0, 0.08, math.radians(45)
    fig, ax = plt.subplots(figsize=(7, 5.5))
    colores = {'up': '#c0392b', 'down': '#3a5a8c'}
    for e, c in colores.items():
        s = K.ik(x, y, z, phi, e)
        q = np.append(s.q, 0)
        P = np.vstack([[0, 0, 0], K.fk_points(q)])
        ax.plot(P[:, 0] * 1000, P[:, 2] * 1000, '-o', color=c, lw=2.5,
                label=f'codo {"arriba" if e == "up" else "abajo"}: q2={math.degrees(q[1]):.0f}°, q3={math.degrees(q[2]):.0f}°, q4={math.degrees(q[3]):.0f}°')
    ax.plot(x * 1000, z * 1000, 'k*', ms=14, label='objetivo (150, 0, 80) mm, θ = 45°')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('Las dos soluciones de la cinemática inversa para el mismo objetivo')
    ax.axis('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='lower left', fontsize=8)
    fig.tight_layout()
    fig.savefig(IMG / 'ik_codo_arriba_abajo.png', dpi=130)
    plt.close(fig)


# --------------------------------------------------------------- simulación
def simulacion(lim) -> None:
    if SIM.exists():
        shutil.rmtree(SIM)
    SIM.mkdir(parents=True)
    cal = Path(tempfile.mkdtemp()) / 'cal.yaml'
    base = ['--sim', '--salida', str(SIM), '--calibracion', str(cal)]
    for cmd in (['identificacion'], ['articulacion', 'codo', '--angulos=-30,0,30,45'],
                ['calib', 'todas'], ['configs'], ['secuencial'], ['interpolacion'],
                ['senoidal', 'codo'], ['fk'], ['ik'], ['figura', 'triangulo'], ['figura', 'cuadrado'],
                ['figura', 'circulo'], ['figura', 'iniciales'], ['dance', '--bpm', '90']):
        lab5(base + cmd)
    PL.plot_workspace(IMG / 'espacio_trabajo.png', lim)
    copias = {
        'a4_elbow.png': 'sim_a4_codo.png', 'a5_calibracion_shoulder.png': 'sim_a5_calibracion_hombro.png',
        'a7_configuraciones.png': 'sim_a7_configuraciones.png', 'a8_trayectoria_tcp.png': 'sim_a8_trayectoria_tcp.png',
        'a8_simultaneo.png': 'sim_a8_simultaneo.png', 'a8_secuencial.png': 'sim_a8_secuencial.png',
        'a9_perfiles.png': 'sim_a9_perfiles.png', 'a10_elbow_A20_f0.25.png': 'sim_a10_codo_A20_f025.png',
        'a10_elbow_A10_f0.1.png': 'sim_a10_codo_A10_f01.png',
        'a14_triangulo.png': 'sim_a14_triangulo.png', 'a14_cuadrado.png': 'sim_a14_cuadrado.png',
        'a14_circulo.png': 'sim_a14_circulo.png', 'a14_iniciales.png': 'sim_a14_iniciales.png',
        'a15_coreografia.png': 'sim_a15_coreografia.png',
    }
    for src, dst in copias.items():
        shutil.copy(SIM / src, IMG / dst)


if __name__ == '__main__':
    lim = L.load_limits()
    diagramas()
    plano_planta(lim)
    diagrama_dimensiones()
    diagrama_ik()
    simulacion(lim)
    print('listo')
