"""Genera worlds/escena.sdf a partir de worlds/pincher_world.sdf y config/escena.yaml.

    python3 -m pincher_gazebo.mundo            (desde la carpeta del paquete, antes de compilar)

El archivo generado se versiona; un test comprueba que está al día.
"""
import math
import sys
from pathlib import Path

import yaml

from .escena import Escena, xy_puesto

RAIZ = Path(__file__).resolve().parent.parent


def _caja(nombre, x, y, z, sx, sy, sz, color, colision=True):
    c = f"""
        <collision name="c_{nombre}"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>""" if colision else ""
    return f"""      <link name="{nombre}">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>{c}
        <visual name="v_{nombre}">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
"""


def _mat(col):
    return f"<material><ambient>{col}</ambient><diffuse>{col}</diffuse><specular>0.25 0.25 0.25 1</specular></material>"


def _cil(nombre, r, largo, x, y, z, eje, col):
    """Cilindro solo visual; eje 'z' (vertical), 'x' o 'y' (horizontal)."""
    rpy = {"z": "0 0 0", "x": "0 1.5708 0", "y": "1.5708 0 0"}[eje]
    return f"""        <visual name="{nombre}">
          <pose>{x:.4f} {y:.4f} {z:.4f} {rpy}</pose>
          <geometry><cylinder><radius>{r:.5f}</radius><length>{largo:.5f}</length></cylinder></geometry>
          {_mat(col)}
        </visual>
"""


def _esf(nombre, r, x, y, z, col):
    return f"""        <visual name="{nombre}">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
          <geometry><sphere><radius>{r:.5f}</radius></sphere></geometry>
          {_mat(col)}
        </visual>
"""


def _oscuro(col):
    return " ".join(f"{float(v) * 0.55:.2f}" for v in col.split()[:3]) + " 1"


def _rampa(col, k):
    return " ".join(f"{min(1.0, float(v) * k):.2f}" for v in col.split()[:3]) + " 1"


def _visuales(d, col):
    """Aspecto de cada accesorio con primitivas (la colision sigue siendo un cilindro vertical)."""
    r, h = d["radio"], d["alto"]
    forma = d["forma"]
    hueco = "0.08 0.08 0.09 1"
    collar = _oscuro(col)
    v = ""
    if forma == "recta" and h <= 0.05:            # union: cuerpo, dos collares, banda central y bocas
        v += _cil("cuerpo", r, h, 0, 0, 0, "z", col)
        for k, z in enumerate((h / 2 - 0.004, -h / 2 + 0.004)):
            v += _cil(f"collar{k}", r * 1.12, 0.008, 0, 0, z, "z", collar)
        v += _cil("banda", r * 1.06, 0.008, 0, 0, 0, "z", _rampa(col, 1.25))
        for k, z in enumerate((h / 2 + 0.0005, -h / 2 - 0.0005)):
            v += _cil(f"boca{k}", r * 0.62, 0.001, 0, 0, z, "z", hueco)
    elif forma == "recta":                         # tubo: cuerpo, aros en los extremos y franja
        v += _cil("cuerpo", r, h, 0, 0, 0, "z", col)
        for k, z in enumerate((h / 2 - 0.002, -h / 2 + 0.002)):
            v += _cil(f"aro{k}", r * 1.08, 0.004, 0, 0, z, "z", collar)
        v += _cil("franja", r * 1.03, 0.006, 0, 0, h * 0.12, "z", "0.95 0.95 0.95 1")
        for k, z in enumerate((h / 2 + 0.0005, -h / 2 - 0.0005)):
            v += _cil(f"boca{k}", r * 0.6, 0.001, 0, 0, z, "z", hueco)
    else:                                          # codo y tee: esfera central y ramas cilindricas
        zc = h * 0.15                              # altura del cruce de ejes
        rama = 0.026
        v += _esf("nudo", r * 1.02, 0, 0, zc, col)
        v += _cil("rama_abajo", r, h / 2 + zc - 0.004, 0, 0, (zc - h / 2) / 2 - 0.002, "z", col)
        v += _cil("collar_abajo", r * 1.12, 0.008, 0, 0, -h / 2 + 0.004, "z", collar)
        v += _cil("boca_abajo", r * 0.62, 0.001, 0, 0, -h / 2 - 0.0005, "z", hueco)
        signos = (1,) if forma == "codo" else (1, -1)
        if forma == "tee":                          # la tee tambien sigue hacia arriba
            v += _cil("rama_arriba", r, h / 2 - zc, 0, 0, zc + (h / 2 - zc) / 2, "z", col)
            v += _cil("collar_arriba", r * 1.12, 0.008, 0, 0, h / 2 - 0.004, "z", collar)
            v += _cil("boca_arriba", r * 0.62, 0.001, 0, 0, h / 2 + 0.0005, "z", hueco)
            signos = (1,)                           # y una rama lateral (T)
        for k, sg in enumerate(signos):
            x0 = sg * (rama / 2 + r * 0.4)
            v += _cil(f"rama_lat{k}", r, rama, x0, 0, zc, "x", col)
            xe = sg * (rama + r * 0.4 - 0.004)
            v += _cil(f"collar_lat{k}", r * 1.12, 0.008, xe, 0, zc, "x", collar)
            v += _cil(f"boca_lat{k}", r * 0.62, 0.001, sg * (rama + r * 0.4 + 0.0005), 0, zc, "x", hueco)
    return v


def _cuerpo_pieza(cfg, modelo, tipo, x, y, z):
    d = cfg["piezas"][tipo]
    r, h, m = d["radio"], d["alto"], d["masa"]
    ixx = m * (3 * r * r + h * h) / 12
    izz = m * r * r / 2
    col = " ".join(f"{v:.2f}" for v in d["color"]) + " 1"
    return f"""    <model name="{modelo}">
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="cuerpo">
        <inertial>
          <mass>{m}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="c">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
{_visuales(d, col)}      </link>
    </model>
"""


def escena_sdf(cfg):
    """Fragmento SDF (modelos) que se inserta en el mundo."""
    esc = Escena(cfg)
    lado = cfg["cuna_m"]
    gris, azul, rojo = "0.55 0.55 0.58 1", "0.30 0.35 0.45 1", "0.70 0.25 0.25 1"
    estaticos = ""
    for nombre, p in cfg["puestos"].items():
        x, y = xy_puesto(cfg, nombre)
        estaticos += _caja("cuna_" + nombre, x, y, p["z"] / 2, lado, lado, p["z"], azul if nombre == "transferencia" else gris)
    bx, by = cfg["bandeja_reserva"]["centro"]
    tx, ty = cfg["bandeja_reserva"]["tam"]
    estaticos += _caja("bandeja_reserva", bx, by, 0.009, tx, ty, 0.018, gris)
    nx, ny = cfg["nido_epson"]["centro"]
    sx, sy = cfg["nido_epson"]["tam"]
    estaticos += _caja("nido_epson", nx, ny, 0.009, sx, sy, 0.018, azul)
    cx, cy = cfg["cesto_rechazo"]["centro"]
    ax, ay, az = cfg["cesto_rechazo"]["tam"]
    e = cfg["cesto_rechazo"]["pared"]
    estaticos += _caja("cesto_base", cx, cy, e / 2, ax, ay, e, rojo)
    estaticos += _caja("cesto_n", cx, cy + ay / 2 - e / 2, az / 2, ax, e, az, rojo)
    estaticos += _caja("cesto_s", cx, cy - ay / 2 + e / 2, az / 2, ax, e, az, rojo)
    estaticos += _caja("cesto_e", cx + ax / 2 - e / 2, cy, az / 2, e, ay, az, rojo)
    estaticos += _caja("cesto_o", cx - ax / 2 + e / 2, cy, az / 2, e, ay, az, rojo)
    salida = f"""
    <!-- ESCENA DE LA ESTACION 2 (generada por pincher_gazebo.mundo a partir de config/escena.yaml) -->
    <model name="soportes">
      <static>true</static>
{estaticos}    </model>
"""
    # posiciones iniciales de las piezas = reparto del lote inicial
    for o in esc._asignar(cfg["inventario_inicial"]):
        _, modelo, x, y, z = o
        salida += _cuerpo_pieza(cfg, modelo, esc.piezas[modelo].tipo, x, y, z)
    return salida


def generar(cfg=None, base=None):
    cfg = cfg or yaml.safe_load((RAIZ / "config" / "escena.yaml").read_text(encoding="utf-8"))
    base = base or (RAIZ / "worlds" / "pincher_world.sdf").read_text(encoding="utf-8")
    return base.replace("  </world>", escena_sdf(cfg) + "  </world>")


def main():
    destino = RAIZ / "worlds" / "escena.sdf"
    destino.write_text(generar(), encoding="utf-8")
    print("escrito", destino)


if __name__ == "__main__":
    sys.exit(main())
