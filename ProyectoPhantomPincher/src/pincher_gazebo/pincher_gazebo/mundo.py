"""Genera worlds/escena.sdf a partir de worlds/pincher_world.sdf y config/escena.yaml.

    python3 -m pincher_gazebo.mundo            (desde la carpeta del paquete, antes de compilar)

El archivo generado se versiona; un test comprueba que está al día.
"""
import math
import sys
from pathlib import Path

import yaml

from .escena import TIPOS, Escena, bandeja_entrada, xy_puesto

RAIZ = Path(__file__).resolve().parent.parent


def _caja(nombre, x, y, z, sx, sy, sz, color, colision=True, yaw=0.0):
    c = f"""
        <collision name="c_{nombre}"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>""" if colision else ""
    return f"""      <link name="{nombre}">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>{c}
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


def _bandeja(nombre, cx, cy, largo, ancho, yaw, color, pared=0.004, alto=0.012):
    """Bandeja de borde bajo (fondo + cuatro paredes) girada ``yaw`` alrededor de su centro."""
    c, s_ = math.cos(yaw), math.sin(yaw)

    def g(dx, dy):
        return cx + dx * c - dy * s_, cy + dx * s_ + dy * c

    fondo = 0.004
    out = _caja(nombre + "_fondo", cx, cy, fondo / 2, largo, ancho, fondo, color, yaw=yaw)
    for tag, dx, dy, sx, sy in (("n", 0, ancho / 2 - pared / 2, largo, pared), ("s", 0, -ancho / 2 + pared / 2, largo, pared),
                                ("e", largo / 2 - pared / 2, 0, pared, ancho), ("o", -largo / 2 + pared / 2, 0, pared, ancho)):
        x, y = g(dx, dy)
        out += _caja(f"{nombre}_{tag}", x, y, fondo + alto / 2, sx, sy, alto, color, yaw=yaw)
    return out


def _epson_t3(cfg):
    """Figura estática del Epson T3-401S (SCARA de sobremesa: eslabones de 225 + 175 mm, alcance 400 mm), a escala ``escala``.

    El brazo se dibuja extendido sobre el centro de su nido (cinemática plana de dos eslabones, codo hacia afuera).
    Solo visual."""
    a = cfg["epson"]
    s = float(a.get("escala", 1.0))
    blanco, azul, gris, negro = "0.92 0.92 0.95 1", "0.10 0.22 0.50 1", "0.55 0.55 0.58 1", "0.12 0.12 0.14 1"

    def v(nombre, geom, x, y, z, color, yaw=0.0):
        return f"""        <visual name="{nombre}">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
          <geometry>{geom}</geometry>
          {_mat(color)}
        </visual>
"""
    cil = lambda r, h: f"<cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder>"
    caja = lambda a_, b, c: f"<box><size>{a_:.4f} {b:.4f} {c:.4f}</size></box>"
    l1, l2 = 0.225 * s, 0.175 * s
    nx, ny = cfg["nido_epson"]["centro"]
    dx, dy = nx - a["x"], ny - a["y"]
    d = min(max(math.hypot(dx, dy), abs(l1 - l2) + 1e-3), l1 + l2 - 1e-3)
    alfa = math.acos((d * d + l1 * l1 - l2 * l2) / (2 * d * l1))
    th1 = math.atan2(dy, dx) + alfa                           # codo hacia el lado de +yaw (lejos del Pincher: -y)
    ex, ey = l1 * math.cos(th1), l1 * math.sin(th1)
    px, py = dx * d / max(math.hypot(dx, dy), 1e-9), dy * d / max(math.hypot(dx, dy), 1e-9)
    th2 = math.atan2(py - ey, px - ex)
    piezas = (v("base", caja(0.180 * s, 0.180 * s, 0.110 * s), 0, 0, 0.055 * s, azul)
              + v("cuerpo", cil(0.075 * s, 0.170 * s), 0, 0, 0.195 * s, blanco)
              + v("junta1", cil(0.050 * s, 0.040 * s), 0, 0, 0.300 * s, gris)
              + v("eslabon1", caja(l1 + 0.05 * s, 0.085 * s, 0.060 * s), ex / 2, ey / 2, 0.320 * s, blanco, th1)
              + v("junta2", cil(0.042 * s, 0.050 * s), ex, ey, 0.330 * s, gris)
              + v("eslabon2", caja(l2 + 0.04 * s, 0.070 * s, 0.050 * s), (ex + px) / 2, (ey + py) / 2, 0.320 * s, blanco, th2)
              + v("eje_z", cil(0.014 * s, 0.160 * s), px, py, 0.215 * s, gris)
              + v("pinza", caja(0.040 * s, 0.050 * s, 0.025 * s), px, py, 0.125 * s, negro))
    return f"""    <model name="epson_t3">
      <static>true</static>
      <pose>{a['x']:.4f} {a['y']:.4f} 0 0 0 0</pose>
      <link name="cuerpo">
{piezas}      </link>
    </model>
"""


def _cuerpo_pieza(cfg, modelo, tipo, x, y, z):
    d = cfg["piezas"][tipo]
    r, h, m = d["radio"], d["alto"], d["masa"]
    ixx = m * (3 * r * r + h * h) / 12
    izz = m * r * r / 2
    col = " ".join(f"{v:.2f}" for v in d["color"]) + " 1"
    return f"""    <model name="{modelo}">
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="cuerpo">
        <!-- Fisica real. El centro de masa va bajo (lastre en la base) para que la pieza no se tumbe con cualquier roce;
             si algo la saca de su sitio, escena_gz la vigila (poses reales de Gazebo) y la recoloca. -->
        <velocity_decay><linear>0.05</linear><angular>0.3</angular></velocity_decay>
        <inertial>
          <pose>0 0 {-0.35 * h:.4f} 0 0 0</pose>
          <mass>{m}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="c">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
{_visuales(d, col)}      </link>
    </model>
"""


def escena_sdf(cfg):
    """Fragmento SDF (modelos) que se inserta en el mundo."""
    esc = Escena(cfg)
    lado, placa = cfg["cuna_m"], cfg["placa_m"]
    gris, azul, neutro = "0.55 0.55 0.58 1", "0.30 0.35 0.45 1", "0.45 0.47 0.52 1"
    estaticos = ""
    for nombre, p in cfg["puestos"].items():
        x, y = xy_puesto(cfg, nombre)
        if nombre.startswith("entrega"):                  # placas de entrega al Epson (mas grandes)
            estaticos += _caja("placa_" + nombre, x, y, p["z"] / 2, placa, placa, p["z"], azul, yaw=math.radians(p["azimut"]))   # girada hacia el Pincher
        else:
            estaticos += _caja("cuna_" + nombre, x, y, p["z"] / 2, lado, lado, p["z"], gris, yaw=math.radians(p["azimut"]))
    for tipo in TIPOS:                                  # bandejas de entrada (piezas ya separadas), una por tipo, en fila
        b = bandeja_entrada(cfg, tipo)
        estaticos += _bandeja("bandeja_" + tipo, *b["centro"], b["largo"], b["ancho"], b["yaw"], neutro)
    r = cfg["entrada"]["reposicion"]                      # almacen oculto bajo la mesa: solo colision, sin visual
    estaticos += f"""      <link name="almacen_oculto">
        <pose>{r['centro'][0]:.4f} {r['centro'][1]:.4f} {r['z_m'] - 0.02:.4f} 0 0 0</pose>
        <collision name="c_almacen"><geometry><box><size>{r['tam'][0]:.4f} {r['tam'][1]:.4f} 0.0400</size></box></geometry></collision>
      </link>
"""
    nx, ny = cfg["nido_epson"]["centro"]                  # placa grande del Epson
    sx, sy = cfg["nido_epson"]["tam"]
    estaticos += _caja("nido_epson", nx, ny, 0.009, sx, sy, 0.018, azul)
    salida = f"""
    <!-- ESCENA DE LA ESTACION 2 (generada por pincher_gazebo.mundo a partir de config/escena.yaml) -->
    <model name="soportes">
      <static>true</static>
{estaticos}    </model>
"""
    salida += _epson_t3(cfg)
    # posiciones iniciales de las piezas = reparto del lote inicial (la Escena ya las dejó en su sitio)
    for modelo, p in esc.piezas.items():
        x, y, z = p.sitio
        salida += _cuerpo_pieza(cfg, modelo, p.tipo, x, y, z)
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
