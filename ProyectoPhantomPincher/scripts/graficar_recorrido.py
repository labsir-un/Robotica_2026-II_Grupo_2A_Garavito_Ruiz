"""Dibuja el recorrido del TCP en una receta (planta y alzado), sin ROS.

Uso (desde la carpeta de la estación):  python3 scripts/graficar_recorrido.py [E1|E2|E3|C0]
Genera img/recorrido_<receta>.png y docs/recorrido_<receta>.csv.
"""
import csv
import sys
from math import degrees
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml
from matplotlib.patches import Circle, Rectangle

RAIZ = Path(__file__).resolve().parents[1]
PAQ = RAIZ / "ros2_ws" / "src" / "pincher_p2"
sys.path.insert(0, str(PAQ))
from pincher_p2 import trayectoria as tr                      # noqa: E402
from pincher_p2.buzon import Buzon                            # noqa: E402
from pincher_p2.celda import Celda                            # noqa: E402
from pincher_p2.cinematica import directa                     # noqa: E402
from pincher_p2.secuencia import Estacion                     # noqa: E402

receta = (sys.argv[1] if len(sys.argv) > 1 else "E1").upper()
celda = Celda(yaml.safe_load((PAQ / "config" / "estacion2.yaml").read_text(encoding="utf-8")))


class Robot:
    def __init__(self):
        self.q, self.cmd, self.llena, self.traza, self.t = tuple(celda.q_home), celda.pinza_abierta(), False, [], 0.0

    def mover(self, trozo):
        pasos = max(2, int(trozo[-1][0] / 0.05))
        for k in range(pasos + 1):
            t = trozo[-1][0] * k / pasos
            q = tr.interpolar(trozo, t)
            pose = directa(q)
            p = (pose.x, pose.y, pose.z)
            self.traza.append((self.t + t, tuple(p), self.cmd))
        self.t += trozo[-1][0]
        self.q = trozo[-1][1]
        return True

    def pinza(self, p):
        self.cmd, self.llena = p, p < celda.pinza_abierta()
        self.t += 0.8
        return True

    def posicion_pinza(self):
        return self.cmd + (celda.cfg["pinza"]["apriete_rad"] if self.llena else 0.0)

    def q_actual(self):
        return self.q


class Linea:
    def __init__(self):
        self.t, self.buzon = 0.0, Buzon()

    def publicar(self, canal, datos):
        if canal == "solicitud":
            for r in {"SOLICITUD": ["LIBRE"], "ENTREGADA": ["RECIBIDA", "COLOCADA", "ZONA_LIBRE"]}[datos["msg"]]:
                self.buzon.recibir(r, datos["id"])

    def esperar(self, msg, ident, timeout):
        return self.buzon.esperar(msg, ident, 0)

    def vaciar(self):
        self.buzon.vaciar()

    def reloj(self):
        self.t += 0.01
        return self.t


robot, linea = Robot(), Linea()
e = Estacion(celda, robot, linea)
assert e.home()
assert e.cargar_lote({"lote": "G1", "estado": "CLASIFICADO", "piezas": {"union": 1, "codo": 1, "tee": 1, "tubo": 3}})
assert e.start(receta), e.alarma
xs = [p[0] for _, p, _ in robot.traza]
ys = [p[1] for _, p, _ in robot.traza]
zs = [p[2] for _, p, _ in robot.traza]
ts = [t for t, _, _ in robot.traza]

fig, ax = plt.subplots(1, 2, figsize=(12, 5.2))
ax[0].plot(xs, ys, color="#1f5fbf", lw=1.2)
for n, p in celda.puestos.items():
    from math import cos, radians, sin
    x, y = p.radio * cos(radians(p.azimut)), p.radio * sin(radians(p.azimut))
    ax[0].add_patch(Rectangle((x - 0.025, y - 0.025), 0.05, 0.05, fill=False, ec="#555"))
    ax[0].annotate(n.replace("entrada_", "").replace("entrega_", "placa ").replace("transferencia", "transf."), (x, y), fontsize=8, ha="center", va="center")
ax[0].add_patch(Circle((0, 0), 0.0275, color="#222"))
ax[0].set_aspect("equal"); ax[0].grid(alpha=.3); ax[0].set_xlabel("x (m)"); ax[0].set_ylabel("y (m)")
ax[0].set_title(f"Planta: recorrido del TCP, receta {receta}")
sc = ax[1].scatter(ts, [1000 * z for z in zs], c=[1 if c >= celda.pinza_abierta() - 1e-9 else 0 for _, _, c in robot.traza],
                   s=3, cmap="coolwarm_r")
ax[1].axhline(1000 * celda.z_min, color="#c0392b", ls="--", label=f"altura mínima segura {1000 * celda.z_min:.0f} mm")
ax[1].set_xlabel("tiempo del ciclo (s)"); ax[1].set_ylabel("altura del TCP (mm)"); ax[1].grid(alpha=.3)
ax[1].set_title("Altura del TCP (azul: pinza abierta; rojo: cerrada)"); ax[1].legend(loc="upper right")
fig.tight_layout()
(RAIZ / "img").mkdir(exist_ok=True)
fig.savefig(RAIZ / "img" / f"recorrido_{receta}.png", dpi=130)
with (RAIZ / "docs" / f"recorrido_{receta}.csv").open("w", newline="") as f:
    w = csv.writer(f); w.writerow(["t_s", "x_m", "y_m", "z_m", "pinza_cmd_rad"])
    for t, p, c in robot.traza[::4]:
        w.writerow([f"{t:.2f}", f"{p[0]:.4f}", f"{p[1]:.4f}", f"{p[2]:.4f}", f"{c:.3f}"])
print(f"{receta}: ciclo {ts[-1]:.1f} s, z mínima {1000 * min(zs):.1f} mm, {len(ts)} puntos")
