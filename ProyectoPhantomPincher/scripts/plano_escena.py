"""Dibuja la planta de la escena de Gazebo (mesa, Pincher, cunas, placas, bandejas, Epson y nido) a partir de
pincher_gazebo/config/escena.yaml.  Uso:  python3 scripts/plano_escena.py   ->  img/planta_escena.png"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle

RAIZ = Path(__file__).resolve().parent.parent
SRC = RAIZ / "ros2_ws" / "src" / "pincher_gazebo"
sys.path.insert(0, str(SRC))
from pincher_gazebo.escena import TIPOS, bandeja_entrada, xy_puesto  # noqa: E402

cfg = yaml.safe_load((SRC / "config" / "escena.yaml").read_text(encoding="utf-8"))
COL = {"union": "#4d85e0", "codo": "#f28c1a", "tee": "#33b34d", "tubo": "#d1d1d9"}


def cuadrado(ax, x, y, lado, yaw, **kw):
    c, s = math.cos(yaw), math.sin(yaw)
    h = lado / 2
    pts = [(x + dx * c - dy * s, y + dx * s + dy * c) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
    ax.add_patch(Polygon(pts, closed=True, **kw))


fig, ax = plt.subplots(figsize=(8.6, 9.6))
# mesa (ejes: x hacia arriba, y hacia la izquierda, como se ve desde atrás del Pincher)
mesa_x, mesa_y = (-0.40, 0.70), (-0.75, 0.85)   # mesa en (horizontal = -y, vertical = x)
ax.add_patch(Rectangle((mesa_y[0], mesa_x[0]), mesa_y[1] - mesa_y[0], mesa_x[1] - mesa_x[0], fc="#f2f2f4", ec="#777", lw=1.5))
P = lambda x, y: (-y, x)      # (x, y) del mundo -> (horizontal, vertical) del dibujo

# alcance del Pincher
for r, ls, txt in ((0.16, "-", "alcance con pinza abajo (≈ 16 cm)"), (0.25, "--", "alcance horizontal máximo (≈ 25 cm)")):
    ax.add_patch(Circle((0, 0), r, fill=False, ec="#c0392b", ls=ls, lw=1.0, alpha=0.7))
    ax.text(0.0, -r - 0.012, txt, ha="center", va="top", fontsize=7, color="#c0392b")
ax.add_patch(Circle((0, 0), 0.045, fc="#222", ec="none"))
ax.text(0, 0, "P2", color="w", ha="center", va="center", fontsize=8, weight="bold")

# bandejas de entrada (fila recta) y sus ranuras
for t in TIPOS:
    b = bandeja_entrada(cfg, t)
    cx, cy = P(*b["centro"])
    ax.add_patch(Rectangle((cx - b["ancho"] / 2, cy - b["largo"] / 2), b["ancho"], b["largo"], fc="#cfd2d8", ec="#555", lw=1))
    for rx, ry in b["ranuras"]:
        ax.add_patch(Circle(P(rx, ry), 0.0135, fc=COL[t], ec="#333", lw=0.6))
    ax.text(cx, cy + b["largo"] / 2 + 0.02, t, ha="center", fontsize=8)
ax.text(P(0.06, 0.50)[0], P(0.06, 0.50)[1] + 0.12, "fila de bandejas de entrada\n(la etapa 1 es una caja negra)", ha="center", fontsize=8, color="#444")

# cunas y placas
for nombre, p in cfg["puestos"].items():
    x, y = xy_puesto(cfg, nombre)
    px, py = P(x, y)
    yaw = math.radians(p["azimut"]) - math.pi / 2 * 0     # el dibujo gira con el azimut en el plano del mundo
    if nombre.startswith("entrada"):
        t = nombre.split("_")[1]
        cuadrado(ax, px, py, cfg["cuna_m"], math.atan2(py, px) + math.pi / 2 * 0 + math.radians(0), fc="#b9bcc4", ec="#444", lw=1)
        ax.add_patch(Circle((px, py), 0.0135, fc=COL[t], ec="#222", lw=0.6))
        ax.text(px, py + 0.04 * (1 if py >= 0 else 1), t, ha="center", fontsize=7)
    else:
        cuadrado(ax, px, py, cfg["placa_m"], yaw, fc="#7b8fb3", ec="#2b3a5c", lw=1.2)     # girada hacia el Pincher, como en el SDF
        lx, ly = P((p["radio"] + 0.062) * math.cos(math.radians(p["azimut"])), (p["radio"] + 0.062) * math.sin(math.radians(p["azimut"])))
        ax.text(lx, ly, nombre.replace("entrega_", "placa "), ha="center", va="center", fontsize=7, color="#1d2b4a")

# nido y Epson
nx, ny = cfg["nido_epson"]["centro"]
sx, sy = cfg["nido_epson"]["tam"]
cx, cy = P(nx, ny)
ax.add_patch(Rectangle((cx - sy / 2, cy - sx / 2), sy, sx, fc="#7b8fb3", ec="#2b3a5c", lw=1.2))
ax.text(cx, cy - sx / 2 - 0.02, "nido del Epson (10 ranuras)", ha="center", va="top", fontsize=8)
for rx, ry in cfg["nido_epson"]["ranuras"]:
    ax.add_patch(Circle(P(rx, ry), 0.008, fc="none", ec="#1d2b4a", lw=0.7))
ex, ey, k = cfg["epson"]["x"], cfg["epson"]["y"], cfg["epson"].get("escala", 1.0)
bx, by = P(ex, ey)
ax.add_patch(Rectangle((bx - 0.09 * k, by - 0.09 * k), 0.18 * k, 0.18 * k, fc="#1a3880", ec="#0b1b44", lw=1.2))
ax.add_patch(Circle((bx, by), 0.075 * k, fc="#e9e9f2", ec="#555", lw=1))
l1, l2 = 0.225 * k, 0.175 * k
dx, dy = nx - ex, ny - ey
d = min(max(math.hypot(dx, dy), abs(l1 - l2) + 1e-3), l1 + l2 - 1e-3)
al = math.acos((d * d + l1 * l1 - l2 * l2) / (2 * d * l1))
th1 = math.atan2(dy, dx) + al
elx, ely = ex + l1 * math.cos(th1), ey + l1 * math.sin(th1)
ax.plot([bx, P(elx, ely)[0], cx], [by, P(elx, ely)[1], cy], color="#bdbdd0", lw=9, solid_capstyle="round", alpha=0.9, zorder=1)
ax.text(bx, by + 0.17 * k + 0.02, "Epson T3-401S (escala 1,5)", ha="center", va="bottom", fontsize=8)

# flujo de material
def flecha(a, b, txt, rad=0.0):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=16, lw=2, color="#2e7d32", connectionstyle=f"arc3,rad={rad}"))
    ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2 + 0.06, txt, color="#2e7d32", fontsize=8, ha="center", weight="bold")
flecha(P(0.27, 0.42), P(0.17, 0.20), "1 · piezas separadas", 0.0)
flecha(P(0.10, -0.20), P(0.19, -0.36), "2 · kit entregado", 0.0)

ax.set_xlim(-0.90, 0.95)       # horizontal = -y: la y positiva queda a la izquierda
ax.set_ylim(-0.50, 0.75)
ax.set_aspect("equal")
ax.set_xlabel("-y (m)   (izquierda del Pincher a la izquierda del dibujo)")
ax.set_ylabel("x (m)  ↑ frente del Pincher")
ax.set_title("Planta de la escena de Gazebo (estación 2)")
ax.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(RAIZ / "img" / "planta_escena.png", dpi=150, bbox_inches="tight")
print("escrito img/planta_escena.png")
