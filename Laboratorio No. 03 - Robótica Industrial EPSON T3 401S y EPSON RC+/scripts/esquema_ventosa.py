"""Dibuja el esquema neumático y eléctrico del gripper de vacío (img/esquema_ventosa.png)."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyArrowPatch

RAIZ = Path(__file__).resolve().parents[1]
AIRE, VAC, ELE = "#1a5fb4", "#8b2fb0", "#c01c28"

fig, ax = plt.subplots(figsize=(13, 6.6))


def caja(x, y, w, h, titulo, sub="", color="#222"):
    ax.add_patch(Rectangle((x, y), w, h, fill=True, facecolor="#f7f7f5", edgecolor=color, lw=1.6))
    ax.text(x + w / 2, y + h / 2 + (.17 if sub else 0), titulo, ha="center", va="center", fontsize=10, weight="bold")
    if sub:
        ax.text(x + w / 2, y + h / 2 - .22, sub, ha="center", va="center", fontsize=8)


def linea(pts, color, texto="", pos=None, ls="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=2.2, ls=ls)
    if texto:
        ax.text(*pos, texto, color=color, fontsize=8.5, ha="center")


caja(0, 3.4, 1.9, 1.2, "Compresor", "red del laboratorio")
caja(2.5, 3.4, 1.9, 1.2, "FRL", "filtro + regulador\n0,4–0,5 MPa")
caja(5.0, 3.4, 2.1, 1.2, "Válvula 3/2 NC", "solenoide 24 V DC\nretorno por muelle")
caja(7.8, 3.4, 2.0, 1.2, "Eyector Venturi", "genera el vacío")
caja(10.5, 3.4, 1.9, 1.2, "Filtro + vacuostato", "(opcional)")
linea([(1.9, 4), (2.5, 4)], AIRE)
linea([(4.4, 4), (5.0, 4)], AIRE, "P", (4.7, 4.1))
linea([(7.1, 4), (7.8, 4)], AIRE, "A", (7.45, 4.1))
linea([(9.8, 4), (10.5, 4)], VAC, "vacío", (10.15, 4.1))
# escape y silenciador
linea([(8.8, 4.6), (8.8, 5.15)], AIRE)
caja(8.2, 5.15, 1.2, .5, "Silenciador")
# ventosa
linea([(12.4, 4), (13.0, 4), (13.0, 2.35)], VAC, "tubo ø6 por\nel interior del brazo", (13.85, 3.05))
ax.add_patch(Rectangle((12.82, 1.95), .36, .4, color="#777"))
ax.add_patch(Polygon([(12.82, 1.95), (13.18, 1.95), (13.45, 1.55), (12.55, 1.55)], color="#3b3b3b"))
ax.add_patch(matplotlib.patches.Ellipse((13.0, .86), 1.0, 1.35, facecolor="#f3dfc1", edgecolor="#8a6d46", lw=1.5))
ax.text(14.0, 2.1, "Racor al eje\nø16 mm", fontsize=8.5)
ax.text(14.0, 1.45, "Ventosa de fuelle\nsilicona ø20 mm", fontsize=8.5)
ax.text(13.75, .75, "Huevo\n≈ 60–70 g", fontsize=8.5)
# eléctrico
caja(0, .6, 3.2, 1.7, "T3-401S · I/O estándar", "pin 15 = Out 9\npin 14 = común Out 8–11", ELE)
caja(4.6, .6, 1.8, .8, "Fuente 24 V DC", "externa", ELE)
linea([(3.2, 1.95), (5.5, 1.95), (5.5, 3.4)], ELE, "pin 15 → bobina (−)", (4.35, 2.05))
linea([(6.6, 3.4), (6.6, 2.75), (7.2, 2.75), (7.2, 1.2), (6.4, 1.2)], ELE, "bobina (+) ← +24 V", (8.15, 2.0))
linea([(3.2, .9), (4.6, .9)], ELE, "pin 14 → 0 V", (3.9, .55))
ax.plot([5.5, 6.6], [3.05, 3.05], color=ELE, lw=1)
ax.add_patch(Polygon([(5.9, 2.92), (5.9, 3.18), (6.2, 3.05)], color=ELE))
ax.plot([6.2, 6.2], [2.92, 3.18], color=ELE, lw=1.6)
ax.text(4.2, 3.0, "diodo de rueda libre", fontsize=8, ha="center", color=ELE)
ax.text(0, -.15, "Azul: aire comprimido · Morado: vacío · Rojo: señal eléctrica.  Bobina ≤ 100 mA (≤ 2,4 W a 24 V); si consume más, "
        "intercalar un relé o módulo de potencia.", fontsize=9)
ax.set_xlim(-.2, 15.4)
ax.set_ylim(-.4, 5.9)
ax.set_aspect("equal")
ax.axis("off")
ax.set_title("Gripper neumático por vacío: esquema neumático y conexión a la salida digital 9", fontsize=12)
fig.tight_layout()
fig.savefig(RAIZ / "img" / "esquema_ventosa.png", dpi=150)
