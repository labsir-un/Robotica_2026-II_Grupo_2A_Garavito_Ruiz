"""Genera los STL (en milímetros) de las cunas y del nido vertical, y un plano acotado.

Medir las piezas reales y ajustar los parámetros antes de imprimir.
"""
import struct
from math import cos, pi, sin
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

RAIZ = Path(__file__).resolve().parents[1]
CAD = RAIZ / "cad"
CAD.mkdir(exist_ok=True)

# cuna en V (acostado)
BASE = 4.0          # espesor de la base
ANCHO = 32.0        # ancho total (tangencial)
LARGO = 48.0        # largo total (radial)
HUECO = 28.0        # zona central libre para los dedos (23 mm) con 2,5 mm por lado
ALTO_V = 11.0       # altura de las paredes en V sobre la base
# nido vertical
D_INT, D_EXT, ALTO_ANILLO, PISO = 22.0, 28.0, 8.0, 9.0   # piso 9 mm: apoyo a 18 mm sobre world


def prisma(base2d, y0, y1):
    """Prisma convexo: sección (x, z) antihoraria extruida en y. Devuelve triángulos."""
    a = [(x, y0, z) for x, z in base2d]
    b = [(x, y1, z) for x, z in base2d]
    tri = []
    n = len(a)
    for i in range(1, n - 1):
        tri.append((a[0], a[i], a[i + 1]))
        tri.append((b[0], b[i + 1], b[i]))
    for i in range(n):
        j = (i + 1) % n
        tri.append((a[i], b[i], b[j]))
        tri.append((a[i], b[j], a[j]))
    return tri


def tubo(r0, r1, z0, z1, n=72):
    tri = []
    def p(r, k, z):
        t = 2 * pi * k / n
        return (r * cos(t), r * sin(t), z)
    for k in range(n):
        j = k + 1
        for r, sentido in ((r1, 1), (r0, -1)):
            q = [p(r, k, z0), p(r, j, z0), p(r, j, z1), p(r, k, z1)]
            if sentido < 0:
                q.reverse()
            tri += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
        sup = [p(r0, k, z1), p(r1, k, z1), p(r1, j, z1), p(r0, j, z1)]
        inf = [p(r0, k, z0), p(r0, j, z0), p(r1, j, z0), p(r1, k, z0)]
        for q in (sup, inf):
            tri += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
    return tri


def volumen(tri):
    v = 0.0
    for a, b, c in tri:
        v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
              + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
    return v


def guardar(nombre, solidos):
    for s in solidos:
        assert volumen(s) > 0, f"{nombre}: normales invertidas"
    tri = [t for s in solidos for t in s]
    with (CAD / nombre).open("wb") as f:
        f.write(b"pincher_p2".ljust(80, b" "))
        f.write(struct.pack("<I", len(tri)))
        for a, b, c in tri:
            u = [b[i] - a[i] for i in range(3)]
            w = [c[i] - a[i] for i in range(3)]
            n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
            m = sum(x * x for x in n) ** 0.5 or 1.0
            f.write(struct.pack("<12fH", *(x / m for x in n), *a, *b, *c, 0))
    print(nombre, len(tri), "triángulos,", round(sum(volumen(s) for s in solidos) / 1000, 1), "cm3")


h, w = BASE + ALTO_V, ANCHO / 2
# en prisma() la sección va en (x, z); el orden se elige para que las normales salgan hacia fuera
rect = [(-w, 0), (w, 0), (w, BASE), (-w, BASE)]
der = [(0, BASE), (w, BASE), (w, h), (ALTO_V, h)]
izq = [(-w, BASE), (0, BASE), (-ALTO_V, h), (-w, h)]
solidos = [prisma(rect, -LARGO / 2, LARGO / 2)]
for y0, y1 in ((-LARGO / 2, -HUECO / 2), (HUECO / 2, LARGO / 2)):
    solidos += [prisma(der, y0, y1), prisma(izq, y0, y1)]
guardar("cuna_V.stl", solidos)
guardar("nido_vertical.stl", [tubo(0.01, D_EXT / 2, 0, PISO), tubo(D_INT / 2, D_EXT / 2, PISO, PISO + ALTO_ANILLO)])

fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 5))
a1.add_patch(Rectangle((-w, 0), ANCHO, BASE, fc="#ddd", ec="k"))
for s in (der, izq):
    a1.add_patch(Polygon(s, closed=True, fc="#bbb", ec="k"))
for R, nombre, col in ((10.67, "tubo Ø21,3", "#26a"), (13.5, "accesorio Ø27", "#c52")):
    zc = BASE + R * 2 ** 0.5
    a1.add_patch(plt.Circle((0, zc), R, fill=False, ec=col, label=f"{nombre}: apoyo a {zc - R + 9:.1f} mm de world"))
for x in (-18, 18):
    a1.plot([x, x], [BASE + 8, 40], "k--", lw=.8)
a1.text(18.5, 34, "dedos\nabiertos", fontsize=8)
a1.set_title("Sección de la cuna (tangencial)"); a1.legend(fontsize=8, loc="upper left")
a1.set_xlim(-30, 30); a1.set_ylim(-5, 45); a1.set_aspect("equal"); a1.set_xlabel("mm")
a2.add_patch(Rectangle((-LARGO / 2, 0), LARGO, BASE, fc="#ddd", ec="k"))
for y0 in (-LARGO / 2, HUECO / 2):
    a2.add_patch(Rectangle((y0, BASE), (LARGO - HUECO) / 2, ALTO_V, fc="#bbb", ec="k"))
a2.add_patch(Rectangle((-11.5, BASE + 8), 23, 28, fill=False, ls="--"))
a2.text(0, 32, "dedo (23 mm)", ha="center", fontsize=8)
for x0, x1, z, t in ((-LARGO / 2, LARGO / 2, -4, f"{LARGO:.0f}"), (-HUECO / 2, HUECO / 2, 19, f"{HUECO:.0f}")):
    a2.annotate("", xy=(x0, z), xytext=(x1, z), arrowprops=dict(arrowstyle="<->", lw=.8))
    a2.text(0, z + .8, t, ha="center", fontsize=9)
a2.set_title("Vista lateral (radial)"); a2.set_xlim(-30, 30); a2.set_ylim(-8, 45); a2.set_aspect("equal"); a2.set_xlabel("mm")
fig.suptitle(f"Cuna en V: base {BASE:.0f}, ancho {ANCHO:.0f}, paredes {ALTO_V:.0f} a 45°")
fig.tight_layout(); fig.savefig(RAIZ / "img" / "plano_cuna.png", dpi=170)
