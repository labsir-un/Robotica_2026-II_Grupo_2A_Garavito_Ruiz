"""Verifica la celda de la estación 2 y genera tabla y planos.

Uso (desde la carpeta de la estación):  python3 scripts/verificar_celda.py
"""
import sys
from math import cos, degrees, radians, sin
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml
from matplotlib.patches import Circle, Polygon, Rectangle

RAIZ = Path(__file__).resolve().parents[1]
PAQ = RAIZ / "ros2_ws" / "src" / "pincher_p2"
sys.path.insert(0, str(PAQ))
from pincher_p2 import trayectoria as tr                       # noqa: E402
from pincher_p2.celda import Celda                             # noqa: E402
from pincher_p2.cinematica import LIMITES, X_HOMBRO, inversa, puntos  # noqa: E402

c = Celda(yaml.safe_load((PAQ / "config" / "estacion2.yaml").read_text(encoding="utf-8")))
(RAIZ / "img").mkdir(exist_ok=True)
ALCANCE = 0.2068         # alcance del centro de la muñeca (L2 + L3)


def margen(q):
    return min(min(v - lo, hi - v) for v, (lo, hi) in zip(q, LIMITES))


usos = [(t, c.puesto_entrada(t)) for t in c.piezas]
usos += [(t, c.puestos[n]) for n in c.puestos if n.startswith("entrega") for t in c.piezas]
usos += [("tubo", c.puestos["transferencia_vertical"])]

filas = ["| Pieza @ puesto | TCP z (mm) | q agarre (°) | q aproximación (°) | Margen mínimo (°) |",
         "|---|---|---|---|---|"]
for tipo, p in usos:
    h = c.altura_agarre(tipo, p)
    qa = inversa(p.pose(h, p.altura_aprox))
    qg = inversa(p.pose(h), qa)
    linea = tr.lineal(qa, p.pose(h))                           # lanza si no es ejecutable
    m = min(margen(q) for _, q in linea)
    assert tr.altura_minima(linea) >= c.z_min
    fmt = lambda q: " / ".join(f"{degrees(v):.1f}" for v in q)
    filas.append(f"| {tipo} @ {p.nombre} | {1000 * (p.z + h):.0f} | {fmt(qg)} | {fmt(qa)} | {degrees(m):.1f} |")
tabla = "\n".join(filas)
(RAIZ / "docs").mkdir(exist_ok=True)
(RAIZ / "docs" / "TABLA_POSES.md").write_text(
    "# Poses calculadas (generado por `scripts/verificar_celda.py`)\n\n"
    "Ángulos q1 / q2 / q3 / q4 (waist, shoulder, elbow, wrist) con la convención del URDF de `pincher_description`.\n\n" + tabla + "\n", encoding="utf-8")
print(tabla)

# separación entre puestos de entrada
ent = [c.puesto_entrada(t) for t in c.piezas]
pos = [(p.pose(0).x, p.pose(0).y) for p in ent]
sep = min(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 for i, a in enumerate(pos) for b in pos[i + 1:])
print(f"separación mínima entre cunas: {1000 * sep:.1f} mm")
ents = [c.puestos[n] for n in c.puestos if n.startswith("entrega")]
pe = [(p.pose(0).x, p.pose(0).y) for p in ents]
sep_e = min(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 for i, a in enumerate(pe) for b in pe[i + 1:])
print(f"separación mínima entre placas de entrega: {1000 * sep_e:.1f} mm")
assert sep_e >= 0.080, "placas de entrega demasiado juntas"
for t in c.piezas:
    print(f"  {t}: entrada {c.piezas[t]['puesto_entrada']} -> entrega {c.puesto_entrega(t).nombre}")

# ---------------------------------------------------------------- planta
fig, ax = plt.subplots(figsize=(9, 6.5))
mm = 1000.0
ax.add_patch(Rectangle((-250, -125), 500, 375, fc="#eef1f4", ec="#556", lw=1.2))   # mesa (referencia)
ax.add_patch(Circle((0, 0), 22, fc="#333"))
ax.text(0, -33, "eje 1 (Pincher P2)", ha="center", fontsize=8)
for r in (125, 200):
    ax.add_patch(Circle((0, 0), r, fill=False, ls=":", ec="#888"))


def plano(x, y):            # world (x adelante, y izquierda) -> dibujo (derecha = -y)
    return (-y * mm, x * mm)


for n, p in c.puestos.items():
    a = radians(p.azimut)
    u = (cos(a), sin(a))
    v = (-sin(a), cos(a))
    cx, cy = X_HOMBRO + p.radio * u[0], p.radio * u[1]
    largo, ancho = (0.024, 0.016) if p.modo == "acostado" else (0.014, 0.014)
    esq = [plano(cx + s * largo * u[0] + t * ancho * v[0], cy + s * largo * u[1] + t * ancho * v[1])
           for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    color = "#2a7" if n.startswith("entrada") else ("#e80" if n.startswith("entrega") else "#c6a")
    ax.add_patch(Polygon(esq, closed=True, fc=color, ec="k", alpha=.85))
    ax.plot(*zip(plano(0, 0), plano(cx, cy)), color=color, lw=.7)
    px, py = plano(cx, cy)
    ax.annotate(f"{n}\nr={p.radio * 1000:.0f}  az={p.azimut:+.0f}°\nx={cx * 1000:.1f}  y={cy * 1000:.1f}",
                (px, py), xytext=(px * 1.65, py + (38 if py > 0 else -48)), fontsize=7.5, ha="center",
                arrowprops=dict(arrowstyle="-", lw=.5))
ax.annotate("", xy=(0, 80), xytext=(0, 25), arrowprops=dict(arrowstyle="->"))
ax.text(5, 70, "+x", fontsize=9)
ax.annotate("", xy=(-70, 0), xytext=(-25, 0), arrowprops=dict(arrowstyle="->"))
ax.text(-72, 6, "+y", fontsize=9)
ax.set_xlim(-260, 260); ax.set_ylim(-135, 260); ax.set_aspect("equal")
ax.set_title("Estación 2 — planta de la celda (mm, marco world: centro de la base)")
fig.tight_layout(); fig.savefig(RAIZ / "img" / "planta_celda.png", dpi=170); plt.close(fig)

# ---------------------------------------------------------------- alzado
fig, ax = plt.subplots(figsize=(9, 5.5))
ax.axhline(0, color="#556", lw=1.5); ax.text(-40, 3, "mesa (z = 0)", fontsize=8)
ax.axhline(18, ls="--", lw=.8, color="#666"); ax.text(215, 20, "apoyo 18", fontsize=8)
casos = [("home", c.q_home, "#555")]
for tipo, nombre, col in (("union", "entrega_1", "#e80"), ("tubo", "transferencia_vertical", "#c6a")):
    p = c.puestos[nombre]
    h = c.altura_agarre(tipo, p)
    casos.append((f"{tipo}: aproximación {nombre}", inversa(p.pose(h, p.altura_aprox)), col))
    casos.append((f"{tipo}: agarre {nombre}", inversa(p.pose(h)), col))
for i, (etq, q, col) in enumerate(casos):
    pts = puntos(q)
    rs = [(((x - X_HOMBRO) * cos(q[0]) + y * sin(q[0])) * mm) for x, y, _ in pts]
    zs = [z * mm for *_, z in pts]
    ax.plot([0] + rs, [0] + zs, marker="o", color=col, ms=4, label=etq, ls="--" if "aprox" in etq else "-")
ax.set_xlabel("distancia radial (mm)"); ax.set_ylabel("z (mm)")
ax.set_aspect("equal"); ax.set_xlim(-60, 300); ax.set_ylim(-5, 280); ax.legend(fontsize=8, loc="upper right")
ax.set_title("Estación 2 — alzado en el plano vertical del brazo")
fig.tight_layout(); fig.savefig(RAIZ / "img" / "alzado_poses.png", dpi=170); plt.close(fig)

# ---------------------------------------------------------------- plantilla 1:1 para marcar la mesa
ANCHO, ALTO = 420.0, 297.0          # A3 apaisado, 1 mm del dibujo = 1 mm real
fig = plt.figure(figsize=(ANCHO / 25.4, ALTO / 25.4))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(-210, 210); ax.set_ylim(-105, 192); ax.axis("off")
ax.plot(0, 0, "k+", ms=18); ax.add_patch(Circle((0, 0), 5, fill=False))
ax.text(0, -14, "centro del eje 1", ha="center", fontsize=8)
ax.plot([0, 0], [0, 180], "k-.", lw=.6); ax.text(2, 183, "eje +x (frente)", fontsize=8)
for n, p in c.puestos.items():
    a = radians(p.azimut); u = (cos(a), sin(a)); v = (-sin(a), cos(a))
    cx, cy = p.radio * u[0], p.radio * u[1]
    L, W = (0.024, 0.016) if p.modo == "acostado" else (0.014, 0.014)
    esq = [plano(cx + s * L * u[0] + t * W * v[0], cy + s * L * u[1] + t * W * v[1])
           for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    ax.add_patch(Polygon(esq, closed=True, fill=False, lw=.8, ls="-" if p.modo == "acostado" else ":"))
    ax.plot(*zip(plano(0, 0), plano(cx, cy)), "k:", lw=.5)
    ax.plot(*plano(cx, cy), "k+", ms=8)
    px, py = plano((p.radio + 0.040) * u[0], (p.radio + 0.040) * u[1])
    ax.text(px, py, n.replace("entrada_", ""), ha="center", fontsize=7)
ax.plot([-50, 50], [-35, -35], "k-", lw=1.2)
for x in (-50, 50):
    ax.plot([x, x], [-38, -32], "k-", lw=1.2)
ax.text(0, -45, "regla de control: debe medir 100 mm (imprimir en A3 al 100 %)", ha="center", fontsize=8)
fig.savefig(RAIZ / "cad" / "plantilla_celda_A3_1a1.pdf"); plt.close(fig)
print("planos generados")
