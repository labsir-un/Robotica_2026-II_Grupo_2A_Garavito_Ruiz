"""Calcula y verifica las rutas de caballo, escribe code/Main.prg y genera las figuras.

Uso (desde la raíz del repositorio):  python3 scripts/generar_lab3.py
Requiere: numpy, matplotlib.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
COLS, FILAS = 6, 5
N = COLS * FILAS
CELDA_H1, CELDA_H2 = 1, 30
# Referencia para una cubeta colombiana de 30 huevos (pasos estimados; medir la real), centrada en (0, 270).
# Solo sirven para el plano y la tabla de alcance. En el robot manda lo enseñado en P0, P1 y P2.
PASO_X, PASO_Y = 48.0, 48.0        # mm entre centros de celdas (columnas, filas)
CENTRO = (0.0, 270.0)              # mm, centro de la cubeta
Z_HUEVO = -135.0                   # mm, Z de toque medida en el montaje real
L1, L2 = 225.0, 175.0              # eslabones del T3-401S
J1_LIM, J2_LIM = (-42.0, 222.0), 141.0


def fila_col(i):
    return (i - 1) // COLS, (i - 1) % COLS


def es_caballo(a, b):
    (fa, ca), (fb, cb) = fila_col(a), fila_col(b)
    return sorted((abs(fa - fb), abs(ca - cb))) == [1, 2]


_VECINOS = {i: tuple(j for j in range(1, N + 1) if es_caballo(i, j)) for i in range(1, N + 1)}


def vecinos(i):
    return _VECINOS[i]


def hamiltoniano(inicio, fin=None, cerrado=False):
    """Búsqueda en profundidad con la heurística de Warnsdorff (menor grado primero)."""
    ruta, usados = [inicio], {inicio}

    def dfs():
        if len(ruta) == N:
            return inicio in vecinos(ruta[-1]) if cerrado else (fin is None or ruta[-1] == fin)
        cand = [v for v in vecinos(ruta[-1]) if v not in usados]
        cand.sort(key=lambda v: (sum(w not in usados for w in vecinos(v)), v))
        for v in cand:
            if v == fin and len(ruta) < N - 1:
                continue
            ruta.append(v)
            usados.add(v)
            if dfs():
                return True
            ruta.pop()
            usados.remove(v)
        return False

    return ruta if dfs() else None


@lru_cache(maxsize=1)
def planes():
    abierto = hamiltoniano(CELDA_H1, fin=CELDA_H2)
    cerrado = hamiltoniano(CELDA_H1, cerrado=True)
    assert abierto and cerrado
    ruta_a = abierto[: N // 2]
    ruta_b = abierto[N // 2:][::-1]
    return ruta_a, ruta_b, cerrado, cerrado.index(CELDA_H2)


def simular(modo):
    """Devuelve la lista de movimientos (huevo, origen, destino) y verifica las reglas."""
    a, b, ciclo, idx2 = planes()
    movs, pos, visit = [], [CELDA_H1, CELDA_H2], [{CELDA_H1}, {CELDA_H2}]
    pasos = N // 2 - 1 if modo == 1 else N - 1
    for k in range(1, pasos + 1):
        for h in (0, 1):
            if modo == 1:
                destino = (a, b)[h][k]
            else:
                destino = ciclo[((0, idx2)[h] + k) % N]
            assert es_caballo(pos[h], destino), (k, h, pos[h], destino)
            assert destino != pos[1 - h], ("colision", k, h, destino)
            movs.append((h + 1, pos[h], destino))
            pos[h] = destino
            visit[h].add(destino)
    return movs, visit


def asignaciones(nombre, valores):
    lineas = []
    for i in range(0, len(valores), 5):
        trozo = [f"{nombre}({j}) = {valores[j]}" for j in range(i, min(i + 5, len(valores)))]
        lineas += ["    " + t for t in trozo]
    return "\n".join(lineas)


SPEL = """' Lab 3 - Epson T3-401S: dos huevos, recorrido de caballo en cubeta de 6 x 5
' Puntos (Robot Manager > Puntos, archivo robot1.pts):
'   P0 = centro de la celda 1 (esquina)   P1 = centro de la celda 6   P2 = centro de la celda 25
' Los tres con Z de toque (la ventosa apenas toca el huevo) y la misma mano (Hand).
' Las celdas se numeran de 1 a 30 por filas: Pallet(1, n).
' Salida de la ventosa: bit 9.   Inicio y fin: Home.

#define ALTO 30      ' mm que sube sobre la celda antes de bajar
#define ESPERA 0.5   ' s para formar o romper el vacio

Function main
    Motor On
    Power Low
    Speed 20
    Accel 20, 20
    Off 9
    Pallet 1, P0, P1, P2, 6, 5
    Home
@LLAMADAS@
    Home
Fend

' Lleva el huevo de la celda "desde" a la celda "hasta"
Function Mover(desde As Integer, hasta As Integer)
    Jump Pallet(1, desde) +Z(ALTO)
    Move Pallet(1, desde)
    On 9
    Wait ESPERA
    Move Pallet(1, desde) +Z(ALTO)
    Jump Pallet(1, hasta) +Z(ALTO)
    Move Pallet(1, hasta)
    Off 9
    Wait ESPERA
    Move Pallet(1, hasta) +Z(ALTO)
Fend
"""


def llamadas(modo):
    movs, _ = simular(modo)
    return "\n".join(f"    Call Mover({o}, {d})    ' huevo {h}" for h, o, d in movs)


def escribir_spel():
    for nombre, modo in (("Main.prg", 2), ("Main_modo1.prg", 1)):
        carpeta = RAIZ / "code" if modo == 2 else RAIZ / "code" / "alternativa"
        carpeta.mkdir(exist_ok=True)
        txt = SPEL.replace("@LLAMADAS@", llamadas(modo))
        etiqueta = "cada huevo recorre las 30 celdas (58 movimientos)" if modo == 2 else "entre los dos cubren las 30 celdas (28 movimientos)"
        txt = txt.replace("recorrido de caballo", "recorrido de caballo, " + etiqueta, 1)
        (carpeta / nombre).write_text(txt, encoding="utf-8", newline="\r\n")


def xy_celda(i):
    f, c = fila_col(i)
    return CENTRO[0] + (c - 2.5) * PASO_X, CENTRO[1] + (f - 2) * PASO_Y


def ik_scara(x, y, derecha=False):   # el robot usa mano Lefty (J2 negativo)
    d = (x * x + y * y - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(d) > 1:
        return None
    t2 = np.arccos(d) * (1 if derecha else -1)
    t1 = np.arctan2(y, x) - np.arctan2(L2 * np.sin(t2), L1 + L2 * np.cos(t2))
    return np.degrees(t1), np.degrees(t2)


def figuras():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    a, b, ciclo, idx2 = planes()
    amar, azul = "#d98200", "#1a5fb4"

    # --- Rutas ---------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.6))
    for ax, titulo, rutas in (
        (axs[0], "Modo 1: cobertura conjunta (28 movimientos)", [(a, amar), (b, azul)]),
        (axs[1], "Modo 2: ciclo cerrado (58 movimientos)", [(ciclo + [ciclo[0]], "#26734d")]),
    ):
        for i in range(1, N + 1):
            f, c = fila_col(i)
            ax.add_patch(Rectangle((c - .5, f - .5), 1, 1, facecolor="#f2efe8" if (f + c) % 2 else "#ffffff", edgecolor="#999"))
            ax.text(c - .42, f - .30, str(i), fontsize=8, color="#555")
        for ruta, color in rutas:
            p = np.array([fila_col(i)[::-1] for i in ruta])
            ax.plot(p[:, 0], p[:, 1], "-", color=color, lw=1.8, alpha=.85)
            if len(rutas) == 2:
                for k, (x, y) in enumerate(p):
                    ax.add_patch(Circle((x, y), .22, color=color, zorder=3))
                    ax.text(x, y, str(k), color="white", ha="center", va="center", fontsize=9, zorder=4, weight="bold")
            else:
                for k, i in enumerate(ciclo):
                    x, y = fila_col(i)[::-1]
                    color_n = amar if i == CELDA_H1 else azul if i == CELDA_H2 else color
                    ax.add_patch(Circle((x, y), .22, color=color_n, zorder=3))
                    ax.text(x, y, str(k), color="white", ha="center", va="center", fontsize=9, zorder=4, weight="bold")
        ax.set_xlim(-.55, 5.55)
        ax.set_ylim(-.55, 4.55)
        ax.set_aspect("equal")
        ax.set_title(titulo, fontsize=11)
        ax.set_xticks(range(6), [f"col {i}" for i in range(1, 7)])
        ax.set_yticks(range(5), [f"fila {i}" for i in range(1, 6)])
    axs[0].set_xlabel("Naranja: huevo 1 · Azul: huevo 2 · número = paso en que llega")
    axs[1].set_xlabel("Número = índice en el ciclo. Huevo 1 parte en 0 (naranja), huevo 2 en %d (azul)" % idx2)
    fig.tight_layout()
    fig.savefig(RAIZ / "img" / "rutas_caballo.png", dpi=150)
    plt.close(fig)

    # --- Plano de planta -------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9, 8))
    rmin = np.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * np.cos(np.radians(J2_LIM)))
    t = np.radians(np.linspace(J1_LIM[0], J1_LIM[1], 300))
    for r, est in ((400, "-"), (rmin, "--")):
        ax.plot(r * np.cos(t), r * np.sin(t), est, color="#666", lw=1)
    ax.fill(np.r_[400 * np.cos(t), rmin * np.cos(t[::-1])], np.r_[400 * np.sin(t), rmin * np.sin(t[::-1])], color="#dbe9f6", alpha=.6)
    ancho, alto = 6 * PASO_X, 5 * PASO_Y
    ax.add_patch(Rectangle((CENTRO[0] - ancho / 2, CENTRO[1] - alto / 2), ancho, alto, fill=False, ec="#6b4f2a", lw=2))
    for i in range(1, N + 1):
        x, y = xy_celda(i)
        col = amar if i == CELDA_H1 else azul if i == CELDA_H2 else "#bbb"
        ax.add_patch(Circle((x, y), 16, color=col, alpha=.9))
        ax.text(x, y, str(i), ha="center", va="center", fontsize=8)
    ax.add_patch(Rectangle((-65, -65), 130, 130, color="#444"))
    ax.text(0, 0, "Base\nT3-401S", color="white", ha="center", va="center", fontsize=9)
    for nombre, i, desp in (("P0 (origen)", 1, (-95, -30)), ("P1 (eje X)", 6, (35, -30)), ("P2 (eje Y)", 25, (-100, 30))):
        x, y = xy_celda(i)
        ax.annotate(f"{nombre}\n({x:.0f}, {y:.0f})", (x, y), (x + desp[0], y + desp[1]), arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.annotate("", (140, 0), (0, 0), arrowprops=dict(arrowstyle="->", color="red", lw=2))
    ax.annotate("", (0, 125), (0, 0), arrowprops=dict(arrowstyle="->", color="green", lw=2))
    ax.text(146, -5, "+X", color="red", fontsize=9)
    ax.text(6, 112, "+Y", color="green", fontsize=10)
    ax.text(-390, 130, "Alcance 400 mm", fontsize=9, color="#555")
    ax.text(70, -150, f"Zona muerta r < {rmin:.1f} mm", fontsize=9, color="#555")
    ax.set_xlim(-430, 430)
    ax.set_ylim(-290, 430)
    ax.set_aspect("equal")
    ax.set_xlabel("X [mm]")
    ax.set_ylabel("Y [mm]")
    ax.set_title("Plano de planta (puntos P0, P1, P2 del Administrador de robot)")
    ax.grid(alpha=.25)
    fig.tight_layout()
    fig.savefig(RAIZ / "img" / "plano_planta.png", dpi=150)
    plt.close(fig)


def tabla_alcance():
    filas = []
    for i in range(1, N + 1):
        x, y = xy_celda(i)
        j1, j2 = ik_scara(x, y)
        assert J1_LIM[0] <= j1 <= J1_LIM[1] and abs(j2) <= J2_LIM, (i, j1, j2)
        filas.append((i, x, y, j1, j2))
    return filas


def escribir_secuencia():
    out = ["# Secuencia de movimientos (generada y verificada por scripts/generar_lab3.py)", ""]
    for modo in (1, 2):
        movs, visit = simular(modo)
        out += [f"## Modo {modo}: {len(movs)} movimientos", "",
                f"Posiciones visitadas por el huevo 1: {len(visit[0])}; por el huevo 2: {len(visit[1])}; unión: {len(visit[0] | visit[1])}.", "",
                "| # | Huevo | Desde | Hasta |", "|--:|:--:|--:|--:|"]
        out += [f"| {n} | {h} | {o} | {d} |" for n, (h, o, d) in enumerate(movs, 1)]
        out.append("")
    out += ["## Alcance nominal (mano Lefty)", "", "| Celda | X mm | Y mm | J1 ° | J2 ° |", "|--:|--:|--:|--:|--:|"]
    out += [f"| {i} | {x:.0f} | {y:.0f} | {a:.1f} | {b:.1f} |" for i, x, y, a, b in tabla_alcance()]
    (RAIZ / "docs" / "SECUENCIA_MOVIMIENTOS.md").write_text("\n".join(out) + "\n", encoding="utf-8")


def figuras_huevos(modo=2):
    """Recorrido de cada huevo. Modo 2: img/recorrido_huevo1.png, _huevo2.png y _ambos.png; modo 1: img/recorrido_modo1_*.png."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    movs, _ = simular(modo)
    pref = "recorrido" if modo == 2 else "recorrido_modo1"
    rutas = {1: [CELDA_H1], 2: [CELDA_H2]}
    for h, _o, d in movs:
        rutas[h].append(d)
    col = {1: "#d98200", 2: "#1a5fb4"}
    nombre = {1: "Huevo 1", 2: "Huevo 2"}

    def tablero(ax):
        for i in range(1, N + 1):
            f, c = fila_col(i)
            ax.add_patch(Rectangle((c - .5, f - .5), 1, 1, facecolor="#f2efe8" if (f + c) % 2 else "#ffffff", edgecolor="#999"))
            ax.text(c + .46, f + .40, str(i), fontsize=8, color="#777", ha="right", va="center")
        ax.set_xlim(-.55, 5.55)
        ax.set_ylim(-.75, 4.55)
        ax.set_aspect("equal")
        ax.set_xticks(range(6), [f"col {i}" for i in range(1, 7)])
        ax.set_yticks(range(5), [f"fila {i}" for i in range(1, 6)])
        ax.text(2.5, -.68, "▼ lado del robot (Home) ▼", ha="center", fontsize=9, color="#555")

    def dibujar(ax, h, curva, desp):
        r = rutas[h]
        pts = [np.array(fila_col(i)[::-1], float) + desp for i in r]
        for k in range(len(pts) - 1):
            ax.annotate("", xy=pts[k + 1], xytext=pts[k], zorder=2,
                        arrowprops=dict(arrowstyle="-|>", mutation_scale=14, color=col[h], lw=1.4 if desp.any() else 1.6, shrinkA=15 if desp.any() else 19, shrinkB=16 if desp.any() else 20, alpha=.8 if desp.any() else .9,
                                        connectionstyle=f"arc3,rad={curva}"))
        for k, (x, y) in enumerate(pts):
            ax.add_patch(Circle((x, y), .17 if desp.any() else .21, color=col[h], zorder=3))
            ax.text(x, y, str(k), color="white", ha="center", va="center", fontsize=7.5 if desp.any() else 9, zorder=4, weight="bold")

    for h in (1, 2):
        fig, ax = plt.subplots(figsize=(8.2, 7.2))
        tablero(ax)
        dibujar(ax, h, .12, np.zeros(2))
        ax.set_title(f"{nombre[h]}: recorre {len(set(rutas[h]))} celdas en {len(rutas[h]) - 1} saltos de caballo\n"
                     f"sale de la celda {rutas[h][0]} y termina en la {rutas[h][-1]}", fontsize=11)
        ax.set_xlabel("Número = paso en que el huevo llega a la celda (0 = salida)")
        fig.tight_layout()
        fig.savefig(RAIZ / "img" / (f"{pref}_huevo{h}.png" if modo == 2 else f"{pref}_huevo{h}.png"), dpi=150)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(8.8, 7.6))
    tablero(ax)
    dibujar(ax, 1, .18, np.array([-.22, .17]))
    dibujar(ax, 2, -.18, np.array([.22, -.17]))
    ax.set_title(f"Ambos huevos (modo {modo}): " + ("los dos recorren las 30 celdas, alternando\n" if modo == 2 else "entre los dos cubren las 30 celdas, alternando\n")
                 + f"{len(movs)} movimientos: huevo 1, huevo 2, huevo 1, huevo 2…", fontsize=11)
    ax.set_xlabel("Naranja: huevo 1 (sale de la celda %d) · Azul: huevo 2 (sale de la celda %d) · número = paso" % (rutas[1][0], rutas[2][0]))
    fig.tight_layout()
    fig.savefig(RAIZ / "img" / f"{pref}_ambos.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    tabla_alcance()
    escribir_spel()
    escribir_secuencia()
    figuras()
    figuras_huevos(2)
    figuras_huevos(1)
    for m in (1, 2):
        movs, v = simular(m)
        print(f"modo {m}: {len(movs)} mov, visitas {len(v[0])}/{len(v[1])}, union {len(v[0] | v[1])}")
    print(planes())
