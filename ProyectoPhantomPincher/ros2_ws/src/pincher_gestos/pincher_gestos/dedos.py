"""Cuenta de dedos a partir de los 21 puntos de la mano de MediaPipe (sin ROS ni cámara).

Índices de MediaPipe Hands: 0 muñeca; pulgar 1-4 (CMC, MCP, IP, punta); índice 5-8;
medio 9-12; anular 13-16; meñique 17-20 (cada dedo: MCP, PIP, DIP, punta).

Los criterios usan solo distancias, así que no dependen de hacia dónde apunta la mano
ni de si es la derecha o la izquierda:
  * índice, medio, anular y meñique: abiertos si la punta está más lejos de la muñeca que su PIP;
  * pulgar: abierto si la punta está más lejos de la base del meñique que su propio MCP.
"""
from math import hypot

NOMBRES = ("pulgar", "indice", "medio", "anular", "menique")
MUNECA = 0
PUNTAS = (4, 8, 12, 16, 20)
PIP = (3, 6, 10, 14, 18)           # para el pulgar se compara con el MCP (2), ver abiertos()
PULGAR_MCP, MENIQUE_MCP = 2, 17


def _d(a, b, aspecto):
    return hypot((a[0] - b[0]) * aspecto, a[1] - b[1])


def abiertos(puntos, aspecto=1.0, margen=1.08):
    """Cinco booleanos (pulgar, índice, medio, anular, meñique): True si el dedo está extendido.

    ``puntos``: 21 tuplas (x, y[, z]) en coordenadas de imagen normalizadas.
    ``aspecto``: ancho/alto de la imagen, para no deformar las distancias.
    ``margen``: cuánto más lejos debe estar la punta para contar como abierto (1,08 = 8 %).
    """
    if len(puntos) != 21:
        raise ValueError("se esperaban 21 puntos de la mano")
    r = []
    base = puntos[MENIQUE_MCP]
    r.append(_d(puntos[4], base, aspecto) > margen * _d(puntos[PULGAR_MCP], base, aspecto))
    for punta, pip in zip(PUNTAS[1:], PIP[1:]):
        r.append(_d(puntos[punta], puntos[MUNECA], aspecto) > margen * _d(puntos[pip], puntos[MUNECA], aspecto))
    return tuple(r)


def conteo(estado):
    return sum(1 for v in estado if v)


def patron(estado):
    """Texto de cinco caracteres, p. ej. '01100' = índice y medio (orden: pulgar a meñique)."""
    return "".join("1" if v else "0" for v in estado)


def estado_desde_texto(texto):
    """Gesto escrito a mano, para probar sin cámara.

    '3' -> tres dedos sin pulgar (índice, medio, anular); '5' -> mano abierta; '10000' -> solo pulgar;
    'ninguna' o '' -> no hay mano (devuelve None).
    """
    t = str(texto).strip().lower()
    if t in ("", "ninguna", "ninguno", "none", "-"):
        return None
    if len(t) == 5 and set(t) <= {"0", "1"}:
        return tuple(c == "1" for c in t)
    if t.isdigit() and 0 <= int(t) <= 5:
        n = int(t)
        return (n == 5,) + tuple(i < min(n, 4) for i in range(4)) if n != 5 else (True,) * 5
    raise ValueError(f"gesto no válido: {texto!r} (use 0-5, un patrón de cinco 0/1 o 'ninguna')")
