"""Genera los 21 puntos de una mano con la combinación de dedos pedida (para probar sin cámara)."""
import random
from math import cos, radians, sin

# (u, v) con v hacia arriba, en metros aproximados; mano derecha con la palma hacia la cámara
MCP = {1: (-0.025, 0.100), 2: (-0.005, 0.105), 3: (0.015, 0.100), 4: (0.035, 0.090)}   # índice..meñique
ABANICO = {1: -0.10, 2: -0.03, 3: 0.04, 4: 0.12}                                        # rad respecto a la vertical


def mano(abiertos, giro_deg=0.0, espejo=False, escala=1.0, ruido=0.0, ancho=640, alto=480, semilla=1):
    az = random.Random(semilla)
    p = [(0.0, 0.0)] * 21
    for f in range(1, 5):                                  # índice, medio, anular, meñique
        base = 4 * f + 1
        u, v = MCP[f]
        a = ABANICO[f]
        if abiertos[f]:
            d = (sin(a), cos(a))
            seg = (0.040, 0.025, 0.022)
            pip = (u + d[0] * seg[0], v + d[1] * seg[0])
            dip = (pip[0] + d[0] * seg[1], pip[1] + d[1] * seg[1])
            tip = (dip[0] + d[0] * seg[2], dip[1] + d[1] * seg[2])
        else:                                              # puño: la punta vuelve hacia la palma
            pip, dip, tip = (u, v + 0.030), (u, v + 0.015), (u, v - 0.010)
        p[base], p[base + 1], p[base + 2], p[base + 3] = (u, v), pip, dip, tip
    p[1], p[2] = (-0.020, 0.025), (-0.040, 0.050)
    if abiertos[0]:
        p[3], p[4] = (-0.065, 0.075), (-0.090, 0.095)
    else:                                                  # cruzado sobre la palma
        p[3], p[4] = (-0.020, 0.070), (0.000, 0.085)
    r = radians(giro_deg)
    salida = []
    for u, v in p:
        if espejo:
            u = -u
        u, v = u * cos(r) - v * sin(r), u * sin(r) + v * cos(r)
        u, v = u * escala + az.gauss(0, ruido), v * escala + az.gauss(0, ruido)
        salida.append((0.5 + u * 2.0 * 480 / ancho, 0.5 - v * 2.0, 0.0))     # a coordenadas normalizadas
    return salida
