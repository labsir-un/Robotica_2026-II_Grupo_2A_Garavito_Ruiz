"""Imagen anotada para mostrar la detección: esqueleto de la mano, dedos contados y avance de la orden."""
from .dedos import NOMBRES, conteo, patron

CONEXIONES = ((0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
              (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17))
PUNTAS = (4, 8, 12, 16, 20)
VERDE, ROJO, AMARILLO, BLANCO = (0, 200, 0), (0, 0, 220), (0, 220, 255), (255, 255, 255)


def anotar(frame, puntos, estado, progreso, regla=None, orden=None):
    """Dibuja sobre ``frame`` (BGR, se modifica) y lo devuelve. ``puntos`` puede ser [] si no hay mano."""
    import cv2
    alto, ancho = frame.shape[:2]
    px = [(int(x * ancho), int(y * alto)) for x, y, _ in puntos]
    for a, b in CONEXIONES:
        if px:
            cv2.line(frame, px[a], px[b], BLANCO, 2)
    for i, p in enumerate(px):
        abierto = estado is not None and i in PUNTAS and estado[PUNTAS.index(i)]
        cv2.circle(frame, p, 7 if i in PUNTAS else 4, VERDE if abierto else ROJO, -1)
    if estado is None:
        cv2.putText(frame, "sin mano", (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, AMARILLO, 2)
    else:
        cv2.putText(frame, f"{conteo(estado)} dedos  {patron(estado)}", (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, AMARILLO, 2)
        cv2.putText(frame, " ".join(n[:3] for n, v in zip(NOMBRES, estado) if v) or "-", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, BLANCO, 1)
    if regla:
        cv2.putText(frame, regla, (10, alto - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.7, BLANCO, 2)
        cv2.rectangle(frame, (10, alto - 28), (210, alto - 12), BLANCO, 1)
        cv2.rectangle(frame, (10, alto - 28), (10 + int(200 * progreso), alto - 12), VERDE, -1)
    if orden:
        cv2.putText(frame, f"ENVIADA: {orden}", (10, alto - 52 - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, VERDE, 2)
    return frame
