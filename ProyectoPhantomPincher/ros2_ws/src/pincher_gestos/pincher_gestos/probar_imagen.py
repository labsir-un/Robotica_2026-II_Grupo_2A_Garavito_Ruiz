"""Cuenta los dedos de una foto (sin ROS): ros2 run pincher_gestos probar_imagen foto.jpg [--modelo ruta]."""
import argparse
import sys

from .dedos import NOMBRES, abiertos, conteo, patron


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("imagen")
    ap.add_argument("--modelo", default=None, help="ruta de hand_landmarker.task (si falta se descarga)")
    a = ap.parse_args(argv)
    from .detector import DetectorManos
    from .fuentes import Fuente
    try:
        frame = Fuente(a.imagen).leer()
        det = DetectorManos(a.modelo, video=False)
    except RuntimeError as e:
        sys.exit(str(e))
    manos = det.detectar(frame)
    if not manos:
        print("no se detectó ninguna mano")
        return 1
    alto, ancho = frame.shape[:2]
    for pts, lado in manos:
        est = abiertos(pts, ancho / alto)
        print(f"mano {lado}: {conteo(est)} dedos, patrón {patron(est)} "
              f"({', '.join(n for n, v in zip(NOMBRES, est) if v) or 'ninguno'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
