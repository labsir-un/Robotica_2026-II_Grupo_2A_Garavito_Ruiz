"""Detector de manos de MediaPipe (API Tasks, modelo hand_landmarker.task)."""
import time
import urllib.request
from pathlib import Path

URL_MODELO = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/"
              "float16/latest/hand_landmarker.task")
MODELO_POR_DEFECTO = Path.home() / ".cache" / "pincher_gestos" / "hand_landmarker.task"


def asegurar_modelo(ruta=None, url=URL_MODELO) -> Path:
    """Devuelve la ruta del modelo; si no existe lo descarga una sola vez."""
    ruta = Path(ruta) if ruta else MODELO_POR_DEFECTO
    if ruta.is_file() and ruta.stat().st_size > 1_000_000:
        return ruta
    ruta.parent.mkdir(parents=True, exist_ok=True)
    try:
        urllib.request.urlretrieve(url, ruta)
    except OSError as e:
        raise RuntimeError(f"no se pudo descargar el modelo de manos ({e}). Descárguelo a mano:\n"
                           f"  mkdir -p {ruta.parent} && wget -O {ruta} {url}") from e
    return ruta


class DetectorManos:
    """``detectar(bgr)`` -> lista de manos; cada una es (21 puntos (x, y, z), 'Left'|'Right')."""

    def __init__(self, modelo=None, max_manos=1, confianza=0.6, video=True):
        try:
            import cv2
            import mediapipe as mp
            from mediapipe.tasks import python as mpt
            from mediapipe.tasks.python import vision
        except ImportError as e:
            raise RuntimeError("falta una dependencia (mediapipe u opencv): "
                               "pip install --break-system-packages mediapipe") from e
        self.cv2, self.mp = cv2, mp
        self.video, self._ts = bool(video), 0
        modo = vision.RunningMode.VIDEO if self.video else vision.RunningMode.IMAGE
        opciones = vision.HandLandmarkerOptions(
            running_mode=modo,
            base_options=mpt.BaseOptions(model_asset_path=str(asegurar_modelo(modelo))),
            num_hands=max_manos,
            min_hand_detection_confidence=confianza,
            min_hand_presence_confidence=confianza,
            min_tracking_confidence=confianza)
        self.hl = vision.HandLandmarker.create_from_options(opciones)

    def detectar(self, bgr):
        rgb = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)
        imagen = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        if self.video:      # modo video: sigue la mano entre fotogramas y solo vuelve a buscarla si la pierde
            self._ts = max(self._ts + 1, int(time.monotonic() * 1000))
            r = self.hl.detect_for_video(imagen, self._ts)
        else:
            r = self.hl.detect(imagen)
        manos = []
        for i, pts in enumerate(r.hand_landmarks):
            lado = r.handedness[i][0].category_name if r.handedness and r.handedness[i] else "?"
            manos.append(([(p.x, p.y, p.z) for p in pts], lado))
        return manos

    def cerrar(self):
        self.hl.close()
