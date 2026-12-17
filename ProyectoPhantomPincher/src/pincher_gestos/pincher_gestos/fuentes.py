"""Origen de las imágenes: cámara, URL de un celular, video o imagen fija (necesita OpenCV)."""
import threading
import time
from pathlib import Path

EXT_IMAGEN = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def tipo_de_fuente(valor: str) -> str:
    """'camara' (índice), 'url', 'imagen' o 'video'. No abre nada."""
    v = str(valor).strip()
    if v.isdigit():
        return "camara"
    if v.lower().startswith(("http://", "https://", "rtsp://")):
        return "url"
    if Path(v).suffix.lower() in EXT_IMAGEN:
        return "imagen"
    return "video"


class Fuente:
    """``leer()`` devuelve un fotograma BGR (numpy) o None si no hay. Un video vuelve a empezar si ``bucle``.

    Cámara y URL se leen en un hilo aparte que guarda solo el último fotograma: si el detector tarda más
    que el intervalo entre fotogramas no se acumula retraso (con un celular el retraso crecería sin parar).
    Un fotograma de más de ``caduca_s`` segundos se descarta (flujo congelado o cortado).
    """

    def __init__(self, valor, bucle=True, caduca_s=2.0):
        import cv2
        self.cv2 = cv2
        self.valor = str(valor).strip()
        self.tipo = tipo_de_fuente(self.valor)
        self.bucle = bucle
        self.imagen = None
        self.cap = None
        self.caduca_s = caduca_s
        self._ultimo, self._t_ultimo, self._activo, self._hilado = None, 0.0, False, False
        self._lk = threading.Condition()
        self._n, self._fps, self._t_prev = 0, 0.0, 0.0
        if self.tipo == "imagen":
            self.imagen = cv2.imread(self.valor)
            if self.imagen is None:
                raise RuntimeError(f"no se pudo leer la imagen {self.valor}")
        else:
            if self.tipo == "video" and not Path(self.valor).is_file():
                raise RuntimeError(f"no existe el video {self.valor}")
            self.cap = cv2.VideoCapture(int(self.valor) if self.tipo == "camara" else self.valor)
            if not self.cap.isOpened():
                raise RuntimeError(self._ayuda())
            if self.tipo in ("camara", "url"):
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self._activo = self._hilado = True
                self._hilo = threading.Thread(target=self._bombear, daemon=True)
                self._hilo.start()

    def _bombear(self):
        while self._activo:
            ok, frame = self.cap.read()
            if ok:
                ahora = time.monotonic()
                with self._lk:
                    self._ultimo, self._t_ultimo = frame, ahora
                    self._n += 1
                    if self._t_prev:
                        self._fps = 0.9 * self._fps + 0.1 / max(ahora - self._t_prev, 1e-3)
                    self._t_prev = ahora
                    self._lk.notify_all()
            else:
                time.sleep(0.05)

    def _ayuda(self):
        if self.tipo == "camara":
            return (f"no se pudo abrir la cámara {self.valor}. En VirtualBox hay que pasar la webcam a la "
                    "máquina virtual (VBoxManage controlvm <VM> webcam attach .1); sin webcam use una URL "
                    "de celular, un video o una imagen (parámetro 'fuente').")
        return f"no se pudo abrir {self.valor}"

    @property
    def fps(self):
        """Fotogramas por segundo que llegan de la cámara o del celular (promedio móvil)."""
        return self._fps

    def esperar_nuevo(self, timeout=0.5):
        """Espera un fotograma que no se haya entregado todavía (cámara o URL); None si no llega en ``timeout``.

        Con video o imagen fija devuelve el siguiente fotograma de inmediato (el ritmo lo pone quien llama).
        """
        if not self._hilado:
            return self.leer()
        with self._lk:
            visto = getattr(self, "_entregado", -1)
            if not self._lk.wait_for(lambda: self._n != visto, timeout):
                return None
            self._entregado = self._n
            return self._ultimo.copy()

    def leer(self):
        if self.imagen is not None:
            return self.imagen.copy()
        if self._hilado:
            with self._lk:
                vigente = self._ultimo is not None and time.monotonic() - self._t_ultimo <= self.caduca_s
                return self._ultimo.copy() if vigente else None
        ok, frame = self.cap.read()
        if not ok and self.tipo == "video" and self.bucle:
            self.cap.set(self.cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        return frame if ok else None

    def cerrar(self):
        self._activo = False
        hilo = getattr(self, "_hilo", None)
        if hilo is not None:
            hilo.join(timeout=3.0)
            if hilo.is_alive():          # lectura bloqueada en un flujo muerto: soltarla desde aquí podría cerrar el proceso
                return
        if self.cap is not None:
            self.cap.release()
