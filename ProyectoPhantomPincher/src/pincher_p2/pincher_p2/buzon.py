"""Buzón de acuses del Epson: guarda los mensajes aunque lleguen antes de esperarlos (sin ROS)."""
import threading


class Buzon:
    def __init__(self):
        self._pendientes = set()
        self._cv = threading.Condition()

    def recibir(self, msg: str, ident: str):
        with self._cv:
            self._pendientes.add((msg, ident))
            self._cv.notify_all()

    def esperar(self, msg: str, ident: str, timeout: float):
        """Devuelve msg, 'FALLA' o None si vence el plazo. Solo acepta el id pedido."""
        def listo():
            return (msg, ident) in self._pendientes or ("FALLA", ident) in self._pendientes
        with self._cv:
            if not self._cv.wait_for(listo, timeout):
                return None
            if ("FALLA", ident) in self._pendientes:
                self._pendientes.discard(("FALLA", ident))
                return "FALLA"
            self._pendientes.discard((msg, ident))
            return msg

    def vaciar(self):
        with self._cv:
            self._pendientes.clear()
