"""Protocolo de texto entre el supervisor ROS 2 y el controlador Epson (sin ROS).

Una orden por línea, terminada en CR LF, con campos separados por ';'.

PC -> Epson :  SOLICITUD;<id>;<tipo>;<seq>;<total>;<receta>
               ENTREGADA;<id>;<tipo>;<seq>;<total>;<receta>
Epson -> PC :  LIBRE;<id>   RECIBIDA;<id>   COLOCADA;<id>   ZONA_LIBRE;<id>   FALLA;<id>
"""

CAMPOS = ("msg", "id", "tipo", "seq", "total", "receta")
RESPUESTAS = ("LIBRE", "RECIBIDA", "COLOCADA", "ZONA_LIBRE", "FALLA")
FIN = "\r\n"


def codificar(solicitud: dict) -> str:
    valores = [str(solicitud[c]) for c in CAMPOS]
    if any(sep in v for v in valores for sep in (";", "\r", "\n")):
        raise ValueError("un campo contiene un separador")
    return ";".join(valores) + FIN


def decodificar(linea: str):
    """Devuelve {'msg':..., 'id':...} o None si la línea no es una respuesta válida."""
    partes = linea.strip().split(";")
    if len(partes) != 2 or partes[0] not in RESPUESTAS or not partes[1]:
        return None
    return {"msg": partes[0], "id": partes[1]}


class Ensamblador:
    """Acumula bytes del socket y entrega líneas completas."""

    def __init__(self, maximo=1024):
        self.buffer, self.maximo = b"", maximo

    def agregar(self, datos: bytes):
        self.buffer += datos
        *lineas, self.buffer = self.buffer.split(b"\n")
        if len(self.buffer) > self.maximo:
            self.buffer = b""
        return [l.rstrip(b"\r").decode("ascii", "replace") for l in lineas]
