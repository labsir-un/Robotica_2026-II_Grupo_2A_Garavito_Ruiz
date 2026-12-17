"""De la cuenta de dedos a una orden de la estación, con retención y enfriamiento (sin ROS).

Una orden solo sale cuando el mismo gesto se mantiene ``retencion_s`` segundos seguidos.
Después hay que cambiar de gesto (o bajar la mano) para que se pueda repetir, y entre dos
órdenes pasa al menos ``enfriamiento_s`` (STOP no espera). Un parpadeo del detector de menos
de ``tolerancia_s`` no reinicia la cuenta. Que la mano desaparezca nunca genera una orden.
"""
from dataclasses import dataclass
from typing import Optional

from .dedos import conteo, patron

ORDENES_VALIDAS = ("HOME", "START", "FIN", "STOP", "RESET")


@dataclass(frozen=True)
class Regla:
    clave: str                 # 'patron:10000' o 'conteo:2'
    orden: dict                # igual que lo que publica `ros2 run pincher_p2 orden ...`
    retencion_s: float


def _orden(d):
    cmd = str(d["cmd"]).upper()
    if cmd not in ORDENES_VALIDAS:
        raise ValueError(f"orden no válida: {cmd}")
    o = {"cmd": cmd}
    if cmd == "START":
        if not d.get("receta"):
            raise ValueError("START necesita 'receta'")
        o["receta"] = str(d["receta"]).upper()
        if d.get("ciclo"):
            o["ciclo"] = True
            if int(d.get("max_kits", 0)) > 0:
                o["max_kits"] = int(d["max_kits"])
    if cmd == "RESET":
        o["condicion_segura"] = bool(d.get("condicion_segura", False))
        o["luego_home"] = bool(d.get("luego_home", False))
    return o


def reglas_desde_config(cfg: dict):
    """Lee la sección ``reglas`` del YAML (ver config/gestos.yaml)."""
    reglas = []
    for tipo, prefijo in (("por_patron", "patron"), ("por_conteo", "conteo")):
        for clave, d in (cfg.get("reglas", {}).get(tipo) or {}).items():
            clave = str(clave)
            if prefijo == "patron" and not (len(clave) == 5 and set(clave) <= {"0", "1"}):
                raise ValueError(f"patrón inválido: {clave!r} (cinco 0/1: pulgar a meñique)")
            if prefijo == "conteo" and not (clave.isdigit() and 0 <= int(clave) <= 5):
                raise ValueError(f"conteo inválido: {clave!r}")
            reglas.append(Regla(f"{prefijo}:{clave}", _orden(d), float(d.get("retencion_s", 1.0))))
    return reglas


class Interprete:
    def __init__(self, reglas, enfriamiento_s=2.0, tolerancia_s=0.25):
        self.reglas = {r.clave: r for r in reglas}
        self.enfriamiento_s = enfriamiento_s
        self.tolerancia_s = tolerancia_s
        self.candidata: Optional[str] = None
        self.desde = 0.0
        self.distinto_desde: Optional[float] = None
        self.armado = True
        self.ultimo_disparo = -1e9

    def clave(self, estado):
        """Clave de la regla que corresponde al gesto (el patrón gana al conteo) o None."""
        if estado is None:
            return None
        for k in (f"patron:{patron(estado)}", f"conteo:{conteo(estado)}"):
            if k in self.reglas:
                return k
        return None

    def actualizar(self, t, estado) -> Optional[dict]:
        """Procesa un fotograma. ``estado``: cinco booleanos o None si no hay mano."""
        k = self.clave(estado)
        if k == self.candidata:
            self.distinto_desde = None
        elif self.candidata is None:          # sin gesto en curso: se adopta el nuevo de inmediato
            self.candidata, self.desde, self.distinto_desde = k, t, None
            self.armado = True
        else:
            if self.distinto_desde is None:
                self.distinto_desde = t
            if t - self.distinto_desde >= self.tolerancia_s:
                self.candidata, self.desde, self.distinto_desde = k, t, None
                self.armado = True            # cambió de gesto o bajó la mano
        r = self.reglas.get(self.candidata) if self.candidata else None
        if r is None or not self.armado or t - self.desde < r.retencion_s:
            return None
        if r.orden["cmd"] != "STOP" and t - self.ultimo_disparo < self.enfriamiento_s:
            return None
        self.armado = False
        self.ultimo_disparo = t
        return dict(r.orden)

    def progreso(self, t):
        """Fracción (0 a 1) de la retención cumplida por el gesto actual; 0 si no hay regla o ya disparó."""
        r = self.reglas.get(self.candidata) if self.candidata else None
        if r is None or not self.armado:
            return 0.0
        return max(0.0, min(1.0, (t - self.desde) / r.retencion_s)) if r.retencion_s > 0 else 1.0
