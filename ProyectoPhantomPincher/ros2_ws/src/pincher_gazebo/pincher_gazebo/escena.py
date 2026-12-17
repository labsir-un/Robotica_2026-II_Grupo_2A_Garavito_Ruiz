"""Lógica de la escena de la estación 2 en Gazebo (sin ROS ni Gazebo, para poder probarla).

Mantiene dónde está cada pieza y decide qué hay que hacer en el simulador. Las piezas tienen física
real (gravedad, colisión, fricción); esta lógica solo las coloca, las suelda a la pinza y vigila que no
se queden fuera de su sitio si algo las empuja o las tumba.

Órdenes que devuelve (las ejecuta ``escena_gz`` en este orden):

* ``('teleport', modelo, x, y, z)``  poner un modelo en una pose (queda vertical y sin velocidad útil)
* ``('esperar', segundos)``          pausa entre dos movimientos (las piezas llegan a su bandeja una a una)
* ``('attach', modelo)``             soldar la pieza al gripper (DetachableJoint)
* ``('detach', modelo)``             soltarla

Dónde puede estar una pieza (``lugar``):

* ``reposicion``     stock de piezas fuera de la zona de trabajo (de aquí llegan las nuevas)
* ``bandeja``        bandeja de entrada de su tipo (piezas ya separadas), detrás de la cuna
* ``cuna``           cuna de entrada del Pincher P2 (de aquí la toma)
* ``sujeta``         en la pinza
* ``transferencia``  en una de las cuatro placas de entrega (una por tipo de pieza), de donde la recoge el Epson
* ``nido``           ya recibida por el Epson
* ``suelta``         en cualquier otro sitio (se cayó o se soltó fuera de las placas de entrega)
"""
import math
from dataclasses import dataclass
from typing import Optional

TIPOS = ("union", "codo", "tee", "tubo")
BASE_BANDEJA_M = 0.004           # espesor del fondo de las bandejas y del stock de reposición
CUNAS = ("cuna", "transferencia")
ENTREGAS = ("entrega_1", "entrega_2", "entrega_3", "entrega_4")


def xy_puesto(cfg, nombre):
    p = cfg["puestos"][nombre]
    a = math.radians(p["azimut"])
    return p["radio"] * math.cos(a), p["radio"] * math.sin(a)


def modelos_de(cfg):
    """{modelo: tipo} para todas las piezas del mundo."""
    return {m: t for t in TIPOS for m in cfg["piezas"][t]["modelos"]}


def bandeja_entrada(cfg, tipo):
    """Geometría de la bandeja de entrada de ``tipo``: centro, yaw, largo, ancho y ranuras (x, y)."""
    e1 = cfg["entrada"]
    b = e1["bandejas"][tipo]
    cx, cy, yaw = b["x"], b["y"], math.radians(b["yaw_deg"])
    n = max(len(cfg["piezas"][tipo]["modelos"]) - 1, 1)
    paso = e1["paso_ranura_m"]
    tx, ty = math.cos(yaw), math.sin(yaw)                  # la bandeja se alarga en su eje x local
    ranuras = [(cx + (k - (n - 1) / 2) * paso * tx, cy + (k - (n - 1) / 2) * paso * ty) for k in range(n)]
    return {"centro": (cx, cy), "yaw": yaw, "largo": n * paso + 0.02, "ancho": e1["ancho_bandeja_m"], "ranuras": ranuras}


@dataclass
class Pieza:
    modelo: str
    tipo: str
    lugar: str = "reposicion"
    sitio: Optional[tuple] = None      # (x, y, z del centro) donde debe estar en reposo
    ranura: Optional[int] = None       # índice de ranura de la bandeja
    desde: Optional[float] = None      # desde cuándo se la ve fuera de su sitio
    placa: Optional[str] = None        # placa de entrega donde se soltó
    ignorar_hasta: float = 0.0


class Escena:
    def __init__(self, cfg):
        self.cfg = cfg
        self.piezas = {m: Pieza(m, t) for m, t in modelos_de(cfg).items()}
        self._indice = {m: i for i, m in enumerate(self.piezas)}
        self.sujeta = None            # modelo en el gripper
        self.ultima_entregada = None  # modelo soltado sobre una placa de entrega
        self.estado_estacion = "IDLE"
        self.lote = None
        self.inventario = dict(cfg["inventario_inicial"])
        self.sucio = False            # hubo movimiento de piezas desde el último reparto
        self.nido_usado = 0
        self.real = {}                # modelo -> (x, y, z, inclinación_rad, t) leído de Gazebo
        self._plan(self.inventario, caida=0.0)    # reparto inicial: ya apoyadas, sin caer

    # ---------------------------------------------------------------- geometría
    def _z_apoyo(self, modelo_o_tipo, z_superficie):
        t = self.piezas[modelo_o_tipo].tipo if modelo_o_tipo in self.piezas else modelo_o_tipo
        return z_superficie + self.cfg["piezas"][t]["alto"] / 2 + 0.0005

    def _cuna(self, tipo):
        nombre = f"entrada_{tipo}"
        x, y = xy_puesto(self.cfg, nombre)
        return x, y, self.cfg["puestos"][nombre]["z"]

    def _en(self, modelo, lugar, x, y, z_superficie, caida=0.0, ranura=None):
        """Registra dónde queda la pieza y devuelve la orden de mover. ``caida``: altura desde la que se suelta."""
        p = self.piezas[modelo]
        z = self._z_apoyo(modelo, z_superficie)
        p.lugar, p.sitio, p.ranura, p.desde, p.placa = lugar, (x, y, z), ranura, None, None
        return ("teleport", modelo, x, y, z + caida)

    def _a_reposicion(self, modelo, caida):
        x, y = self.cfg["entrada"]["reposicion"]["ranuras"][self._indice[modelo]]
        return self._en(modelo, "reposicion", x, y, float(self.cfg["entrada"]["reposicion"]["z_m"]), caida)

    def _plan(self, inventario, caida):
        """Reparte las piezas según el lote dejando en su sitio las que ya están bien. Devuelve las órdenes."""
        e1 = self.cfg["entrada"]
        espera = float(e1["espera_reposicion_s"])
        mover, reposicion, ordenes = [], [], []
        destinos = []              # (modelo, lugar, x, y, zs, ranura) en el orden de llegada
        for tipo in TIPOS:
            modelos = self.cfg["piezas"][tipo]["modelos"]
            n = min(int(inventario.get(tipo, 0)), len(modelos))
            bandeja = bandeja_entrada(self.cfg, tipo)
            en_cuna = [m for m in modelos if self.piezas[m].lugar == "cuna"][:1]
            en_bandeja = [m for m in modelos if self.piezas[m].lugar == "bandeja"]
            quedan = (en_cuna + en_bandeja)[:n]
            sobran = [m for m in en_cuna + en_bandeja if m not in quedan]
            libres = [m for m in modelos if m not in quedan and self.piezas[m].lugar in ("reposicion", "suelta") and m != self.sujeta]
            traer = libres[: n - len(quedan)]
            reposicion += sobran
            ocupadas = {self.piezas[m].ranura for m in quedan if self.piezas[m].lugar == "bandeja"}
            libres_ranura = [k for k in range(len(bandeja["ranuras"])) if k not in ocupadas]
            cx, cy, zc = self._cuna(tipo)
            # la cuna siempre debe tener una pieza si el lote trae alguna de este tipo
            if not en_cuna and n >= 1:
                if quedan:                                    # el alimentador pasa la primera de la bandeja a la cuna
                    m = quedan[0]
                    libres_ranura.append(self.piezas[m].ranura)
                    destinos.append((m, "cuna", cx, cy, zc, None))
                    quedan = quedan[1:]
                elif traer:
                    destinos.append((traer.pop(0), "cuna", cx, cy, zc, None))
            for m in traer:
                k = libres_ranura.pop(0) if libres_ranura else None
                if k is None:
                    break
                x, y = bandeja["ranuras"][k]
                destinos.append((m, "bandeja", x, y, BASE_BANDEJA_M, k))
        for m in reposicion:
            if self.piezas[m].lugar != "reposicion":
                ordenes.append(self._a_reposicion(m, caida))
                ordenes.append(("esperar", 0.3))
        for m, lugar, x, y, zs, k in destinos:
            ordenes.append(self._en(m, lugar, x, y, zs, caida, k))
            ordenes.append(("esperar", espera if lugar == "bandeja" else 0.0))
        # piezas del pool que no se usan quedan donde estén (stock de reposición); las ``suelta`` se recogen al retirar
        while ordenes and ordenes[-1][0] == "esperar":
            ordenes.pop()
        return ordenes

    # ---------------------------------------------------------------- eventos
    def soltar_libres(self):
        """Ordenes ``detach`` para todas las piezas que no estan en la pinza.

        Es un seguro: si Gazebo arranco con alguna pieza soldada a la pinza (o quedo soldada por error),
        se suelta; para una pieza que ya esta suelta el plugin ignora el mensaje.
        """
        return [("detach", m) for m in self.piezas if m != self.sujeta]

    def estacion(self, estado):
        self.estado_estacion = estado

    def nuevo_lote(self, lote):
        """Llega un lote CLASIFICADO (etapa previa): se reponen las bandejas de entrada. Devuelve las órdenes."""
        piezas = lote.get("piezas") or {}
        inventario = {t: int(piezas.get(t, 0)) for t in TIPOS}
        self.lote = lote.get("lote")
        if self.sujeta or self.estado_estacion in ("RUN", "WAIT"):
            return []
        if not self.sucio and inventario == self.inventario:
            return []
        self.inventario = inventario
        ordenes = [("detach", m) for m in self.piezas if m != self.sujeta]
        ordenes += self._plan(inventario, caida=float(self.cfg["entrada"]["caida_m"]))
        self.sucio = False
        return ordenes

    def cerrar(self, tcp):
        """La pinza se cerró: ``tcp`` = (x, y, z). Suelda la pieza más cercana si hay una a su alcance."""
        if self.sujeta or tcp is None:
            return []
        ag = self.cfg["agarre"]
        vig = self.cfg["vigilancia"]
        mejor, dmin = None, ag["radio_xy_m"]
        for p in self.piezas.values():
            if p.lugar not in CUNAS + ("suelta",):
                continue
            pos = self._pos_real(p)
            if pos is None:
                if p.lugar == "suelta" or p.sitio is None:
                    continue                                # sin lectura de Gazebo no se agarra una pieza suelta
                pos = (p.sitio[0], p.sitio[1], p.sitio[2], 0.0)
            if math.degrees(pos[3]) > vig["inclinacion_max_deg"]:
                continue                                    # tumbada: no se puede tomar
            d = math.hypot(tcp[0] - pos[0], tcp[1] - pos[1])
            if d <= dmin and tcp[2] <= 0.018 + ag["altura_max_m"]:
                mejor, dmin = p, d
        if not mejor:
            return []
        zs = 0.018 if mejor.lugar in CUNAS else 0.0
        mejor.lugar = "sujeta"
        self.sujeta = mejor.modelo
        self.sucio = True
        mejor.sitio = None
        # primero se centra la pieza entre los dedos y después se suelda (el orden lo respeta escena_gz)
        return [("teleport", mejor.modelo, tcp[0], tcp[1], self._z_apoyo(mejor.modelo, zs)),
                ("attach", mejor.modelo)]

    def abrir(self, tcp):
        """La pinza se abrió: suelta la pieza que lleva. Cómo queda (de pie, tumbada...) lo decide la física:
        la orientación es la que traía de la trayectoria del Pincher, no se corrige."""
        if not self.sujeta:
            return []
        p = self.piezas[self.sujeta]
        self.sujeta = None
        placa = self._placa_cercana(tcp)
        if placa:
            self.ultima_entregada = p.modelo
            p.lugar, p.sitio, p.ranura, p.desde, p.placa = "transferencia", None, None, None, placa
        else:
            p.lugar = "suelta"       # cae por su peso donde esté
        p.ignorar_hasta = 0.0
        return [("detach", p.modelo)]

    def _entregas(self):
        """Placas de entrega que define la configuración (``entrega_*``); ``ENTREGAS`` si no hay ninguna."""
        return [n for n in self.cfg["puestos"] if n.startswith("entrega")] or list(ENTREGAS)

    def _placa_cercana(self, tcp):
        """Nombre de la placa de entrega bajo el TCP, o None."""
        if tcp is None:
            return None
        mejor, dmin = None, self.cfg["agarre"]["radio_xy_m"] * 2
        for nombre in self._entregas():
            x, y = xy_puesto(self.cfg, nombre)
            d = math.hypot(tcp[0] - x, tcp[1] - y)
            if d <= dmin:
                mejor, dmin = nombre, d
        return mejor

    def recibida(self):
        """El Epson confirmó la pieza: la levanta de su placa y la lleva a su nido."""
        m = self.ultima_entregada
        if not m:
            return []
        self.ultima_entregada = None
        p = self.piezas[m]
        real = self._pos_real(p)
        if real is not None:
            xt, yt, zt = real[0], real[1], real[2]
        else:
            xt, yt = xy_puesto(self.cfg, p.placa or self._entregas()[0])
            zt = self._z_apoyo(m, 0.018)
        ranuras = self.cfg["nido_epson"]["ranuras"]
        x, y = ranuras[self.nido_usado % len(ranuras)]
        self.nido_usado += 1
        izar = ("teleport", m, xt, yt, zt + 0.09)                  # el Epson la levanta de su placa...
        puesta = self._en(m, "nido", x, y, 0.018, float(self.cfg["entrada"]["caida_m"]))
        return [izar, ("esperar", 0.5), puesta]                     # ...y la deja en su nido

    def retirar_entregadas(self):
        """Fin del kit (o RESET): lo del nido y toda pieza suelta vuelve al stock de reposición."""
        ordenes = []
        for p in self.piezas.values():
            if p.lugar in ("nido", "suelta", "transferencia") and p.modelo != self.sujeta:
                ordenes.append(("detach", p.modelo))
                ordenes.append(self._a_reposicion(p.modelo, float(self.cfg["entrada"]["caida_m"])))
                ordenes.append(("esperar", 0.35))
        while ordenes and ordenes[-1][0] == "esperar":
            ordenes.pop()
        if ordenes:
            self.nido_usado = 0
            self.ultima_entregada = None
            self.sucio = True
        return ordenes

    def rellenar(self, tcp):
        """El alimentador pasa la siguiente pieza de la bandeja a la cuna cuando el brazo ya se alejó."""
        if tcp is None or self.sujeta:
            return []
        ordenes = []
        for tipo in TIPOS:
            modelos = [self.piezas[m] for m in self.cfg["piezas"][tipo]["modelos"]]
            if any(p.lugar == "cuna" for p in modelos):
                continue
            bandeja = [p for p in modelos if p.lugar == "bandeja"]
            if not bandeja:
                continue
            x, y, zs = self._cuna(tipo)
            if math.hypot(tcp[0] - x, tcp[1] - y) < self.cfg["agarre"]["liberar_m"]:
                continue
            ordenes.append(self._en(bandeja[0].modelo, "cuna", x, y, zs, float(self.cfg["entrada"]["caida_m"])))
        return ordenes

    # ---------------------------------------------------------------- lo que Gazebo dice que pasa
    def actualizar_poses(self, poses, t):
        """``poses``: {modelo: (x, y, z, qx, qy, qz, qw)} leídas de Gazebo."""
        for m, (x, y, z, qx, qy, _qz, _qw) in poses.items():
            if m in self.piezas:
                cos_incl = max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))   # componente z del eje de la pieza
                self.real[m] = (x, y, z, math.acos(cos_incl), t)

    def _pos_real(self, p, t=None):
        r = self.real.get(p.modelo)
        if r is None or (t is not None and t - r[4] > 3.0):
            return None
        return r[:4]

    def vigilar(self, tcp, t):
        """Recoloca las piezas que algo empujó o tumbó (y que el brazo no está manipulando)."""
        vig = self.cfg["vigilancia"]
        ordenes = []
        for p in self.piezas.values():
            r = self.real.get(p.modelo)
            if r is None or t - r[4] > 3.0 or p.lugar == "sujeta" or t < p.ignorar_hasta:
                continue
            x, y, z, incl, _ = r
            if p.sitio is None:                                     # suelta: solo se recupera si cayó de la mesa
                fuera = z < -0.03 or abs(x) > 0.9 or abs(y) > 0.7
                if not fuera:
                    p.desde = None
                    continue
                destino = None
            else:
                fuera = (math.hypot(x - p.sitio[0], y - p.sitio[1]) > vig["tolerancia_xy_m"]
                         or z < p.sitio[2] - 0.02 or math.degrees(incl) > vig["inclinacion_max_deg"])
                destino = p.sitio
            if not fuera:
                p.desde = None
                continue
            if tcp is not None and math.hypot(tcp[0] - x, tcp[1] - y) < vig["brazo_cerca_m"] and tcp[2] < 0.12:
                p.desde = None                                      # el brazo la está tocando: se espera
                continue
            if p.desde is None:
                p.desde = t
            if t - p.desde < vig["reposo_s"]:
                continue
            p.desde, p.ignorar_hasta = None, t + 3.0
            if destino is None:
                ordenes.append(self._a_reposicion(p.modelo, float(self.cfg["entrada"]["caida_m"])))
            else:
                ordenes.append(("teleport", p.modelo, destino[0], destino[1], destino[2] + 0.004))
        return ordenes
