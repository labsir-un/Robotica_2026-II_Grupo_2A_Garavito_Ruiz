"""Lógica de la escena de la estación 2 en Gazebo (sin ROS ni Gazebo, para poder probarla).

Mantiene dónde está cada pieza y decide qué hay que hacer en el simulador:

* ``('teleport', modelo, x, y, z)``  mover un modelo (dejar el lote en sus cunas, rellenar, nido del Epson)
* ``('attach', modelo)``             soldar la pieza al gripper (DetachableJoint)
* ``('detach', modelo)``             soltarla

El nodo ``escena_gz`` traduce estas órdenes a mensajes de Gazebo.
"""
import math
from dataclasses import dataclass

TIPOS = ("union", "codo", "tee", "tubo")


def xy_puesto(cfg, nombre):
    p = cfg["puestos"][nombre]
    a = math.radians(p["azimut"])
    return p["radio"] * math.cos(a), p["radio"] * math.sin(a)


def modelos_de(cfg):
    """{modelo: tipo} para todas las piezas del mundo."""
    return {m: t for t in TIPOS for m in cfg["piezas"][t]["modelos"]}


@dataclass
class Pieza:
    modelo: str
    tipo: str
    lugar: str          # cuna | reserva | almacen | sujeta | transferencia | nido | suelta


class Escena:
    def __init__(self, cfg):
        self.cfg = cfg
        self.piezas = {m: Pieza(m, t, "almacen") for m, t in modelos_de(cfg).items()}
        self.sujeta = None            # modelo en el gripper
        self.ultima_entregada = None  # modelo soltado en la transferencia
        self.estado_estacion = "IDLE"
        self.lote = None
        self.inventario = dict(cfg["inventario_inicial"])
        self.limpio = True            # el mundo arranca con el inventario inicial en sus cunas
        self.nido_usado = 0
        self._asignar(self.inventario)

    # ---------------------------------------------------------------- geometría
    def _z_apoyo(self, modelo_o_tipo, z_superficie):
        t = self.piezas[modelo_o_tipo].tipo if modelo_o_tipo in self.piezas else modelo_o_tipo
        return z_superficie + self.cfg["piezas"][t]["alto"] / 2 + 0.0005

    def _cuna(self, tipo):
        nombre = f"entrada_{tipo}"
        x, y = xy_puesto(self.cfg, nombre)
        return x, y, self.cfg["puestos"][nombre]["z"]

    def _asignar(self, inventario):
        """Reparte las piezas según el lote; devuelve las órdenes de movimiento."""
        ordenes = []
        reservas = [tuple(p) for p in self.cfg["reserva_tubos"]]
        almacen = [tuple(p) for p in self.cfg["almacen"]]
        z_mesa = 0.0
        for tipo in TIPOS:
            n = min(int(inventario.get(tipo, 0)), len(self.cfg["piezas"][tipo]["modelos"]))
            for i, modelo in enumerate(self.cfg["piezas"][tipo]["modelos"]):
                p = self.piezas[modelo]
                if i == 0 and n >= 1:
                    x, y, zs = self._cuna(tipo)
                    p.lugar, destino = "cuna", (x, y, self._z_apoyo(modelo, zs))
                elif i < n and reservas:
                    x, y = reservas.pop(0)
                    p.lugar, destino = "reserva", (x, y, self._z_apoyo(modelo, 0.018))
                else:
                    x, y = almacen.pop(0) if almacen else (0.55, 0.0)
                    p.lugar, destino = "almacen", (x, y, self._z_apoyo(modelo, z_mesa))
                ordenes.append(("teleport", modelo, *destino))
        return ordenes

    # ---------------------------------------------------------------- eventos
    def estacion(self, estado):
        self.estado_estacion = estado

    def nuevo_lote(self, lote):
        """Un lote CLASIFICADO de la estación 1. Devuelve las órdenes para preparar la escena."""
        piezas = lote.get("piezas") or {}
        inventario = {t: int(piezas.get(t, 0)) for t in TIPOS}
        self.lote = lote.get("lote")
        if self.sujeta or self.estado_estacion in ("RUN", "WAIT"):
            return []
        if self.limpio and inventario == self.inventario:
            return []
        self.inventario = inventario
        ordenes = [("detach", m) for m in self.piezas]
        ordenes += self._asignar(inventario)
        self.limpio = True
        self.ultima_entregada = None
        self.nido_usado = 0
        return ordenes

    def cerrar(self, tcp):
        """La pinza se cerró: ``tcp`` = (x, y, z). Suelda la pieza más cercana si hay una a su alcance."""
        if self.sujeta or tcp is None:
            return []
        ag = self.cfg["agarre"]
        mejor, dmin = None, ag["radio_xy_m"]
        for p in self.piezas.values():
            if p.lugar not in ("cuna", "transferencia"):
                continue
            x, y = self._xy_actual(p)
            d = math.hypot(tcp[0] - x, tcp[1] - y)
            if d <= dmin and tcp[2] <= self._z_lugar(p) + ag["altura_max_m"]:
                mejor, dmin = p, d
        if not mejor:
            return []
        mejor.lugar = "sujeta"
        self.sujeta = mejor.modelo
        self.limpio = False
        return [("attach", mejor.modelo)]

    def abrir(self, tcp):
        """La pinza se abrió: suelta la pieza que lleva."""
        if not self.sujeta:
            return []
        p = self.piezas[self.sujeta]
        self.sujeta = None
        x, y = xy_puesto(self.cfg, "transferencia")
        cerca = tcp is not None and math.hypot(tcp[0] - x, tcp[1] - y) <= self.cfg["agarre"]["radio_xy_m"] * 2
        p.lugar = "transferencia" if cerca else "suelta"
        if cerca:
            self.ultima_entregada = p.modelo
        return [("detach", p.modelo)]

    def recibida(self):
        """El Epson confirmó la pieza: se la lleva a su nido."""
        m = self.ultima_entregada
        if not m:
            return []
        self.ultima_entregada = None
        ranuras = self.cfg["nido_epson"]["ranuras"]
        x, y = ranuras[self.nido_usado % len(ranuras)]
        self.nido_usado += 1
        self.piezas[m].lugar = "nido"
        return [("teleport", m, x, y, self._z_apoyo(m, 0.018))]

    def rellenar(self, tcp):
        """Pone en la cuna otro tubo de reserva cuando el brazo ya se alejó de ella."""
        if tcp is None or self.sujeta:
            return []
        ordenes = []
        for tipo in TIPOS:
            modelos = [self.piezas[m] for m in self.cfg["piezas"][tipo]["modelos"]]
            if any(p.lugar == "cuna" for p in modelos):
                continue
            reserva = [p for p in modelos if p.lugar == "reserva"]
            if not reserva:
                continue
            x, y, zs = self._cuna(tipo)
            if math.hypot(tcp[0] - x, tcp[1] - y) < self.cfg["agarre"]["liberar_m"]:
                continue
            p = reserva[0]
            p.lugar = "cuna"
            ordenes.append(("teleport", p.modelo, x, y, self._z_apoyo(p.modelo, zs)))
        return ordenes

    # ---------------------------------------------------------------- auxiliares
    def _xy_actual(self, p):
        if p.lugar == "cuna":
            x, y, _ = self._cuna(p.tipo)
            return x, y
        if p.lugar == "transferencia":
            return xy_puesto(self.cfg, "transferencia")
        return 1e3, 1e3

    def _z_lugar(self, p):
        return 0.018
