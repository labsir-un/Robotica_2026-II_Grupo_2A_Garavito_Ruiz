"""Descripción de la celda (puestos, piezas y recetas) leída de un diccionario/YAML."""
from dataclasses import dataclass

from .cinematica import PINZA_MAX, PINZA_MIN, inversa, pinza_de_dedo, pose_polar

TIPOS = ("union", "codo", "tee", "tubo")
MODOS = {"C0": "C", "E1": "E", "E2": "E", "E3": "E"}


@dataclass(frozen=True)
class Puesto:
    nombre: str
    radio: float
    azimut: float
    z: float
    phi: float
    altura_aprox: float
    modo: str = "acostado"      # "acostado" (pinza hacia abajo) o "vertical" (tubo parado)

    def pose(self, agarre, sobre=0.0):
        """Pose del TCP: ``agarre`` sobre el apoyo, más ``sobre`` para la aproximación."""
        return pose_polar(self.radio, self.azimut, self.z + agarre + sobre, self.phi)


class Celda:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.puestos = {n: Puesto(n, **p) for n, p in cfg["puestos"].items()}
        self.piezas = cfg["piezas"]
        self.recetas = cfg["recetas"]
        self.q_home = tuple(cfg["poses_articulares"]["home"])
        self.q_espera = tuple(cfg["poses_articulares"]["espera"])
        self.z_min = float(cfg["seguridad"]["z_minima"])
        self.entrega_receta = dict(cfg.get("entrega_por_receta") or {})
        self.entrega_por_defecto = next(iter(self.entrega_receta.values()), "transferencia")
        for r, nombre in self.entrega_receta.items():
            if nombre not in self.puestos:
                raise ValueError(f"receta {r}: placa de entrega desconocida '{nombre}'")
        self.validar()

    def validar(self):
        """Falla al arrancar (y no a mitad de ciclo) si algo está mal configurado."""
        for t in TIPOS:
            pz = self.piezas[t]
            ancho = pz["ancho_agarre_m"]
            g = self.pinza_contacto(t) - float(self.cfg["pinza"]["apriete_rad"])
            if not PINZA_MIN <= g <= PINZA_MAX:
                raise ValueError(f"{t}: ancho {ancho} m fuera del recorrido de la pinza "
                                 f"(comando {g:.3f} rad, permitido {PINZA_MIN:.3f} a {PINZA_MAX:.3f})")
            if not PINZA_MIN <= self.pinza_abierta() <= PINZA_MAX or self.pinza_abierta() <= self.pinza_contacto(t):
                raise ValueError(f"{t}: la pinza abierta debe quedar más abierta que el agarre")
            for nombre in (pz["puesto_entrada"], pz.get("puesto_entrega", self.entrega_por_defecto)):
                if nombre not in self.puestos:
                    raise ValueError(f"{t}: puesto desconocido '{nombre}'")
            if self.puestos[pz["puesto_entrada"]].modo != "acostado":
                raise ValueError(f"{t}: la entrada debe ser 'acostado'")
            for puesto in {self.puesto_entrada(t), *(self.puesto_entrega(t, r) for r in MODOS)}:
                if puesto.modo == "vertical" and pz.get("largo_m", 0) < 0.040:
                    raise ValueError(f"{t}: para entregar vertical se necesita largo >= 40 mm")
                h = self.altura_agarre(t, puesto)
                if puesto.z + h < self.z_min:
                    raise ValueError(f"{t}: agarre en {puesto.nombre} por debajo de z_minima")
                for sobre in (0.0, puesto.altura_aprox):
                    inversa(puesto.pose(h, sobre))          # lanza SinSolucion
        for nombre, receta in self.recetas.items():
            if nombre not in MODOS:
                raise ValueError(f"receta desconocida {nombre}")
            for t in receta:
                if t not in TIPOS:
                    raise ValueError(f"{nombre}: tipo desconocido {t}")

    def puesto_entrada(self, tipo):
        return self.puestos[self.piezas[tipo]["puesto_entrada"]]

    def puesto_entrega(self, tipo, receta=None):
        """Placa donde se deja ``tipo``: la propia de la pieza, si la tiene; si no, la de la receta."""
        nombre = self.piezas[tipo].get("puesto_entrega") or self.entrega_receta.get(receta, self.entrega_por_defecto)
        return self.puestos[nombre]

    def altura_agarre(self, tipo, puesto):
        """Altura del TCP sobre el apoyo. Un tubo parado se sujeta por su mitad."""
        if puesto.modo == "vertical":
            return self.piezas[tipo]["largo_m"] / 2
        return self.piezas[tipo]["altura_agarre_m"]

    def secuencia(self, receta: str, inventario: dict):
        """Lista ordenada de tipos a entregar; lanza ValueError si falta material."""
        if receta not in MODOS:
            raise ValueError(f"receta inválida: {receta}")
        if receta == "C0":
            lista = [t for t in TIPOS for _ in range(int(inventario.get(t, 0)))]
            if not lista:
                raise ValueError("lote vacío")
            return lista
        lista = list(self.recetas[receta])
        for t in set(lista):
            if int(inventario.get(t, 0)) < lista.count(t):
                raise ValueError(f"material faltante: {t} (se necesitan {lista.count(t)})")
        return lista

    def pinza_abierta(self):
        """Valor de ``gripper`` (rad) con la pinza abierta."""
        return float(self.cfg["pinza"]["abierta_rad"])

    def pinza_contacto(self, tipo):
        """Valor de ``gripper`` (rad) en el que los dedos tocan la pieza.

        Cada dedo queda a ``ancho/2 + desfase_dedo_m`` del eje de la pinza (el desfase
        es el espesor del dedo hasta el origen de su articulación: medirlo).
        """
        medio = self.piezas[tipo]["ancho_agarre_m"] / 2 + float(self.cfg["pinza"]["desfase_dedo_m"])
        return pinza_de_dedo(-medio)

    def pinza_agarre(self, tipo):
        """Valor comandado al cerrar: el de contacto menos el apriete (cerrar = disminuir)."""
        return self.pinza_contacto(tipo) - float(self.cfg["pinza"]["apriete_rad"])
