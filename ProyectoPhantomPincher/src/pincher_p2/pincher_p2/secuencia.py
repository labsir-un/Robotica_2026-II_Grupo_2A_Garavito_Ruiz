"""Lógica de la estación 2: máquina de estados y protocolo de transferencia (sin ROS).

Estados comunes de la línea: IDLE, READY, RUN, WAIT, FAULT, DONE.

La clase ``Estacion`` usa dos objetos que se le inyectan:

* robot: ``mover(trayectoria)``, ``pinza(posicion)``, ``posicion_pinza()``, ``q_actual()``
* linea: ``publicar(canal, dict)``, ``esperar(msg, id, timeout)``, ``vaciar()``, ``reloj()``
"""
import threading

from . import trayectoria as tr
from .cinematica import inversa, SinSolucion

GIRO_MIN_RAD = 0.03      # diferencias menores no cuentan como giro de la cintura
IDLE, READY, RUN, WAIT, FAULT, DONE = "IDLE", "READY", "RUN", "WAIT", "FAULT", "DONE"


class Falla(Exception):
    def __init__(self, codigo, detalle=""):
        super().__init__(f"{codigo}: {detalle}")
        self.codigo, self.detalle = codigo, detalle


class Estacion:
    def __init__(self, celda, robot, linea):
        self.celda, self.robot, self.linea = celda, robot, linea
        self.estado = IDLE
        self.alarma = None
        self.receta = None
        self.lote = None
        self.zona_propia = False          # True solo mientras P2 puede ocupar la transferencia
        self.entrega_pendiente = None     # id de una pieza entregada y aún no confirmada
        self.contadores = {"tomadas": 0, "entregadas": 0, "recibidas": 0, "colocadas": 0,
                           "fallas": 0, "reintentos": 0, "kits": 0}
        self.parar = threading.Event()    # STOP: corta de inmediato y deja FAULT
        self.fin = threading.Event()      # FIN: termina el kit en curso y vuelve a HOME en READY
        self.kits_ciclo = 0

    # ------------------------------------------------------------------ utilidades
    def _evento(self, evento, **datos):
        self.linea.publicar("registro", {"t": self.linea.reloj(), "evento": evento, "lote": self._id_lote(), **datos})

    def _id_lote(self):
        return self.lote["lote"] if self.lote else None

    def _estado(self, nuevo):
        self.estado = nuevo
        self.linea.publicar("estado", {
            "estacion": 2, "estado": nuevo, "receta": self.receta, "lote": self._id_lote(),
            "zona_p2": self.zona_propia, "alarma": self.alarma, "contadores": dict(self.contadores)})

    def _chequear_parada(self):
        if self.parar.is_set():
            raise Falla("PARADA", "orden STOP o pérdida de autorización")

    # ------------------------------------------------------------------ movimiento
    def _ejecutar(self, tray):
        if tr.altura_minima(tray) < self.celda.z_min:
            raise Falla("PERDIDA_REFERENCIA", "la trayectoria baja de la altura mínima segura")
        choque = tr.autocolision_trayectoria(tray)
        if choque:
            raise Falla("PERDIDA_REFERENCIA", "la trayectoria choca con el propio robot: " + choque)
        for trozo in tr.trocear(tray, float(self.celda.cfg["seguridad"]["trozo_s"])):
            self._chequear_parada()
            if not self.robot.mover(trozo):
                raise Falla("PERDIDA_REFERENCIA", "el robot no alcanzó el objetivo (%s)" % (getattr(self.robot, "detalle_error", "") or "sin dato"))
        self._chequear_parada()

    def _ir_q(self, q):
        self._ejecutar(tr.articular(self.robot.q_actual(), q))

    def _ir_q_alto(self, q):
        """Va a ``q`` sin barrer la mesa: si hay que girar la cintura, primero se endereza el brazo
        (recto y alto, q = [cintura, 0, 0, 0]), se gira ahí arriba y solo entonces se baja en el plano del destino."""
        q0 = list(self.robot.q_actual())
        if abs(q[0] - q0[0]) > GIRO_MIN_RAD:
            recto = [q0[0], 0.0, 0.0, 0.0]
            if max(abs(a - b) for a, b in zip(q0, recto)) > GIRO_MIN_RAD:
                self._ir_q(recto)                          # sube y se endereza sin mover la cintura
            self._ir_q([q[0], 0.0, 0.0, 0.0])              # gira con el brazo recto y alto
        self._ir_q(q)

    def _ir_sobre(self, puesto, agarre):
        try:
            self._ir_q_alto(inversa(puesto.pose(agarre, puesto.altura_aprox), self.robot.q_actual()))
        except SinSolucion as e:
            raise Falla("PERDIDA_REFERENCIA", str(e)) from e

    def _recto(self, pose):
        try:
            self._ejecutar(tr.lineal(self.robot.q_actual(), pose))
        except SinSolucion as e:
            raise Falla("PERDIDA_REFERENCIA", str(e)) from e

    def _pinza(self, posicion):
        self._chequear_parada()
        if not self.robot.pinza(posicion):
            raise Falla("PERDIDA_REFERENCIA", "la pinza no respondió")

    def _sujeta(self, tipo):
        """Hay pieza si los dedos se quedan más abiertos que la posición comandada."""
        holgura = self.robot.posicion_pinza() - self.celda.pinza_agarre(tipo)
        return holgura >= float(self.celda.cfg["pinza"]["umbral_pieza_rad"])

    # ------------------------------------------------------------------ órdenes
    def home(self):
        if self.estado == FAULT:
            return False
        if self.zona_propia or self.estado in (RUN, WAIT):
            return False
        self._estado(RUN)                 # así un STOP durante el movimiento se atiende entre tramos
        try:
            self._ir_q_alto(self.celda.q_home)
        except Falla as f:
            self._fallar(f)
            return False
        self._estado(READY)
        return True

    def reset(self, condicion_segura: bool):
        """Sale de FAULT solo si el operador confirma que la condición segura se restableció."""
        if self.estado not in (FAULT, DONE):
            return False
        if self.estado == FAULT and not condicion_segura:
            return False
        self.parar.clear()
        self.alarma = None
        self.receta = None
        self.zona_propia = False
        self.entrega_pendiente = None
        self.linea.vaciar()
        self._evento("RESET")
        self.lote = None          # tras una falla las cunas cambiaron: exigir un lote nuevo
        self._estado(IDLE)
        return True

    def stop(self):
        self.parar.set()
        if self.estado not in (RUN, WAIT, FAULT):    # en FAULT se conserva la alarma original
            self._fallar(Falla("PARADA", "orden STOP"))

    def fin_suave(self):
        """Parada ordenada: el kit en curso se termina, no se empieza otro y el robot queda en HOME."""
        self.fin.set()
        self._evento("FIN_SOLICITADO")

    def cargar_lote(self, lote: dict):
        if self.estado in (RUN, WAIT):
            return False
        if lote.get("estado") != "CLASIFICADO" or "lote" not in lote or not isinstance(lote.get("piezas"), dict):
            return False
        self.lote = lote
        self._estado(self.estado)
        return True

    def _fallar(self, falla):
        self.alarma = {"codigo": falla.codigo, "detalle": falla.detalle}
        self.contadores["fallas"] += 1
        self.linea.publicar("alarma", {"estacion": 2, **self.alarma, "zona_p2": self.zona_propia})
        self._evento("FALLA", codigo=falla.codigo, detalle=falla.detalle)
        self._estado(FAULT)

    # ------------------------------------------------------------------ ciclo
    def ciclo(self, receta: str, max_kits: int = 0):
        """Repite la receta con cada lote nuevo hasta recibir FIN (o STOP, o una falla).

        Termina en READY con el brazo en HOME. ``max_kits`` > 0 limita el número de kits.
        """
        if self.estado == DONE and not self.zona_propia:
            self._estado(READY)
        if self.estado != READY:
            return False
        self.fin.clear()
        self.kits_ciclo = 0
        self._evento("INICIO_CICLO", receta=receta)
        while True:
            if not self._esperar_lote():
                return False
            if self.fin.is_set():
                break
            if not self.start(receta):
                return False              # falla o STOP: la estación queda en FAULT
            self.kits_ciclo += 1
            self.receta = None
            self._estado(READY)           # la salida del kit ya se publicó; se sigue con el próximo
            if self.fin.is_set() or (max_kits and self.kits_ciclo >= max_kits):
                break
        self._evento("CICLO_FIN", kits=self.kits_ciclo)
        self._estado(READY)
        return True

    def _esperar_lote(self):
        """Espera un lote CLASIFICADO de la estación 1 (en READY, para que la línea siga publicando)."""
        limite = self.linea.reloj() + float(self.celda.cfg["seguridad"].get("timeout_lote_s", 60.0))
        try:
            while self.lote is None and not self.fin.is_set():
                self._chequear_parada()
                if self.linea.reloj() > limite:
                    raise Falla("MATERIAL_FALTANTE", "no llega un lote CLASIFICADO de la estación 1")
                self.linea.esperar("LOTE", "-", 0.2)
            self._chequear_parada()
        except Falla as f:
            self._fallar(f)
            return False
        return True

    def start(self, receta: str):
        """Ejecuta un kit completo. Devuelve True si termina en DONE."""
        if self.estado == DONE and not self.zona_propia:
            self._estado(READY)           # el kit anterior terminó con el brazo en HOME: se puede seguir sin RESET
        if self.estado != READY:
            return False
        if not self.lote:
            # sin lote no hay nada que armar, pero tampoco es una falla: se rechaza la orden y se queda en READY
            self._evento("START_RECHAZADO", receta=receta, motivo="falta un lote CLASIFICADO de la estación 1")
            return False
        self.receta = receta
        try:
            try:
                lista = self.celda.secuencia(receta, self.lote["piezas"])
            except ValueError as e:
                codigo = "RECETA_INVALIDA" if "inválida" in str(e) else "MATERIAL_FALTANTE"
                raise Falla(codigo, str(e)) from e
            self._estado(RUN)
            t0 = self.linea.reloj()
            self._evento("INICIO_KIT", receta=receta, piezas=lista)
            kit = []
            for n, tipo in enumerate(lista, 1):
                ident = f"{self.lote['lote']}-{n:02d}"
                self._tomar(ident, tipo)
                self._transferir(ident, tipo, n, len(lista))
                kit.append({"id": ident, "tipo": tipo, "orientacion_ok": True})
            self._ir_q_alto(self.celda.q_home)
            self.contadores["kits"] += 1
            self.linea.publicar("kit", {"lote": self._id_lote(), "receta": receta, "estado": "KIT_LISTO", "piezas": kit})
            self._evento("KIT_LISTO", ciclo_s=round(self.linea.reloj() - t0, 3))
            self.lote = None               # un lote no se procesa dos veces
            self._estado(DONE)
            return True
        except Falla as f:
            self._fallar(f)
            return False

    def _tomar(self, ident, tipo):
        puesto = self.celda.puesto_entrada(tipo)
        h = self.celda.altura_agarre(tipo, puesto)
        intentos = 1 + int(self.celda.cfg["seguridad"]["reintentos_pick"])
        t0 = self.linea.reloj()
        for intento in range(1, intentos + 1):
            self._pinza(self.celda.pinza_abierta())
            self._ir_sobre(puesto, h)
            self._recto(puesto.pose(h))
            self._pinza(self.celda.pinza_agarre(tipo))
            self._recto(puesto.pose(h, puesto.altura_aprox))
            if self._sujeta(tipo):
                self.contadores["tomadas"] += 1
                self._evento("PICK_OK", id=ident, tipo=tipo, intento=intento, dur_s=round(self.linea.reloj() - t0, 3))
                return
            self.contadores["reintentos"] += 1
            self._evento("PICK_VACIO", id=ident, tipo=tipo, intento=intento)
        raise Falla("PICK_FALLIDO", f"{tipo} {ident}: sin pieza tras {intentos} intentos")

    def _esperar(self, esperado, ident):
        self._estado(WAIT)
        limite = self.linea.reloj() + float(self.celda.cfg["seguridad"]["timeout_epson_s"])
        respuesta = None
        while respuesta is None and self.linea.reloj() < limite:
            self._chequear_parada()
            respuesta = self.linea.esperar(esperado, ident, 0.2)   # en tramos, para atender STOP
        self._chequear_parada()
        if respuesta is None:
            raise Falla("TRANSFERENCIA_BLOQUEADA", f"sin '{esperado}' del Epson para {ident}")
        if respuesta == "FALLA":
            raise Falla("TRANSFERENCIA_BLOQUEADA", f"el Epson reportó falla con {ident}")
        self._estado(RUN)

    def _transferir(self, ident, tipo, n, total):
        if self.entrega_pendiente is not None:
            raise Falla("TRANSFERENCIA_BLOQUEADA", "hay una entrega sin confirmar")
        destino = self.celda.puesto_entrega(tipo, self.receta)
        h = self.celda.altura_agarre(tipo, destino)
        self._ir_q_alto(self.celda.q_espera)                       # fuera de la zona compartida
        base = {"id": ident, "tipo": tipo, "seq": n, "total": total, "receta": self.receta}
        self._evento("SOLICITUD", id=ident, tipo=tipo)
        self.linea.publicar("solicitud", {**base, "msg": "SOLICITUD"})
        self._esperar("LIBRE", ident)                         # el Epson está fuera de la zona
        self.zona_propia = True
        self._estado(RUN)
        self._ir_sobre(destino, h)
        if not self._sujeta(tipo):
            raise Falla("PICK_FALLIDO", f"{ident}: pieza perdida en el trayecto")
        self._recto(destino.pose(h))
        self._pinza(self.celda.pinza_abierta())
        self._recto(destino.pose(h, destino.altura_aprox))
        self._ir_q_alto(self.celda.q_espera)
        self.zona_propia = False                              # P2 ya salió: se cede la zona
        self.entrega_pendiente = ident
        self.contadores["entregadas"] += 1
        self.linea.publicar("solicitud", {**base, "msg": "ENTREGADA"})
        self._esperar("RECIBIDA", ident)                      # acuse de pieza presente en el Epson
        self.contadores["recibidas"] += 1
        self._esperar("COLOCADA", ident)                      # en su nido y con orientación
        self.contadores["colocadas"] += 1
        self._esperar("ZONA_LIBRE", ident)
        self.entrega_pendiente = None
        self._evento("TRANSFERENCIA_OK", id=ident, tipo=tipo)
