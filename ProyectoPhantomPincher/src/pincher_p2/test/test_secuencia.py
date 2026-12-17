import pytest

from pincher_p2.buzon import Buzon
from pincher_p2.celda import Celda
from pincher_p2.secuencia import DONE, FAULT, IDLE, READY, Estacion

LOTE = {"lote": "L001", "estado": "CLASIFICADO", "piezas": {"union": 1, "codo": 1, "tee": 1, "tubo": 3}}


class Robot:
    def __init__(self, celda, vacios=0):
        self.celda, self.vacios = celda, vacios      # número de cierres que no encuentran pieza
        self.q = tuple(celda.q_home)
        self.cmd = celda.pinza_abierta()
        self.llena = False
        self.movimientos = 0
        self.al_mover = None

    def mover(self, trozo):
        assert max(abs(a - b) for a, b in zip(trozo[0][1], self.q)) < 1e-9, "salto en la trayectoria"
        self.movimientos += 1
        self.q = trozo[-1][1]
        if self.al_mover:
            self.al_mover(self)
        return True

    def pinza(self, p):
        if p >= self.celda.pinza_abierta():
            self.llena = False
        elif self.vacios > 0:
            self.vacios -= 1
        else:
            self.llena = True
        self.cmd = p
        return True

    def posicion_pinza(self):
        return self.cmd + (self.celda.cfg["pinza"]["apriete_rad"] if self.llena else 0.0)

    def q_actual(self):
        return self.q


class Linea:
    """Línea simulada con reloj virtual. ``epson`` decide qué contesta a cada solicitud."""

    def __init__(self, mudo=None, falla=None):
        self.t, self.msgs, self.buzon = 0.0, [], Buzon()
        self.mudo, self.falla = mudo, falla

    def publicar(self, canal, datos):
        self.msgs.append((canal, datos))
        if canal != "solicitud":
            return
        respuestas = {"SOLICITUD": ["LIBRE"], "ENTREGADA": ["RECIBIDA", "ZONA_LIBRE", "COLOCADA"]}[datos["msg"]]
        for r in respuestas:
            if r == self.mudo:
                continue
            self.buzon.recibir("FALLA" if r == self.falla else r, datos["id"])

    def esperar(self, msg, ident, timeout):
        r = self.buzon.esperar(msg, ident, 0)
        if r is None:
            self.t += timeout
        return r

    def vaciar(self):
        self.buzon.vaciar()

    def reloj(self):
        self.t += 0.01
        return self.t

    def de(self, canal):
        return [d for c, d in self.msgs if c == canal]


def armar(cfg, vacios=0, lote=LOTE, **kw):
    celda = Celda(cfg)
    robot, linea = Robot(celda, vacios), Linea(**kw)
    e = Estacion(celda, robot, linea)
    assert e.estado == IDLE
    assert e.home() and e.estado == READY
    if lote:
        assert e.cargar_lote(dict(lote))
    return e, robot, linea


@pytest.mark.parametrize("receta,tipos", [
    ("E1", ["union", "tubo", "tubo"]), ("E2", ["codo", "tubo", "tubo"]), ("E3", ["tee", "tubo", "tubo"]),
    ("C0", ["union", "codo", "tee", "tubo", "tubo", "tubo"])])
def test_recetas_completas(cfg, receta, tipos):
    e, robot, linea = armar(cfg)
    assert e.start(receta) and e.estado == DONE
    kit = linea.de("kit")[0]
    assert kit["estado"] == "KIT_LISTO" and [p["tipo"] for p in kit["piezas"]] == tipos
    n = len(tipos)
    for c in ("tomadas", "entregadas", "recibidas", "colocadas"):
        assert e.contadores[c] == n
    # protocolo: nunca una solicitud nueva antes de cerrar la anterior
    assert [d["msg"] for d in linea.de("solicitud")] == ["SOLICITUD", "ENTREGADA"] * n
    assert not e.zona_propia and e.entrega_pendiente is None


def test_reintenta_un_pick_vacio(cfg):
    e, _, _ = armar(cfg, vacios=1)
    assert e.start("E1") and e.contadores["reintentos"] == 1


def test_pick_fallido(cfg):
    e, _, linea = armar(cfg, vacios=2)
    assert not e.start("E1") and e.estado == FAULT and e.alarma["codigo"] == "PICK_FALLIDO"
    assert not linea.de("solicitud") and not linea.de("kit")


@pytest.mark.parametrize("receta,piezas,codigo", [
    ("E2", {"codo": 1, "tubo": 1}, "MATERIAL_FALTANTE"),
    ("E1", {}, "MATERIAL_FALTANTE"),
    ("Z9", {"codo": 9}, "RECETA_INVALIDA")])
def test_rechaza_sin_mover(cfg, receta, piezas, codigo):
    e, robot, _ = armar(cfg, lote={**LOTE, "piezas": piezas})
    n = robot.movimientos
    assert not e.start(receta) and e.alarma["codigo"] == codigo and robot.movimientos == n


@pytest.mark.parametrize("mudo", ["LIBRE", "RECIBIDA", "COLOCADA", "ZONA_LIBRE"])
def test_epson_mudo_bloquea_la_transferencia(cfg, mudo):
    e, _, linea = armar(cfg, mudo=mudo)
    assert not e.start("E1") and e.alarma["codigo"] == "TRANSFERENCIA_BLOQUEADA"
    assert linea.t >= cfg["seguridad"]["timeout_epson_s"]
    assert len([d for d in linea.de("solicitud") if d["msg"] == "SOLICITUD"]) == 1
    if mudo == "LIBRE":
        assert not e.zona_propia and e.contadores["entregadas"] == 0


def test_falla_reportada_por_epson(cfg):
    e, _, _ = armar(cfg, falla="COLOCADA")
    assert not e.start("E1") and e.alarma["codigo"] == "TRANSFERENCIA_BLOQUEADA"


def test_stop_detiene_y_exige_condicion_segura(cfg):
    e, robot, linea = armar(cfg)

    def parar(r):
        if r.movimientos == 8:
            e.stop()
    robot.al_mover = parar
    assert not e.start("E1")
    assert e.estado == FAULT and e.alarma["codigo"] == "PARADA" and robot.movimientos == 8
    assert not e.home()                       # en FAULT no se mueve
    assert not e.reset(False)                 # sin confirmar seguridad no se rearma
    assert e.reset(True) and e.estado == IDLE
    assert e.home() and e.estado == READY
    assert not e.start("E1") and e.estado == READY and e.alarma is None      # sin lote nuevo: se rechaza, sin FAULT
    assert e.cargar_lote(dict(LOTE))
    robot.al_mover = None
    assert e.start("E1") and e.estado == DONE


def test_stop_en_reposo(cfg):
    e, _, _ = armar(cfg)
    e.stop()
    assert e.estado == FAULT and not e.start("E1")


def test_no_arranca_desde_idle_ni_repite_lote(cfg):
    e, _, _ = armar(cfg)
    assert e.start("E1") and not e.start("E1")
    assert e.home() and not e.start("E1") and e.estado == READY and e.alarma is None   # el lote ya se usó
    assert e.cargar_lote(dict(LOTE)) and e.start("E1") and e.estado == DONE


def test_despues_de_un_kit_se_puede_seguir_sin_reset(cfg):
    e, _, _ = armar(cfg)
    assert e.start("E1") and e.estado == DONE
    assert e.cargar_lote(dict(LOTE))          # llega el siguiente lote estando en DONE
    assert e.start("E2") and e.estado == DONE  # START desde DONE: no hace falta RESET ni HOME


def test_buzon_ignora_otro_id_y_guarda_adelantados():
    b = Buzon()
    b.recibir("LIBRE", "X")
    assert b.esperar("LIBRE", "Y", 0) is None
    assert b.esperar("LIBRE", "X", 0) == "LIBRE"
    assert b.esperar("LIBRE", "X", 0) is None


def test_configuracion_invalida(cfg):
    cfg["piezas"]["codo"]["ancho_agarre_m"] = 0.08
    with pytest.raises(ValueError):
        Celda(cfg)


def test_entrega_vertical_del_tubo(cfg):
    cfg["piezas"]["tubo"]["puesto_entrega"] = "transferencia_vertical"
    e, _, _ = armar(cfg)
    assert e.start("E1") and e.estado == DONE


def test_vertical_exige_largo_minimo(cfg):
    cfg["piezas"]["tubo"].update(puesto_entrega="transferencia_vertical", largo_m=0.035)
    with pytest.raises(ValueError):
        Celda(cfg)


def _con_lotes(e, linea, cada=1):
    """Hace que la 'estación 1' entregue un lote nuevo cada vez que P2 lo espera."""
    original = linea.esperar

    def esperar(msg, ident, timeout):
        if msg == "LOTE" and e.lote is None:
            e.cargar_lote(dict(LOTE))
        return original(msg, ident, timeout)
    linea.esperar = esperar


def test_ciclo_repite_kits_y_termina_en_home(cfg):
    e, robot, linea = armar(cfg, lote=None)
    _con_lotes(e, linea)
    assert e.ciclo("E1", max_kits=3)
    assert e.estado == READY and e.contadores["kits"] == 3 and e.kits_ciclo == 3
    assert tuple(robot.q) == tuple(e.celda.q_home)
    assert [d["evento"] for d in linea.de("registro")].count("KIT_LISTO") == 3


def test_fin_suave_termina_el_kit_en_curso_y_no_empieza_otro(cfg):
    e, robot, linea = armar(cfg, lote=None)
    _con_lotes(e, linea)
    robot.al_mover = lambda r: e.fin_suave() if r.movimientos == 5 else None
    assert e.ciclo("E1")
    assert e.estado == READY and e.contadores["kits"] == 1
    assert e.contadores["colocadas"] == 3                 # el kit se completó
    assert tuple(robot.q) == tuple(e.celda.q_home)
    eventos = [d["evento"] for d in linea.de("registro")]
    assert "FIN_SOLICITADO" in eventos and eventos[-1] == "CICLO_FIN"


def test_fin_sin_ciclo_activo_no_bloquea_un_start(cfg):
    e, _, _ = armar(cfg)
    e.fin_suave()
    e.fin.clear()                                         # el nodo lo limpia antes de un START simple
    assert e.start("E1") and e.estado == DONE


def test_ciclo_sin_lotes_falla_por_material(cfg):
    e, _, _ = armar(cfg, lote=None)
    assert not e.ciclo("E1")
    assert e.estado == FAULT and e.alarma["codigo"] == "MATERIAL_FALTANTE"


def test_stop_durante_el_ciclo_es_paro_de_emergencia(cfg):
    e, robot, linea = armar(cfg, lote=None)
    _con_lotes(e, linea)
    robot.al_mover = lambda r: e.stop() if r.movimientos == 20 else None
    assert not e.ciclo("E1")
    assert e.estado == FAULT and e.alarma["codigo"] == "PARADA"


@pytest.mark.parametrize("receta", ["E1", "E2", "E3", "C0"])
def test_la_cintura_solo_gira_con_el_brazo_recto_y_alto(cfg, receta):
    """Nunca se baja y luego se gira: con la cintura en movimiento el TCP va alto (brazo recto)
    y la pieza que se lleva queda por encima de todo lo que hay en la mesa."""
    from pincher_p2.cinematica import directa
    e, robot, _ = armar(cfg)
    giros = []

    def vigilar(r):
        q = r.q
        # un ajuste de menos de 2 grados (p. ej. de la espera a la placa 1) no es un giro
        if vigilar.prev is not None and abs(q[0] - vigilar.prev[0]) > 0.005:
            giros.append(directa(q).z)
        vigilar.prev = q
    vigilar.prev = tuple(robot.q)
    robot.al_mover = vigilar
    assert e.start(receta) and e.estado == DONE
    assert giros and min(giros) > 0.15, f"giro con el TCP a {min(giros)*1000:.0f} mm"


def test_la_aproximacion_queda_por_encima_de_la_pieza_mas_alta(cfg):
    """El TCP llega sobre la pieza a más de 66 mm (63 mm la pieza más alta con su cuna) y de ahí baja en línea recta."""
    from pincher_p2.cinematica import directa
    c = Celda(cfg)
    for tipo in ("union", "codo", "tee", "tubo"):
        p = c.puesto_entrada(tipo)
        sobre = p.pose(c.altura_agarre(tipo, p), p.altura_aprox)
        assert sobre.z >= 0.066, tipo


def test_cada_tipo_se_entrega_en_su_propia_placa(cfg):
    """Cuatro tipos, cuatro placas: la placa depende del tipo, no de la receta."""
    c = Celda(cfg)
    esperado = {"union": "entrega_1", "codo": "entrega_2", "tee": "entrega_3", "tubo": "entrega_4"}
    for r in ("C0", "E1", "E2", "E3"):
        assert {t: c.puesto_entrega(t, r).nombre for t in esperado} == esperado
    assert len(set(esperado.values())) == 4


def test_las_cuatro_placas_quedan_a_la_derecha_y_atras_y_separadas(cfg):
    from math import dist
    c = Celda(cfg)
    placas = [c.puestos[f"entrega_{k}"] for k in (1, 2, 3, 4)]
    xy = [(p.pose(0).x, p.pose(0).y) for p in placas]
    assert all(y < 0 for _, y in xy)                                   # a la derecha del Pincher
    assert xy[3][0] < 0                                                # la cuarta, detras de la base
    assert [p.azimut for p in placas] == sorted((p.azimut for p in placas), reverse=True)
    for i, a in enumerate(xy):
        for b in xy[i + 1:]:
            assert dist(a, b) >= 0.080                                 # la pinza abierta no roza a la vecina
    for p in placas:
        assert abs(p.azimut) <= 115.0 and p.radio <= 0.152             # dentro de la cintura (+-120) y del alcance


def test_el_kit_E1_usa_la_placa_de_la_union_y_la_del_tubo(cfg):
    """E1 = union, tubo, tubo: la union va a entrega_1 y los dos tubos a entrega_4."""
    c = Celda(cfg)
    lista = c.secuencia("E1", {"union": 1, "tubo": 2})
    assert [c.puesto_entrega(t, "E1").nombre for t in lista] == ["entrega_1", "entrega_4", "entrega_4"]
