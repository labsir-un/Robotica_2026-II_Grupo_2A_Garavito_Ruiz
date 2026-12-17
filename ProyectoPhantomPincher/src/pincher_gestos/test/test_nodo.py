"""Prueba el nodo con un rclpy de mentira (sin ROS ni cámara): gesto simulado -> orden publicada."""
import json
import sys
import types
from pathlib import Path

import pytest

RAIZ = Path(__file__).resolve().parents[1]


class _Param:
    def __init__(self, v):
        self.value = v


class _Nodo:
    parametros = {}                      # valores que "pasa el usuario" (ros2 run ... -p nombre:=valor)

    def __init__(self, nombre):
        self.p, self.publicados, self.subs = {}, [], {}

    def declare_parameter(self, n, v, desc=None):
        self.p[n] = self.parametros.get(n, v)

    def get_parameter(self, n):
        return _Param(self.p[n])

    def create_publisher(self, tipo, topico, n):
        nodo = self
        return types.SimpleNamespace(publish=lambda m: nodo.publicados.append((topico, m.data)))

    def create_subscription(self, tipo, topico, cb, n):
        self.subs[topico] = cb

    def create_timer(self, periodo, cb):
        self.timer = cb

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: "t"))

    def get_logger(self):
        log = types.SimpleNamespace()
        for n in ("info", "warning", "error", "debug"):
            setattr(log, n, lambda *a, **k: None)
        return log


@pytest.fixture
def modulo(monkeypatch):
    def mod(nombre, **attrs):
        m = types.ModuleType(nombre)
        m.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, nombre, m)
        return m
    mod("rclpy")
    mod("rclpy.node", Node=_Nodo)
    mod("sensor_msgs"); mod("sensor_msgs.msg", Image=lambda: types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=None, frame_id=""), data=b""))
    mod("std_msgs"); mod("std_msgs.msg", String=lambda data="": types.SimpleNamespace(data=data))
    mod("rcl_interfaces"); mod("rcl_interfaces.msg", ParameterDescriptor=lambda **k: None)
    mod("ament_index_python"); mod("ament_index_python.packages", get_package_share_directory=lambda n: str(RAIZ))
    sys.modules.pop("pincher_gestos.nodo", None)
    from pincher_gestos import nodo
    return nodo


def crear(modulo, **parametros):
    _Nodo.parametros = {"fuente": "ninguno", **parametros}
    return modulo.NodoGestos()


def test_gesto_simulado_publica_la_orden(modulo, monkeypatch):
    reloj = [100.0]
    monkeypatch.setattr(modulo.time, "monotonic", lambda: reloj[0])
    n = crear(modulo)
    n.subs["/gestos/simulado"](types.SimpleNamespace(data="2"))
    for _ in range(30):                      # 3 s a 10 Hz
        n.timer()
        reloj[0] += 0.1
    ordenes = [json.loads(d) for t, d in n.publicados if t == "/linea/orden"]
    assert ordenes == [{"cmd": "START", "receta": "E1"}]
    estados = [json.loads(d) for t, d in n.publicados if t == "/gestos/estado"]
    assert estados[0]["dedos"] == 2 and estados[0]["regla"] == "conteo:2"


def test_ensayo_no_publica(modulo, monkeypatch):
    reloj = [0.0]
    monkeypatch.setattr(modulo.time, "monotonic", lambda: reloj[0])
    n = crear(modulo, enviar=False)
    n.subs["/gestos/simulado"](types.SimpleNamespace(data="5"))
    for _ in range(10):
        n.timer()
        reloj[0] += 0.1
    assert not [1 for t, _ in n.publicados if t == "/linea/orden"]


def test_gesto_simulado_invalido_se_ignora(modulo):
    n = crear(modulo)
    n.subs["/gestos/simulado"](types.SimpleNamespace(data="9"))
    n.timer()
    assert [json.loads(d)["dedos"] for t, d in n.publicados if t == "/gestos/estado"] == [None]


def test_publica_la_imagen_anotada(modulo):
    cv2 = pytest.importorskip("cv2")
    import numpy as np
    from mano_sintetica import mano
    n = crear(modulo)
    n.pub_imagen = types.SimpleNamespace(publish=lambda m: n.publicados.append(("/gestos/imagen", m)))
    frame = np.zeros((48, 64, 3), np.uint8)
    n._mostrar((frame, mano((False, True, True, False, False))), (False, True, True, False, False), 0.0)
    (_, m), = [x for x in n.publicados if x[0] == "/gestos/imagen"]
    assert (m.height, m.width, m.encoding, m.step) == (48, 64, "bgr8", 192) and len(m.data) == 48 * 64 * 3


def _con_fuente_falsa(modulo, monkeypatch, detectar):
    """Cámara y detector de mentira: la fuente entrega fotogramas negros, el detector responde ``detectar``."""
    import numpy as np
    import pincher_gestos.detector as det
    import pincher_gestos.fuentes as fue

    class Fuente:
        fps = 25.0

        def __init__(self, *a, **k):
            pass

        def esperar_nuevo(self, timeout=0.5):
            import time
            time.sleep(0.01)
            return np.zeros((48, 64, 3), np.uint8)

        def cerrar(self):
            pass

    class Detector:
        def __init__(self, *a, **k):
            self.llamadas = 0

        def detectar(self, bgr):
            self.llamadas += 1
            return detectar(self)

        def cerrar(self):
            pass

    monkeypatch.setattr(fue, "Fuente", Fuente)
    monkeypatch.setattr(det, "DetectorManos", Detector)


def test_el_hilo_detecta_y_el_ciclo_publica_la_orden(modulo, monkeypatch):
    import time
    from mano_sintetica import mano
    _con_fuente_falsa(modulo, monkeypatch, lambda d: [(mano((True,) * 5), "Right")])
    n = crear(modulo, fuente="camara_falsa", puerto_web=0)
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0 and not [1 for t, d in n.publicados if t == "/linea/orden"]:
            n.timer()
            time.sleep(0.03)
        ordenes = [json.loads(d) for t, d in n.publicados if t == "/linea/orden"]
        assert ordenes and ordenes[0]["cmd"] == "STOP"           # palma abierta, 0.4 s
        ultimo = json.loads([d for t, d in n.publicados if t == "/gestos/estado"][-1])
        assert ultimo["dedos"] == 5 and ultimo["fps_deteccion"] > 5 and ultimo["fps_camara"] == 25.0
    finally:
        n.cerrar()


def test_si_el_detector_falla_el_nodo_sigue_vivo(modulo, monkeypatch):
    import time

    def falla(d):
        raise RuntimeError("modelo roto")
    _con_fuente_falsa(modulo, monkeypatch, falla)
    n = crear(modulo, fuente="camara_falsa", puerto_web=0)
    try:
        time.sleep(0.7)
        n.timer()
        assert n._hilo.is_alive()
        assert json.loads([d for t, d in n.publicados if t == "/gestos/estado"][-1])["dedos"] is None
        assert not [1 for t, _ in n.publicados if t == "/linea/orden"]
    finally:
        n.cerrar()


def test_un_error_al_publicar_no_tumba_el_ciclo(modulo):
    n = crear(modulo)

    def mal(m):
        raise RuntimeError("DDS caído")
    n.pub_estado = types.SimpleNamespace(publish=mal)
    n.timer()                                    # no debe lanzar


def test_la_mano_que_desaparece_no_genera_orden(modulo, monkeypatch):
    import time
    from mano_sintetica import mano
    hay = [True]
    _con_fuente_falsa(modulo, monkeypatch, lambda d: [(mano((False, True, False, False, False)), "Left")] if hay[0] else [])
    n = crear(modulo, fuente="camara_falsa", puerto_web=0)
    try:
        time.sleep(0.3)
        hay[0] = False
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.8:
            n.timer()
            time.sleep(0.03)
        assert not [1 for t, _ in n.publicados if t == "/linea/orden"]
    finally:
        n.cerrar()
