import sys
import types

import pytest


@pytest.fixture
def construir(monkeypatch):
    """Importa orden.py con rclpy/std_msgs sustituidos si no hay ROS instalado."""
    for nombre in ("rclpy", "std_msgs", "std_msgs.msg"):
        try:
            __import__(nombre)
        except ImportError:
            falso = types.ModuleType(nombre)
            falso.String = object
            monkeypatch.setitem(sys.modules, nombre, falso)
    from pincher_p2.orden import construir
    return construir


def test_ordenes(construir):
    assert construir(["start", "e2"]) == ("/linea/orden", {"cmd": "START", "receta": "E2"})
    assert construir(["RESET"])[1]["condicion_segura"] is False
    assert construir(["RESET", "--seguro"])[1]["condicion_segura"] is True
    assert construir(["RESET", "--seguro"])[1]["luego_home"] is False
    assert construir(["RESET", "--seguro", "--home"])[1]["luego_home"] is True
    assert construir(["start", "e1", "--ciclo"])[1] == {"cmd": "START", "receta": "E1", "ciclo": True}
    assert construir(["START", "E1", "--ciclo", "5"])[1]["max_kits"] == 5
    assert construir(["fin"])[1] == {"cmd": "FIN"}
    topico, lote = construir(["LOTE", "L1", "union=1", "tubo=2"])
    assert topico == "/linea/e1/lote" and lote["piezas"] == {"union": 1, "tubo": 2}


@pytest.mark.parametrize("argv", [[], ["VOLAR"], ["START"], ["LOTE", "L1"], ["LOTE", "L1", "union"]])
def test_ordenes_invalidas(construir, argv):
    with pytest.raises(SystemExit):
        construir(argv)
