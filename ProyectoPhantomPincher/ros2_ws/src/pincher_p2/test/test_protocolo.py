import pytest

from pincher_p2.protocolo_tcp import Ensamblador, codificar, decodificar

SOL = {"msg": "SOLICITUD", "id": "L001-01", "tipo": "union", "seq": 1, "total": 3, "receta": "E1"}


def test_codificar():
    assert codificar(SOL) == "SOLICITUD;L001-01;union;1;3;E1\r\n"


def test_codificar_rechaza_separadores():
    with pytest.raises(ValueError):
        codificar({**SOL, "id": "a;b"})


@pytest.mark.parametrize("linea,esperado", [
    ("LIBRE;L001-01\r\n", {"msg": "LIBRE", "id": "L001-01"}),
    ("FALLA;X", {"msg": "FALLA", "id": "X"}),
    ("LIBRE", None), ("LIBRE;", None), ("HOLA;1", None), ("LIBRE;1;2", None)])
def test_decodificar(linea, esperado):
    assert decodificar(linea) == esperado


def test_ensamblador_une_fragmentos():
    e = Ensamblador()
    assert e.agregar(b"LIB") == []
    assert e.agregar(b"RE;1\r\nRECIBIDA;1\r\nCOL") == ["LIBRE;1", "RECIBIDA;1"]
    assert e.agregar(b"OCADA;1\n") == ["COLOCADA;1"]
