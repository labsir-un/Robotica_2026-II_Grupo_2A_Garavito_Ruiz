import pytest

from pincher_gestos.decision import Interprete, reglas_desde_config
from pincher_gestos.dedos import estado_desde_texto as g


def correr(interprete, secuencia, paso=0.1):
    """secuencia: [(texto_del_gesto, segundos)]; devuelve [(t, orden)]."""
    t, salidas = 0.0, []
    for texto, dur in secuencia:
        for _ in range(round(dur / paso)):
            o = interprete.actualizar(t, g(texto))
            if o:
                salidas.append((round(t, 2), o))
            t += paso
    return salidas


@pytest.fixture
def interprete(cfg):
    return Interprete(reglas_desde_config(cfg), cfg["enfriamiento_s"], cfg["tolerancia_s"])


def test_la_orden_sale_tras_la_retencion(interprete):
    s = correr(interprete, [("1", 3.0)])
    assert len(s) == 1 and s[0][1] == {"cmd": "HOME"} and 1.1 <= s[0][0] <= 1.4


def test_un_gesto_corto_no_envia_nada(interprete):
    assert correr(interprete, [("2", 1.0), ("ninguna", 1.0)]) == []


def test_no_repite_mientras_se_mantiene_el_gesto(interprete):
    assert len(correr(interprete, [("2", 10.0)])) == 1


def test_se_repite_si_se_baja_la_mano_y_se_vuelve_a_subir(interprete):
    s = correr(interprete, [("2", 2.0), ("ninguna", 0.5), ("2", 2.0)])
    assert [o["receta"] for _, o in s] == ["E1", "E1"]


def test_stop_con_palma_abierta_es_rapido_y_no_espera_enfriamiento(interprete):
    s = correr(interprete, [("1", 1.6), ("5", 1.0)])      # HOME y enseguida STOP
    assert [o["cmd"] for _, o in s] == ["HOME", "STOP"]
    assert s[1][0] - 1.6 < 0.9


def test_enfriamiento_entre_ordenes_normales(interprete):
    s = correr(interprete, [("2", 1.7), ("3", 5.0)])
    assert [o.get("receta") for _, o in s] == ["E1", "E2"]
    assert s[1][0] - s[0][0] >= 2.0


def test_reset_pide_tres_segundos_y_confirma_condicion_segura(interprete):
    s = correr(interprete, [("10000", 2.5)])
    assert s == []
    s = correr(Interprete(interprete.reglas.values(), 2.0, 0.25), [("10000", 4.0)])
    assert s[0][1] == {"cmd": "RESET", "condicion_segura": True, "luego_home": True}
    assert 3.0 <= s[0][0] <= 3.3


def test_el_patron_gana_al_conteo(interprete):
    assert interprete.clave(g("10000")) == "patron:10000"
    assert interprete.clave(g("01000")) == "conteo:1"


def test_el_puno_cinco_segundos_arranca_el_ciclo_infinito(interprete):
    assert correr(interprete, [("0", 4.8)]) == []                    # un puño corto no hace nada
    (t, o), = correr(interprete, [("0", 10.0)])
    assert 4.9 <= t <= 5.2
    assert o == {"cmd": "START", "receta": "E1", "ciclo": True}


def test_pulgar_mas_indice_cuenta_como_dos(interprete):
    assert interprete.clave(g("11000")) == "conteo:2"


def test_un_parpadeo_del_detector_no_reinicia_la_retencion(interprete):
    s = correr(interprete, [("2", 1.0), ("ninguna", 0.1), ("2", 1.0)])
    assert len(s) == 1


def test_cambiar_de_gesto_reinicia_la_retencion(interprete):
    s = correr(interprete, [("2", 1.0), ("3", 1.0), ("2", 1.0)])
    assert s == []


def test_perder_la_mano_no_genera_orden(interprete):
    assert correr(interprete, [("ninguna", 10.0)]) == []


def test_progreso(interprete):
    interprete.actualizar(0.0, g("2"))
    assert interprete.progreso(0.0) == 0.0
    interprete.actualizar(0.75, g("2"))
    assert interprete.progreso(0.75) == pytest.approx(0.5)


def test_config_invalida():
    with pytest.raises(ValueError):
        reglas_desde_config({"reglas": {"por_patron": {"111": {"cmd": "HOME"}}}})
    with pytest.raises(ValueError):
        reglas_desde_config({"reglas": {"por_conteo": {"9": {"cmd": "HOME"}}}})
    with pytest.raises(ValueError):
        reglas_desde_config({"reglas": {"por_conteo": {"1": {"cmd": "APAGAR"}}}})
    with pytest.raises(ValueError):
        reglas_desde_config({"reglas": {"por_conteo": {"1": {"cmd": "START"}}}})


def test_las_ordenes_del_yaml_son_las_que_entiende_la_estacion(cfg):
    for r in reglas_desde_config(cfg):
        assert r.orden["cmd"] in ("HOME", "START", "FIN", "STOP", "RESET")
        assert r.retencion_s > 0
