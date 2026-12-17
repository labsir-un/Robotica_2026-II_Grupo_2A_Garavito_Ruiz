import math
from pathlib import Path

import pytest
import yaml

from pincher_gazebo import mundo
from pincher_gazebo.escena import Escena, xy_puesto

RAIZ = Path(__file__).resolve().parent.parent
CFG = yaml.safe_load((RAIZ / 'config' / 'escena.yaml').read_text(encoding='utf-8'))


@pytest.fixture
def esc():
    return Escena(CFG)


def tcp_sobre(nombre, z=0.04):
    x, y = xy_puesto(CFG, nombre)
    return x, y, z


def test_los_puestos_coinciden_con_los_de_la_estacion():
    ruta = RAIZ.parent / 'pincher_p2' / 'config' / 'estacion2.yaml'
    if not ruta.exists():
        pytest.skip('pincher_p2 no está junto a pincher_gazebo')
    est = yaml.safe_load(ruta.read_text(encoding='utf-8'))['puestos']
    for nombre, p in CFG['puestos'].items():
        for k in ('radio', 'azimut', 'z'):
            assert p[k] == pytest.approx(est[nombre][k]), (nombre, k)


def test_el_mundo_generado_esta_al_dia():
    assert (RAIZ / 'worlds' / 'escena.sdf').read_text(encoding='utf-8') == mundo.generar()


def test_inicio_con_el_lote_inicial_en_las_cunas(esc):
    cunas = {p.modelo for p in esc.piezas.values() if p.lugar == 'cuna'}
    assert cunas == {'pieza_union', 'pieza_codo', 'pieza_tee', 'pieza_tubo1'}
    assert {p.modelo for p in esc.piezas.values() if p.lugar == 'reserva'} == {'pieza_tubo2', 'pieza_tubo3'}


def test_agarre_y_entrega_de_una_pieza(esc):
    assert esc.cerrar((0.5, 0.5, 0.04)) == []                       # lejos de todo: no suelda nada
    assert esc.cerrar(tcp_sobre('entrada_union')) == [('attach', 'pieza_union')]
    assert esc.sujeta == 'pieza_union' and esc.cerrar(tcp_sobre('entrada_union')) == []
    assert esc.abrir(tcp_sobre('transferencia')) == [('detach', 'pieza_union')]
    assert esc.piezas['pieza_union'].lugar == 'transferencia' and esc.ultima_entregada == 'pieza_union'
    orden = esc.recibida()
    assert orden[0][:2] == ('teleport', 'pieza_union')
    assert esc.piezas['pieza_union'].lugar == 'nido'
    assert esc.recibida() == []


def test_no_agarra_si_el_tcp_esta_muy_alto(esc):
    assert esc.cerrar(tcp_sobre('entrada_codo', z=0.20)) == []


def test_agarra_la_pieza_mas_cercana(esc):
    x, y = xy_puesto(CFG, 'entrada_codo')
    assert esc.cerrar((x + 0.004, y, 0.04)) == [('attach', 'pieza_codo')]


def test_rellena_la_cuna_de_tubos_cuando_el_brazo_se_aleja(esc):
    assert esc.cerrar(tcp_sobre('entrada_tubo')) == [('attach', 'pieza_tubo1')]
    assert esc.rellenar(tcp_sobre('entrada_tubo')) == []            # sujeta: nada que hacer
    esc.abrir(tcp_sobre('transferencia'))
    assert esc.rellenar(tcp_sobre('entrada_tubo', 0.1)) == []       # aún encima de la cuna
    orden = esc.rellenar((0.0, -0.10, 0.1))
    assert [o[:2] for o in orden] == [('teleport', 'pieza_tubo2')]
    x, y = xy_puesto(CFG, 'entrada_tubo')
    assert orden[0][2:4] == pytest.approx((x, y))
    assert esc.rellenar((0.0, -0.10, 0.1)) == []                    # la cuna ya está llena


def test_lote_nuevo_reordena_solo_si_hace_falta(esc):
    igual = {'lote': 'L2', 'estado': 'CLASIFICADO', 'piezas': {'union': 1, 'codo': 1, 'tee': 1, 'tubo': 3}}
    assert esc.nuevo_lote(igual) == []                              # el mundo ya está así
    esc.cerrar(tcp_sobre('entrada_union'))
    esc.abrir(tcp_sobre('transferencia'))
    esc.recibida()
    ordenes = esc.nuevo_lote({**igual, 'lote': 'L3'})
    teleports = {o[1]: o for o in ordenes if o[0] == 'teleport'}
    assert set(teleports) == set(esc.piezas)
    assert {o[1] for o in ordenes if o[0] == 'detach'} == set(esc.piezas)
    assert esc.piezas['pieza_union'].lugar == 'cuna' and esc.nido_usado == 0


def test_lote_con_otras_cantidades(esc):
    ordenes = esc.nuevo_lote({'lote': 'L9', 'estado': 'CLASIFICADO', 'piezas': {'union': 0, 'codo': 2, 'tee': 1, 'tubo': 1}})
    assert esc.piezas['pieza_union'].lugar == 'almacen'
    assert esc.piezas['pieza_codo'].lugar == 'cuna'
    assert esc.piezas['pieza_tubo1'].lugar == 'cuna' and esc.piezas['pieza_tubo2'].lugar == 'almacen'
    assert ordenes


def test_no_reordena_mientras_la_estacion_trabaja_o_hay_pieza_sujeta(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    assert esc.nuevo_lote({'lote': 'X', 'estado': 'CLASIFICADO', 'piezas': {'codo': 2}}) == []
    esc.abrir(tcp_sobre('transferencia'))
    esc.estacion('RUN')
    assert esc.nuevo_lote({'lote': 'Y', 'estado': 'CLASIFICADO', 'piezas': {'codo': 2}}) == []


def test_las_piezas_caben_en_los_dedos_abiertos():
    # gap con la pinza abierta (abierta_rad de la estación): dedos de 16 mm, origen a 26,5 mm + 8 mm/rad
    ruta = RAIZ.parent / 'pincher_p2' / 'config' / 'estacion2.yaml'
    if not ruta.exists():
        pytest.skip('pincher_p2 no está junto a pincher_gazebo')
    g = yaml.safe_load(ruta.read_text(encoding='utf-8'))['pinza']['abierta_rad']
    interior = min(0.0265 + 0.008 * g, 0.04) - 0.016            # cara interior de cada dedo
    for tipo, d in CFG['piezas'].items():
        assert interior - d['radio'] >= 0.004, f'{tipo}: holgura menor de 4 mm con la pinza abierta'


def test_puestos_sobre_la_mesa():
    for nombre in CFG['puestos']:
        x, y = xy_puesto(CFG, nombre)
        assert -0.35 < x < 0.65 and -0.4 < y < 0.4, nombre
        assert math.hypot(x, y) == pytest.approx(CFG['puestos'][nombre]['radio'])
