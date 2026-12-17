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


def lugares(esc):
    return {m: p.lugar for m, p in esc.piezas.items()}


def test_inicio_con_el_lote_inicial_en_las_cunas_y_bandejas(esc):
    assert {m for m, l in lugares(esc).items() if l == 'cuna'} == {'pieza_union', 'pieza_codo', 'pieza_tee', 'pieza_tubo1'}
    assert {m for m, l in lugares(esc).items() if l == 'bandeja'} == {
        'pieza_union2', 'pieza_codo2', 'pieza_tee2', 'pieza_tubo2', 'pieza_tubo3', 'pieza_tubo4'}


def test_agarre_y_entrega_de_una_pieza(esc):
    assert esc.cerrar((0.5, 0.5, 0.04)) == []                       # lejos de todo: no suelda nada
    assert [o[:2] for o in esc.cerrar(tcp_sobre('entrada_union'))] == [('teleport', 'pieza_union'), ('attach', 'pieza_union')]
    assert esc.sujeta == 'pieza_union' and esc.cerrar(tcp_sobre('entrada_union')) == []
    assert esc.abrir(tcp_sobre('entrega_1')) == [('detach', 'pieza_union')]       # la fisica y la trayectoria deciden como queda
    assert esc.piezas['pieza_union'].lugar == 'transferencia' and esc.ultima_entregada == 'pieza_union'
    orden = esc.recibida()
    assert orden[0][:2] == ('teleport', 'pieza_union')
    assert esc.piezas['pieza_union'].lugar == 'nido'
    assert esc.recibida() == []


def test_no_agarra_si_el_tcp_esta_muy_alto(esc):
    assert esc.cerrar(tcp_sobre('entrada_codo', z=0.20)) == []


def test_agarra_la_pieza_mas_cercana(esc):
    x, y = xy_puesto(CFG, 'entrada_codo')
    assert [o[:2] for o in esc.cerrar((x + 0.004, y, 0.04))] == [('teleport', 'pieza_codo'), ('attach', 'pieza_codo')]


def test_la_pieza_se_centra_en_la_pinza_antes_de_soldarse(esc):
    x, y = xy_puesto(CFG, 'entrada_union')
    tcp = (x + 0.01, y - 0.01, 0.04)
    tele, att = esc.cerrar(tcp)
    assert tele[:4] == ('teleport', 'pieza_union', tcp[0], tcp[1]) and att == ('attach', 'pieza_union')


def test_el_alimentador_pasa_la_siguiente_pieza_de_la_bandeja_a_la_cuna(esc):
    esc.cerrar(tcp_sobre('entrada_tubo'))
    assert esc.rellenar(tcp_sobre('entrada_tubo')) == []            # sujeta: nada que hacer
    esc.abrir(tcp_sobre('entrega_1'))
    assert esc.rellenar(tcp_sobre('entrada_tubo', 0.1)) == []       # aun encima de la cuna
    orden = esc.rellenar((0.0, -0.10, 0.1))
    assert [o[:2] for o in orden] == [('teleport', 'pieza_tubo2')]
    x, y = xy_puesto(CFG, 'entrada_tubo')
    assert orden[0][2:4] == pytest.approx((x, y))
    assert esc.piezas['pieza_tubo2'].lugar == 'cuna'
    assert esc.rellenar((0.0, -0.10, 0.1)) == []                    # la cuna ya esta llena


def test_ciclo_completo_sin_fin(esc):
    """Entrega un kit, el Epson lo recibe, las piezas se reponen en la entrada."""
    for tipo in ('union', 'tubo', 'tubo'):
        esc.cerrar(tcp_sobre('entrada_' + tipo))
        esc.abrir(tcp_sobre('entrega_1'))
        esc.recibida()
        esc.rellenar((0.0, -0.10, 0.1))
    assert sum(1 for l in lugares(esc).values() if l == 'nido') == 3
    retiro = esc.retirar_entregadas()
    assert {o[1] for o in retiro if o[0] == 'teleport'} == {'pieza_union', 'pieza_tubo1', 'pieza_tubo2'}
    assert all(esc.piezas[m].lugar == 'reposicion' for m in ('pieza_union', 'pieza_tubo1', 'pieza_tubo2')) and esc.nido_usado == 0
    lote = {'lote': 'L2', 'estado': 'CLASIFICADO', 'piezas': {'union': 2, 'codo': 2, 'tee': 2, 'tubo': 4}}
    ordenes = esc.nuevo_lote(lote)
    assert any(o[0] == 'esperar' for o in ordenes)                  # las piezas llegan una a una
    assert {p.lugar for m, p in esc.piezas.items() if m.startswith('pieza_tubo')} == {'cuna', 'bandeja'}
    assert sum(1 for p in esc.piezas.values() if p.lugar == 'cuna') == 4
    assert sum(1 for p in esc.piezas.values() if p.lugar == 'bandeja') == 6
    assert esc.nuevo_lote({**lote, 'lote': 'L3'}) == []             # ya esta todo repuesto
    for _ in range(3):                                              # y puede repetirse
        for tipo in ('codo', 'tubo', 'tubo'):
            esc.cerrar(tcp_sobre('entrada_' + tipo))
            esc.abrir(tcp_sobre('entrega_1'))
            esc.recibida()
            esc.rellenar((0.0, -0.10, 0.1))
        esc.retirar_entregadas()
        assert esc.nuevo_lote({**lote, 'lote': 'Lx'})
        assert sum(1 for p in esc.piezas.values() if p.lugar in ('cuna', 'bandeja')) == 10


def test_las_piezas_entregadas_no_se_mueven_hasta_que_se_retiran(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    esc.abrir(tcp_sobre('entrega_1'))
    esc.recibida()
    lote = {'lote': 'L2', 'estado': 'CLASIFICADO', 'piezas': {'union': 2, 'codo': 2, 'tee': 2, 'tubo': 4}}
    esc.nuevo_lote(lote)
    assert esc.piezas['pieza_union'].lugar == 'nido'                # sigue en el nido del Epson
    assert esc.piezas['pieza_union2'].lugar == 'cuna'               # la cuna ya tiene la siguiente


def test_lote_con_otras_cantidades(esc):
    ordenes = esc.nuevo_lote({'lote': 'L9', 'estado': 'CLASIFICADO', 'piezas': {'union': 0, 'codo': 2, 'tee': 1, 'tubo': 1}})
    assert esc.piezas['pieza_union'].lugar == 'reposicion' and esc.piezas['pieza_union2'].lugar == 'reposicion'
    assert esc.piezas['pieza_codo'].lugar == 'cuna' and esc.piezas['pieza_codo2'].lugar == 'bandeja'
    assert esc.piezas['pieza_tubo1'].lugar == 'cuna' and esc.piezas['pieza_tubo2'].lugar == 'reposicion'
    assert ordenes


def test_no_reordena_mientras_la_estacion_trabaja_o_hay_pieza_sujeta(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    assert esc.nuevo_lote({'lote': 'X', 'estado': 'CLASIFICADO', 'piezas': {'codo': 2}}) == []
    esc.abrir(tcp_sobre('entrega_1'))
    esc.estacion('RUN')
    assert esc.nuevo_lote({'lote': 'Y', 'estado': 'CLASIFICADO', 'piezas': {'codo': 2}}) == []


def pose(m, x, y, z, inclinada=False):
    q = (math.sin(math.pi / 4), 0, 0, math.cos(math.pi / 4)) if inclinada else (0, 0, 0, 1)    # 90 grados sobre x
    return {m: (x, y, z, *q)}


def test_la_vigilancia_recoloca_una_pieza_tumbada_o_desplazada(esc):
    sx, sy, sz = esc.piezas['pieza_tubo2'].sitio
    esc.actualizar_poses(pose('pieza_tubo2', sx, sy, 0.01, inclinada=True), t=10.0)          # tumbada
    assert esc.vigilar(None, 10.0) == []                                                      # aun no: puede estar cayendo
    assert esc.vigilar(None, 11.0) == []
    orden = esc.vigilar(None, 13.0)
    assert [o[:2] for o in orden] == [('teleport', 'pieza_tubo2')] and orden[0][2:4] == pytest.approx((sx, sy))
    assert esc.vigilar(None, 13.5) == []                                                      # se le da tiempo a llegar


def test_la_vigilancia_no_toca_lo_que_el_brazo_esta_manipulando(esc):
    sx, sy, sz = esc.piezas['pieza_tubo1'].sitio
    esc.actualizar_poses(pose('pieza_tubo1', sx + 0.04, sy, sz), t=0.0)
    for t in (0.0, 1.0, 5.0, 9.0):
        esc.actualizar_poses(pose('pieza_tubo1', sx + 0.04, sy, sz), t=t)
        assert esc.vigilar((sx + 0.03, sy, 0.05), t) == []


def test_una_pieza_caida_de_la_mesa_vuelve_a_reposicion(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    esc.abrir((0.3, 0.3, 0.05))                                     # se suelta lejos de la transferencia: queda suelta
    assert esc.piezas['pieza_union'].lugar == 'suelta'
    esc.actualizar_poses(pose('pieza_union', 0.3, 0.3, 0.0), t=0.0)
    assert esc.vigilar(None, 10.0) == []                            # sobre la mesa se queda donde esta
    esc.actualizar_poses(pose('pieza_union', 0.8, 0.3, -0.5), t=11.0)
    esc.vigilar(None, 11.0)
    orden = esc.vigilar(None, 14.0)
    assert orden and orden[0][1] == 'pieza_union' and esc.piezas['pieza_union'].lugar == 'reposicion'


def test_solo_agarra_lo_que_de_verdad_esta_al_alcance(esc):
    sx, sy, sz = esc.piezas['pieza_codo'].sitio
    esc.actualizar_poses(pose('pieza_codo', sx + 0.20, sy, sz), t=0.0)                       # alguien la empujo lejos
    assert esc.cerrar(tcp_sobre('entrada_codo')) == []
    esc.actualizar_poses(pose('pieza_codo', sx, sy, 0.01, inclinada=True), t=1.0)           # o la tumbo
    assert esc.cerrar(tcp_sobre('entrada_codo')) == []
    esc.actualizar_poses(pose('pieza_codo', sx, sy, sz), t=2.0)
    assert esc.cerrar(tcp_sobre('entrada_codo'))


def test_hay_ranuras_de_sobra_en_el_nido_y_el_reposicion():
    n = sum(len(p['modelos']) for p in CFG['piezas'].values())
    assert len(CFG['nido_epson']['ranuras']) >= n and len(CFG['entrada']['reposicion']['ranuras']) >= n


def test_bandejas_en_fila_paralela_y_lejos_del_pincher():
    from pincher_gazebo.escena import bandeja_entrada, TIPOS
    b = {t: bandeja_entrada(CFG, t) for t in TIPOS}
    assert len({round(v['yaw'], 6) for v in b.values()}) == 1                          # todas paralelas
    assert len({round(v['centro'][1], 6) for v in b.values()}) == 1                    # en una misma fila
    for i, a in enumerate(TIPOS):
        assert math.hypot(*b[a]['centro']) > 0.30                                      # lejos del Pincher
        for c in TIPOS[i + 1:]:
            assert math.dist(b[a]['centro'], b[c]['centro']) > b[a]['ancho'] + 0.03, (a, c)


def _esquinas_placa(nombre):
    x, y = xy_puesto(CFG, nombre)
    a, h = math.radians(CFG['puestos'][nombre]['azimut']), CFG['placa_m'] / 2          # girada hacia el Pincher (como en el SDF)
    return [(x + dx * math.cos(a) - dy * math.sin(a), y + dx * math.sin(a) + dy * math.cos(a))
            for dx, dy in ((h, h), (h, -h), (-h, -h), (-h, h))]


def _holgura(A, B):
    """Distancia de separación entre dos cuadrados (eje separador); negativa si se pisan."""
    mejor = -9.0
    for P in (A, B):
        for i in range(4):
            ex, ey = P[(i + 1) % 4][0] - P[i][0], P[(i + 1) % 4][1] - P[i][1]
            n = math.hypot(ex, ey)
            nx, ny = -ey / n, ex / n
            pa = [x * nx + y * ny for x, y in A]
            pb = [x * nx + y * ny for x, y in B]
            mejor = max(mejor, min(pb) - max(pa), min(pa) - max(pb))
    return mejor


def test_cuatro_placas_de_entrega_grandes_y_separadas():
    nombres = ('entrega_1', 'entrega_2', 'entrega_3', 'entrega_4')
    for i, a in enumerate(nombres):
        for c in nombres[i + 1:]:
            assert math.dist(xy_puesto(CFG, a), xy_puesto(CFG, c)) >= 0.080             # la pinza abierta no roza a la vecina
            assert _holgura(_esquinas_placa(a), _esquinas_placa(c)) >= 0.004, (a, c)   # y las placas no se tocan
    assert CFG['placa_m'] > CFG['cuna_m']


def test_el_epson_alcanza_las_placas_y_su_nido_sin_pisarlo():
    ex, ey, k = CFG['epson']['x'], CFG['epson']['y'], CFG['epson']['escala']
    alcance = 0.400 * k                                                                    # T3-401S: 225 + 175 mm, a la escala del dibujo
    for n in ('entrega_1', 'entrega_2', 'entrega_3', 'entrega_4'):
        assert math.dist((ex, ey), xy_puesto(CFG, n)) <= alcance, n
    for ranura in CFG['nido_epson']['ranuras']:
        assert math.dist((ex, ey), ranura) <= alcance
    assert k >= 1.4 and math.hypot(ex, ey) >= 0.6                                          # grande y lejos del Pincher
    cx, cy = CFG['nido_epson']['centro']
    sx, sy = CFG['nido_epson']['tam']
    assert cx + sx / 2 < ex - 0.09 * k                                                     # el nido no invade la base del Epson


def test_todo_cabe_sobre_la_mesa_y_no_hay_cestos():
    mesa = (-0.40, 0.70, -0.85, 0.75)
    puntos = [xy_puesto(CFG, n) for n in CFG['puestos']] + [tuple(r) for r in CFG['nido_epson']['ranuras']]
    puntos += [(CFG['epson']['x'], CFG['epson']['y'])] + [(b['x'], b['y']) for b in CFG['entrada']['bandejas'].values()]
    assert all(mesa[0] < x < mesa[1] and mesa[2] < y < mesa[3] for x, y in puntos)
    assert 'cesto' not in mundo.generar().lower() and 'stock_reposicion' not in mundo.generar()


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


def test_el_seguro_suelta_todas_menos_la_que_va_en_la_pinza(esc):
    todas = {m for p in CFG['piezas'].values() for m in p['modelos']}
    assert {m for _, m in esc.soltar_libres()} == todas                     # al arrancar: ninguna debe ir soldada
    esc.cerrar(tcp_sobre('entrada_union'))
    assert {m for _, m in esc.soltar_libres()} == todas - {'pieza_union'}   # la agarrada se respeta
    assert all(o == 'detach' for o, _ in esc.soltar_libres())


def test_fuera_de_la_transferencia_la_pieza_cae_por_su_peso(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    assert esc.abrir((0.30, 0.30, 0.05)) == [('detach', 'pieza_union')]      # sin teleport: la fisica hace el resto
    assert esc.piezas['pieza_union'].lugar == 'suelta'


def test_las_piezas_tienen_fisica_real_y_lastre():
    sdf = mundo.generar()
    for m in CFG['piezas']['union']['modelos'] + CFG['piezas']['tubo']['modelos']:
        trozo = sdf.split(f'<model name="{m}">')[1].split('</model>')[0]
        assert '<collision' in trozo and '<gravity>false' not in trozo
        assert '<inertial>\n          <pose>0 0 -' in trozo            # centro de masa bajo


def test_el_epson_levanta_la_pieza_y_la_deja_en_el_nido(esc):
    esc.cerrar(tcp_sobre('entrada_union'))
    esc.abrir(tcp_sobre('entrega_1'))
    levantar, pausa, poner = esc.recibida()
    assert levantar[0] == poner[0] == 'teleport' and pausa[0] == 'esperar'
    assert levantar[4] > poner[4] - 0.02 or levantar[4] > 0.08          # primero sube, luego baja al nido
    nx, ny = CFG['nido_epson']['ranuras'][0]
    assert poner[2:4] == pytest.approx((nx, ny))


def test_el_mundo_dibuja_al_epson_y_no_al_abb():
    sdf = mundo.generar()
    assert '<model name="epson_t3">' in sdf and 'abb' not in sdf.lower()


@pytest.mark.parametrize('placa', ['entrega_1', 'entrega_2', 'entrega_3', 'entrega_4'])
def test_la_pieza_soltada_en_cada_placa_se_reconoce_y_el_epson_la_recoge_de_ahi(placa):
    esc = Escena(CFG)
    esc.sujeta = 'pieza_tubo1'
    esc.piezas['pieza_tubo1'].lugar = 'sujeta'
    assert esc.abrir(tcp_sobre(placa)) == [('detach', 'pieza_tubo1')]
    assert esc.piezas['pieza_tubo1'].placa == placa
    x, y = xy_puesto(CFG, placa)
    ordenes = esc.recibida()
    assert ordenes[0][0] == 'teleport' and math.hypot(ordenes[0][2] - x, ordenes[0][3] - y) < 1e-6


def test_el_sdf_trae_las_cuatro_placas():
    sdf = mundo.escena_sdf(CFG)
    for k in (1, 2, 3, 4):
        assert f'placa_entrega_{k}' in sdf
