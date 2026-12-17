import math

import numpy as np
import pytest

from pincher_lab5 import activities as AC
from pincher_lab5 import choreo as CH
from pincher_lab5 import figures as FG
from pincher_lab5 import runner as RN
from pincher_lab5 import trajectories as TR
from pincher_lab5.clients import SimClient
from pincher_lab5.limits import SafetyError, load_limits

LIM = load_limits()
D = np.radians


def _ctx(tmp_path, **kw):
    return AC.Ctx(SimClient(**kw), LIM, np.zeros(5), tmp_path, sim=True, say=lambda s: None,
                  cal_path=tmp_path / 'cal.yaml')


def test_perfiles_extremos_y_derivadas():
    for kind in ('lineal', 'cubica', 'quintica'):
        t, Q = TR.interpolate([0, 0], [1, 2], 2.0, 100, kind)
        assert np.allclose(Q[0], 0) and np.allclose(Q[-1], [1, 2])
    t, Q = TR.interpolate([0], [1], 2.0, 200, 'quintica')
    v = np.gradient(Q[:, 0], t)
    assert abs(v[0]) < 0.02 and abs(v[-1]) < 0.02
    assert TR.PEAK_FACTOR['quintica'] == pytest.approx(1.875)


def test_secuencial_dura_mas_que_simultaneo():
    q0, q1 = np.zeros(5), D(np.array([40, 30, 30, -20, 10]))
    ts, _ = TR.sequential(q0, q1, [0, 1, 2, 3, 4], 0.5)
    td, _ = TR.interpolate(q0, q1, TR.min_duration(q0, q1, 0.5), 50)
    assert ts[-1] > 2 * td[-1]


def test_limites_bloquean_trayectoria(tmp_path):
    t, Q = TR.interpolate(np.zeros(5), D(np.array([150, 0, 0, 0, 0])), 3.0)
    with pytest.raises(SafetyError):
        LIM.check_trajectory(Q, t)


def test_velocidad_excedida_bloquea():
    t, Q = TR.interpolate(np.zeros(5), D(np.array([60, 0, 0, 0, 0])), 0.2)
    with pytest.raises(SafetyError):
        LIM.check_trajectory(Q, t)


def test_cinco_configuraciones_del_lab_son_seguras(tmp_path):
    info = AC.validar_configs(_ctx(tmp_path))
    assert all(i['nota'] == 'segura' for i in info)


def test_calibracion_recupera_offset_oculto(tmp_path):
    ctx = _ctx(tmp_path, hidden_offset_deg=(1.2, -0.8, 1.5, -2.0, 0))
    res = AC.calibrar(ctx, 2, guardar=True)
    assert res['offset_cero_deg'] == pytest.approx(-1.5, abs=0.3)
    assert (tmp_path / 'cal.yaml').exists()
    assert len(res['q_deseado_deg']) == 5


def test_offset_aplicado_reduce_error(tmp_path):
    sim = SimClient(hidden_offset_deg=(0, 0, 3.0, 0, 0))
    ctx = AC.Ctx(sim, LIM, D(np.array([0, 0, -3.0, 0, 0])), tmp_path, sim=True, say=lambda s: None)
    RN.go_to(sim, LIM, ctx.offsets, D(np.array([0, 0, 20.0, 0, 0])), 50)
    assert abs(sim.get_q_external()[2] - math.radians(20.0)) < math.radians(0.5)


def test_senoidal_cuatro_pruebas(tmp_path):
    res = AC.senoidal(_ctx(tmp_path), 2)
    assert len(res) == 4
    assert all(r['rmse_deg'] <= r['max_deg'] for r in res)
    # a mayor frecuencia, mayor error de seguimiento
    assert res[1]['rmse_deg'] > res[0]['rmse_deg']


def test_ik_actividad_reporta_inalcanzable(tmp_path):
    r = AC.cinematica_inversa(_ctx(tmp_path))
    assert len(r) >= 5
    assert r[-1]['soluciones'] == []
    assert any('elegida' in x for x in r[:-1])


def test_figuras_alcanzables_y_dentro_de_limites():
    for nombre in ('triangulo', 'cuadrado', 'circulo', 'iniciales'):
        st = FG.to_cartesian(FG.shape_strokes(nombre, 0.05, 'DM'), 0.16, 0.0)
        t, Q4, P, down = FG.plan_drawing(st, 0.05, 0.08, math.radians(70), 'up')
        Q = np.column_stack([Q4, np.zeros(len(Q4))])
        t = RN.stretch_to_limits(t, Q, LIM)
        LIM.check_trajectory(Q, t)
        assert down.any() and not down.all()


def test_dibujo_en_simulacion_cierra_figura(tmp_path):
    ctx = _ctx(tmp_path)
    AC.dibujar(ctx, 'cuadrado')
    log = RN.Log.load_csv(tmp_path / 'a14_cuadrado.csv')
    assert np.max(np.abs(log.error())) < math.radians(5)


def test_coreografia_cumple_requisitos():
    t, Q, ts, names = CH.build(90.0)
    assert t[-1] >= 45.0
    LIM.check_trajectory(Q, t)
    assert np.allclose(Q[0], 0) and np.allclose(Q[-1], 0)
    assert (np.ptp(Q, axis=0) > math.radians(20)).all()      # todas las articulaciones se mueven


def test_coreografia_tempo_alto_exige_medio_tiempo():
    t, Q, _, _ = CH.build(120.0)
    with pytest.raises(SafetyError):
        LIM.check_trajectory(Q, t)
    t, Q, _, _ = CH.build(120.0, half_time=True)
    LIM.check_trajectory(Q, t)


def test_interrupcion_mantiene_posicion(tmp_path):
    sim = SimClient()
    orig = sim.sleep
    n = {'k': 0}

    def sleeper(dt):
        n['k'] += 1
        if n['k'] == 30:
            raise KeyboardInterrupt
        orig(dt)
    sim.sleep = sleeper
    t, Q = TR.interpolate(np.zeros(5), D(np.array([20, 0, 0, 0, 0])), 3.0)
    with pytest.raises(RN.Interrupted):
        RN.run_trajectory(sim, LIM, np.zeros(5), t, Q, 50)
    assert abs(sim.goal[0] - sim.get_q()[0]) < math.radians(1.0)


def test_poses_teach_por_defecto_validas():
    poses = AC._leer_poses(__import__('pincher_lab5.limits', fromlist=['x']).config_dir() / 'poses_teach.yaml')
    assert len(poses) >= 8
    for p in poses:
        assert LIM.check_q(np.radians(p['q_deg'])) == []
    assert poses[0]['q_deg'] == poses[-1]['q_deg']


def test_salir_de_una_pose_baja_no_queda_bloqueado(tmp_path):
    """Si el robot (vencido por la gravedad) queda bajo z_min, go_to debe poder subirlo."""
    q_baja = np.array([0, D(25), D(55), D(27), 0])
    assert LIM.check_q(q_baja), 'la pose de prueba debe violar z_min'
    sim = SimClient()
    sim.send(q_baja)
    ctx = AC.Ctx(sim, LIM, np.zeros(5), tmp_path, sim=True, say=lambda s: None, cal_path=tmp_path / 'cal.yaml')
    RN.go_to(ctx.client, LIM, ctx.offsets, LIM.safe_pose, ctx.rate)
    assert np.allclose(sim.get_q(), LIM.safe_pose, atol=0.02)


def test_desde_actual_no_permite_bajar_mas():
    q_baja = np.array([0, D(25), D(55), D(27), 0])
    q_mas_baja = np.array([0, D(25), D(55), D(35), 0])
    t, Q = TR.interpolate(q_baja, q_mas_baja, 1.0, 50, 'quintica')
    with pytest.raises(SafetyError):
        LIM.check_trajectory(Q, t, desde_actual=True)


def test_desde_actual_exige_meta_segura():
    q_baja = np.array([0, D(25), D(55), D(27), 0])
    meta_mala = np.array([0, D(25), D(55), D(26), 0])
    t, Q = TR.interpolate(q_baja, meta_mala, 1.0, 50, 'quintica')
    with pytest.raises(SafetyError):
        LIM.check_trajectory(Q, t, desde_actual=True)
