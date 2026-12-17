import math
import random

import numpy as np

from pincher_lab5 import kinematics as K

D = math.radians


def test_fk_cero():
    p = K.fk([0, 0, 0, 0])
    assert abs(p.x - 0.2515) < 1e-4 and abs(p.y) < 1e-9 and abs(p.z - 0.1905) < 1e-4


def test_fk_cinco_configuraciones_lab():
    esperado = {
        (25, 25, 20, -20): (227.0, 105.9, 46.0),
        (-35, 35, -30, 30): (230.9, -161.7, 77.1),
        (85, -20, 55, 25): (12.0, 136.8, 34.1),
        (80, -35, 55, -45): (29.6, 168.0, 206.0),
    }
    for q, (x, y, z) in esperado.items():
        p = K.fk([D(v) for v in q])
        assert abs(p.x * 1000 - x) < 0.1 and abs(p.y * 1000 - y) < 0.1 and abs(p.z * 1000 - z) < 0.1


def test_ik_ida_y_vuelta():
    random.seed(3)
    n = 0
    for _ in range(500):
        q = [random.uniform(-1.5, 1.5) for _ in range(4)]
        p = K.fk(q)
        for s in K.ik_all(p.x, p.y, p.z, p.pitch):
            n += 1
            r = K.fk(s.q)
            assert np.allclose([r.x, r.y, r.z], [p.x, p.y, p.z], atol=1e-9)
            assert abs(((r.pitch - p.pitch + math.pi) % (2 * math.pi)) - math.pi) < 1e-9
    assert n > 500


def test_ik_inalcanzable():
    assert K.ik(0.4, 0.0, 0.1, 0.0, 'up') is None
    assert K.ik_all(0.4, 0.0, 0.1, 0.0) == []


def test_ik_codo_arriba_mas_alto():
    up = K.ik(0.15, 0.0, 0.08, D(45), 'up')
    down = K.ik(0.15, 0.0, 0.08, D(45), 'down')
    assert K.fk_points(up.q)[1][2] > K.fk_points(down.q)[1][2]


def test_autocolision_en_limites_y_poses_del_laboratorio():
    import numpy as np
    from pincher_lab5 import activities as AC
    from pincher_lab5 import kinematics as K
    from pincher_lab5.limits import load_limits
    lim = load_limits()
    q_plegada = np.radians([0, 27, 96, 90, 0])
    assert K.autocolision(K.fk_points(q_plegada))
    assert any('autocolision' in p for p in lim.check_q(q_plegada))
    for c in AC.CONFIGS_LAB:                  # las configuraciones del laboratorio no se chocan
        assert not K.autocolision(K.fk_points(np.radians(c)))
    assert not K.autocolision(K.fk_points(np.zeros(5)))
