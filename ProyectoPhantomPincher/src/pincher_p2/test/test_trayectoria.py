from math import dist

import pytest

from pincher_p2 import trayectoria as tr
from pincher_p2.celda import Celda
from pincher_p2.cinematica import directa, inversa


def test_articular_extremos_y_velocidad():
    q0, qf = (0, 0, 0.5, 0.5), (-1.2, 0.7, 0.3, 0.1)
    t = tr.articular(q0, qf)
    assert t[0][1] == pytest.approx(q0) and t[-1][1] == pytest.approx(qf)
    for (ta, a), (tb, b) in zip(t, t[1:]):
        assert tb > ta
        assert max(abs(y - x) for x, y in zip(a, b)) / (tb - ta) <= tr.V_MAX + 1e-6


def _usos(c):
    """Todas las combinaciones (pieza, puesto) de la celda, incluida la entrega vertical."""
    for tipo in c.piezas:
        yield tipo, c.puesto_entrada(tipo)
        yield tipo, c.puestos["entrega_1"]
    yield "tubo", c.puestos["transferencia_vertical"]


def test_lineal_es_recta(cfg):
    c = Celda(cfg)
    for tipo, p in _usos(c):
        h = c.altura_agarre(tipo, p)
        q0 = inversa(p.pose(h, p.altura_aprox))
        t = tr.lineal(q0, p.pose(h))
        a, b = directa(q0), p.pose(h)
        for _, q in t:
            r = directa(q)
            # distancia punto-recta: al ser vertical, x e y no cambian
            assert dist((r.x, r.y), (a.x, a.y)) < 1e-6
        assert directa(t[-1][1]).z == pytest.approx(b.z, abs=1e-7)


def test_trocear_conserva_la_trayectoria():
    t = tr.articular((0, 0, 0, 0), (1.5, 0.5, 0.2, 0.1))
    trozos = tr.trocear(t, 0.5)
    assert all(z[0][0] == 0 and z[-1][0] <= 0.5 + 1e-9 for z in trozos)
    unidos = [q for _, q in trozos[0]]
    for z in trozos[1:]:
        assert z[0][1] == unidos[-1]
        unidos += [q for _, q in z[1:]]
    assert unidos == [q for _, q in t]


def test_ningun_movimiento_de_la_celda_baja_del_limite(cfg):
    c = Celda(cfg)
    paradas = [c.q_home, c.q_espera] + [
        inversa(p.pose(c.altura_agarre(t, p), p.altura_aprox)) for t, p in _usos(c)]
    base = [c.q_home, c.q_espera]
    for a in base:                  # la estacion siempre viaja entre puestos pasando por 'espera' u 'home' (recto y alto)
        for b in paradas:
            assert tr.altura_minima(tr.articular(a, b)) >= c.z_min
            assert tr.altura_minima(tr.articular(b, a)) >= c.z_min
    # y los trayectos de la estación (siempre por "espera" u "home") llegan al punto de
    # aproximación sin bajar de él más de 5 mm
    for centro in (c.q_espera, c.q_home):
        for tipo, p in _usos(c):
            z_aprox = p.z + c.altura_agarre(tipo, p) + p.altura_aprox
            q = inversa(p.pose(c.altura_agarre(tipo, p), p.altura_aprox))
            for ida, vuelta in ((centro, q), (q, centro)):
                assert min(directa(x).z for _, x in tr.articular(ida, vuelta)) >= z_aprox - 0.005


def test_interpolar():
    trozo = [(0.0, (0.0, 0.0)), (0.1, (1.0, 2.0)), (0.2, (1.0, 4.0))]
    assert tr.interpolar(trozo, -1) == (0.0, 0.0)
    assert tr.interpolar(trozo, 0.05) == pytest.approx((0.5, 1.0))
    assert tr.interpolar(trozo, 0.15) == pytest.approx((1.0, 3.0))
    assert tr.interpolar(trozo, 9) == (1.0, 4.0)
