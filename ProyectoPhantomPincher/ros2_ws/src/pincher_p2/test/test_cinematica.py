import random
from math import cos, degrees, pi, radians, sin

import pytest

from pincher_p2 import cinematica as C
from pincher_p2.cinematica import (LIMITES, Pose, SinSolucion, autocolision, directa, inversa,
                                   inversa_todas, puntos)

# Referencia: con q = 0 el TCP está en (251,5 ; 0 ; 190,5) mm en tf link0 -> gripper_bar;
# la cadena DH coincide con pincher_lab5.kinematics (comprobado a 1e-16).


def test_pose_cero():
    d = directa((0, 0, 0, 0))
    assert (d.x, d.y, d.z) == pytest.approx((0.2515, 0.0, 0.1905), abs=2e-4)
    assert d.phi == pytest.approx(pi / 2)


def test_herramienta_hacia_abajo():
    # q2+q3+q4 = 90 grados: la herramienta apunta hacia abajo y phi = pi
    q = (0.3, 0.1, -0.2, pi / 2 - 0.1 + 0.2)
    assert directa(q).phi == pytest.approx(pi)
    muneca, tcp = puntos(q)[-2:]
    assert tcp[2] == pytest.approx(muneca[2] - C.L4, abs=1e-9)
    assert (tcp[0], tcp[1]) == pytest.approx((muneca[0], muneca[1]), abs=1e-9)


def test_el_tcp_cae_con_q_positivos():
    assert directa((0, 0.3, 0, 0)).z < directa((0, 0, 0, 0)).z


def test_giro_de_base():
    d = directa((pi / 2, 0, 0, 0))
    assert (d.x, d.y) == pytest.approx((0.0, 0.2515), abs=2e-4)


def test_inversa_reconstruye_la_pose():
    azar = random.Random(1)
    sin_solucion = 0
    for _ in range(3000):
        q = [azar.uniform(lo, hi) for lo, hi in LIMITES]
        objetivo = directa(q)
        radial = puntos(q)[-1][0] * cos(q[0]) + puntos(q)[-1][1] * sin(q[0])
        soluciones = inversa_todas(objetivo)
        if radial >= 0 and not autocolision(puntos(q)):
            assert soluciones, q
        else:                       # el TCP queda "detrás" del eje: la base mira al otro lado
            sin_solucion += not soluciones
        for s in soluciones:
            r = directa(s)
            assert (r.x, r.y, r.z) == pytest.approx((objetivo.x, objetivo.y, objetivo.z), abs=1e-7)
            assert abs((r.phi - objetivo.phi + pi) % (2 * pi) - pi) < 1e-7


def test_inversa_prefiere_codo_arriba():
    p = C.pose_polar(0.15, 20, 0.06, 180)
    q = inversa(p)
    assert directa(q).z == pytest.approx(0.06, abs=1e-9)
    todas = inversa_todas(p)
    assert q == todas[0] if len(todas) > 1 else True


def test_respeta_limites():
    assert all(lo <= v <= hi for v, (lo, hi) in zip(inversa(C.pose_polar(0.15, 20, 0.06, 180)), LIMITES))
    assert degrees(LIMITES[0][1]) == pytest.approx(120)


def test_fuera_de_alcance():
    with pytest.raises(SinSolucion):
        inversa(Pose(0.5, 0.0, 0.1, pi))


def test_pinza():
    assert C.pinza_de_dedo(-0.0265) == pytest.approx(0.0)
    assert C.pinza_de_dedo(C.DEDO_MIN) > C.PINZA_MAX      # el URDF limita antes por el ángulo
    assert C.PINZA_MIN == pytest.approx(-1.4375)


def test_autocolision_detecta_herramienta_contra_brazo_superior():
    q_plegada = (0.0, radians(27), radians(96), radians(90))
    assert autocolision(puntos(q_plegada))
    assert not autocolision(puntos((0, 0, 0, 0)))
    assert not autocolision(puntos((0, radians(25), radians(20), radians(-20))))


def test_inversa_descarta_soluciones_que_se_chocan():
    for q in ((0.3, radians(27), radians(96), radians(90)), (0.0, radians(25), radians(100), radians(100))):
        for s in inversa_todas(directa(q)):
            assert not autocolision(puntos(s))


def test_trayectoria_con_autocolision_se_detecta():
    from pincher_p2 import trayectoria as tr
    q0 = (0, 0, 0, 0)
    q1 = (0.0, radians(27), radians(96), radians(90))
    assert tr.autocolision_trayectoria(tr.articular(q0, q0)) is None
    assert tr.autocolision_trayectoria(tr.articular(q0, q1)) is not None
