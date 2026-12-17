import math

from pincher_gazebo import mapeo as M


def test_brazo_pasa_directo():
    c = M.comandos(['waist', 'elbow'], [0.3, -0.5])
    assert c == {'waist': 0.3, 'elbow': -0.5}


def test_limite_150_grados():
    c = M.comandos(['shoulder'], [10.0])
    assert math.isclose(c['shoulder'], math.radians(150))


def test_pinza_mueve_los_dedos():
    c = M.comandos(['gripper'], [0.0])
    assert c['joint6'] == c['joint7'] == -0.0265
    c = M.comandos(['gripper'], [math.pi / 2])
    assert M.DEDO_MIN <= c['joint6'] <= M.DEDO_MAX


def test_ignora_nan_y_nombres_desconocidos():
    assert M.comandos(['waist', 'otro'], [float('nan'), 1.0]) == {}


def test_topicos():
    assert M.topico('waist') == '/pincher/gz/waist'
    assert set(M.TODAS) == {'waist', 'shoulder', 'elbow', 'wrist', 'gripper', 'joint6', 'joint7'}
