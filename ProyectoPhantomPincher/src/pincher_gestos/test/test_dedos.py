import itertools

import pytest

from mano_sintetica import mano
from pincher_gestos.dedos import abiertos, conteo, estado_desde_texto, patron

ASPECTO = 640 / 480
COMBINACIONES = list(itertools.product([False, True], repeat=5))


@pytest.mark.parametrize("giro", [0, 35, 90, 180, 270])
@pytest.mark.parametrize("espejo", [False, True])
def test_las_32_combinaciones_en_cualquier_orientacion(giro, espejo):
    for c in COMBINACIONES:
        assert abiertos(mano(c, giro, espejo), ASPECTO) == c, (c, giro, espejo)


def test_robusto_al_tamano_y_al_ruido():
    for escala in (0.5, 1.0, 2.0):
        for c in COMBINACIONES:
            assert abiertos(mano(c, 20, False, escala, ruido=0.002 * escala), ASPECTO) == c


def test_conteo_y_patron():
    est = (True, False, True, True, False)
    assert conteo(est) == 3 and patron(est) == "10110"


def test_exige_21_puntos():
    with pytest.raises(ValueError):
        abiertos([(0, 0)] * 20)


def test_gesto_escrito_a_mano():
    assert estado_desde_texto("2") == (False, True, True, False, False)
    assert estado_desde_texto("5") == (True,) * 5
    assert estado_desde_texto("0") == (False,) * 5
    assert estado_desde_texto("10000") == (True, False, False, False, False)
    assert estado_desde_texto("ninguna") is None
    with pytest.raises(ValueError):
        estado_desde_texto("7")


def test_imagen_anotada_no_falla_con_ni_sin_mano():
    cv2 = pytest.importorskip("cv2")
    import numpy as np
    from pincher_gestos.dibujo import anotar
    base = np.zeros((480, 640, 3), np.uint8)
    est = (True, True, False, False, False)
    out = anotar(base.copy(), mano(est), est, 0.5, "START E1", "HOME")
    assert out.shape == base.shape and out.any()
    assert anotar(base.copy(), [], None, 0.0).any()
