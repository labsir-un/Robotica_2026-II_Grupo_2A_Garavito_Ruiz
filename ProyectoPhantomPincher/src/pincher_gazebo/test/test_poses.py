from pincher_gazebo.poses import AnalizadorPoses, LectorPoses

TEXTO = '''header {
  stamp {
    sec: 3
  }
}
pose {
  name: "pieza_union"
  id: 44
  position {
    x: 0.1175
    z: 0.041
  }
  orientation {
    w: 1
  }
}
pose {
  name: "cuerpo"
  position {
    y: -2
  }
}
pose {
  name: "pieza_tubo1"
  position {
    x: -1.5e-05
    y: 0.2
    z: 0.05
  }
  orientation {
    x: 0.5
    w: 0.5
  }
}
'''


def test_el_analizador_lee_las_poses_y_completa_los_ceros():
    a = AnalizadorPoses()
    r = [x for x in map(a.linea, TEXTO.splitlines()) if x]
    assert r[0] == ('pieza_union', (0.1175, 0.0, 0.041, 0.0, 0.0, 0.0, 1.0))
    assert r[2] == ('pieza_tubo1', (-1.5e-05, 0.2, 0.05, 0.5, 0.0, 0.0, 0.5))


def test_el_lector_filtra_las_piezas_y_las_entrega():
    recibido = []
    lector = LectorPoses("x", ["pieza_union", "pieza_tubo1"], recibido.append, periodo_s=0.0)
    lector._leer(iter((TEXTO * 3).splitlines()))
    assert recibido and set(recibido[0]) <= {"pieza_union", "pieza_tubo1"} and "cuerpo" not in recibido[0]
