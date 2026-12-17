"""Revisa el modelo de Gazebo generado (necesita el paquete python 'xacro')."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from pincher_gazebo import mapeo

xacro = pytest.importorskip('xacro')
RUTA = Path(__file__).resolve().parent.parent / 'urdf' / 'pincher_gz.urdf.xacro'


@pytest.fixture(scope='module')
def robot():
    doc = xacro.process_file(str(RUTA), mappings={'use_meshes': 'false'})
    return ET.fromstring(doc.toxml())


def test_todos_los_enlaces_tienen_inercia(robot):
    for l in robot.findall('link'):
        if l.get('name') != 'world':
            assert l.find('inertial') is not None, l.get('name')


def test_sin_mimic(robot):
    assert robot.find('.//mimic') is None


def test_un_controlador_por_articulacion_comandada(robot):
    plugins = [p for p in robot.iter('plugin') if 'joint-position' in p.get('filename')]
    juntas = {p.find('joint_name').text for p in plugins}
    topicos = {p.find('topic').text for p in plugins}
    assert juntas == set(mapeo.TODAS)
    assert topicos == {mapeo.topico(j) for j in mapeo.TODAS}


def test_las_articulaciones_existen_en_el_urdf(robot):
    nombres = {j.get('name') for j in robot.findall('joint')}
    assert set(mapeo.TODAS) <= nombres


def test_limites_de_dedos_coinciden_con_el_mapeo(robot):
    j6 = [j for j in robot.findall('joint') if j.get('name') == 'joint6'][0]
    lim = j6.find('limit')
    assert float(lim.get('lower')) == mapeo.DEDO_MIN and float(lim.get('upper')) == mapeo.DEDO_MAX


def test_las_piezas_no_arrancan_soldadas_a_la_pinza():
    """Con escena:=true cada DetachableJoint debe empezar suelto (initial_attach=false);
    si no, Gazebo suelda todas las piezas a link4 al arrancar y se mueven con el robot."""
    doc = xacro.process_file(str(RUTA), mappings={'use_meshes': 'false', 'escena': 'true'})
    raiz = ET.fromstring(doc.toxml())
    soldaduras = [p for p in raiz.iter('plugin') if 'detachable-joint' in p.get('filename')]
    assert len(soldaduras) == 10
    for p in soldaduras:
        assert p.find('initial_attach').text.strip() == 'false', p.find('child_model').text
