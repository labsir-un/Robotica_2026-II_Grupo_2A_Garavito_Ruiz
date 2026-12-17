"""Nodo de la escena de la estación 2 en Gazebo.

Lo que hace:
  * Detecta el agarre: cuando llega un comando de pinza "cerrar" y el TCP está sobre una pieza,
    la suelda al gripper (DetachableJoint); al abrir la pinza la suelta.
  * Cuando llega un lote nuevo (/linea/e1/lote) deja las piezas en sus cunas.
  * Rellena la cuna de tubos con los de reserva cuando el brazo se aleja.
  * Cuando el Epson acusa RECIBIDA, lleva la pieza a su nido.

No depende del código de la estación: solo observa /pincher/command, /joint_states (vía tf) y los
mensajes de la línea, así que sirve igual con otra estación o con una orden manual.
Los movimientos de modelos se hacen con ``gz service .../set_pose``.
"""
import json
import queue
import subprocess
import threading
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from .escena import Escena


def comando_set_pose(mundo, modelo, x, y, z):
    req = (f'name: "{modelo}" position {{x: {x:.5f} y: {y:.5f} z: {z:.5f}}} '
           'orientation {x: 0 y: 0 z: 0 w: 1}')
    return ['gz', 'service', '-s', f'/world/{mundo}/set_pose', '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req]


class EscenaGz(Node):
    def __init__(self):
        super().__init__('escena_gz')
        ruta = Path(get_package_share_directory('pincher_gazebo')) / 'config' / 'escena.yaml'
        self.declare_parameter('config', str(ruta))
        cfg = yaml.safe_load(Path(self.get_parameter('config').value).read_text(encoding='utf-8'))
        self.cfg, self.escena = cfg, Escena(cfg)
        self.mundo = cfg['mundo']
        self.cola = queue.Queue()
        self.lk = threading.RLock()       # la escena se toca desde el ejecutor y desde el temporizador
        self.cerrar_timer = None

        self.pub = {}
        for m in self.escena.piezas:
            self.pub[(m, 'attach')] = self.create_publisher(Empty, f'/pincher/{m}/attach', 10)
            self.pub[(m, 'detach')] = self.create_publisher(Empty, f'/pincher/{m}/detach', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(JointState, '/pincher/command', self._cb_comando, 20)
        self.create_subscription(String, '/linea/e1/lote', self._cb_lote, 10)
        self.create_subscription(String, '/linea/e2/estado', self._cb_estado, 10)
        self.create_subscription(String, '/linea/e2/epson/respuesta', self._cb_epson, 10)
        self.create_timer(0.25, self._rellenar)
        threading.Thread(target=self._trabajador, daemon=True).start()
        self.get_logger().info('Escena de la estación 2 lista (piezas: %s)' % ', '.join(self.escena.piezas))

    # ------------------------------------------------------------------ entradas
    def _tcp(self):
        try:
            t = self.tf.lookup_transform('world', self.cfg['agarre']['marco_tcp'], Time(),
                                         timeout=Duration(seconds=0.2)).transform.translation
            return t.x, t.y, t.z
        except Exception as e:      # tf aún sin datos
            self.get_logger().debug(f'sin tf: {e}')
            return None

    def _cb_comando(self, msg):
        if 'gripper' not in msg.name:
            return
        valor = msg.position[list(msg.name).index('gripper')]
        if valor < self.cfg['agarre']['gripper_cerrado_bajo_rad']:
            if self.cerrar_timer is None:
                self.cerrar_timer = threading.Timer(self.cfg['agarre']['espera_cierre_s'], self._cerrar)
                self.cerrar_timer.start()
        else:
            if self.cerrar_timer is not None:
                self.cerrar_timer.cancel()
                self.cerrar_timer = None
            self._con(self.escena.abrir, self._tcp())

    def _cerrar(self):
        self.cerrar_timer = None
        self._con(self.escena.cerrar, self._tcp())

    def _cb_lote(self, msg):
        try:
            lote = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(lote, dict) and lote.get('estado') == 'CLASIFICADO':
            self._con(self.escena.nuevo_lote, lote)

    def _cb_estado(self, msg):
        try:
            with self.lk:
                self.escena.estacion(json.loads(msg.data).get('estado', 'IDLE'))
        except (json.JSONDecodeError, AttributeError):
            pass

    def _cb_epson(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(d, dict) and d.get('msg') == 'RECIBIDA':
            self._con(self.escena.recibida)

    def _rellenar(self):
        self._con(self.escena.rellenar, self._tcp())

    # ------------------------------------------------------------------ salidas
    def _con(self, accion, *args):
        with self.lk:
            ordenes = accion(*args)
        self._ejecutar(ordenes)

    def _ejecutar(self, ordenes):
        for o in ordenes:
            if o[0] in ('attach', 'detach'):
                self.pub[(o[1], o[0])].publish(Empty())
                self.get_logger().info(f'{o[0]} {o[1]}')
            else:
                self.cola.put(o)

    def _trabajador(self):
        while True:
            _, modelo, x, y, z = self.cola.get()
            try:
                r = subprocess.run(comando_set_pose(self.mundo, modelo, x, y, z), capture_output=True,
                                   text=True, timeout=5)
                if r.returncode != 0 or 'false' in r.stdout:
                    self.get_logger().warning(f'set_pose {modelo}: {r.stdout.strip()} {r.stderr.strip()}')
            except (OSError, subprocess.TimeoutExpired) as e:
                self.get_logger().warning(f'set_pose {modelo} falló: {e}')


def main(args=None):
    rclpy.init(args=args)
    nodo = EscenaGz()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
