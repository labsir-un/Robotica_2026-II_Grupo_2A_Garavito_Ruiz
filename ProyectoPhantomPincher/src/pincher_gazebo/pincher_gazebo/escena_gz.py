"""Nodo de la escena de la estación 2 en Gazebo.

Lo que hace (las piezas tienen física real):
  * Detecta el agarre: cuando llega un comando de pinza "cerrar" y el TCP está sobre una pieza,
    la centra, la suelda al gripper (DetachableJoint) y al abrir la pinza la suelta.
  * La etapa previa es una caja negra: con cada lote nuevo (/linea/e1/lote) las piezas ya separadas
    llegan a sus bandejas de entrada; cuando una cuna queda vacía y el brazo se aleja, pasa la siguiente.
  * Cuando el Epson acusa RECIBIDA, levanta la pieza de su placa de entrega y la deja en su nido; con
    KIT_LISTO (o un RESET) las piezas entregadas se reponen en la entrada y el ciclo puede repetirse sin fin.
  * Lee las poses reales de Gazebo: si algo empuja o tumba una pieza, la recoloca; y solo agarra lo
    que de verdad está al alcance de la pinza.

No depende del código de la estación: solo observa /pincher/command, /joint_states (vía tf) y los
mensajes de la línea, así que sirve igual con otra estación o con una orden manual.
Los movimientos de modelos se hacen con ``gz service .../set_pose``.
"""
import json
import queue
import subprocess
import threading
import time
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
from .poses import LectorPoses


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
        self.anterior = 'IDLE'
        self.avisado, self.t0 = False, time.monotonic()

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
        self.create_subscription(String, '/linea/e2/kit', self._cb_kit, 10)
        self.create_timer(0.25, self._rellenar)
        self.create_timer(2.0, self._asegurar_sueltas)
        self.create_timer(1.0, self._vigilar)
        self.lector = LectorPoses(self.mundo, list(self.escena.piezas), self._cb_poses)
        self.lector.start()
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
            estado = json.loads(msg.data).get('estado', 'IDLE')
            with self.lk:
                self.escena.estacion(estado)
        except (json.JSONDecodeError, AttributeError):
            return
        if estado == 'IDLE' and self.anterior != 'IDLE':        # RESET: lo entregado o caído vuelve al stock de reposición
            self._despues(6.0, self.escena.retirar_entregadas)
        self.anterior = estado

    def _cb_kit(self, msg):
        try:
            kit = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(kit, dict) and kit.get('estado') == 'KIT_LISTO':
            self.get_logger().info('KIT_LISTO: el Epson termina con las piezas del nido')
            self._despues(float(self.cfg['entrada']['retiro_nido_s']), self.escena.retirar_entregadas)

    def _despues(self, segundos, accion):
        t = threading.Timer(segundos, lambda: self._con(accion))
        t.daemon = True
        t.start()

    def _cb_poses(self, poses):
        with self.lk:
            self.escena.actualizar_poses(poses, time.monotonic())

    def _vigilar(self):
        if not self.lector.ultimo_mensaje and not self.avisado and time.monotonic() - self.t0 > 20.0:
            self.avisado = True
            self.get_logger().warning(
                f'No llegan poses de Gazebo: sin ellas no se recolocan piezas caidas. Compruebe con: '
                f'gz topic -e -t /world/{self.mundo}/dynamic_pose/info -n 1')
        self._con(self.escena.vigilar, self._tcp(), time.monotonic())

    def _cb_epson(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(d, dict) and d.get('msg') == 'RECIBIDA':
            self._con(self.escena.recibida)

    def _asegurar_sueltas(self):
        """Cada 2 s suelta toda pieza que no este en la pinza: ninguna debe seguir al brazo sin haber sido agarrada."""
        with self.lk:
            for o in self.escena.soltar_libres():
                self.pub[(o[1], 'detach')].publish(Empty())

    def _rellenar(self):
        self._con(self.escena.rellenar, self._tcp())

    # ------------------------------------------------------------------ salidas
    def _con(self, accion, *args):
        with self.lk:
            ordenes = accion(*args)
        self._ejecutar(ordenes)

    def _ejecutar(self, ordenes):
        for o in ordenes:
            if o[0] == 'detach':
                self.pub[(o[1], 'detach')].publish(Empty())
                self.get_logger().info(f'detach {o[1]}')
            else:                       # teleport y attach van en cola para que se cumplan en orden
                self.cola.put(o)

    def _trabajador(self):
        while True:
            o = self.cola.get()
            if o[0] == 'esperar':
                time.sleep(o[1])
                continue
            if o[0] == 'attach':
                time.sleep(0.3)          # deja que Gazebo aplique el set_pose anterior antes de soldar
                self.pub[(o[1], 'attach')].publish(Empty())
                self.get_logger().info(f'attach {o[1]}')
                continue
            _, modelo, x, y, z = o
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
        nodo.lector.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
