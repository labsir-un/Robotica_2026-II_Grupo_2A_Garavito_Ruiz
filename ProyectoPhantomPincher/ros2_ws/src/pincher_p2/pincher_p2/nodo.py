"""Nodo ROS 2 de la estación 2 (PhantomX Pincher P2).

Habla con el robot por la interfaz de ``pincher_control`` (guía 06), que es la misma en
Gazebo y en el robot real:

* ``/pincher/command`` (sensor_msgs/JointState, rad): posiciones objetivo; admite nombres parciales
* ``/joint_states``: posiciones medidas
* ``/pincher/profile_velocity`` (std_msgs/UInt32): velocidad del servo (opcional)
"""
import csv
import json
import queue
import threading
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32

from .buzon import Buzon
from .celda import Celda
from .cinematica import NOMBRES_BRAZO, NOMBRES_PINZA
from .secuencia import Estacion, Falla
from .trayectoria import interpolar

TOPICO_COMANDO = "/pincher/command"
TOPICO_VELOCIDAD = "/pincher/profile_velocity"
HZ_COMANDO = 50.0


class RobotROS:
    def __init__(self, node: Node, celda: Celda, simulacion: bool, velocidad_servo: int = 0):
        self.node, self.celda, self.simulacion = node, celda, simulacion
        self._js = {}
        self._t_js = 0.0
        self._cmd_pinza = None
        self.pub = node.create_publisher(JointState, TOPICO_COMANDO, 10)
        self.pub_vel = node.create_publisher(UInt32, TOPICO_VELOCIDAD, 10)
        node.create_subscription(JointState, "/joint_states", self._cb_js, 20)
        if velocidad_servo > 0:
            self.pub_vel.publish(UInt32(data=int(velocidad_servo)))

    def _cb_js(self, msg: JointState):
        self._js.update(zip(msg.name, msg.position))
        if NOMBRES_BRAZO[0] in msg.name:
            self._t_js = time.monotonic()

    def _leer(self, nombres, plazo=3.0):
        fin = time.monotonic() + plazo
        while time.monotonic() < fin:
            if all(n in self._js for n in nombres) and time.monotonic() - self._t_js < 0.5:
                return tuple(self._js[n] for n in nombres)
            time.sleep(0.02)
        raise Falla("PERDIDA_REFERENCIA", "no llegan /joint_states recientes")

    def q_actual(self):
        return self._leer(NOMBRES_BRAZO)

    def _publicar(self, nombres, posiciones):
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(nombres)
        msg.position = [float(v) for v in posiciones]
        self.pub.publish(msg)

    def mover(self, trozo):
        """Recorre el tramo publicando a 50 Hz y verifica la posición medida al terminar."""
        duracion = trozo[-1][0]
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            self._publicar(NOMBRES_BRAZO, interpolar(trozo, min(t, duracion)))
            if t >= duracion:
                break
            time.sleep(1.0 / HZ_COMANDO)
        objetivo = trozo[-1][1]
        seg = self.celda.cfg["seguridad"]
        tol = float(seg["tolerancia_q_rad"])
        tol_asentado = float(seg.get("tolerancia_asentada_rad", 0.15))
        plazo = float(seg.get("espera_asentamiento_s", 4.0))
        fin = time.monotonic() + plazo
        previo, t_previo = None, time.monotonic()
        self.detalle_error = ""
        while time.monotonic() < fin:
            q = self.q_actual()
            err = [abs(a - b) for a, b in zip(q, objetivo)]
            peor = max(err)
            self.detalle_error = "%s error %.3f rad" % (NOMBRES_BRAZO[err.index(peor)], peor)
            if peor <= tol:
                return True
            # Con control P y gravedad queda un error estacionario: se acepta si el brazo
            # ya no se mueve y el error es moderado.
            if previo is not None and time.monotonic() - t_previo >= 0.4:
                quieto = max(abs(a - b) for a, b in zip(q, previo)) < 0.003
                if quieto and peor <= tol_asentado:
                    return True
                previo, t_previo = q, time.monotonic()
            elif previo is None:
                previo, t_previo = q, time.monotonic()
            self._publicar(NOMBRES_BRAZO, objetivo)
            time.sleep(0.05)
        return False

    def pinza(self, posicion):
        self._cmd_pinza = posicion
        self._publicar(NOMBRES_PINZA, (posicion,))
        time.sleep(0.8)                      # asentamiento
        self._leer(NOMBRES_BRAZO)
        return True

    def posicion_pinza(self):
        if self.simulacion:
            # Sin contacto simulado se finge la pieza al cerrar
            if self._cmd_pinza >= self.celda.pinza_abierta():
                return self._cmd_pinza
            return self._cmd_pinza + float(self.celda.cfg["pinza"]["apriete_rad"])
        return self._leer(NOMBRES_PINZA)[0]


class LineaROS:
    CANALES = {"estado": "/linea/e2/estado", "alarma": "/linea/e2/alarma", "kit": "/linea/e2/kit",
               "solicitud": "/linea/e2/epson/solicitud", "registro": "/linea/e2/registro"}

    def __init__(self, node: Node, ruta_csv: Path):
        self.buzon = Buzon()
        self.pubs = {c: node.create_publisher(String, t, 10) for c, t in self.CANALES.items()}
        self.ultimo_estado = None
        self.csv = ruta_csv
        self.csv.parent.mkdir(parents=True, exist_ok=True)

    def publicar(self, canal, datos):
        texto = json.dumps(datos, ensure_ascii=False)
        if canal == "estado":
            self.ultimo_estado = texto
        if canal == "registro":
            nuevo = not self.csv.exists()
            with self.csv.open("a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if nuevo:
                    w.writerow(["t", "evento", "lote", "datos"])
                resto = {k: v for k, v in datos.items() if k not in ("t", "evento", "lote")}
                w.writerow([f"{datos['t']:.3f}", datos["evento"], datos["lote"], json.dumps(resto, ensure_ascii=False)])
        self.pubs[canal].publish(String(data=texto))

    def esperar(self, msg, ident, timeout):
        return self.buzon.esperar(msg, ident, timeout)

    def vaciar(self):
        self.buzon.vaciar()

    @staticmethod
    def reloj():
        return time.time()


class NodoEstacion2(Node):
    def __init__(self):
        super().__init__("estacion2_p2")
        defecto = str(Path(get_package_share_directory("pincher_p2")) / "config" / "estacion2.yaml")
        self.declare_parameter("config", defecto)
        self.declare_parameter("simulacion", True)
        self.declare_parameter("velocidad_servo", -1)
        self.declare_parameter("registro_csv", str(Path.home() / "pincher_p2_registro.csv"))
        with open(self.get_parameter("config").value, encoding="utf-8") as f:
            celda = Celda(yaml.safe_load(f))
        self.linea = LineaROS(self, Path(self.get_parameter("registro_csv").value))
        vel = int(self.get_parameter("velocidad_servo").value)
        if vel < 0:                      # -1: usar el valor del YAML
            vel = int(celda.cfg["seguridad"].get("velocidad_servo", 0))
        robot = RobotROS(self, celda, bool(self.get_parameter("simulacion").value), vel)
        self.estacion = Estacion(celda, robot, self.linea)
        self.cola = queue.Queue()
        self.create_subscription(String, "/linea/orden", self._cb_orden, 10)
        self.create_subscription(String, "/linea/e1/lote", self._cb_lote, 10)
        self.create_subscription(String, "/linea/e2/epson/respuesta", self._cb_epson, 10)
        self.create_timer(1.0, self._latido)
        threading.Thread(target=self._trabajador, daemon=True).start()
        self.get_logger().info("Estación 2 en IDLE. Enviar HOME para pasar a READY.")

    def _json(self, msg):
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict):
                return d
        except json.JSONDecodeError:
            pass
        self.get_logger().warning(f"Mensaje ignorado (no es un objeto JSON): {msg.data!r}")
        return None

    def _cb_orden(self, msg):
        d = self._json(msg)
        if not d:
            return
        cmd = d.get("cmd")
        if cmd == "STOP":
            self.estacion.stop()                  # inmediato, sin pasar por la cola
        elif cmd == "FIN":
            self.estacion.fin_suave()             # termina el kit y deja el brazo en HOME
        elif cmd in ("START", "HOME", "RESET"):
            if self.estacion.estado in ("RUN", "WAIT"):
                self.get_logger().warning(f"{cmd} ignorado: estación ocupada")
            else:
                self.cola.put(d)
        else:
            self.get_logger().warning(f"Orden desconocida: {cmd}")

    def _cb_lote(self, msg):
        d = self._json(msg)
        if d and not self.estacion.cargar_lote(d):
            self.get_logger().warning("Lote rechazado (estado ocupado o formato inválido)")

    def _cb_epson(self, msg):
        d = self._json(msg)
        if d and "msg" in d and "id" in d:
            self.linea.buzon.recibir(str(d["msg"]), str(d["id"]))

    def _latido(self):
        if self.linea.ultimo_estado:
            self.linea.pubs["estado"].publish(String(data=self.linea.ultimo_estado))
        else:
            self.estacion._estado(self.estacion.estado)

    def _trabajador(self):
        while rclpy.ok():
            try:
                d = self.cola.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if d["cmd"] == "START" and d.get("ciclo") is True:
                    ok = self.estacion.ciclo(str(d.get("receta", "")), int(d.get("max_kits", 0)))
                elif d["cmd"] == "START":
                    self.estacion.fin.clear()
                    ok = self.estacion.start(str(d.get("receta", "")))
                elif d["cmd"] == "HOME":
                    ok = self.estacion.home()
                else:
                    ok = self.estacion.reset(d.get("condicion_segura") is True)
                    if ok and d.get("luego_home") is True:      # RESET --seguro --home
                        ok = self.estacion.home()
                self.get_logger().info(f"{d['cmd']} -> {'ok' if ok else 'no ejecutado'} ({self.estacion.estado})")
            except Exception as e:      # cualquier error inesperado deja la estación en FAULT
                self.get_logger().error(f"Error ejecutando {d['cmd']}: {e!r}")
                self.estacion._fallar(Falla("PERDIDA_REFERENCIA", repr(e)))


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoEstacion2()
    ejecutor = MultiThreadedExecutor(num_threads=4)
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
