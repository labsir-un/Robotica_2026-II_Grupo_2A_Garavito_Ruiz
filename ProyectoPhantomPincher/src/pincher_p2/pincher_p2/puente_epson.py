"""Puente TCP entre los tópicos de la estación 2 y el controlador Epson (servidor).

El Epson se conecta como cliente (OpenNet #201 As Client). Solo se admite una
conexión, y opcionalmente solo desde la IP indicada en ``ip_epson``.
"""
import json
import socket
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .protocolo_tcp import Ensamblador, codificar, decodificar


class PuenteEpson(Node):
    def __init__(self):
        super().__init__("puente_epson")
        self.declare_parameter("direccion", "0.0.0.0")   # mejor: la IP del PC en la red de la celda
        self.declare_parameter("puerto", 2001)
        self.declare_parameter("ip_epson", "")           # vacío = cualquiera
        self.conn = None
        self.candado = threading.Lock()
        self.pub = self.create_publisher(String, "/linea/e2/epson/respuesta", 10)
        self.create_subscription(String, "/linea/e2/epson/solicitud", self._cb, 10)
        self.srv = socket.create_server(
            (self.get_parameter("direccion").value, int(self.get_parameter("puerto").value)))
        threading.Thread(target=self._servir, daemon=True).start()

    def _cb(self, msg):
        try:
            trama = codificar(json.loads(msg.data)).encode("ascii")
        except (ValueError, KeyError) as e:
            self.get_logger().error(f"solicitud inválida: {e}")
            return
        with self.candado:
            if self.conn is None:
                self.get_logger().error("Epson no conectado: la estación vencerá su plazo")
                return
            try:
                self.conn.sendall(trama)
            except OSError as e:
                self.get_logger().error(f"error enviando al Epson: {e}")

    def _servir(self):
        permitida = self.get_parameter("ip_epson").value
        while rclpy.ok():
            conn, (ip, _) = self.srv.accept()
            if permitida and ip != permitida:
                self.get_logger().warning(f"conexión rechazada desde {ip}")
                conn.close()
                continue
            self.get_logger().info(f"Epson conectado desde {ip}")
            with self.candado:
                self.conn = conn
            lineas = Ensamblador()
            try:
                while datos := conn.recv(256):
                    for linea in lineas.agregar(datos):
                        resp = decodificar(linea)
                        if resp:
                            self.pub.publish(String(data=json.dumps(resp)))
                        else:
                            self.get_logger().warning(f"línea ignorada: {linea!r}")
            except OSError as e:
                self.get_logger().warning(f"conexión perdida: {e}")
            with self.candado:
                self.conn = None
            conn.close()


def main(args=None):
    rclpy.init(args=args)
    nodo = PuenteEpson()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
