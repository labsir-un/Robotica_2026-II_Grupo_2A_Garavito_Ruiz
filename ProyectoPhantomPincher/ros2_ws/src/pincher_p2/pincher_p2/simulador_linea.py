"""Imita a la estación 1 y al Epson para probar la estación 2 en solitario."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SimuladorLinea(Node):
    def __init__(self):
        super().__init__("simulador_linea")
        self.declare_parameter("falla_en_pieza", 0)  # n.º de pieza del kit en la que el "Epson" falla
        self.pub_lote = self.create_publisher(String, "/linea/e1/lote", 10)
        self.pub_resp = self.create_publisher(String, "/linea/e2/epson/respuesta", 10)
        self.create_subscription(String, "/linea/e2/epson/solicitud", self._cb, 10)
        self.n = 0
        self.libre = True
        self.create_timer(3.0, self._lote)
        self.create_subscription(String, "/linea/e2/estado", self._cb_estado, 10)
        self.estado = "IDLE"

    def _cb_estado(self, msg):
        self.estado = json.loads(msg.data).get("estado", "IDLE")

    def _lote(self):
        if self.estado in ("RUN", "WAIT"):
            return
        self.n += 1
        lote = {"lote": f"SIM{self.n:03d}", "estado": "CLASIFICADO",
                "piezas": {"union": 2, "codo": 2, "tee": 2, "tubo": 4}}
        self.pub_lote.publish(String(data=json.dumps(lote)))

    def _responder(self, retardo, msg, ident):
        def enviar():
            timer.cancel()
            self.destroy_timer(timer)
            self.pub_resp.publish(String(data=json.dumps({"msg": msg, "id": ident})))
            self.get_logger().info(f"Epson simulado: {msg} {ident}")
        timer = self.create_timer(retardo, enviar)

    def _cb(self, msg):
        d = json.loads(msg.data)
        ident = d["id"]
        if d["seq"] == self.get_parameter("falla_en_pieza").value:
            self._responder(0.5, "FALLA", ident)
        elif d["msg"] == "SOLICITUD":
            self._responder(0.5, "LIBRE", ident)
        elif d["msg"] == "ENTREGADA":
            self._responder(1.0, "RECIBIDA", ident)
            self._responder(2.0, "ZONA_LIBRE", ident)
            self._responder(3.0, "COLOCADA", ident)


def main(args=None):
    rclpy.init(args=args)
    nodo = SimuladorLinea()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
