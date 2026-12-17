"""Nodo de gestos: cuenta los dedos de la mano y publica la orden correspondiente en /linea/orden.

    ros2 launch pincher_gestos gestos.launch.py fuente:=0                      # webcam
    ros2 launch pincher_gestos gestos.launch.py fuente:=http://IP:4747/video   # celular
    ros2 launch pincher_gestos gestos.launch.py fuente:=ninguno                # sin cámara (tópico)
    firefox http://localhost:8090                                              # ver la detección (fluido)
    ros2 run rqt_image_view rqt_image_view /gestos/imagen                      # o por ROS
    ros2 topic pub --once /gestos/simulado std_msgs/String "{data: '2'}"       # gesto escrito a mano

Arquitectura: un hilo captura y detecta lo más rápido que pueda (``fps_max``), y un temporizador de ROS
(``ciclo_hz``) interpreta el último resultado, publica órdenes e imagen (``fps_imagen``). Así la detección,
la imagen y las órdenes no se esperan entre sí, y un fallo de la cámara o del modelo nunca tumba el nodo.
Con ``enviar:=false`` solo informa qué orden enviaría (ensayo). No sustituye el paro de emergencia físico.
"""
import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .decision import Interprete, reglas_desde_config
from .dedos import NOMBRES, abiertos, conteo, estado_desde_texto, patron

VIGENCIA_S = 1.0        # un resultado de detección más viejo que esto cuenta como "sin mano"
INFORME_S = 5.0         # cada cuánto se escribe en el log la velocidad de cámara y detección


def describir(clave):
    tipo, valor = clave.split(":")
    if tipo == "conteo":
        return f"{valor} dedo{'s' if valor != '1' else ''}"
    return "solo " + ", ".join(n for n, v in zip(NOMBRES, valor) if v == "1") if valor.count("1") == 1 \
        else "dedos " + ", ".join(n for n, v in zip(NOMBRES, valor) if v == "1")


class NodoGestos(Node):
    def __init__(self):
        super().__init__("gestos")
        ruta = Path(get_package_share_directory("pincher_gestos")) / "config" / "gestos.yaml"
        for nombre, valor in (("config", str(ruta)), ("fuente", "0"), ("modelo", ""), ("ciclo_hz", 30.0),
                              ("fps_max", 30.0), ("fps_imagen", 15.0), ("ancho_max", 480), ("video", True),
                              ("puerto_web", 8090), ("mostrar", False), ("publicar_imagen", True),
                              ("enviar", True), ("bucle", True), ("max_manos", 1), ("confianza", 0.6)):
            # fuente admite entero (-p fuente:=0) o texto: se normaliza a str
            self.declare_parameter(nombre, valor, ParameterDescriptor(dynamic_typing=nombre == "fuente"))
        p = lambda n: str(self.get_parameter(n).value) if n == "fuente" else self.get_parameter(n).value
        cfg = yaml.safe_load(Path(p("config")).read_text(encoding="utf-8"))
        self.interprete = Interprete(reglas_desde_config(cfg), float(cfg.get("enfriamiento_s", 2.0)),
                                     float(cfg.get("tolerancia_s", 0.25)))
        self.enviar = bool(p("enviar"))
        self.mostrar = bool(p("mostrar"))
        self.simulado = None          # gesto escrito a mano (tópico /gestos/simulado)
        self.hay_simulado = False
        self.fuente = self.detector = self.visor = None
        self._vivo = True
        self._res = None              # último resultado del hilo de detección
        self._lk = threading.Lock()
        self._n_img, self._t_img = 0, 0.0
        self._stats = {"cam": 0.0, "det": 0.0, "ms": 0.0}
        self._t_informe = time.monotonic()
        self._periodo_det = 1.0 / max(float(p("fps_max")), 1.0)
        self._periodo_img = 1.0 / max(float(p("fps_imagen")), 0.5)
        self._ancho_max = int(p("ancho_max"))
        if str(p("fuente")).strip().lower() not in ("ninguno", "ninguna", "none", ""):
            from .detector import DetectorManos
            from .fuentes import Fuente
            self.fuente = Fuente(p("fuente"), bool(p("bucle")))
            self.detector = DetectorManos(p("modelo") or None, int(p("max_manos")), float(p("confianza")),
                                          video=bool(p("video")))
            if int(p("puerto_web")) > 0:
                try:
                    from .visor_web import VisorWeb
                    self.visor = VisorWeb(int(p("puerto_web")))
                except OSError as e:
                    self.get_logger().warning(f"visor web no disponible (puerto {p('puerto_web')} ocupado): {e}")
        self.pub_orden = self.create_publisher(String, "/linea/orden", 10)
        self.pub_estado = self.create_publisher(String, "/gestos/estado", 10)
        self.pub_imagen = self.create_publisher(Image, "/gestos/imagen", 1) if p("publicar_imagen") else None
        self.ultima_orden, self.t_orden = "", 0.0
        self.create_subscription(String, "/gestos/simulado", self._cb_simulado, 10)
        self.create_timer(1.0 / float(p("ciclo_hz")), self._ciclo)
        if self.fuente is not None:
            self._hilo = threading.Thread(target=self._detectar_siempre, daemon=True)
            self._hilo.start()
        self.get_logger().info(
            f"Gestos listo (fuente={p('fuente')}, {'enviando órdenes' if self.enviar else 'ENSAYO: no se publica nada'})."
            + (f" Imagen en http://localhost:{self.visor.puerto}" if self.visor else ""))
        for k, r in self.interprete.reglas.items():
            self.get_logger().info(f"  {describir(k):<22} -> {r.orden['cmd']}"
                                   + (f" {r.orden['receta']}" if "receta" in r.orden else "")
                                   + (" --seguro --home" if r.orden["cmd"] == "RESET" else "")
                                   + f"   (mantener {r.retencion_s:g} s)")

    # ------------------------------------------------------------------ hilo de detección
    def _reducir(self, frame):
        alto, ancho = frame.shape[:2]
        if self._ancho_max and ancho > self._ancho_max:
            import cv2
            frame = cv2.resize(frame, (self._ancho_max, int(alto * self._ancho_max / ancho)),
                               interpolation=cv2.INTER_AREA)
        return frame

    def _detectar_siempre(self):
        n, ema_det, ema_ms, ultimo = 0, 0.0, 0.0, 0.0
        while self._vivo:
            t_ini = time.monotonic()
            try:
                frame = self.fuente.esperar_nuevo(0.5)
                if frame is not None:
                    frame = self._reducir(frame)
                    t0 = time.monotonic()
                    manos = self.detector.detectar(frame)
                    ms = (time.monotonic() - t0) * 1000.0
                    ahora = time.monotonic()
                    if ultimo:
                        ema_det = 0.8 * ema_det + 0.2 / max(ahora - ultimo, 1e-3)
                    ema_ms, ultimo, n = (ms if not n else 0.8 * ema_ms + 0.2 * ms), ahora, n + 1
                    if manos:
                        pts, lado = manos[0]
                        estado = abiertos(pts, frame.shape[1] / frame.shape[0])
                    else:
                        pts, lado, estado = [], "", None
                    with self._lk:
                        self._res = SimpleNamespace(n=n, t=ahora, estado=estado, lado=lado, pts=pts, frame=frame)
                        self._stats = {"cam": self.fuente.fps, "det": ema_det, "ms": ema_ms}
                elif self._res is not None:
                    with self._lk:               # sin fotogramas nuevos: el resultado envejece y caduca solo
                        self._stats["cam"] = self.fuente.fps
            except Exception as e:               # cámara o modelo: se informa y se reintenta, nunca se cae
                self.get_logger().error(f"detección: {e!r}", throttle_duration_sec=5.0)
                time.sleep(0.3)
            resto = self._periodo_det - (time.monotonic() - t_ini)
            if resto > 0:
                time.sleep(resto)

    def _cb_simulado(self, msg):
        try:
            self.simulado = estado_desde_texto(msg.data)
            self.hay_simulado = True
            self.get_logger().info(f"gesto simulado: {msg.data!r}")
        except ValueError as e:
            self.get_logger().warning(str(e))

    def _estado_actual(self, t):
        """(estado, mano, imagen) vigente; el gesto simulado tiene prioridad si existe."""
        if self.hay_simulado:
            return self.simulado, "simulada", None
        with self._lk:
            r = self._res
        if r is None or t - r.t > VIGENCIA_S:
            return None, "", None
        return r.estado, r.lado, r

    def _ciclo(self):
        try:
            self._ciclo_seguro()
        except Exception as e:      # ninguna falla del ciclo debe apagar el nodo
            self.get_logger().error(f"ciclo de gestos: {e!r}", throttle_duration_sec=5.0)

    def _ciclo_seguro(self):
        t = time.monotonic()
        estado, lado, r = self._estado_actual(t)
        orden = self.interprete.actualizar(t, estado)
        with self._lk:
            st = dict(self._stats)
        self.pub_estado.publish(String(data=json.dumps({
            "mano": lado, "dedos": None if estado is None else conteo(estado),
            "patron": None if estado is None else patron(estado),
            "regla": self.interprete.candidata, "progreso": round(self.interprete.progreso(t), 2),
            "fps_camara": round(st["cam"], 1), "fps_deteccion": round(st["det"], 1),
            "ms_deteccion": round(st["ms"], 1)})))
        if orden:
            self.get_logger().info(f"gesto {patron(estado)} -> {orden}" + ("" if self.enviar else "  (ensayo, no enviada)"))
            if self.enviar:
                self.pub_orden.publish(String(data=json.dumps(orden)))
            self.ultima_orden = orden["cmd"] + (" " + orden["receta"] if "receta" in orden else "")
            self.t_orden = t
        if r is not None and r.n != self._n_img and t - self._t_img >= self._periodo_img \
                and (self.mostrar or self.pub_imagen is not None or self.visor is not None):
            self._n_img, self._t_img = r.n, t
            self._mostrar((r.frame.copy(), r.pts), estado, t)
        if self.fuente is not None and t - self._t_informe >= INFORME_S:
            self._t_informe = t
            self.get_logger().info(f"cámara {st['cam']:.1f} fps | detección {st['det']:.1f} fps ({st['ms']:.0f} ms por fotograma)")

    def _mostrar(self, imagen, estado, t):
        """Anota la imagen; la publica en /gestos/imagen y, si se pide, la muestra en una ventana."""
        try:
            from .dibujo import anotar
            frame, pts = imagen if isinstance(imagen, tuple) else (imagen, [])
            regla = self.interprete.reglas.get(self.interprete.candidata)
            texto = f"{regla.orden['cmd']}{' ' + regla.orden['receta'] if 'receta' in regla.orden else ''}" if regla else None
            enviada = self.ultima_orden if t - self.t_orden < 2.0 else None
            frame = anotar(frame, pts, estado, self.interprete.progreso(t), texto, enviada)
            if self.pub_imagen is not None:
                m = Image()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = "camara"
                m.height, m.width = frame.shape[:2]
                m.encoding, m.is_bigendian, m.step = "bgr8", 0, frame.shape[1] * 3
                m.data = frame.tobytes()
                self.pub_imagen.publish(m)
            if self.visor is not None:
                import cv2
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    self.visor.publicar(jpg.tobytes())
            if self.mostrar:
                import cv2
                cv2.imshow("gestos", frame)
                cv2.waitKey(1)
        except Exception as e:      # sin pantalla o sin cv2: se apaga la ventana y se sigue
            self.get_logger().warning(f"no se pudo anotar o mostrar la imagen: {e}", throttle_duration_sec=10.0)
            self.mostrar = False

    def cerrar(self):
        self._vivo = False
        if getattr(self, "_hilo", None) is not None:
            self._hilo.join(timeout=3.0)
        if self.visor:
            self.visor.cerrar()
        if self.fuente:
            self.fuente.cerrar()
        if self.detector and not (getattr(self, "_hilo", None) and self._hilo.is_alive()):
            self.detector.cerrar()


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoGestos()
    try:
        while rclpy.ok():
            try:
                rclpy.spin(nodo)
                break
            except KeyboardInterrupt:
                break
            except Exception as e:          # un callback con error no debe apagar el nodo
                nodo.get_logger().error(f"error en el nodo, se continúa: {e!r}")
                time.sleep(0.2)
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
