#!/usr/bin/env python3
"""
move_turtle.py
==============
Laboratorio No. 04 - Robótica 2026-II - Universidad Nacional de Colombia
Intro a ROS 2 Lyrical Luth - Turtlesim

Integrantes:
    - Marbel Alexandra Garavito Cordero
    - David Felipe Ruiz Reyes

Nodo propio que controla a ``turtle1`` desde el teclado, SIN usar
``turtle_teleop_key``. Lee las teclas directamente de la terminal y
publica comandos de velocidad (geometry_msgs/Twist) en /turtle1/cmd_vel.

Mapa de teclas
--------------
    Flechas ↑ ↓ ← →   Control manual (avanzar, retroceder, girar izq./der.)
    s                 Dibujar un cuadrado
    t                 Dibujar un triángulo equilátero
    r                 Reiniciar la posición de la tortuga (centro) y limpiar
    p                 Activar / desactivar el lápiz
    a                 Activar / desactivar la trayectoria automática
                      (recorre la ventana sin salirse de los límites)
    q                 Detener completamente la tortuga
    m g c d f         Dibujar las letras M, G, C, D, F (mayúscula o minúscula)
    Shift+A, Shift+R  Dibujar las letras A y R (en minúscula son acciones)
    Ctrl+C            Salir del programa

Iniciales del equipo:
    Marbel Alexandra Garavito Cordero -> M, A, G, C
    David Felipe Ruiz Reyes           -> D, F, R

Arquitectura
------------
    Publica:      /turtle1/cmd_vel        (geometry_msgs/msg/Twist)
    Se suscribe:  /turtle1/pose           (turtlesim_msgs/msg/Pose)
    Servicios:    /turtle1/set_pen        (turtlesim_msgs/srv/SetPen)
                  /turtle1/teleport_absolute (turtlesim_msgs/srv/TeleportAbsolute)
                  /clear                  (std_srvs/srv/Empty)

Diseño no bloqueante
--------------------
Ninguna función usa ``time.sleep`` ni bucles largos. Las figuras y letras se
convierten en una *cola de segmentos* (moverse con cierta velocidad durante
cierto tiempo, ir a un punto, cambiar el lápiz, teletransportarse...). Un timer
de 100 Hz ejecuta un pedacito de esa cola en cada ciclo, así el nodo siempre
sigue atendiendo el teclado, la pose y los servicios.
"""

import math
import os
import select
import sys
import termios
import threading
import tty
from collections import deque
from queue import Empty as QueueEmpty
from queue import Queue

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import SetPen, TeleportAbsolute

# ---------------------------------------------------------------------------
# Constantes de configuración
# ---------------------------------------------------------------------------
WORLD_MAX = 11.08          # tamaño del mundo de turtlesim (0 .. 11.08)
CENTER = 5.544445          # posición inicial de turtle1
TICK = 0.01                # periodo del timer principal [s] (100 Hz)

# Control manual
MANUAL_LINEAR = 2.0        # velocidad lineal con ↑ / ↓ [unidades/s]
MANUAL_ANGULAR = 2.0       # velocidad angular con ← / → [rad/s]
MANUAL_HOLD = 0.25         # tiempo que dura cada pulsación [s]

# Lápiz por defecto (color y grosor)
PEN_R, PEN_G, PEN_B, PEN_WIDTH = 255, 255, 255, 3

# Controlador "ir a un punto" (usado para las letras)
GOTO_LIN_MAX = 1.5         # velocidad lineal máxima [unidades/s]
GOTO_ANG_MAX = 2.0         # velocidad angular máxima [rad/s]
GOTO_TOL = 0.03            # tolerancia de posición [unidades]
HEADING_TOL = 0.01         # tolerancia de orientación [rad]
SEGMENT_TIMEOUT = 15.0     # tiempo máximo por segmento (manejo de errores) [s]

# Trayectoria automática (tecla a)
AUTO_MARGIN = 1.5          # distancia a la pared en la que empieza a girar
AUTO_SPEED = 2.0           # velocidad lineal en zona segura

# Tamaño de las letras (caja de LETTER_W x LETTER_H)
LETTER_W = 1.6
LETTER_H = 2.0


# ---------------------------------------------------------------------------
# Funciones auxiliares
# ---------------------------------------------------------------------------
def normalize_angle(angle):
    """Lleva un ángulo al rango [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    """Limita ``value`` al intervalo [low, high]."""
    return max(low, min(high, value))


def arc_points(cx, cy, rx, ry, a0_deg, a1_deg, n=12):
    """Puntos de un arco de elipse con centro (cx, cy) y radios (rx, ry),
    desde a0_deg hasta a1_deg (grados). Sirve para las letras curvas."""
    points = []
    for i in range(n + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / n)
        points.append((cx + rx * math.cos(a), cy + ry * math.sin(a)))
    return points


# ---------------------------------------------------------------------------
# Definición de las letras
# ---------------------------------------------------------------------------
# Cada letra es una lista de "trazos". Cada trazo es una lista de puntos
# (x, y) en coordenadas locales: (0, 0) es la esquina inferior izquierda de
# la letra, x hacia la derecha, y hacia arriba. Entre trazos el lápiz se
# levanta. La tortuga recorre los puntos con el controlador "ir a un punto".
LETTER_STROKES = {
    # M: Marbel
    'M': [[(0.0, 0.0), (0.0, 2.0), (0.7, 0.8), (1.4, 2.0), (1.4, 0.0)]],
    # A: Alexandra (dos trazos: la "V" invertida y la barra horizontal)
    'A': [[(0.0, 0.0), (0.7, 2.0), (1.4, 0.0)],
          [(0.35, 1.0), (1.05, 1.0)]],
    # G: Garavito (arco + gancho)
    'G': [arc_points(0.8, 1.0, 0.8, 1.0, 50, 330)
          + [(1.49, 1.0), (0.9, 1.0)]],
    # C: Cordero (arco abierto a la derecha)
    'C': [arc_points(0.8, 1.0, 0.8, 1.0, 50, 310)],
    # D: David (palo vertical + medio óvalo)
    'D': [[(0.0, 0.0), (0.0, 2.0), (0.6, 2.0)]
          + arc_points(0.6, 1.0, 0.8, 1.0, 90, -90)[1:]
          + [(0.0, 0.0)]],
    # F: Felipe (palo, techo y barra media)
    'F': [[(1.3, 2.0), (0.0, 2.0), (0.0, 0.0)],
          [(0.0, 1.1), (1.0, 1.1)]],
    # R: Ruiz, Reyes (palo + "barriga" + pierna diagonal)
    'R': [[(0.0, 0.0), (0.0, 2.0), (0.7, 2.0)]
          + arc_points(0.7, 1.5, 0.6, 0.5, 90, -90)[1:]
          + [(0.0, 1.0)],
          [(0.6, 1.0), (1.3, 0.0)]],
}


# ---------------------------------------------------------------------------
# Lectura del teclado (hilo aparte para no bloquear el nodo)
# ---------------------------------------------------------------------------
ARROW_CODES = {b'A': 'UP', b'B': 'DOWN', b'C': 'RIGHT', b'D': 'LEFT'}


def parse_keys(data):
    """Convierte los bytes leídos de la terminal en una lista de teclas.
    Las flechas llegan como secuencias de escape: ESC [ A/B/C/D."""
    keys = []
    i = 0
    while i < len(data):
        byte = data[i:i + 1]
        if byte == b'\x1b' and i + 2 < len(data) and data[i + 1:i + 2] in (b'[', b'O'):
            code = data[i + 2:i + 3]
            if code in ARROW_CODES:
                keys.append(ARROW_CODES[code])
            i += 3
            continue
        if byte != b'\x1b':
            try:
                keys.append(byte.decode())
            except UnicodeDecodeError:
                pass
        i += 1
    return keys


class KeyboardReader(threading.Thread):
    """Hilo que lee la terminal sin bloquear y deja las teclas en una cola.
    El nodo las consume desde su timer (patrón productor/consumidor)."""

    def __init__(self, fd, out_queue):
        super().__init__(daemon=True)
        self.fd = fd
        self.out_queue = out_queue
        self._stop_event = threading.Event()

    def run(self):
        while not self._stop_event.is_set():
            ready, _, _ = select.select([self.fd], [], [], 0.1)
            if not ready:
                continue
            data = os.read(self.fd, 32)
            for key in parse_keys(data):
                self.out_queue.put(key)

    def stop(self):
        self._stop_event.set()


# ---------------------------------------------------------------------------
# Nodo principal
# ---------------------------------------------------------------------------
class TurtleController(Node):
    """Controla a turtle1 con el teclado y ejecuta figuras, letras y una
    trayectoria automática de forma no bloqueante."""

    def __init__(self):
        super().__init__('turtle_controller')

        # --- Publicador y suscriptor ---
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose = None
        self.create_subscription(Pose, '/turtle1/pose', self._on_pose, 10)

        # --- Clientes de servicios ---
        self.pen_cli = self.create_client(SetPen, '/turtle1/set_pen')
        self.teleport_cli = self.create_client(
            TeleportAbsolute, '/turtle1/teleport_absolute')
        self.clear_cli = self.create_client(Empty, '/clear')
        self._wait_for_services()

        # --- Estado interno ---
        self.key_queue = Queue()      # teclas que llegan del hilo lector
        self.queue = deque()          # cola de segmentos por ejecutar
        self.current = None           # segmento continuo en ejecución
        self.pending = None           # llamada a servicio en curso (future)
        self.origin = (0.0, 0.0)      # origen de la figura actual
        self.pen_enabled = True       # estado del lápiz elegido con la tecla p
        self.auto_mode = False        # trayectoria automática activa
        self.manual_twist = Twist()
        self.manual_until = None      # instante en que termina la pulsación
        self.writing_word = False     # True mientras se escriben letras seguidas

        self.create_timer(TICK, self._on_timer)
        self._print_help()

    # ------------------------------------------------------------------
    # Inicialización y utilidades
    # ------------------------------------------------------------------
    def _wait_for_services(self):
        """Verifica que turtlesim esté corriendo (manejo de errores)."""
        for client, name in ((self.pen_cli, '/turtle1/set_pen'),
                             (self.teleport_cli, '/turtle1/teleport_absolute'),
                             (self.clear_cli, '/clear')):
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(
                    f'No encuentro el servicio {name}. '
                    '¿Está corriendo "ros2 run turtlesim turtlesim_node"?')

    def _print_help(self):
        self.get_logger().info(
            '\n=== Control de turtle1 (Lab 04) ===\n'
            '  Flechas : mover manualmente\n'
            '  s / t   : cuadrado / triángulo\n'
            '  r       : reiniciar posición     p : lápiz on/off\n'
            '  a       : trayectoria automática q : detener\n'
            '  m g c d f, Shift+A, Shift+R : letras M G C D F A R\n'
            '  Ctrl+C  : salir')

    def _now(self):
        """Tiempo actual del nodo en segundos."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pose(self, msg):
        """Callback del suscriptor: guarda la última pose de turtle1."""
        self.pose = msg

    def _publish(self, linear=0.0, angular=0.0):
        """Publica un comando de velocidad en /turtle1/cmd_vel."""
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def safe_stop(self):
        """Detiene la tortuga al cerrar el programa (finalización segura)."""
        try:
            self._publish(0.0, 0.0)
        except Exception:  # el contexto puede estar cerrado ya
            pass

    # ------------------------------------------------------------------
    # Llamadas a servicios (asíncronas, no bloquean)
    # ------------------------------------------------------------------
    def _call(self, client, request, name):
        """Hace una llamada asíncrona. Devuelve el future o None si falla."""
        if not client.service_is_ready():
            self.get_logger().warning(f'Servicio {name} no disponible, se omite.')
            return None
        return client.call_async(request)

    def _call_set_pen(self, on):
        """Configura el lápiz. on=True/False lo fuerza; on=None restaura el
        estado elegido por el usuario con la tecla p."""
        if on is None:
            on = self.pen_enabled
        req = SetPen.Request()
        req.r, req.g, req.b, req.width = PEN_R, PEN_G, PEN_B, PEN_WIDTH
        req.off = 0 if on else 1
        return self._call(self.pen_cli, req, '/turtle1/set_pen')

    def _call_teleport(self, x, y, theta):
        req = TeleportAbsolute.Request()
        req.x, req.y, req.theta = float(x), float(y), float(theta)
        return self._call(self.teleport_cli, req, '/turtle1/teleport_absolute')

    # ------------------------------------------------------------------
    # Bucle principal (timer a 100 Hz)
    # ------------------------------------------------------------------
    def _on_timer(self):
        """1) atiende teclas, 2) control manual, 3) cola de segmentos,
        4) trayectoria automática."""
        self._process_keys()
        now = self._now()

        # Control manual: tiene prioridad sobre todo lo demás
        if self.manual_until is not None:
            if now < self.manual_until:
                self.cmd_pub.publish(self.manual_twist)
                return
            self.manual_until = None
            self._publish(0.0, 0.0)

        self._run_queue(now)

        idle = self.current is None and not self.queue and self.pending is None
        if self.auto_mode and idle:
            self._auto_step(now)

    def _process_keys(self):
        """Saca todas las teclas pendientes de la cola del hilo lector."""
        while True:
            try:
                key = self.key_queue.get_nowait()
            except QueueEmpty:
                break
            self._handle_key(key)

    def _handle_key(self, key):
        """Selecciona la acción según la tecla presionada."""
        arrows = {
            'UP': (MANUAL_LINEAR, 0.0),
            'DOWN': (-MANUAL_LINEAR, 0.0),
            'LEFT': (0.0, MANUAL_ANGULAR),
            'RIGHT': (0.0, -MANUAL_ANGULAR),
        }
        actions = {
            's': self.draw_square,
            't': self.draw_triangle,
            'r': self.reset_turtle,
            'p': self.toggle_pen,
            'a': self.toggle_auto,
            'q': self.stop_all,
        }
        is_letter = key in ('A', 'R') or (
            key.lower() not in actions and key.upper() in LETTER_STROKES)
        if not is_letter:
            self.writing_word = False      # cualquier otra tecla termina la palabra
        if key in arrows:
            self.manual_move(*arrows[key])
        elif key in ('A', 'R'):            # Shift+A / Shift+R -> letras
            self.draw_letter(key)
        elif key.lower() in actions:
            actions[key.lower()]()
        elif key.upper() in LETTER_STROKES:
            self.draw_letter(key.upper())

    # ------------------------------------------------------------------
    # 1) Control manual
    # ------------------------------------------------------------------
    def manual_move(self, linear, angular):
        """Cada pulsación de flecha mueve la tortuga durante MANUAL_HOLD s.
        Si se mantiene presionada, la repetición del teclado la prolonga.
        Cualquier flecha interrumpe las rutinas automáticas."""
        self._cancel_automatic()
        self.manual_twist = Twist()
        self.manual_twist.linear.x = float(linear)
        self.manual_twist.angular.z = float(angular)
        self.manual_until = self._now() + MANUAL_HOLD

    # ------------------------------------------------------------------
    # 2) Acciones complementarias
    # ------------------------------------------------------------------
    def stop_all(self):
        """Tecla q: detiene por completo la tortuga y cancela todo."""
        self._cancel_automatic()
        self.manual_until = None
        self._publish(0.0, 0.0)
        self.get_logger().info('Tortuga detenida.')

    def toggle_pen(self):
        """Tecla p: activa o desactiva el lápiz."""
        self.pen_enabled = not self.pen_enabled
        if self.current is None and not self.queue:
            self.queue.append(('pen', None))
        estado = 'activado' if self.pen_enabled else 'desactivado'
        self.get_logger().info(f'Lápiz {estado}.')

    def reset_turtle(self):
        """Tecla r: lleva la tortuga al centro mirando a la derecha y limpia
        el dibujo (servicios teleport_absolute y clear)."""
        self._cancel_automatic()
        self.manual_until = None
        self.queue.extend([
            ('pen', False),
            ('teleport', CENTER, CENTER, 0.0),
            ('clear',),
            ('wait', 0.1),
            ('pen', None),
        ])
        self.get_logger().info('Reiniciando posición de la tortuga.')

    def toggle_auto(self):
        """Tecla a: activa/desactiva la trayectoria automática."""
        if self.auto_mode:
            self.stop_all()
            return
        self._cancel_automatic()
        self.manual_until = None
        self.auto_mode = True
        self.get_logger().info('Trayectoria automática activada (a o q para parar).')

    def draw_square(self):
        """Tecla s: cuadrado de lado 2.0.
        Lados en lazo abierto: v = 1.0 u/s durante 2.0 s.
        Esquinas en lazo cerrado: gira hasta 90°, 180°, 270° y 360° medidos
        con /turtle1/pose (w máx. = 2.0 rad/s), así el retardo de la máquina
        virtual no deforma la figura."""
        side, v = 2.0, 1.0
        segs = self._figure_prelude(width=side, height=side)
        if not segs:
            return
        segs.append(('pen', True))
        for k in range(1, 5):
            segs += [('vel', v, 0.0, side / v), ('wait', 0.15),
                     ('turn_to', k * math.pi / 2), ('wait', 0.15)]
        segs.append(('pen', None))
        self._start_routine(segs, 'Dibujando cuadrado.')

    def draw_triangle(self):
        """Tecla t: triángulo equilátero de lado 2.5.
        Lados en lazo abierto: v = 1.25 u/s durante 2.0 s.
        Esquinas en lazo cerrado: gira hasta 120°, 240° y 360° (ángulo
        externo de 120° en cada vértice)."""
        side, v = 2.5, 1.25
        height = side * math.sqrt(3) / 2
        segs = self._figure_prelude(width=side, height=height)
        if not segs:
            return
        segs.append(('pen', True))
        for k in range(1, 4):
            segs += [('vel', v, 0.0, side / v), ('wait', 0.15),
                     ('turn_to', k * 2 * math.pi / 3), ('wait', 0.15)]
        segs.append(('pen', None))
        self._start_routine(segs, 'Dibujando triángulo equilátero.')

    # ------------------------------------------------------------------
    # 3) Letras personalizadas
    # ------------------------------------------------------------------
    def draw_letter(self, letter):
        """Dibuja una letra de LETTER_STROKES. Usa el controlador "ir a un
        punto" (lazo cerrado con /turtle1/pose) para que los trazos queden
        precisos.

        Funciona como una máquina de escribir:
          - La primera letra de una palabra empieza en el borde izquierdo,
            a la altura actual de la tortuga.
          - Cada letra deja la tortuga lista a la derecha para la siguiente.
          - Si la siguiente letra no cabe, salta a la línea de abajo.
        """
        if self.pose is None:
            self.get_logger().warning('Aún no se recibe /turtle1/pose.')
            return
        width, margin = LETTER_W + 0.4, 0.5
        start = None
        if not self.writing_word:
            start = (0.8, self.pose.y)                       # inicio de línea
        elif self.pose.x > WORLD_MAX - margin - width:
            start = (0.8, self.pose.y - (LETTER_H + 0.8))    # salto de línea
        if start is not None and start[1] < margin:
            start = (start[0], WORLD_MAX - margin - LETTER_H)  # vuelve arriba
        segs = self._figure_prelude(width=width, height=LETTER_H, start=start)
        if not segs:
            return
        for stroke in LETTER_STROKES[letter]:
            segs += [('pen', False), ('goto', *stroke[0]), ('pen', True)]
            segs += [('goto', *point) for point in stroke[1:]]
        segs += [('pen', False), ('goto', width, 0.0),
                 ('face', 0.0), ('pen', None)]
        self.writing_word = True
        self._start_routine(segs, f'Dibujando la letra {letter}.')

    # ------------------------------------------------------------------
    # Trayectoria automática (tecla a)
    # ------------------------------------------------------------------
    def _auto_step(self, now):
        """Recorre la ventana con un movimiento ondulado. Si se acerca a una
        pared (a menos de AUTO_MARGIN), gira hacia el centro para no salir."""
        if self.pose is None:
            return
        x, y, theta = self.pose.x, self.pose.y, self.pose.theta
        near_wall = (x < AUTO_MARGIN or x > WORLD_MAX - AUTO_MARGIN or
                     y < AUTO_MARGIN or y > WORLD_MAX - AUTO_MARGIN)
        if near_wall:
            to_center = math.atan2(CENTER - y, CENTER - x)
            err = normalize_angle(to_center - theta)
            angular = clamp(4.0 * err, -2.5, 2.5)
            linear = 0.4 if abs(err) > 0.6 else 1.5
        else:
            linear = AUTO_SPEED
            angular = 1.2 * math.sin(0.8 * now)
        self._publish(linear, angular)

    # ------------------------------------------------------------------
    # Motor de la cola de segmentos (no bloqueante)
    # ------------------------------------------------------------------
    # Tipos de segmento:
    #   ('vel', v, w, t)      velocidad v, w durante t segundos (lazo abierto)
    #   ('wait', t)           quieta durante t segundos
    #   ('goto', lx, ly)      ir al punto (lx, ly) relativo al origen (lazo cerrado)
    #   ('turn_to', th)       girar en el sitio hasta la orientación th (lazo cerrado)
    #   ('origin', x, y)      fija el origen de la figura actual
    #   ('pen', on)           lápiz on (True), off (False) o el del usuario (None)
    #   ('teleport', x, y, th) teletransporta la tortuga
    #   ('face', th)          gira a la orientación absoluta th sin moverse
    #   ('clear',)            borra el dibujo
    def _figure_prelude(self, width, height, start=None):
        """Prepara una figura: cancela lo que esté corriendo, orienta la
        tortuga hacia la derecha y, si la figura no cabe donde está (o si se
        pide un punto de inicio ``start``), la reubica sin dibujar."""
        if self.pose is None:
            self.get_logger().warning('Aún no se recibe /turtle1/pose.')
            return []
        self._cancel_automatic()
        self.manual_until = None
        x, y = self.pose.x, self.pose.y
        margin = 0.5
        max_x = WORLD_MAX - margin - width
        max_y = WORLD_MAX - margin - height
        segs = [('pen', False)]
        if start is not None:
            x, y = clamp(start[0], margin, max_x), clamp(start[1], margin, max_y)
            segs.append(('teleport', x, y, 0.0))
        elif margin <= x <= max_x and margin <= y <= max_y:
            segs.append(('face', 0.0))
        else:
            x, y = clamp(x, margin, max_x), clamp(y, margin, max_y)
            self.get_logger().info('La figura no cabe aquí: reubicando la tortuga.')
            segs.append(('teleport', x, y, 0.0))
        segs += [('wait', 0.1), ('origin', x, y)]
        return segs

    def _start_routine(self, segs, message):
        self.queue.extend(segs)
        self.get_logger().info(message)

    def _cancel_automatic(self):
        """Cancela figuras, letras y la trayectoria automática."""
        if self.queue or self.current is not None or self.auto_mode:
            self.queue.clear()
            self.current = None
            self.auto_mode = False
            self._publish(0.0, 0.0)
            self.queue.append(('pen', None))   # deja el lápiz como lo tenía el usuario

    def _run_queue(self, now):
        """Ejecuta la cola: espera servicios pendientes, arranca el siguiente
        segmento y avanza el segmento actual un paso."""
        if self.pending is not None:
            if not self.pending.done():
                return
            if self.pending.exception() is not None:
                self.get_logger().error(f'Error en servicio: {self.pending.exception()}')
            self.pending = None

        while self.current is None and self.queue:
            self._start_segment(self.queue.popleft(), now)
            if self.pending is not None:
                return

        if self.current is not None:
            self._step_segment(now)

    def _start_segment(self, seg, now):
        """Inicia un segmento. Los instantáneos se resuelven aquí mismo; los
        continuos quedan en self.current."""
        kind = seg[0]
        if kind == 'vel':
            _, v, w, t = seg
            self.current = {'kind': 'vel', 'v': v, 'w': w, 'end': now + t}
        elif kind == 'wait':
            self.current = {'kind': 'vel', 'v': 0.0, 'w': 0.0, 'end': now + seg[1]}
        elif kind == 'goto':
            ox, oy = self.origin
            self.current = {'kind': 'goto', 'tx': ox + seg[1], 'ty': oy + seg[2],
                            'phase': 'rotate', 'heading': None, 'start': now}
        elif kind == 'turn_to':
            self.current = {'kind': 'turn', 'target': normalize_angle(seg[1]),
                            'start': now}
        elif kind == 'origin':
            self.origin = (seg[1], seg[2])
        elif kind == 'pen':
            self.pending = self._call_set_pen(seg[1])
        elif kind == 'teleport':
            self.pending = self._call_teleport(*seg[1:])
        elif kind == 'face':
            if self.pose is not None:
                self.pending = self._call_teleport(self.pose.x, self.pose.y, seg[1])
        elif kind == 'clear':
            self.pending = self._call(self.clear_cli, Empty.Request(), '/clear')

    def _step_segment(self, now):
        """Avanza un paso del segmento continuo actual."""
        seg = self.current
        if seg['kind'] == 'vel':
            if now < seg['end']:
                self._publish(seg['v'], seg['w'])
            else:
                self._publish(0.0, 0.0)
                self.current = None
            return
        if seg['kind'] == 'turn':
            self._step_turn(seg, now)
            return
        self._step_goto(seg, now)

    def _step_turn(self, seg, now):
        """Gira en el sitio hasta la orientación objetivo usando la pose."""
        if self.pose is None:
            return
        err = normalize_angle(seg['target'] - self.pose.theta)
        if abs(err) < HEADING_TOL or now - seg['start'] > SEGMENT_TIMEOUT:
            self._publish(0.0, 0.0)
            self.current = None
            return
        w = clamp(4.0 * err, -GOTO_ANG_MAX, GOTO_ANG_MAX)
        if abs(w) < 0.15:
            w = math.copysign(0.15, w)
        self._publish(0.0, w)

    def _step_goto(self, seg, now):
        """Controlador "ir a un punto": primero gira en el sitio hacia el
        objetivo y luego avanza corrigiendo la orientación."""
        if self.pose is None:
            return
        if now - seg['start'] > SEGMENT_TIMEOUT:
            self.get_logger().warning('Segmento demasiado largo, se omite.')
            self._publish(0.0, 0.0)
            self.current = None
            return

        dx = seg['tx'] - self.pose.x
        dy = seg['ty'] - self.pose.y
        dist = math.hypot(dx, dy)
        if dist < GOTO_TOL:
            self._publish(0.0, 0.0)
            self.current = None
            return

        if seg['heading'] is None:
            seg['heading'] = math.atan2(dy, dx)
            # Si ya mira casi hacia el objetivo (p. ej. puntos de un arco),
            # no se detiene a girar: corrige la orientación mientras avanza.
            if abs(normalize_angle(seg['heading'] - self.pose.theta)) < 0.6:
                seg['phase'] = 'drive'

        if seg['phase'] == 'rotate':
            err = normalize_angle(seg['heading'] - self.pose.theta)
            if abs(err) < HEADING_TOL:
                seg['phase'] = 'drive'
                self._publish(0.0, 0.0)
                return
            w = clamp(4.0 * err, -GOTO_ANG_MAX, GOTO_ANG_MAX)
            if abs(w) < 0.15:
                w = math.copysign(0.15, w)
            self._publish(0.0, w)
            return

        # Fase de avance
        err = normalize_angle(math.atan2(dy, dx) - self.pose.theta)
        if abs(err) > math.pi / 2:      # ya se pasó del objetivo
            self._publish(0.0, 0.0)
            self.current = None
            return
        v = clamp(2.5 * dist, 0.4, GOTO_LIN_MAX)
        w = clamp(4.0 * err, -GOTO_ANG_MAX, GOTO_ANG_MAX)
        self._publish(v, w)


# ---------------------------------------------------------------------------
# Punto de entrada
# ---------------------------------------------------------------------------
def main(args=None):
    if not sys.stdin.isatty():
        print('Error: ejecuta este nodo en una terminal con '
              '"ros2 run my_turtle_controller move_turtle" (necesita leer el teclado).')
        return

    rclpy.init(args=args)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    node = None
    reader = None
    try:
        tty.setcbreak(fd)                 # lee tecla por tecla, sin Enter
        node = TurtleController()
        reader = KeyboardReader(fd, node.key_queue)
        reader.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        print(f'\nError: {error}')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)  # restaura la terminal
        if reader is not None:
            reader.stop()
        if node is not None:
            node.safe_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
