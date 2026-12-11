#!/usr/bin/env python3
"""
turtle_follower.py
==================
Laboratorio No. 04 - Robótica 2026-II - Universidad Nacional de Colombia

Integrantes:
    - Marbel Alexandra Garavito Cordero
    - David Felipe Ruiz Reyes

Sistema líder-seguidor: crea una segunda tortuga (turtle2) con el servicio
/spawn y la hace seguir automáticamente a turtle1.

Arquitectura
------------
    Servicio:     /spawn                (turtlesim_msgs/srv/Spawn)
                  /turtle2/set_pen      (turtlesim_msgs/srv/SetPen)
    Se suscribe:  /turtle1/pose         (turtlesim_msgs/msg/Pose)  -> líder
                  /turtle2/pose         (turtlesim_msgs/msg/Pose)  -> seguidora
    Publica:      /turtle2/cmd_vel      (geometry_msgs/msg/Twist)

Ley de control (cada 0.05 s)
----------------------------
    distancia  d   = sqrt((x1 - x2)^2 + (y1 - y2)^2)
    ángulo     phi = atan2(y1 - y2, x1 - x2)
    error      e   = phi - theta2          (normalizado a [-pi, pi])

    Si d > follow_distance:
        v = k_linear  * (d - follow_distance) * max(0, cos(e))
        w = k_angular * e
    Si no: v = 0, w = 0  (se queda a una distancia prudente)

El factor cos(e) hace que primero gire hacia la líder y luego avance.

Parámetros (se pueden cambiar con --ros-args -p nombre:=valor)
    follow_distance (1.0), k_linear (1.2), k_angular (5.0), draw_trail (true)
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import SetPen, Spawn

LEADER = 'turtle1'
FOLLOWER = 'turtle2'
MAX_LINEAR = 3.0       # velocidad lineal máxima de la seguidora [u/s]
MAX_ANGULAR = 6.0      # velocidad angular máxima de la seguidora [rad/s]


def normalize_angle(angle):
    """Lleva un ángulo al rango [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    """Limita ``value`` al intervalo [low, high]."""
    return max(low, min(high, value))


class TurtleFollower(Node):
    """Nodo que crea turtle2 y la hace seguir a turtle1."""

    def __init__(self):
        super().__init__('turtle_follower')

        # --- Parámetros ajustables ---
        self.declare_parameter('follow_distance', 1.0)
        self.declare_parameter('k_linear', 1.2)
        self.declare_parameter('k_angular', 5.0)
        self.declare_parameter('draw_trail', True)
        self.follow_distance = self.get_parameter('follow_distance').value
        self.k_linear = self.get_parameter('k_linear').value
        self.k_angular = self.get_parameter('k_angular').value
        draw_trail = self.get_parameter('draw_trail').value

        # --- Crear la segunda tortuga con el servicio /spawn ---
        self._spawn_follower(x=2.0, y=2.0, theta=0.0)
        self._configure_pen(draw_trail)

        # --- Suscripciones a las poses de ambas tortugas ---
        self.leader_pose = None
        self.follower_pose = None
        self.create_subscription(Pose, f'/{LEADER}/pose', self._on_leader_pose, 10)
        self.create_subscription(Pose, f'/{FOLLOWER}/pose', self._on_follower_pose, 10)

        # --- Publicador de velocidad de la seguidora ---
        self.cmd_pub = self.create_publisher(Twist, f'/{FOLLOWER}/cmd_vel', 10)

        # --- Lazo de control a 20 Hz ---
        self.create_timer(0.05, self._control_loop)
        self.get_logger().info(f'{FOLLOWER} siguiendo a {LEADER} '
                               f'(distancia = {self.follow_distance}).')

    # ------------------------------------------------------------------
    # Servicios
    # ------------------------------------------------------------------
    def _spawn_follower(self, x, y, theta):
        """Llama a /spawn. Si turtle2 ya existe, turtlesim responde con un
        nombre vacío y simplemente se reutiliza."""
        client = self.create_client(Spawn, '/spawn')
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('No encuentro /spawn. ¿Está corriendo turtlesim_node?')
        request = Spawn.Request()
        request.x, request.y, request.theta = x, y, theta
        request.name = FOLLOWER
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            self.get_logger().error('La llamada a /spawn no respondió.')
        elif result.name == '':
            self.get_logger().info(f'{FOLLOWER} ya existía; se reutiliza.')
        else:
            self.get_logger().info(f'{FOLLOWER} creada en ({x}, {y}).')

    def _configure_pen(self, draw_trail):
        """Pone el rastro de turtle2 en verde (o lo apaga)."""
        client = self.create_client(SetPen, f'/{FOLLOWER}/set_pen')
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warning('No se pudo configurar el lápiz de turtle2.')
            return
        request = SetPen.Request()
        request.r, request.g, request.b, request.width = 0, 200, 0, 2
        request.off = 0 if draw_trail else 1
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

    # ------------------------------------------------------------------
    # Suscriptores
    # ------------------------------------------------------------------
    def _on_leader_pose(self, msg):
        self.leader_pose = msg

    def _on_follower_pose(self, msg):
        self.follower_pose = msg

    # ------------------------------------------------------------------
    # Lazo de control
    # ------------------------------------------------------------------
    def _control_loop(self):
        """Calcula distancia y orientación relativa y publica la velocidad."""
        if self.leader_pose is None or self.follower_pose is None:
            return  # todavía no han llegado las poses

        dx = self.leader_pose.x - self.follower_pose.x
        dy = self.leader_pose.y - self.follower_pose.y
        distance = math.hypot(dx, dy)
        error = normalize_angle(math.atan2(dy, dx) - self.follower_pose.theta)

        cmd = Twist()
        if distance > self.follow_distance:
            linear = self.k_linear * (distance - self.follow_distance)
            linear *= max(0.0, math.cos(error))   # primero girar, luego avanzar
            cmd.linear.x = clamp(linear, 0.0, MAX_LINEAR)
            cmd.angular.z = clamp(self.k_angular * error, -MAX_ANGULAR, MAX_ANGULAR)
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f'distancia = {distance:.2f}, error angular = {math.degrees(error):.1f}°',
            throttle_duration_sec=2.0)

    def safe_stop(self):
        """Detiene a turtle2 al cerrar el programa."""
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TurtleFollower()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        print(f'\nError: {error}')
    finally:
        if node is not None:
            node.safe_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
