"""Clientes del robot: simulado (sin ROS) y real (ROS 2).

Ambos exponen la misma interfaz, de modo que las actividades se escriben una
sola vez y se prueban sin hardware.
"""

import math
import time
from typing import Optional

import numpy as np

from . import kinematics as K

AX12A_RAD_PER_COUNT = math.radians(300.0) / 1023.0
# Unidad de velocidad: AX-12A 0.111 rpm/unidad, XL430 0.229 rpm/unidad
SPEED_UNIT_RAD_S = {'ax12a': 0.111 * 2 * math.pi / 60.0, 'xl430': 0.229 * 2 * math.pi / 60.0}


class SimClient:
    """Robot simulado con retardo de primer orden, límite de velocidad,
    cuantización del encoder y offset de cero oculto.

    Sirve para probar el código y generar las gráficas de demostración. Los
    resultados NO son mediciones del robot real.
    """

    def __init__(self, hidden_offset_deg=(1.2, -0.8, 1.5, -2.0, 0.0), tau: float = 0.08,
                 vmax: float = 1.5, noise_deg: float = 0.0, seed: int = 1,
                 q0=None, dt_sim: float = 0.005):
        self.hidden_offset = np.radians(hidden_offset_deg)
        self.tau = tau
        self.vmax = vmax
        self.dt = dt_sim
        self.rng = np.random.default_rng(seed)
        self.noise = math.radians(noise_deg)
        self.q = np.zeros(5) if q0 is None else np.array(q0, float)
        self.goal = self.q.copy()
        self.t = 0.0
        self.torque = True
        self.sent = []

    def now(self) -> float:
        return self.t

    def get_q(self) -> np.ndarray:
        """Posición leída del encoder (cuantizada)."""
        return np.round(self.q / AX12A_RAD_PER_COUNT) * AX12A_RAD_PER_COUNT

    def get_q_external(self) -> np.ndarray:
        """Ángulo físico real (lo que mediría un transportador)."""
        return self.q + self.hidden_offset + self.rng.normal(0, self.noise, 5)

    def send(self, q) -> None:
        self.goal = np.asarray(q, float).copy()
        self.sent.append((self.t, self.goal.copy()))

    def sleep(self, dt: float) -> None:
        steps = max(1, int(round(dt / self.dt)))
        h = dt / steps
        for _ in range(steps):
            if self.torque:
                step = (self.goal - self.q) * (1.0 - math.exp(-h / self.tau))
                lim = self.vmax * h
                self.q += np.clip(step, -lim, lim)
            self.t += h

    def set_speed(self, value: int) -> None:
        pass

    def set_torque(self, enabled: bool) -> bool:
        self.torque = enabled
        return True

    def home(self) -> bool:
        self.send(np.zeros(5))
        return True

    def stop(self) -> bool:
        self.torque = False
        return True

    def close(self) -> None:
        pass


class RosClient:
    """Cliente ROS 2 sobre los tópicos y servicios de ``pincher_control``."""

    def __init__(self, timeout_state: float = 5.0):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import UInt32
        from std_srvs.srv import SetBool, Trigger

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
        self._JointState = JointState
        self._SetBool = SetBool
        self._Trigger = Trigger
        self._UInt32 = UInt32
        self.node = Node('pincher_lab5')
        self.pub = self.node.create_publisher(JointState, '/pincher/command', 10)
        self.pub_speed = self.node.create_publisher(UInt32, '/pincher/profile_velocity', 10)
        self.sub = self.node.create_subscription(JointState, '/joint_states', self._on_state, 10)
        self.cli_home = self.node.create_client(Trigger, '/pincher/home')
        self.cli_stop = self.node.create_client(Trigger, '/pincher/software_stop')
        self.cli_torque = self.node.create_client(SetBool, '/pincher/torque_enable')
        self._q: Optional[np.ndarray] = None
        self._t0 = time.monotonic()
        end = time.monotonic() + timeout_state
        while self._q is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if self._q is None:
            raise RuntimeError('No llegan mensajes en /joint_states. ¿Está corriendo pincher_system.launch.py?')

    def _on_state(self, msg) -> None:
        pos = dict(zip(msg.name, msg.position))
        try:
            self._q = np.array([pos[n] for n in K.JOINT_NAMES], float)
        except KeyError:
            pass

    def now(self) -> float:
        return time.monotonic() - self._t0

    def get_q(self) -> np.ndarray:
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        return self._q.copy()

    def send(self, q) -> None:
        msg = self._JointState()
        msg.name = list(K.JOINT_NAMES)
        msg.position = [float(v) for v in q]
        self.pub.publish(msg)

    def sleep(self, dt: float) -> None:
        end = time.monotonic() + dt
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            self._rclpy.spin_once(self.node, timeout_sec=min(left, 0.005))

    def set_speed(self, value: int) -> None:
        msg = self._UInt32()
        msg.data = int(value)
        self.pub_speed.publish(msg)
        self.sleep(0.1)

    def _call(self, client, request, timeout: float = 3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
        return future.result() if future.done() else None

    def set_torque(self, enabled: bool) -> bool:
        req = self._SetBool.Request()
        req.data = bool(enabled)
        res = self._call(self.cli_torque, req)
        return bool(res and res.success)

    def home(self) -> bool:
        res = self._call(self.cli_home, self._Trigger.Request())
        return bool(res and res.success)

    def stop(self) -> bool:
        res = self._call(self.cli_stop, self._Trigger.Request())
        return bool(res and res.success)

    def publish_path(self, points: np.ndarray, frame: str = 'world') -> None:
        """Publica el trazo en /lab5/trazo (nav_msgs/Path) para verlo en RViz."""
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path as PathMsg
        from rclpy.qos import DurabilityPolicy, QoSProfile

        if not hasattr(self, 'pub_path'):
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_path = self.node.create_publisher(PathMsg, '/lab5/trazo', qos)
        msg = PathMsg()
        msg.header.frame_id = frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        for p in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(p[0]), float(p[1]), float(p[2]))
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)

    def close(self) -> None:
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()
