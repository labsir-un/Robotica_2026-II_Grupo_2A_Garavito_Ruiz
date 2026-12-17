"""Puente entre la interfaz del robot real y Gazebo.

Entra:  /pincher/command (sensor_msgs/JointState, radianes, convención del URDF)
Sale:   /pincher/gz/<articulación> (std_msgs/Float64) que ros_gz_bridge pasa a Gazebo
Ofrece los mismos servicios que pincher_controller para que lab5, la GUI y
pincher_p2 funcionen igual en simulación y en el robot real:
  /pincher/home, /pincher/software_stop, /pincher/torque_enable
y escucha /pincher/profile_velocity (se ignora: Gazebo no usa ese registro).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String, UInt32
from std_srvs.srv import SetBool, Trigger

from .mapeo import BRAZO, TODAS, comandos, topico


class GzCommandBridge(Node):
    def __init__(self):
        super().__init__('pincher_gz_bridge')
        self.pub_cmd = {j: self.create_publisher(Float64, topico(j), 10) for j in TODAS}
        self.estado = self.create_publisher(String, '/pincher/status', 10)
        self.create_subscription(JointState, '/pincher/command', self._on_command, 10)
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)
        self.create_subscription(UInt32, '/pincher/profile_velocity', self._on_speed, 10)
        self.create_service(Trigger, '/pincher/home', self._srv_home)
        self.create_service(Trigger, '/pincher/software_stop', self._srv_stop)
        self.create_service(SetBool, '/pincher/torque_enable', self._srv_torque)
        self.posicion = {}
        self.ultimo = {}
        self.torque = True
        self.parado = False
        self.get_logger().info('Puente Gazebo listo: /pincher/command -> /pincher/gz/*')

    # ------------------------------------------------------------------ utilidades
    def _publicar(self, cmds):
        for j, v in cmds.items():
            self.ultimo[j] = v
            self.pub_cmd[j].publish(Float64(data=float(v)))

    def _decir(self, texto):
        self.estado.publish(String(data=texto))
        self.get_logger().info(texto)

    def _mantener(self):
        """Ordena a Gazebo quedarse donde está (parada de software o torque apagado)."""
        cmds = {j: self.posicion[j] for j in TODAS if j in self.posicion}
        self._publicar(cmds)

    # ------------------------------------------------------------------ tópicos
    def _on_state(self, msg: JointState):
        self.posicion.update(zip(msg.name, msg.position))

    def _on_speed(self, msg: UInt32):
        self._decir(f'Velocidad {msg.data} ignorada en Gazebo (solo aplica al robot real).')

    def _on_command(self, msg: JointState):
        if self.parado or not self.torque:
            self.get_logger().warning('Comando ignorado: parada de software o torque deshabilitado.')
            return
        cmds = comandos(msg.name, msg.position)
        if not cmds:
            self.get_logger().warning('El mensaje /pincher/command no tiene articulaciones reconocidas.')
            return
        self._publicar(cmds)

    # ------------------------------------------------------------------ servicios
    def _srv_home(self, request, response):
        if self.parado or not self.torque:
            response.success = False
            response.message = 'HOME bloqueado: habilita el torque y libera la parada primero.'
        else:
            self._publicar(comandos(BRAZO + ['gripper'], [0.0] * 5))
            response.success = True
            response.message = 'Comando HOME enviado.'
        self._decir(response.message)
        return response

    def _srv_stop(self, request, response):
        self.parado = True
        self.torque = False
        self._mantener()
        response.success = True
        response.message = 'Parada de software activa: se mantiene la posición.'
        self._decir(response.message)
        return response

    def _srv_torque(self, request, response):
        self.torque = bool(request.data)
        if self.torque:
            self.parado = False
        self._mantener()
        response.success = True
        response.message = f'Torque {"habilitado" if self.torque else "deshabilitado"} (simulado).'
        self._decir(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    nodo = GzCommandBridge()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
