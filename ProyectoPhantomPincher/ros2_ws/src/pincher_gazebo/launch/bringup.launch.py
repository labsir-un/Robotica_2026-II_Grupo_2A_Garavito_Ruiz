"""Un solo comando para simulación o robot real, con la misma interfaz.

    ros2 launch pincher_gazebo bringup.launch.py modo:=gazebo
    ros2 launch pincher_gazebo bringup.launch.py modo:=gazebo escena:=true   # estacion 2 con piezas
    ros2 launch pincher_gazebo bringup.launch.py modo:=rviz       # sin física, solo modelo
    ros2 launch pincher_gazebo bringup.launch.py modo:=real motor_model:=ax12a port:=/dev/ttyUSB0

En todos los modos se publica /joint_states y se recibe /pincher/command; lab5 y
pincher_p2 no cambian entre simulación y robot real.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _elegir(context):
    modo = LaunchConfiguration('modo').perform(context)
    if modo == 'gazebo':
        fuente = os.path.join(get_package_share_directory('pincher_gazebo'), 'launch', 'gazebo.launch.py')
        args = {'use_meshes': LaunchConfiguration('use_meshes'), 'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'), 'escena': LaunchConfiguration('escena')}
    elif modo in ('rviz', 'real'):
        fuente = os.path.join(get_package_share_directory('pincher_control'), 'launch', 'pincher_system.launch.py')
        args = {'motor_model': LaunchConfiguration('motor_model'),
                'use_hardware': 'true' if modo == 'real' else 'false',
                'port': LaunchConfiguration('port'), 'baudrate': LaunchConfiguration('baudrate'),
                'use_meshes': LaunchConfiguration('use_meshes'),
                'start_rviz': LaunchConfiguration('rviz'), 'start_gui': 'false'}
    else:
        raise RuntimeError(f"modo '{modo}' no válido: use gazebo, rviz o real")
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(fuente), launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('modo', default_value='gazebo', description='gazebo | rviz | real'),
        DeclareLaunchArgument('use_meshes', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('escena', default_value='false', description='solo modo gazebo: mesa, piezas y cunas de la estacion 2'),
        DeclareLaunchArgument('motor_model', default_value='ax12a', description='ax12a | xl430 (modos rviz y real)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='1000000'),
        OpaqueFunction(function=_elegir),
    ])
