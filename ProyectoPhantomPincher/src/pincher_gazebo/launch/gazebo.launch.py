"""Pincher en Gazebo (Jetty) con la misma interfaz que el robot real.

    ros2 launch pincher_gazebo gazebo.launch.py

Publica /joint_states y recibe /pincher/command, igual que pincher_controller.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('pincher_gazebo')
    desc_share = get_package_share_directory('pincher_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Para que Gazebo resuelva package://pincher_description/meshes/...
    recursos = os.pathsep.join([os.path.dirname(desc_share), os.path.dirname(share)])
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        recursos += os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH']

    escena = LaunchConfiguration('escena')
    mundo = PythonExpression([
        "'", LaunchConfiguration('world'), "' if '", LaunchConfiguration('world'), "' != '' else ('",
        os.path.join(share, 'worlds', 'escena.sdf'), "' if '", escena, "' == 'true' else '",
        os.path.join(share, 'worlds', 'pincher_world.sdf'), "')"])
    urdf = os.path.join(share, 'urdf', 'pincher_gz.urdf.xacro')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf, ' use_meshes:=', LaunchConfiguration('use_meshes'), ' escena:=', escena]),
        value_type=str)

    modelo = 'pincher'
    mundo_nombre = 'pincher_world'
    topico_estado = f'/world/{mundo_nombre}/model/{modelo}/joint_state'
    articulaciones = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper', 'joint6', 'joint7']
    puentes = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               f'{topico_estado}@sensor_msgs/msg/JointState[gz.msgs.Model']
    puentes += [f'/pincher/gz/{j}@std_msgs/msg/Float64]gz.msgs.Double' for j in articulaciones]

    piezas = ['pieza_union', 'pieza_codo', 'pieza_tee', 'pieza_tubo1', 'pieza_tubo2', 'pieza_tubo3',
              'pieza_union2', 'pieza_codo2', 'pieza_tee2', 'pieza_tubo4']
    puentes_escena = [f'/pincher/{p}/{ev}@std_msgs/msg/Empty]gz.msgs.Empty' for p in piezas for ev in ('attach', 'detach')]

    return LaunchDescription([
        DeclareLaunchArgument('use_meshes', default_value='true', description='true: mallas STL; false: cajas'),
        DeclareLaunchArgument('gui', default_value='true', description='true: ventana de Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='true: abre RViz'),
        DeclareLaunchArgument('escena', default_value='false',
                              description='true: mesa con cunas, piezas con colision y soldadura pieza-pinza (estacion 2)'),
        DeclareLaunchArgument('world', default_value='', description='archivo .sdf propio (vacio: el que corresponde a escena)'),
        DeclareLaunchArgument('gz_extra', default_value='',
                              description="opciones de gz sim, p. ej. '--render-engine ogre' en máquinas virtuales"),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', recursos),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_extra'), ' ', mundo], 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('gui'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -s ', LaunchConfiguration('gz_extra'), ' ', mundo], 'on_exit_shutdown': 'true'}.items(),
            condition=UnlessCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', modelo, '-x', '0', '-y', '0', '-z', '0.0']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=puentes,
             remappings=[(topico_estado, '/joint_states')]),
        Node(package='pincher_gazebo', executable='gz_command_bridge', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', name='puente_escena',
             arguments=puentes_escena, condition=IfCondition(escena)),
        Node(package='pincher_gazebo', executable='escena_gz', output='screen',
             parameters=[{'use_sim_time': True}], condition=IfCondition(escena)),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(desc_share, 'rviz', 'pincher.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
