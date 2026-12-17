"""Lanza la lógica de la estación 2. El robot (simulado o real) se lanza aparte con el kit."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("simulacion", default_value="true",
                              description="true: sin contacto real en la pinza"),
        DeclareLaunchArgument("sim_linea", default_value="true",
                              description="true: imitar estación 1 y Epson"),
        DeclareLaunchArgument("puente_epson", default_value="false",
                              description="true: servidor TCP para el Epson real (usar con sim_linea:=false)"),
        Node(package="pincher_p2", executable="estacion", output="screen",
             parameters=[{"simulacion": ParameterValue(LaunchConfiguration("simulacion"), value_type=bool)}]),
        Node(package="pincher_p2", executable="simulador_linea", output="screen",
             condition=IfCondition(LaunchConfiguration("sim_linea"))),
        Node(package="pincher_p2", executable="puente_epson", output="screen",
             condition=IfCondition(LaunchConfiguration("puente_epson"))),
    ])
