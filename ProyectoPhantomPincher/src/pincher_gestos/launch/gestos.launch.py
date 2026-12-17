"""ros2 launch pincher_gestos gestos.launch.py fuente:=0 enviar:=true mostrar:=false"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    argumentos = {
        "fuente": ("0", "índice de cámara, URL (http/rtsp), video, imagen, o 'ninguno' (solo tópico /gestos/simulado)"),
        "enviar": ("true", "false = ensayo: se informa la orden pero no se publica"),
        "mostrar": ("false", "ventana de OpenCV con la detección (puede fallar con Qt; mejor rqt_image_view /gestos/imagen)"),
        "publicar_imagen": ("true", "publica la imagen anotada en /gestos/imagen"),
        "modelo": ("", "ruta de hand_landmarker.task (vacío = ~/.cache/pincher_gestos)"),
        "fps_max": ("30.0", "tope de fotogramas detectados por segundo (la detección va tan rápido como pueda hasta este tope)"),
        "fps_imagen": ("15.0", "imágenes anotadas publicadas por segundo"),
        "ancho_max": ("480", "ancho máximo (px) al que se reduce cada fotograma antes de detectar"),
        "puerto_web": ("8090", "visor en el navegador http://localhost:PUERTO (0 = desactivado)"),
    }
    declaraciones = [DeclareLaunchArgument(k, default_value=v[0], description=v[1]) for k, v in argumentos.items()]
    tipos = {"fuente": str, "enviar": bool, "mostrar": bool, "publicar_imagen": bool, "modelo": str, "fps_max": float, "fps_imagen": float, "ancho_max": int, "puerto_web": int}
    # 'fuente:=0' debe llegar como texto, no como entero
    parametros = {k: ParameterValue(LaunchConfiguration(k), value_type=tipos[k]) for k in argumentos}
    return LaunchDescription(declaraciones + [
        Node(package="pincher_gestos", executable="gestos", name="gestos", output="screen",
             respawn=True, respawn_delay=2.0,      # si el proceso muere por algo externo, vuelve a arrancar solo
             parameters=[parametros])])
