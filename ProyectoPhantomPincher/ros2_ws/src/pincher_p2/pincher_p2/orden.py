"""HMI mínima por consola.

    ros2 run pincher_p2 orden HOME | START E2 [--ciclo [N]] | FIN | STOP | RESET --seguro
    ros2 run pincher_p2 orden LOTE L001 union=1 tubo=2     (sustituye a la estación 1)
"""
import json
import sys
import time

import rclpy
from std_msgs.msg import String

USO = "uso: orden HOME | START <C0|E1|E2|E3> [--ciclo [N]] | FIN | STOP | RESET --seguro [--home] | LOTE <id> tipo=n ..."


def construir(argv):
    """Devuelve (tópico, diccionario) a partir de los argumentos (sin ROS)."""
    if not argv or argv[0].upper() not in ("HOME", "START", "FIN", "STOP", "RESET", "LOTE"):
        raise SystemExit(USO)
    cmd = argv[0].upper()
    if cmd == "LOTE":
        try:
            piezas = {k: int(v) for k, v in (a.split("=") for a in argv[2:])}
            if not piezas:
                raise ValueError
        except ValueError:
            raise SystemExit(USO) from None
        return "/linea/e1/lote", {"lote": argv[1], "estado": "CLASIFICADO", "piezas": piezas}
    d = {"cmd": cmd}
    if cmd == "START":
        if len(argv) < 2:
            raise SystemExit("falta la receta")
        d["receta"] = argv[1].upper()
        if "--ciclo" in argv:
            d["ciclo"] = True
            i = argv.index("--ciclo")
            if i + 1 < len(argv) and argv[i + 1].isdigit():
                d["max_kits"] = int(argv[i + 1])
    if cmd == "RESET":
        d["condicion_segura"] = "--seguro" in argv
        d["luego_home"] = "--home" in argv
    return "/linea/orden", d


def main(args=None):
    topico, d = construir(sys.argv[1:])
    rclpy.init(args=args)
    nodo = rclpy.create_node("orden_hmi")
    pub = nodo.create_publisher(String, topico, 10)
    fin = time.time() + 5.0
    while pub.get_subscription_count() == 0 and time.time() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("Nadie escucha", topico)
    pub.publish(String(data=json.dumps(d)))
    rclpy.spin_once(nodo, timeout_sec=0.5)
    print("enviado:", d)
    nodo.destroy_node()
    rclpy.shutdown()
