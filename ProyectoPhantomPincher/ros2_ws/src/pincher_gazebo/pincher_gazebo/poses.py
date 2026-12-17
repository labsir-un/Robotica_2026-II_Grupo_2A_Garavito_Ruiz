"""Lee de Gazebo las poses reales de los modelos (``gz topic -e`` sobre dynamic_pose/info).

El mensaje es un ``gz.msgs.Pose_V`` en formato de texto de protobuf; los campos con valor 0 no aparecen:

    pose {
      name: "pieza_union"
      position { x: 0.1175  y: 0.0428  z: 0.041 }     (en líneas separadas)
      orientation { w: 1 }
    }
"""
import re
import subprocess
import threading
import time

_VALOR = re.compile(r'^(\w+):\s*(.+)$')


class AnalizadorPoses:
    """Analiza el texto línea a línea y entrega cada ``pose`` completa como (nombre, (x, y, z, qx, qy, qz, qw))."""

    def __init__(self):
        self.profundidad = 0
        self.bloque = None            # nombre del bloque de nivel 1 en curso (header, pose)
        self.sub = None               # position | orientation
        self.actual = None

    def linea(self, texto):
        t = texto.strip()
        if not t:
            return None
        if t.endswith("{"):
            nombre = t[:-1].strip()
            if self.profundidad == 0:
                self.bloque = nombre
                if nombre == "pose":
                    self.actual = {"name": None, "position": {}, "orientation": {}}
            elif self.profundidad == 1 and self.bloque == "pose":
                self.sub = nombre
            self.profundidad += 1
            return None
        if t == "}":
            self.profundidad = max(0, self.profundidad - 1)
            if self.profundidad == 1:
                self.sub = None
            if self.profundidad == 0 and self.bloque == "pose" and self.actual and self.actual["name"]:
                a, self.actual, self.bloque = self.actual, None, None
                p, o = a["position"], a["orientation"]
                return a["name"], (p.get("x", 0.0), p.get("y", 0.0), p.get("z", 0.0),
                                   o.get("x", 0.0), o.get("y", 0.0), o.get("z", 0.0), o.get("w", 0.0))
            return None
        m = _VALOR.match(t)
        if m and self.bloque == "pose" and self.actual is not None:
            k, v = m.group(1), m.group(2).strip()
            if self.profundidad == 1 and k == "name":
                self.actual["name"] = v.strip('"')
            elif self.profundidad == 2 and self.sub in ("position", "orientation") and k in "xyzw":
                try:
                    self.actual[self.sub][k] = float(v)
                except ValueError:
                    pass
        return None


class LectorPoses(threading.Thread):
    """Hilo que mantiene un ``gz topic -e`` abierto y avisa (``callback(dict)``) con las poses de ``modelos``."""

    def __init__(self, mundo, modelos, callback, periodo_s=0.5, comando=None):
        super().__init__(daemon=True)
        self.comando = comando or ["gz", "topic", "-e", "-t", f"/world/{mundo}/dynamic_pose/info"]
        self.modelos, self.callback, self.periodo_s = set(modelos), callback, periodo_s
        self.proceso = None
        self.vivo = True
        self.ultimo_mensaje = 0.0

    def run(self):
        while self.vivo:
            try:
                self.proceso = subprocess.Popen(self.comando, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
                self._leer(self.proceso.stdout)
            except OSError:
                pass
            if self.vivo:
                time.sleep(2.0)          # gz aún no arrancó o se cerró: reintentar

    def _leer(self, flujo):
        an, acumulado, t0 = AnalizadorPoses(), {}, time.monotonic()
        for linea in flujo:
            r = an.linea(linea)
            if r and r[0] in self.modelos:
                acumulado[r[0]] = r[1]
            if acumulado and time.monotonic() - t0 >= self.periodo_s:
                self.ultimo_mensaje = time.monotonic()
                self.callback(acumulado)
                acumulado, t0 = {}, time.monotonic()
            if not self.vivo:
                break

    def cerrar(self):
        self.vivo = False
        if self.proceso and self.proceso.poll() is None:
            self.proceso.terminate()
