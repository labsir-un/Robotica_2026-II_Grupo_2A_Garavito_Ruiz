"""Dimensiones (caja envolvente) de las mallas STL del PX100, en milímetros.

Uso: python3 medidas_stl.py ../ros2_ws/src/pincher_description/meshes
Sirve como medición de respaldo de la Actividad 3 (vía STL).
"""
import struct
import sys
from pathlib import Path

import numpy as np


def leer_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    if raw[:5] == b'solid' and b'facet' in raw[:400]:
        pts = []
        for line in raw.decode('utf-8', 'ignore').splitlines():
            line = line.strip()
            if line.startswith('vertex'):
                pts.append([float(v) for v in line.split()[1:4]])
        return np.array(pts)
    n = struct.unpack('<I', raw[80:84])[0]
    data = np.frombuffer(raw[84:84 + n * 50], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return data['v'].reshape(-1, 3).astype(float)


def main() -> None:
    carpeta = Path(sys.argv[1] if len(sys.argv) > 1 else '.')
    print('| Malla | X (mm) | Y (mm) | Z (mm) |')
    print('|---|---|---|---|')
    for f in sorted(carpeta.glob('*.stl')):
        v = leer_stl(f)
        d = v.max(axis=0) - v.min(axis=0)
        print(f'| {f.name} | {d[0]:.1f} | {d[1]:.1f} | {d[2]:.1f} |')


if __name__ == '__main__':
    main()
