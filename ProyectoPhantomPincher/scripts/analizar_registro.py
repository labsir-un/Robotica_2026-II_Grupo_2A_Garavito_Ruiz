"""Calcula los indicadores de la estación 2 a partir del CSV que escribe el nodo.

    python3 analizar_registro.py ~/pincher_p2_registro.csv
"""
import csv
import json
import sys
from collections import Counter, defaultdict
from statistics import mean, stdev


def analizar(filas):
    n = Counter()
    fallas = Counter()
    receta_de = {}
    ciclos = defaultdict(list)
    recuperaciones = []
    t_falla = None
    for f in filas:
        ev, lote, t = f["evento"], f["lote"], float(f["t"])
        d = json.loads(f["datos"] or "{}")
        n[ev] += 1
        if ev == "INICIO_KIT":
            receta_de[lote] = d["receta"]
        elif ev == "PICK_OK" and d["intento"] == 1:
            n["PICK_AL_PRIMER_INTENTO"] += 1
        elif ev == "KIT_LISTO":
            ciclos[receta_de.get(lote, "?")].append(d["ciclo_s"])
        elif ev == "FALLA":
            fallas[d["codigo"]] += 1
            t_falla = t_falla or t
        elif ev == "RESET" and t_falla is not None:
            recuperaciones.append(t - t_falla)
            t_falla = None
    intentos = n["PICK_OK"] + n["PICK_VACIO"]
    return {
        "intentos_de_recogida": intentos,
        "exito_recogida_sin_reintento": n["PICK_AL_PRIMER_INTENTO"] / intentos if intentos else None,
        "transferencias_solicitadas": n["SOLICITUD"],
        "exito_transferencia": n["TRANSFERENCIA_OK"] / n["SOLICITUD"] if n["SOLICITUD"] else None,
        "kits_iniciados": n["INICIO_KIT"],
        "kits_completos": n["KIT_LISTO"],
        "ciclo_por_receta_s": {
            r: {"n": len(v), "media": mean(v), "desv": stdev(v) if len(v) > 1 else 0.0,
                "min": min(v), "max": max(v)} for r, v in sorted(ciclos.items())},
        "fallas_por_codigo": dict(fallas),
        "recuperacion_media_s": mean(recuperaciones) if recuperaciones else None,
    }


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    with open(sys.argv[1], newline="", encoding="utf-8") as fh:
        print(json.dumps(analizar(list(csv.DictReader(fh))), indent=2, ensure_ascii=False))
