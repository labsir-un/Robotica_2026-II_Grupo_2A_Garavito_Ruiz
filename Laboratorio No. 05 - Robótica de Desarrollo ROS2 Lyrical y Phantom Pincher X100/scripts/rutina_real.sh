#!/usr/bin/env bash
# Ejecuta las actividades del laboratorio con el robot real, una tras otra.
# Entre actividad y actividad lleva el robot a HOME y espera unos segundos.
#   scripts/rutina_real.sh          -> pausa de 5 s
#   scripts/rutina_real.sh 10       -> pausa de 10 s
# Requisitos: el controlador corriendo (bringup.launch.py modo:=real ...) y el brazo con espacio libre.
# No incluye calib ni teach porque piden datos o mover el brazo a mano.
# Ctrl+C detiene toda la rutina. Usa --si: no pide confirmacion antes de cada movimiento.
PAUSA="${1:-5}"
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash
source "${LAB5_WS:-$HOME/lab5_ws}/install/setup.bash"
cd "$AQUI"
L="ros2 run pincher_lab5 lab5 --motor ax12a --salida datos/real --si"

paso() {
  echo; echo "=== $* ==="
  $L "$@"
  if [ $? -eq 130 ]; then echo "Interrumpido"; exit 130; fi
  echo "--- HOME y pausa de ${PAUSA} s ---"
  $L home
  sleep "$PAUSA"
}

# no mueven el robot
$L estado
$L identificacion
$L fk
$L fk --q 25,25,20,-20

# actividad 4
paso articulacion base --angulos=-30,0,30
paso articulacion hombro --angulos=-30,0,30
paso articulacion codo --angulos=-30,0,30,45
paso articulacion muneca --angulos=-30,0,30
paso articulacion pinza --angulos=-30,0,30

# actividades 7 a 10
paso configs
paso secuencial
paso interpolacion
paso senoidal codo

# actividad 12
paso ik --ejecutar
paso ik --punto 150,0,80,45 --punto 180,60,100,30 --codo up --ejecutar

# actividad 13
paso play

# actividad 14
paso figura triangulo
paso figura cuadrado
paso figura circulo
paso figura iniciales --texto DM

# actividad 15
paso dance --bpm 90

echo; echo "=== Rutina terminada ==="
