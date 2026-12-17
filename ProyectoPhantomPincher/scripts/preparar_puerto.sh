#!/usr/bin/env bash
# Prepara el adaptador USB (U2D2 / USB2Dynamixel) antes de lanzar el controlador del robot real.
#   scripts/preparar_puerto.sh                 -> /dev/ttyUSB0
#   scripts/preparar_puerto.sh /dev/ttyUSB1
# Da permisos al puerto, fija el temporizador de latencia en 1 ms y avisa si hay otro controlador abierto.
PUERTO="${1:-/dev/ttyUSB0}"
NOMBRE="$(basename "$PUERTO")"

if [ ! -e "$PUERTO" ]; then
  echo "No existe $PUERTO."
  echo "En una maquina virtual: Dispositivos > USB > marcar el FTDI (U2D2) y repetir."
  exit 1
fi

sudo chmod 666 "$PUERTO"
LAT="/sys/bus/usb-serial/devices/$NOMBRE/latency_timer"
if [ -e "$LAT" ]; then echo 1 | sudo tee "$LAT" > /dev/null; echo "latency_timer = $(cat "$LAT")"; fi

if pgrep -f control_servo > /dev/null; then
  echo "Ya hay un control_servo en ejecucion (PID $(pgrep -f control_servo | tr '\n' ' '))."
  echo "Cerrarlo antes de lanzar otro: pkill -f control_servo"
fi
ls -l "$PUERTO"
