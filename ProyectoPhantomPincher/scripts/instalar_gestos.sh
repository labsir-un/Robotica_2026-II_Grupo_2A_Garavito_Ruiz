#!/usr/bin/env bash
# Instala lo que necesita el nodo de gestos: MediaPipe (pip), el modelo de manos y el visor de imagen.
#   scripts/instalar_gestos.sh
# Es idempotente: se puede repetir. El modelo queda en ~/.cache/pincher_gestos/hand_landmarker.task
set -eo pipefail

URL="https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"
DESTINO="$HOME/.cache/pincher_gestos/hand_landmarker.task"
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

sudo apt install -y python3-pip wget ros-lyrical-rqt-image-view
pip install --break-system-packages -r "$AQUI/ros2_ws/src/pincher_gestos/requirements.txt"

mkdir -p "$(dirname "$DESTINO")"
if [ ! -s "$DESTINO" ]; then
  wget -O "$DESTINO" "$URL"
fi
[ "$(stat -c %s "$DESTINO")" -gt 1000000 ] || { echo "El modelo no se descargo bien: $DESTINO"; rm -f "$DESTINO"; exit 1; }

python3 - <<PY
import mediapipe as mp
from mediapipe.tasks import python as mpt
from mediapipe.tasks.python import vision
vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
    base_options=mpt.BaseOptions(model_asset_path="$DESTINO"), num_hands=1)).close()
print("MediaPipe", mp.__version__, "y modelo de manos: OK")
PY
