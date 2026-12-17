#!/usr/bin/env bash
# Crea el workspace de ROS 2 de este repositorio, instala dependencias y compila.
#   scripts/crear_workspace.sh              -> $HOME/proyecto_ws
#   scripts/crear_workspace.sh /otra/ruta   -> en otra carpeta
# Los paquetes se enlazan (no se copian): editar el repositorio actualiza el workspace.
set -eo pipefail

WS="${1:-$HOME/proyecto_ws}"
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -d "$AQUI/ros2_ws/src" ] || { echo "No se encuentra $AQUI/ros2_ws/src"; exit 1; }

source /opt/ros/lyrical/setup.bash
mkdir -p "$WS/src"
for p in "$AQUI"/ros2_ws/src/*/; do
  ln -sfn "${p%/}" "$WS/src/$(basename "$p")"
done

cd "$WS"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
rosdep install -y -r -i --from-paths src --rosdistro lyrical
colcon build --symlink-install
echo
echo "Listo. En cada terminal nueva:"
echo "  source /opt/ros/lyrical/setup.bash && source $WS/install/setup.bash"
