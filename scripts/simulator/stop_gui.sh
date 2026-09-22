#!/bin/bash
# stop_gui.sh — Cierra la interfaz y su traductor, y deja el resto en marcha.
#
# El traductor se va con la ventana porque hoy es lo unico a lo que sirve. NO es
# una dependencia: cualquier interfaz puede pedirle traducciones, y el dia que
# haya una segunda habra que dejar de cerrarlo aqui. Mientras solo hay una, un
# traductor sin nadie a quien traducir es un proceso de mas.
#
# Lo demas -- Gazebo, MoveIt, la capa de aplicacion, el vigilante -- sigue
# corriendo: cerrar una pantalla no detiene un brazo.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPT_DIR/../.." && pwd)/projects/simulator/ros2_ws"

set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

for senal in -TERM -KILL; do
    matar_nodo "$senal" sim_gui run
    matar_nodo "$senal" barc_gui run
    matar_nodo "$senal" barc_translator run
    sleep 2
done

QUEDAN=""
for n in sim_gui barc_gui barc_translator; do
    esta_activo "$n" && QUEDAN="$QUEDAN $n"
done
if [ -n "$QUEDAN" ]; then
    echo "NO se pudieron cerrar:$QUEDAN"
    exit 1
fi
echo "interfaz cerrada; el sistema sigue en marcha"
