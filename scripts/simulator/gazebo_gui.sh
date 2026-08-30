#!/bin/bash
# La ventana de Gazebo, aparte del servidor que ya esta corriendo.
#
# El simulador arranca sin ventana: la interfaz va maximizada y no deja sitio
# para mirar las dos, ademas de que el servidor sin ventana cuesta bastante
# menos maquina. Esta ventana se abre cuando hace falta ver la escena del
# simulador -- colisiones, el mundo, la fisica -- y se cierra cuando no.
#
# CERRARLA NO PARA LA SIMULACION. Es un cliente: el servidor sigue en pie
# publicando /joint_states, que es lo unico por lo que el vigilante juzga si el
# brazo contesta. Se puede abrir y cerrar tantas veces como haga falta.
set -eu

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/simulator/ros2_ws"

# `source` de los setup de ROS pisa variables sin definir, y con `set -u` eso
# aborta el script antes de llegar a ninguna parte.
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

# Una sola. Abrir una segunda no da error: da dos ventanas iguales encima de la
# otra y a nadie le queda claro cual esta mirando.
if pgrep -f -- "$PATRON_GZ_VENTANA" >/dev/null 2>&1; then
    echo "la ventana de Gazebo ya esta abierta"
    exit 0
fi

if ! pgrep -f -- "$PATRON_GZ_SERVIDOR" >/dev/null 2>&1; then
    echo "el simulador no esta corriendo: no hay nada a lo que asomarse"
    exit 1
fi

# La misma configuracion de camara con la que arrancaba cuando traia ventana
# propia, para que la escena aparezca encuadrada y no a lo lejos.
CONFIG="$WS/install/sim_gazebo/share/sim_gazebo/config/gui.config"
ARGS="-g --force-version 8"
[ -f "$CONFIG" ] && ARGS="$ARGS --gui-config $CONFIG"

# Desapegada del terminal que la lanzo: quien la abrio -- la interfaz, o una
# consola -- puede cerrarse sin llevarse la ventana por delante.
LOG="${TMPDIR:-/tmp}/gazebo_gui.log"
setsid gz sim $ARGS >> "$LOG" 2>&1 < /dev/null &
echo "ventana de Gazebo lanzada (registro en $LOG)"
