#!/bin/bash
# stop.sh — Baja el simulador entero: perifericos, capa de aplicacion, Gazebo.
#
# Esto vive en un script y no en un alias por una razon concreta: `pkill -f`
# casa contra la linea de comandos COMPLETA de cada proceso, y la del shell que
# lo invoca contiene el propio patron. Escrito a mano en una sesion ssh, se mata
# a si mismo. Dentro de un script, el patron no esta en la linea del shell padre.
#
# Como se eligen los patrones, y por que no vale el nombre a secas: nodos_comun.sh
#
# Es la pareja de launch_simulator.sh, que no mata nada nunca. Para reiniciar
# algo hay que pasar por aqui, y esa es la idea: asi no se relanza encima de lo
# que seguia vivo.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPT_DIR/../.." && pwd)/projects/simulator/ros2_ws"

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

# Gazebo y MoveIt no salen de un paquete de este repo, asi que van por patron
# propio. Los dos primeros viven en nodos_comun.sh para no tener la misma
# cadena escrita en dos sitios, que es como se desincronizan.
AJENOS="$PATRON_GAZEBO|$PATRON_MOVEIT|sim_moveit.launch.py|robot_state_publisher|rviz2|ros_gz_bridge|parameter_bridge|gz-sim-server|gz-sim-gui|joy_node"

# Orden inverso al arranque: primero los que piden, luego los que obedecen. Al
# reves, motion_controller recibe ordenes de un mando que se esta muriendo.
bajar() {
    local senal=$1 patron
    matar_nodo "$senal" system_watchdog run
    matar_nodo "$senal" sim_gui run
    matar_nodo "$senal" barc_gui run
    matar_nodo "$senal" sim_translator run
    matar_nodo "$senal" gamepad_driver launch
    sleep 1

    matar_nodo "$senal" input_router run
    matar_nodo "$senal" motion_controller run
    matar_nodo "$senal" route_manager launch
    matar_nodo "$senal" tool_manager launch
    matar_nodo "$senal" mode_manager run
    sleep 1

    echo "$AJENOS" | tr '|' '\n' | while read -r patron; do
        [ -n "$patron" ] && pkill "$senal" -f -- "$patron" 2>/dev/null
    done
    sleep 2
    return 0
}

bajar -TERM
# Lo que siga en pie despues de un SIGTERM no va a salir solo.
bajar -KILL

# El demonio cachea nodos muertos y luego `ros2 node list` miente durante
# minutos. Tirarlo aqui evita diagnosticar un fantasma en el proximo arranque.
ros2 daemon stop >/dev/null 2>&1

# Se comprueba en vez de darlo por hecho: un stop que dice "detenido" con algo
# todavia en pie es como se acaba relanzando encima.
QUEDAN=""
for n in mode_manager motion_controller input_router route_manager tool_manager gamepad_driver sim_gui barc_gui sim_translator system_watchdog; do
    esta_activo "$n" && QUEDAN="$QUEDAN $n"
done
pgrep -f -- "$PATRON_GAZEBO" >/dev/null 2>&1 && QUEDAN="$QUEDAN gazebo"
pgrep -f -- "$PATRON_MOVEIT" >/dev/null 2>&1 && QUEDAN="$QUEDAN move_group"

if [ -n "$QUEDAN" ]; then
    echo "NO se pudo bajar del todo, siguen en pie:$QUEDAN"
    exit 1
fi
echo "simulador detenido"
