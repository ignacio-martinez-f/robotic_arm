#!/bin/bash
# restart_app.sh — Reinicia SOLO la capa de aplicacion.
#
# Es el remedio que las alarmas de nodo nombran ("reiniciar la capa") y el que
# el boton de la GUI ejecuta. Deja en pie Gazebo, MoveIt, los perifericos y el
# vigilante: el que pulsa el boton es la GUI, y un remedio que mata a quien lo
# pidio deja al operador mirando una pantalla muerta sin saber si funciono.
#
# EL BRAZO NO SE MUEVE POR ESTO. Ningun nodo de aqui manda al hardware por su
# cuenta; lo que se pierde es lo que estuviera en marcha, que es justamente lo
# que se quiere perder cuando la capa esta atascada.
#
# Solo devuelve lo que estaba: si route_manager o tool_manager no se habian
# levantado, no aparecen ahora. Un "reinicio" que ademas anade nodos cambia la
# instalacion por la puerta de atras, y encima haria que el vigilante alarmase
# por un nodo que su lista no espera.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

LOG=/tmp/arm_launch.log

# El reloj se anota antes de matar, como lo demas. motion_controller y
# tool_manager viven en el reloj del puerto abierto: simulado con el simulador,
# de pared sin puerto o con el brazo real. Antes se relanzaban con use_sim_time
# fijo a true, y sin nadie publicando /clock eso los deja mudos: sus
# temporizadores no disparan y el vigilante acaba levantando una PARADA por un
# nodo sano. Se pregunta a motion_controller en que reloj estaba; si no
# contesta (no estaba, o esta colgado, que es cuando se pulsa este boton) se
# vuelve a pared, que es el reloj que nunca deja a nadie mudo.
#
# Se pregunta ANTES de avisar al vigilante: con motion_controller colgado la
# pregunta se come sus 10 s enteros, y el margen que da expect_restart (35 s)
# tiene que quedar para matar y levantar, no para esperar una respuesta.
RELOJ_SIM=false
if timeout 10 ros2 param get /motion_controller use_sim_time 2>/dev/null | grep -q "True"; then
    RELOJ_SIM=true
fi
echo "   reloj de motion_controller y tool_manager: use_sim_time=$RELOJ_SIM"

# Se avisa al vigilante ANTES de matar. Sin esto, el remedio de una alarma
# generaba otra: al reiniciar, los nodos desaparecen unos segundos, el vigilante
# los echa de menos y levanta una PARADA que bloquea el brazo justo despues de
# haberlo arreglado. No apaga la vigilancia -- las condiciones se siguen
# publicando -- solo dice que un nodo ausente ya esta explicado.
#
# Si el vigilante no esta, esto falla y no pasa nada: no habria quien alarmase.
timeout 10 ros2 service call /system_watchdog/expect_restart     std_srvs/srv/Trigger {} >/dev/null 2>&1 || true

# Se anota ANTES de matar: es la unica forma de devolver la capa como estaba.
HABIA_RUTAS=""; esta_activo route_manager && HABIA_RUTAS=1
HABIA_HERRAMIENTA=""; esta_activo tool_manager && HABIA_HERRAMIENTA=1

# El vigilante NO esta en esta lista, y no por olvido: lea nodos_comun.sh.
bajar() {
    local senal=$1
    matar_nodo "$senal" input_router run
    matar_nodo "$senal" motion_controller run
    matar_nodo "$senal" route_manager launch
    matar_nodo "$senal" tool_manager launch
    matar_nodo "$senal" mode_manager run
}

bajar -TERM
sleep 3
bajar -KILL
sleep 2

# levantar <paquete> <segundos de margen> -- <orden...>
# Si algo sobrevivio a los dos intentos, NO se arranca un segundo encima: dos
# motion_controller no fallan, se pelean, y el sintoma no se parece a la causa.
levantar() {
    local paquete=$1 margen=$2
    shift 3
    if esta_activo "$paquete"; then
        echo "   $paquete sobrevivio al cierre; no arranco otro encima"
        return 0
    fi
    "$@" >> "$LOG" 2>&1 &
    sleep "$margen"
}

# Mismo orden que el arranque: quien publica el estado primero, quien lo
# consulta despues.
levantar mode_manager 2 -- ros2 run mode_manager mode_manager
[ -n "$HABIA_HERRAMIENTA" ] && levantar tool_manager 3 -- ros2 launch tool_manager tool_manager.launch.py fitted_tool:=ar4_gripper use_sim_time:=$RELOJ_SIM
[ -n "$HABIA_RUTAS" ] && levantar route_manager 3 -- ros2 launch route_manager route_manager.launch.py
levantar input_router 3 -- ros2 run input_router input_router
levantar motion_controller 3 -- ros2 run motion_controller motion_controller --ros-args -p use_sim_time:=$RELOJ_SIM

sleep 2
FALTAN=""
for n in mode_manager input_router motion_controller; do
    esta_activo "$n" || FALTAN="$FALTAN $n"
done
if [ -n "$FALTAN" ]; then
    echo "capa reiniciada, pero NO arrancaron:$FALTAN  (mira $LOG)"
    exit 1
fi
echo "capa de aplicacion reiniciada"
