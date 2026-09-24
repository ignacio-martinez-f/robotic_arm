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
# por un nodo que su lista no espera. Y los devuelve en el reloj del puerto
# abierto y con la herramienta que llevaban (abajo, "el puerto").
#
# NO SE CRUZA CON link_manager. Mientras un puerto se abre o se cierra,
# link_manager reinicia motion_controller y tool_manager en el reloj nuevo
# (restart_clock_nodes.sh); este guion se niega a hacer lo mismo a la vez y
# lo dice. Salida: 0 capa reiniciada, 1 alguno no arranco, 2 negado sin tocar
# nada.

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
# La herramienta de reserva: la misma que pone el lanzador.
HERRAMIENTA_RESERVA=ar4_gripper

# negarse <motivo>: no se toca nada y se dice por que, aqui y en el log de los
# nodos. Desde el boton de la GUI este guion va desapegado y nadie lee su
# salida; en el log queda la razon de que la capa no se reiniciara.
negarse() {
    echo "NO reinicio la capa: $1"
    echo "== restart_app.sh $(date -Iseconds): NO reinicio la capa: $1" >> "$LOG"
    exit 2
}

# ---------------------------------------------------------------- el puerto
# Todo se anota antes de matar, y ANTES de avisar al vigilante: cada lectura
# de la CLI puede comerse su plazo entero, y el margen que da expect_restart
# (35 s) tiene que quedar para matar y levantar, no para esperar respuestas.
#
# motion_controller y tool_manager viven en el reloj del puerto abierto:
# simulado con SIM, de pared sin puerto o con el brazo real. Antes se
# preguntaba a motion_controller en que reloj estaba (`ros2 param get`), y ese
# es justo el nodo que puede estar colgado o muerto cuando se pulsa este boton:
# sin respuesta volvia en pared con el simulador abierto, y el brazo dejaba de
# moverse (E-23 de la auditoria del selector). El reloj sale ahora del PUERTO,
# que lo publica link_manager, y link_manager no se reinicia aqui.
#
#   SIM en CONNECTED o LINK_LOST      use_sim_time=true (en LINK_LOST, cuando
#                                     vuelva el /clock, link_manager pasa otra
#                                     vez por el reinicio del reloj)
#   CONNECTING o DISCONNECTING        se niega: link_manager esta a mitad de
#                                     mover el reloj de estos mismos nodos, y
#                                     dos reinicios cruzados dejan el que
#                                     llegue ultimo, en el reloj que sea
#   lo demas (sin puerto, USB, WIFI,  pared, el reloj que nunca deja a nadie
#   FAILED, link_manager mudo)        mudo; al abrir el puerto link_manager los
#                                     pasa al suyo
#
# Tambien se niega si restart_clock_nodes.sh esta corriendo, sea cual sea la
# fase: es el mismo cruce, dicho por el proceso y no por el mensaje.
if pgrep -f -- "$PATRON_AYUDA_RELOJ" >/dev/null 2>&1; then
    negarse "restart_clock_nodes.sh esta cambiando de reloj a motion_controller y tool_manager; espera a que acabe y vuelve a pedirlo"
fi
RELOJ_SIM=false
if ! esta_activo link_manager; then
    echo "   sin link_manager nadie dice el puerto: reloj de pared"
elif ! leer_enlace; then
    echo "   /link_state no contesta: reloj de pared"
else
    case "$ENLACE_FASE" in
        CONNECTING)
            negarse "el puerto${ENLACE_PUERTO:+ $ENLACE_PUERTO} se esta abriendo (CONNECTING) y link_manager va a reiniciar el mismo motion_controller y tool_manager; espera a CONNECTED y vuelve a pedirlo" ;;
        DISCONNECTING)
            negarse "el puerto${ENLACE_PUERTO:+ $ENLACE_PUERTO} se esta cerrando (DISCONNECTING) y link_manager va a reiniciar el mismo motion_controller y tool_manager; espera a que acabe y vuelve a pedirlo" ;;
        CONNECTED|LINK_LOST)
            [ "$ENLACE_PUERTO" = SIM ] && RELOJ_SIM=true ;;
    esac
    echo "   enlace: ${ENLACE_PUERTO:-sin puerto}, fase $ENLACE_FASE"
fi
echo "   reloj de motion_controller y tool_manager: use_sim_time=$RELOJ_SIM"

# Se anota ANTES de matar: es la unica forma de devolver la capa como estaba.
HABIA_RUTAS=""; esta_activo route_manager && HABIA_RUTAS=1
HABIA_HERRAMIENTA=""; esta_activo tool_manager && HABIA_HERRAMIENTA=1

# La herramienta que llevaba puesta, leida de /tool_state como hace
# restart_clock_nodes.sh (alli esta el porque de cada detalle; si cambia alli,
# cambia aqui). Antes volvia siempre ar4_gripper, llevara la que llevara.
# /tool_state es enclavado: se lee aunque nadie cambie de herramienta. Con
# --field sale el nombre y luego '---'; el nombre es la linea JUSTO ANTES de
# '---' (delante puede haber ruido de Fast DDS). Sin '---' no se leyo nada y se
# pone la de reserva; un nombre vacio con '---' SI es una lectura: no llevaba
# herramienta, y asi vuelve.
HERRAMIENTA=""
if [ -n "$HABIA_HERRAMIENTA" ]; then
    LECTURA=$(timeout 10 ros2 topic echo /tool_state --once --field name 2>/dev/null)
    if printf '%s\n' "$LECTURA" | grep -q '^---$'; then
        HERRAMIENTA=$(printf '%s\n' "$LECTURA" |
            awk '/^---$/ { print previa; exit } { previa = $0 }')
        echo "   herramienta puesta: ${HERRAMIENTA:-ninguna}"
    else
        HERRAMIENTA=$HERRAMIENTA_RESERVA
        echo "   no pude leer /tool_state; repongo la de reserva: $HERRAMIENTA"
    fi
fi

# Se avisa al vigilante ANTES de matar. Sin esto, el remedio de una alarma
# generaba otra: al reiniciar, los nodos desaparecen unos segundos, el vigilante
# los echa de menos y levanta una PARADA que bloquea el brazo justo despues de
# haberlo arreglado. No apaga la vigilancia -- las condiciones se siguen
# publicando -- solo dice que un nodo ausente ya esta explicado.
#
# Si el vigilante no esta, esto falla y no pasa nada: no habria quien alarmase.
timeout 10 ros2 service call /system_watchdog/expect_restart     std_srvs/srv/Trigger {} >/dev/null 2>&1 || true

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
    # En su propia sesion, como en launch_barc.sh (alli esta el porque): un
    # Ctrl+C en la terminal desde la que se corrio esto no tiene que llevarse
    # la capa que acaba de levantar.
    setsid "$@" >> "$LOG" 2>&1 &
    sleep "$margen"
}

# Mismo orden que el arranque: quien publica el estado primero, quien lo
# consulta despues.
levantar mode_manager 2 -- ros2 run mode_manager mode_manager
if [ -n "$HABIA_HERRAMIENTA" ]; then
    # Sin herramienta no se pasa fitted_tool: el launch ya la deja vacia.
    if [ -n "$HERRAMIENTA" ]; then
        levantar tool_manager 3 -- ros2 launch tool_manager tool_manager.launch.py fitted_tool:="$HERRAMIENTA" use_sim_time:=$RELOJ_SIM
    else
        levantar tool_manager 3 -- ros2 launch tool_manager tool_manager.launch.py use_sim_time:=$RELOJ_SIM
    fi
fi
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
