#!/bin/bash
# restart_clock_nodes.sh — Relanza los dos nodos del reloj en el reloj pedido.
#
#   restart_clock_nodes.sh sim     use_sim_time:=true, el reloj de Gazebo
#   restart_clock_nodes.sh real    use_sim_time:=false, el reloj de pared
#
# Baja y sube motion_controller y tool_manager, y NADA MAS.
#
# POR QUE HACE FALTA
# Esos dos nodos viven en el reloj del ejecutor: con el simulador, en el tiempo
# simulado que Gazebo publica en /clock; sin puerto o con el brazo real, en el
# de pared. Con use_sim_time y sin nadie publicando /clock el reloj ROS se
# queda en cero y sus temporizadores no disparan: el nodo esta vivo y no hace
# nada (medido en la fase 1). Y conmutar use_sim_time en caliente deja buferes
# de TF con sellos de dos relojes. Asi que el reloj no se cambia: se reinicia
# el nodo con el nuevo. Cada vez que nace o muere un /clock -- abrir el puerto
# SIM, cerrarlo, relanzar Gazebo -- alguien llama a esto con el reloj que toca.
# Relanzar move_group o el agente no toca el reloj y no pasa por aqui.
#
# POR QUE NO ES UN FLAG DE restart_app.sh
# El contrato de restart_app.sh es "los cinco de la capa", y este es el
# contrario: solo los dos del reloj. mode_manager no se toca nunca por una
# conexion -- el paro virtual y el modo base viven en su memoria, y un paro
# pulsado sin puerto tiene que seguir enclavado despues de conectar --, e
# input_router y route_manager van en pared y guardan estado (el dueno del
# brazo, la biblioteca) que no hay motivo para perder.
#
# LO QUE PROMETE
# - Con `sim`, antes de tocar nada, exige oir /clock: espera un mensaje, con
#   plazo (RELOJ_INTENTOS x RELOJ_PLAZO s, 30 s como mucho). Si no llega
#   ninguno sale 3 sin haber bajado a nadie: arrancar en tiempo simulado sin
#   reloj es arrancar mudo, y el vigilante acabaria levantando una PARADA por
#   un nodo sano. El 3 es reintentable: quien llama puede volver a pedirlo
#   (link_manager lo hace, ver su README).
# - Avisa al vigilante (expect_restart) antes de matar, como restart_app.sh.
# - Devuelve lo que habia: tool_manager solo si estaba, y con la herramienta
#   que llevaba puesta (leida de /tool_state antes de matar; si no se puede
#   leer, ar4_gripper, la que pone el lanzador). motion_controller siempre: es
#   un nodo de la capa base y sin el no se mueve nada.
# - Si algo sobrevive al TERM y al KILL no arranca otro encima: dos
#   motion_controller no fallan, se pelean.
#
# Codigos de salida, para quien lo llama desde un programa (link_manager):
#   0  los dos (o motion_controller, si no habia tool_manager) en pie
#   1  alguno no arranco; el log es /tmp/arm_launch.log
#   2  argumento no reconocido
#   3  `sim` y ningun mensaje de /clock en el plazo; no se ha tocado nada
#
# EL BRAZO NO SE MUEVE POR ESTO, por lo mismo que en restart_app.sh: ninguno
# de los dos manda al hardware por su cuenta.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
LOG=/tmp/arm_launch.log
# Lo que espera cada nodo a verse en `ps` despues de lanzarlo.
ESPERA_MAX=20
# La herramienta de reserva: la misma que pone el lanzador.
HERRAMIENTA_RESERVA=ar4_gripper

ayuda() {
    echo "uso: $(basename "$0") sim | real"
    echo ""
    echo "  sim   relanza motion_controller y tool_manager con use_sim_time:=true"
    echo "        (espera oir /clock, hasta 30 s; si no, sale 3 sin tocar nada)"
    echo "  real  los relanza con use_sim_time:=false, en reloj de pared"
    echo ""
    echo "Salida: 0 en pie, 1 alguno no arranco, 2 argumento malo, 3 sim sin /clock."
}

case "${1:-}" in
    sim)         RELOJ_SIM=true ;;
    real)        RELOJ_SIM=false ;;
    --ayuda|-h)  ayuda; exit 0 ;;
    *)           ayuda; exit 2 ;;
esac

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

# ---------------------------------------------------------------- /clock
# Se espera un MENSAJE de /clock, con plazo, y no se cuentan publicadores.
# Contarlos (`ros2 topic info /clock --no-daemon --spin-time 3`) daba falsos
# negativos: con /clock publicado desde hacia 24 s, 2 de 12 comprobaciones
# dijeron 0 publicadores, porque un participante nuevo no siempre descubre
# todo el grafo en 3 s (E-01 de la auditoria del selector). Y un 0 falso aqui
# era un FAILED sin reintento con la pila sana. Un mensaje recibido, en
# cambio, no puede ser falso, y la espera dura lo que tarde el
# descubrimiento: acerto 10 de 10.
# Sin el demonio de ros2 y con el tipo dicho, por la misma razon que antes:
# el demonio recuerda lo que vio aunque ya no exista (el puente de /clock de
# un Gazebo muerto), la trampa que sim_stack.sh esquiva al esperar sus
# acciones. Con un mensaje de por medio tampoco engana, pero asi no hay que
# pensarlo.
# Hasta RELOJ_INTENTOS esperas de RELOJ_PLAZO s cada una, cada una con un
# proceso nuevo: solo cuando ninguna ha oido nada se sale con 3.
# Lo oido es la linea que es SOLO un numero (los segundos del reloj), no la
# primera: Fast DDS escribe sus errores por la salida estandar ("RTPS_
# TRANSPORT_SHM Error ... open_and_lock_file failed", visto tras matar nodos
# con KILL), y tomar la primera linea daba por oido un /clock que no llego.
RELOJ_PLAZO=10
RELOJ_INTENTOS=3

oir_clock() {
    timeout "$RELOJ_PLAZO" ros2 topic echo /clock rosgraph_msgs/msg/Clock \
        --once --no-daemon --field clock.sec 2>/dev/null | grep -m1 -E '^[0-9]+$'
}

if [ "$RELOJ_SIM" = true ]; then
    SEG=""
    for intento in $(seq 1 "$RELOJ_INTENTOS"); do
        SEG=$(oir_clock)
        [ -n "$SEG" ] && break
        echo "   /clock sin mensajes en ${RELOJ_PLAZO} s (intento $intento de $RELOJ_INTENTOS)"
    done
    if [ -z "$SEG" ]; then
        echo "   nadie publica /clock: no relanzo nada en tiempo simulado"
        echo "   (sube antes el simulador: $SCRIPT_DIR/sim_stack.sh up)"
        exit 3
    fi
    echo "   /clock publicado (t=$SEG s)"
fi

# ---------------------------------------------------------------- aviso
# Se avisa al vigilante ANTES de matar: la razon esta en restart_app.sh. Si no
# esta, falla y no pasa nada: no habria quien alarmase.
timeout 10 ros2 service call /system_watchdog/expect_restart std_srvs/srv/Trigger {} >/dev/null 2>&1 || true

# ---------------------------------------------------------------- anotar
# Todo lo que haya que devolver se anota ANTES de matar.
HABIA_HERRAMIENTA=""; esta_activo tool_manager && HABIA_HERRAMIENTA=1
HERRAMIENTA=""
if [ -n "$HABIA_HERRAMIENTA" ]; then
    # /tool_state es enclavado: se lee aunque nadie cambie de herramienta. Con
    # --field sale el nombre y luego '---'; sin '---' no se leyo nada (el nodo
    # no contesto a tiempo) y se pone la de reserva. Un nombre vacio con '---'
    # SI es una lectura: no llevaba herramienta, y asi vuelve.
    # El nombre es la linea JUSTO ANTES de '---', no la primera: delante puede
    # haber ruido por la salida estandar (el "A message was lost!!!" del
    # propio echo, un error de Fast DDS), y con la primera linea tool_manager
    # volvia con fitted_tool:="A message was lost!!!" -- sin herramienta -- o
    # no volvia (el launch no traga el texto del error): visto en las pruebas
    # de este mismo paso del reloj.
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

# ---------------------------------------------------------------- bajar
# Solo estos dos. matar_nodo caza por la ruta de instalacion, que no aparece en
# la linea de ningun otro nodo: la razon esta en nodos_comun.sh.
bajar() {
    local senal=$1
    matar_nodo "$senal" motion_controller run
    matar_nodo "$senal" tool_manager launch
}

bajar -TERM
sleep 3
bajar -KILL
sleep 2

# ---------------------------------------------------------------- levantar
# levantar <paquete> -- <orden...>
# Igual que en restart_app.sh: si sobrevivio a los dos intentos, NO se arranca
# un segundo encima.
levantar() {
    local paquete=$1
    shift 2
    if esta_activo "$paquete"; then
        echo "   $paquete sobrevivio al cierre; no arranco otro encima"
        return 0
    fi
    "$@" >> "$LOG" 2>&1 &
}

echo "== motion_controller y tool_manager con use_sim_time=$RELOJ_SIM"
if [ -n "$HABIA_HERRAMIENTA" ]; then
    # Sin herramienta no se pasa fitted_tool: el launch ya la deja vacia.
    if [ -n "$HERRAMIENTA" ]; then
        levantar tool_manager -- ros2 launch tool_manager tool_manager.launch.py \
            fitted_tool:="$HERRAMIENTA" use_sim_time:=$RELOJ_SIM
    else
        levantar tool_manager -- ros2 launch tool_manager tool_manager.launch.py \
            use_sim_time:=$RELOJ_SIM
    fi
fi
levantar motion_controller -- ros2 run motion_controller motion_controller \
    --ros-args -p use_sim_time:=$RELOJ_SIM

# ---------------------------------------------------------------- comprobar
ESPERADOS="motion_controller"
[ -n "$HABIA_HERRAMIENTA" ] && ESPERADOS="tool_manager $ESPERADOS"
desde=$SECONDS
while :; do
    FALTAN=""
    for n in $ESPERADOS; do
        esta_activo "$n" || FALTAN="$FALTAN $n"
    done
    [ -z "$FALTAN" ] && break
    if [ $((SECONDS - desde)) -ge "$ESPERA_MAX" ]; then
        echo "NO arrancaron:$FALTAN  (mira $LOG)"
        exit 1
    fi
    sleep 1
done
echo "nodos del reloj en pie ($ESPERADOS), use_sim_time=$RELOJ_SIM"
exit 0
