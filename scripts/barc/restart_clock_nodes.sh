#!/bin/bash
# restart_clock_nodes.sh — Relanza los dos nodos del reloj en el reloj pedido.
#
#   restart_clock_nodes.sh sim     use_sim_time:=true, el reloj de Gazebo
#   restart_clock_nodes.sh real    use_sim_time:=false, el reloj de pared
#
#   y detras, opcionales, lo que quien llama ya sabe (link_manager los pasa):
#     --avisado              el vigilante ya tiene su expect_restart
#     --clock-oido           ya se oyo un mensaje de /clock (solo con `sim`)
#     --herramienta=NOMBRE   la que lleva tool_manager; vacio, ninguna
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
# - Avisa al vigilante (expect_restart) antes de matar, como restart_app.sh,
#   salvo que quien llama ya lo hiciera (--avisado): un aviso por reinicio.
# - Devuelve lo que habia: tool_manager solo si estaba, y con la herramienta
#   que llevaba puesta (la de --herramienta=, o leida de /tool_state antes de
#   matar; si no se puede leer, ar4_gripper, la que pone el lanzador).
#   motion_controller siempre: es un nodo de la capa base y sin el no se
#   mueve nada.
# - Si algo sobrevive al TERM y al KILL no arranca otro encima: dos
#   motion_controller no fallan, se pelean.
#
# LO QUE NO REPITE SI QUIEN LLAMA YA LO SABE
# Este paso esta en el camino de cada conexion -- el arranque por el icono
# pasa por el igual que Abrir desde el selector (D6) -- y costaba unos 20 s,
# casi todos esperando (E-10 de la auditoria del selector):
#   - comprobar /clock por la CLI, en frio: unos 6 s. sim_stack.sh para el
#     demonio de ros2, asi que cada `ros2 ...` de aqui descubre el grafo desde
#     cero;
#   - expect_restart por la CLI, cuando link_manager ya lo habia pedido, y
#     leer /tool_state con `echo --once`: unos 7,6 s entre los dos;
#   - sleep 3 tras el TERM y sleep 2 tras el KILL, fijos: 5,2 s, con los dos
#     nodos muertos en menos de un segundo.
# link_manager tiene un participante vivo desde el arranque, con el grafo ya
# descubierto: oye /clock y /tool_state al momento y ya ha avisado al
# vigilante. Asi que lo dice con los flags de arriba y este script se salta lo
# suyo. Sin flags -- a mano, o si link_manager no llego a oir algo -- hace lo
# de siempre, CLI incluida: los flags ahorran tiempo, no cambian el resultado.
# Y el cierre ya no duerme a ciegas: mira cada 0,2 s si queda alguno, con los
# mismos 3 s y 2 s de antes como maximo.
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
    echo "uso: $(basename "$0") sim | real  [--avisado] [--clock-oido] [--herramienta=NOMBRE]"
    echo ""
    echo "  sim   relanza motion_controller y tool_manager con use_sim_time:=true"
    echo "        (espera oir /clock, hasta 30 s; si no, sale 3 sin tocar nada)"
    echo "  real  los relanza con use_sim_time:=false, en reloj de pared"
    echo ""
    echo "  --avisado             no llama a expect_restart: ya lo hizo quien llama"
    echo "  --clock-oido          no espera /clock: quien llama ya oyo un mensaje"
    echo "  --herramienta=NOMBRE  no lee /tool_state: repone esta (vacio, ninguna)"
    echo ""
    echo "Salida: 0 en pie, 1 alguno no arranco, 2 argumento malo, 3 sim sin /clock."
}

case "${1:-}" in
    sim)         RELOJ_SIM=true ;;
    real)        RELOJ_SIM=false ;;
    --ayuda|-h)  ayuda; exit 0 ;;
    *)           ayuda; exit 2 ;;
esac
shift

# Lo que quien llama ya sabe. Vacio: se averigua aqui, como siempre.
AVISADO=""
CLOCK_OIDO=""
HERRAMIENTA_DADA=""
HERRAMIENTA_PASADA=""
while [ $# -gt 0 ]; do
    case "$1" in
        --avisado)        AVISADO=1 ;;
        --clock-oido)     CLOCK_OIDO=1 ;;
        # Con '=' y no como argumento aparte: "sin herramienta" es un nombre
        # vacio, y un argumento vacio detras de --herramienta no se distingue
        # de haberlo olvidado.
        --herramienta=*)  HERRAMIENTA_DADA=1; HERRAMIENTA_PASADA="${1#*=}" ;;
        *)                ayuda; exit 2 ;;
    esac
    shift
done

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

# Con --clock-oido no se espera nada: quien llama oyo un mensaje de /clock
# desde un participante que lleva vivo todo el arranque, y un mensaje recibido
# no puede ser falso (arriba). Es lo que ahorra estos segundos en cada
# conexion; sin el flag se espera como siempre, reintento de 3 incluido.
if [ "$RELOJ_SIM" = true ] && [ -n "$CLOCK_OIDO" ]; then
    echo "   /clock oido por quien llama; no lo espero otra vez"
elif [ "$RELOJ_SIM" = true ]; then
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
# UNA vez por reinicio: con --avisado ya lo hizo quien llama (link_manager, en
# el mismo instante en que lanza esto), y pedirlo otra vez solo costaba unos
# segundos de CLI y un segundo "reinicio anunciado" en el registro.
if [ -n "$AVISADO" ]; then
    echo "   vigilante ya avisado por quien llama"
else
    timeout 10 ros2 service call /system_watchdog/expect_restart std_srvs/srv/Trigger {} >/dev/null 2>&1 || true
fi

# ---------------------------------------------------------------- anotar
# Todo lo que haya que devolver se anota ANTES de matar.
HABIA_HERRAMIENTA=""; esta_activo tool_manager && HABIA_HERRAMIENTA=1
HERRAMIENTA=""
if [ -n "$HABIA_HERRAMIENTA" ] && [ -n "$HERRAMIENTA_DADA" ]; then
    # Quien llama la leyo de /tool_state por suscripcion, que es la misma
    # fuente que el `echo --once` de abajo sin sus segundos de descubrimiento.
    HERRAMIENTA=$HERRAMIENTA_PASADA
    echo "   herramienta puesta (dicha por quien llama): ${HERRAMIENTA:-ninguna}"
elif [ -n "$HABIA_HERRAMIENTA" ]; then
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

# Si queda alguno de los dos: el nodo por su ruta, o su envoltorio de ros2.
queda_alguno() {
    esta_activo motion_controller || esta_activo tool_manager ||
        pgrep -f -- "ros2 run motion_controller" >/dev/null 2>&1 ||
        pgrep -f -- "ros2 launch tool_manager" >/dev/null 2>&1
}

# esperar_bajada <decimas>: mira cada 0,2 s hasta que no quede ninguno, como
# mucho esas decimas de segundo. 0 si se fueron todos.
# Sustituye a los sleep 3 y sleep 2 fijos de antes: con TERM los dos se van
# en menos de un segundo, y esos 5 s se pagaban enteros en cada conexion. Los
# plazos siguen siendo los mismos 3 s y 2 s, ahora como maximo.
esperar_bajada() {
    local decimas=$1 t=0
    while queda_alguno; do
        [ "$t" -ge "$decimas" ] && return 1
        sleep 0.2
        t=$((t + 2))
    done
    return 0
}

bajar -TERM
if ! esperar_bajada 30; then
    echo "   alguno sigue en pie 3 s despues del TERM; KILL"
    bajar -KILL
    esperar_bajada 20
fi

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
    # 0,2 s y no 1: aparecen en `ps` en poco mas de un segundo, y cada vuelta
    # de mas es tiempo de conexion que no hace nada.
    sleep 0.2
done
echo "nodos del reloj en pie ($ESPERADOS), use_sim_time=$RELOJ_SIM"
exit 0
