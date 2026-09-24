# nodos_comun.sh — Como se reconoce y como se mata un nodo de este sistema.
#
# Se incluye con `source`; no se ejecuta suelto.
#
# Lleva ademas leer_enlace, al final: en que puerto y en que fase dice
# link_manager que esta el sistema. La usan el lanzador (--estado y su recuento)
# y restart_app.sh (el reloj de la capa sale del puerto), y dos copias de ese
# analisis del mensaje eran una de mas.
#
# It also holds what the launchers and the restart scripts do alike: levantar,
# esperar_bajada, leer_herramienta, the LOG_* paths and PATRON_LANZADORES.
#
# EL PROBLEMA QUE RESUELVE
# `pgrep -f` y `pkill -f` casan contra la linea de comandos completa, y en ROS
# los nombres de los nodos aparecen dentro de la linea de OTROS nodos. Medido en
# esta maquina:
#
#   ros2 run system_watchdog system_watchdog --ros-args
#       -p optional_nodes:=[route_manager,tool_manager,barc_gui]
#
# Buscar "route_manager" encuentra al vigilante. Matar por ese patron se lo
# lleva por delante -- reiniciar la capa de aplicacion mataria justo al nodo que
# vigila si la capa vuelve. Y preguntar por ese patron responde "si, ya esta en
# pie" cuando route_manager no existe, con lo que el lanzador se lo saltaria.
#
# LO QUE SI DISTINGUE
# Cada nodo corre desde su propia ruta de instalacion:
#
#   .../install/route_manager/lib/route_manager/route_manager
#
# `/lib/<paquete>/` solo aparece en la linea de ese nodo. El envoltorio de ros2
# se caza aparte, con el verbo delante ("run x", "launch x"), que tampoco
# aparece dentro de una lista de parametros.
#
# Vale igual para link_manager, el nodo que abre y cierra los puertos: corre
# desde .../lib/link_manager/ como los demas, asi que esta_activo y matar_nodo
# lo cubren sin nada propio.
#
# Nada de esto vale para Gazebo ni MoveIt: no salen de un paquete de este repo.
# Van con patron propio, abajo. link_manager/procesos.py lleva una copia de
# PATRON_GZ_SERVIDOR y PATRON_MOVEIT para vigilar la pila SIM: si cambian aqui,
# cambian alli.

# Ojo con "gz sim" y el espacio: "sim" a secas casa con gz sim y tambien con
# sim_gazebo, asi que un patron "sim" solo casaria con la ruta de mas procesos
# que el de Gazebo.
#
# PATRON_GAZEBO casa con el servidor Y con la ventana, a proposito: es el de
# bajar y listar (la pila de sim_stack.sh, lo que queda tras stop.sh), donde la
# ventana tiene que irse con el resto. Para preguntar si el simulador esta en
# pie NO vale: eso es el servidor, abajo.
PATRON_GAZEBO="gz sim"
PATRON_MOVEIT="moveit_ros_move_group/move_group"

# El servidor y la ventana de Gazebo, por separado. Hacen falta separados desde
# que la ventana se abre y se cierra a mano: "gz sim" a secas casa con las dos,
# asi que con ese patron no se puede preguntar si la ventana esta abierta sin
# que conteste que si porque el servidor lo esta.
#
# Cada uno tiene dos formas segun como arrancara el simulador. Suelto sale como
# `gz sim -s` / `gz sim -g`; cuando el propio launch trae los dos, salen como
# procesos hijos llamados `gz sim server` / `gz sim gui`.
PATRON_GZ_SERVIDOR="gz sim -s|gz sim server"
PATRON_GZ_VENTANA="gz sim -g|gz sim gui"

# El agente micro-ROS, la pila de los puertos USB y WiFi. Tampoco es de este
# repo. stop.sh lo baja con los ajenos desde ya (hoy no casa con nada: nadie lo
# lanza aun); agent.sh y link_manager lo usaran en la fase 5.
PATRON_AGENTE="micro_ros_agent"

# Los dos guiones que link_manager lanza en su propia sesion (procesos.py) y
# que siguen trabajando aunque link_manager muera: restart_clock_nodes.sh
# relanza motion_controller y tool_manager al acabar su espera de /clock (hasta
# 30 s), y sim_stack.sh up sigue subiendo la pila. stop.sh los baja ANTES que
# a los nodos, y restart_app.sh no se cruza con el primero (E-15 y E-23 de la
# auditoria del selector). "up" y no el guion a secas: `sim_stack.sh down` es
# justo lo que stop.sh lanza despues. El corchete es el truco de siempre, por
# si alguien copia el patron a una linea de ordenes (un `ssh maquina 'pkill
# -f ...'`): escrito asi, esa linea no casa consigo misma.
PATRON_AYUDA_RELOJ='restart_clock_node[s]\.sh'
PATRON_AYUDA_PILA='sim_stack\.s[h] up'

# The two launchers, launch_barc.sh and restart_app.sh, matched as the PROCESS
# of the script ("bash .../launch_barc.sh"), not as their name anywhere in a
# command line: the desktop icon runs them inside a `bash -c
# ".../launch_barc.sh ...; read -p ..."` wrapper, and killing that wrapper
# would close the terminal before anyone could read how it ended. A launcher
# closed with Ctrl+C turns itself into stop.sh with exec (cerrar_todo() in
# launch_barc.sh), and that process is "bash .../stop.sh", which this pattern
# does not match: stop.sh never takes down whoever asked for it. The brackets
# keep the pattern from matching a command line that has it written out.
PATRON_LANZADORES='^[^ ]*bash [^ ]*(launch_bar[c]|restart_ap[p])\.sh'

# The logs, one per writer:
#   LOG_NODOS    the nodes: those the launchers start and those the scripts
#                start (Gazebo, move_group, the two clock nodes)
#   LOG_ENLACE   what the scripts link_manager runs say (sim_stack.sh,
#                restart_clock_nodes.sh), each run under its own header
#   LOG_GUI      the interface, whose toolkit writes hundreds of lines that
#                would bury everyone else's
# launch_barc.sh empties the three when it starts, so each holds one launch;
# every other script only appends. link_manager/procesos.py carries a copy of
# the first two: if they change here, they change there.
LOG_NODOS=/tmp/arm_launch.log
LOG_ENLACE=/tmp/arm_link_manager.log
LOG_GUI=/tmp/barc_gui.log


esta_activo() {   # esta_activo <paquete>   -> 0 si el nodo esta corriendo
    pgrep -f -- "/lib/$1/" >/dev/null 2>&1
}


cuantos_activos() {   # cuantos_activos <paquete>   -> cuantas INSTANCIAS hay
    # `/lib/<paquete>/` casa con un proceso por instancia, ni mas ni menos:
    # el envoltorio `ros2 run` no lleva esa ruta. Medido con dos GUIs a la vez,
    # que es como se descubrio que hacia falta contarlas.
    #
    # No vale para Gazebo: alli el patron casa con el sh que lo lanza y con el
    # proceso real, y son un solo Gazebo.
    #
    # Sin el || echo 0 de antes: pgrep -c YA imprime un cero cuando no
    # encuentra nada, y ademas sale con 1. El || anadia un segundo cero, la
    # sustitucion daba dos lineas y la comparacion numerica reventaba. Solo se
    # veia cuando faltaba un nodo, que es justo cuando tiene que funcionar.
    local n
    n=$(pgrep -c -f -- "/lib/$1/" 2>/dev/null)
    echo "${n:-0}"
}


esta_activo_sim() {   # el simulador: Gazebo y MoveIt son dos procesos ajenos
    # El SERVIDOR de Gazebo, no "gz sim" a secas (E-14 de la auditoria del
    # selector): con la ventana abierta y el servidor muerto, "gz sim" seguia
    # casando con `gz sim -g`, y el simulador salia en pie sin nadie que
    # publicara /clock. link_manager miraba lo mismo por su copia del patron, y
    # tomaba el servidor muerto por un simulador en pausa.
    pgrep -f -- "$PATRON_GZ_SERVIDOR" >/dev/null 2>&1 &&
        pgrep -f -- "$PATRON_MOVEIT" >/dev/null 2>&1
}


matar_nodo() {   # matar_nodo <senal> <paquete> [run|launch]
    local senal=$1 paquete=$2 verbo=${3:-run}
    pkill "$senal" -f -- "/lib/$paquete/" 2>/dev/null
    pkill "$senal" -f -- "ros2 $verbo $paquete" 2>/dev/null
    return 0
}


levantar() {   # levantar <paquete> <segundos> <log> [--same-session] -- <orden...>  -> 1 if it was already up
    # Starts <orden> in the background, appending to <log>, and waits
    # <segundos> before returning: the margin the NEXT node needs this one to
    # have been running, not a diagnosis (whether it came up is the caller's
    # to check). Nothing is started over a node that is already up: two
    # motion_controller do not fail, they fight, and the symptom looks nothing
    # like the cause. That case returns 1 and says nothing; what it means is
    # the caller's to say.
    #
    # In a session of its own (setsid), out of the caller's terminal process
    # group: a Ctrl+C there must not reach the nodes as a SIGINT to the whole
    # group, where rclpy and ros2 launch set their own handlers and each would
    # fall whenever and however it happened to. Taking them down is stop.sh's
    # job, in order. The install path is still on the command line, so
    # esta_activo and stop.sh find them the same way.
    #
    # --same-session leaves them in the caller's session. restart_clock_nodes.sh
    # uses it: link_manager already starts that script in a session of its own
    # (procesos.py), which is where it runs in normal use.
    local paquete=$1 margen=$2 log=$3 propia=1
    shift 3
    if [ "$1" = "--same-session" ]; then
        propia=""
        shift
    fi
    shift                         # the --
    esta_activo "$paquete" && return 1
    if [ -n "$propia" ]; then
        setsid "$@" >> "$log" 2>&1 &
    else
        "$@" >> "$log" 2>&1 &
    fi
    [ "$margen" = 0 ] || sleep "$margen"
    return 0
}


esperar_bajada() {   # esperar_bajada <decimas> <paquete...>  -> 0 once none is up, 1 if time ran out
    # Looks every 0.2 s until none of the packages is up -- the node by its
    # install path, or the `ros2 run`/`ros2 launch` wrapper still holding it --
    # for at most <decimas> tenths of a second. A node on TERM is usually gone
    # in under a second, and a fixed sleep would pay the whole margin every
    # time; the margin stays as the upper bound.
    local decimas=$1 t=0 p arriba
    shift
    while :; do
        arriba=""
        for p in "$@"; do
            if esta_activo "$p" ||
                pgrep -f -- "ros2 (run|launch) $p( |\$)" >/dev/null 2>&1; then
                arriba=1
                break
            fi
        done
        [ -z "$arriba" ] && return 0
        [ "$t" -ge "$decimas" ] && return 1
        sleep 0.2
        t=$((t + 2))
    done
}


# leer_herramienta <reserva>: the tool tool_manager has on, in HERRAMIENTA, so
# a restart puts back the same one. Returns 1 when it could not be read and
# <reserva> was used. Needs ROS sourced (it uses the CLI), like its callers.
#
# /tool_state is latched, so the last sample arrives at once even when nobody
# is changing tools. With --field the output is the name and then '---'. The
# name is the line JUST BEFORE '---', not the first one: other text can come
# first on standard output (the echo's own "A message was lost!!!", a Fast DDS
# error), and taken as the name it would bring tool_manager back with that
# text as its tool, or not at all. No '---' means nothing was read in time;
# an empty name WITH '---' is a reading: no tool fitted, and it comes back
# without one.
leer_herramienta() {
    local lectura
    lectura=$(timeout 10 ros2 topic echo /tool_state --once --field name 2>/dev/null)
    if printf '%s\n' "$lectura" | grep -q '^---$'; then
        HERRAMIENTA=$(printf '%s\n' "$lectura" |
            awk '/^---$/ { print previa; exit } { previa = $0 }')
        echo "   herramienta puesta: ${HERRAMIENTA:-ninguna}"
        return 0
    fi
    HERRAMIENTA=$1
    echo "   no pude leer /tool_state; repongo la de reserva: $HERRAMIENTA"
    return 1
}


# Lo que dice /link_state, en tres variables: ENLACE_PUERTO (SIM, USB, WIFI o
# vacio sin puerto), ENLACE_FASE (NO_PORT, CONNECTING...) y ENLACE_DETALLE.
# Devuelve 1 si no contesta nadie. Es enclavado, asi que la ultima muestra
# llega al momento; el plazo solo se paga si link_manager no esta.
# Necesita ROS cargado (usa la CLI), como quien la llama.
leer_enlace() {
    local texto
    ENLACE_PUERTO=""; ENLACE_FASE=""; ENLACE_DETALLE=""
    texto=$(timeout 8 ros2 topic echo /link_state barc_interfaces/msg/LinkState --once \
        --qos-durability transient_local --qos-reliability reliable 2>/dev/null) || return 1
    # Solo las claves de primer nivel: las de ports[] van sangradas o tras '- '.
    local p f
    p=$(printf '%s\n' "$texto" | sed -n 's/^port: //p' | head -1)
    f=$(printf '%s\n' "$texto" | sed -n 's/^phase: //p' | head -1)
    ENLACE_DETALLE=$(printf '%s\n' "$texto" | sed -n 's/^detail: //p' | head -1)
    ENLACE_DETALLE="${ENLACE_DETALLE#\'}"; ENLACE_DETALLE="${ENLACE_DETALLE%\'}"
    case "$p" in 1) ENLACE_PUERTO=SIM ;; 2) ENLACE_PUERTO=USB ;; 3) ENLACE_PUERTO=WIFI ;; esac
    case "$f" in
        0) ENLACE_FASE=NO_PORT ;; 1) ENLACE_FASE=CONNECTING ;; 2) ENLACE_FASE=CONNECTED ;;
        3) ENLACE_FASE=LINK_LOST ;; 4) ENLACE_FASE=DISCONNECTING ;; 5) ENLACE_FASE=FAILED ;;
        *) return 1 ;;
    esac
    return 0
}
