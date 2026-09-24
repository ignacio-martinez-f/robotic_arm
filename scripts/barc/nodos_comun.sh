# nodos_comun.sh — Como se reconoce y como se mata un nodo de este sistema.
#
# Se incluye con `source`; no se ejecuta suelto.
#
# Lleva ademas leer_enlace, al final: en que puerto y en que fase dice
# link_manager que esta el sistema. La usan el lanzador (--estado y su recuento)
# y restart_app.sh (el reloj de la capa sale del puerto), y dos copias de ese
# analisis del mensaje eran una de mas.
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
