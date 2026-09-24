# nodos_comun.sh — Como se reconoce y como se mata un nodo de este sistema.
#
# Se incluye con `source`; no se ejecuta suelto.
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
