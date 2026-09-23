#!/bin/bash
# sim_stack.sh — La pila del puerto simulador: subirla, bajarla, mirarla.
#
#   sim_stack.sh up [--ventana] [mundo]
#   sim_stack.sh down
#   sim_stack.sh estado
#
# La pila es lo que el simulador pone en el lugar del brazo: Gazebo con sus
# controladores, robot_state_publisher, el puente de /clock y move_group. Todo
# sale de un solo `sim_moveit.launch.py`.
#
# POR QUE ESTO ES UN SCRIPT APARTE
# Hasta ahora subirla era el paso 1 de launch_barc.sh y bajarla era media lista
# de AJENOS de stop.sh. Asi solo se podia tener simulador levantando o tirando
# el sistema entero. Con el selector de puerto, el simulador pasa a ser uno de
# los tres puertos, y abrirlo o cerrarlo es algo que se hace con el resto del
# sistema en pie: lo llama link_manager al abrir o cerrar el puerto SIM, y lo
# puede llamar una persona desde una consola. Los dos lanzan la misma orden y
# esperan lo mismo, porque es este fichero y no una copia de el.
#
# Los otros dos puertos, USB y WiFi, tendran su pareja (agent.sh) con los mismos
# tres verbos. Quien los llama no necesita saber mas del puerto que eso.
#
# LO QUE PROMETE CADA VERBO
# up     No sube nada encima de lo que ya esta: si el simulador esta en pie dice
#        "ya en pie" y sale 0 sin tocarlo, igual que el lanzador con cada nodo.
#        Si no, lanza y NO da la pila por subida hasta ver SERVIDAS las dos
#        acciones de las que vive el movimiento: `move_action` (move_group, lo
#        que esperaba el lanzador desde siempre) y
#        `arm_controller/follow_joint_trajectory` (los controladores ya
#        cargados dentro de Gazebo).
#        Codigos de salida, para quien lo llama desde un programa:
#          0  las dos con servidor (o ya estaba en pie)
#          1  no aparecieron en 120 s; lo que se lanzo se queda como esta, para
#             que el log y los procesos cuenten que paso. Bajarlo es `down`.
#          2  el mundo pedido no existe; no se lanza nada
# down   TERM y luego KILL sobre la parte de simulador de la lista de AJENOS de
#        stop.sh, imprimiendo cada proceso con su PID antes de bajarlo. Sale 1
#        si algo sobrevive a los dos.
# estado Dice si el simulador esta en pie (la misma pregunta que el lanzador:
#        esta_activo_sim) y los PID de cada proceso de la pila. No toca nada.
#
# EL MUNDO
# Un nombre suelto se busca en sim_gazebo/worlds y en
# robotic_arm_external/barc/worlds, las dos carpetas que gazebo.launch.py pone
# en GZ_SIM_RESOURCE_PATH. Se comprueba AQUI antes de lanzar porque Gazebo con
# un mundo que no existe no falla deprisa: sale con un error enterrado en el log
# y el que espera move_action se come los dos minutos enteros para nada.
#
# EL RELOJ NACE DEL DE PARED (D16.1)
# `up` arranca Gazebo con initial_sim_time:=$(date +%s), con ventana y sin
# ella: el reloj simulado empieza en el segundo de pared en que se abre el
# puerto, no en cero. Los nodos que no se reinician con el puerto (la GUI,
# mode_manager) guardan un buffer tf de una conexion a la siguiente, y con un
# Gazebo que volvia a nacer en cero cada transformada nueva llevaba un sello
# MENOR que la ultima que tenian: tf2 la tiraba (TF_OLD_DATA) y el brazo se
# quedaba pintado en la pose de la sesion anterior (E-03 de la auditoria).
# Naciendo del de pared, cada sesion sella despues que la anterior, y simulado y
# pared quedan juntos salvo la deriva del factor de tiempo real. El reloj de
# pared de la maquina NO se toca: es de todos y no es el problema.
#
# RADIO DE ACCION
# robot_state_publisher, rviz2 y parameter_bridge se matan por el nombre a
# secas, y eso alcanza a los de OTROS workspaces de la maquina. Es lo mismo que
# hacia stop.sh y la razon esta en su cabecera; por eso `down` lista cada
# proceso ajeno con su PID antes de matarlo.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
# El mismo fichero que el lanzador. Aqui solo se ANADE: launch_barc.sh lo vacia
# al empezar, y lo que diga el simulador tiene que quedar debajo de eso, no
# borrarlo.
LOG=/tmp/arm_launch.log
MUNDO_POR_DEFECTO=arm_world.sdf
ESPERA_MAX=120

source "$SCRIPT_DIR/nodos_comun.sh"

# La parte de simulador de AJENOS de stop.sh. Gazebo y MoveIt no salen de un
# paquete de este repo, asi que van por patron propio; los dos primeros viven en
# nodos_comun.sh para no tener la misma cadena escrita en dos sitios.
PILA_SIM="$PATRON_GAZEBO|$PATRON_MOVEIT|sim_moveit.launch.py|robot_state_publisher|ros_gz_bridge|parameter_bridge|gz-sim-server|gz-sim-gui|rviz2"

ayuda() {
    echo "uso: $(basename "$0") up [--ventana] [mundo] | down | estado"
    echo ""
    echo "  up      sube Gazebo + MoveIt2 y espera move_action y el arm_controller (hasta ${ESPERA_MAX} s)"
    echo "          --ventana   con la ventana de Gazebo (por defecto, sin ella)"
    echo "          mundo       nombre en sim_gazebo/worlds o robotic_arm_external/barc/worlds,"
    echo "                      o una ruta (por defecto $MUNDO_POR_DEFECTO)"
    echo "  down    baja Gazebo, MoveIt2, robot_state_publisher, el puente y RViz"
    echo "  estado  dice si el simulador esta en pie y con que PID"
    echo ""
    echo "Salida de up: 0 en pie, 1 no llego en ${ESPERA_MAX} s, 2 el mundo no existe."
}

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
cargar_ros() {
    if [ ! -f "$WS/install/setup.bash" ]; then
        echo "No encuentro el workspace compilado en:"
        echo "   $WS/install"
        echo "Compilalo antes:  cd $WS && colcon build --symlink-install"
        exit 1
    fi
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"
    set -u
}

# Imprime cada proceso de la pila con su PID, con un prefijo que dice por que se
# lista. Sin procesos no imprime nada.
listar_pila() {   # listar_pila <prefijo>
    pgrep -a -f -- "$PILA_SIM" 2>/dev/null | while read -r pid orden; do
        echo "  $1 -> PID $pid: $orden"
    done
}

# ---------------------------------------------------------------- mundo
# Devuelve 0 si el mundo existe. Con una barra dentro es una ruta y se mira tal
# cual; si no, en las dos carpetas de mundos, en el mismo orden que
# GZ_SIM_RESOURCE_PATH: la del paquete primero.
existe_mundo() {   # existe_mundo <mundo>
    local mundo=$1 share externa
    case "$mundo" in
        */*) [ -f "$mundo" ]; return ;;
    esac
    share="$(ros2 pkg prefix sim_gazebo 2>/dev/null)/share/sim_gazebo/worlds"
    [ -f "$share/$mundo" ] && return 0
    # La carpeta externa sale de barc.rutas, la misma funcion con la que la
    # resuelve gazebo.launch.py: ARM_EXTERNAL_ROOT incluido. Escribirla aqui a
    # mano seria la segunda copia de una ruta, y la primera en desincronizarse.
    externa="$(python3 -c 'from barc.rutas import external_path; print(external_path("barc", "worlds"))' 2>/dev/null)"
    [ -n "$externa" ] && [ -f "$externa/$mundo" ]
}

# ---------------------------------------------------------------- verbos
# 0 si la accion tiene al menos un servidor. Un cliente no cuenta: la razon
# esta en subir(), junto a la espera.
accion_servida() {   # accion_servida <accion>
    ros2 action info "/$1" 2>/dev/null | grep -q "Action servers: [1-9]"
}

subir() {
    local ventana="" mundo="$MUNDO_POR_DEFECTO"
    while [ $# -gt 0 ]; do
        case "$1" in
            --ventana) ventana=1 ;;
            -*) echo "argumento no reconocido: $1  (prueba --ayuda)"; exit 1 ;;
            *)  mundo=$1 ;;
        esac
        shift
    done

    if esta_activo_sim; then
        echo "   ya en pie, no lo toco: simulador (Gazebo + MoveIt2)"
        return 0
    fi

    cargar_ros
    if ! existe_mundo "$mundo"; then
        echo "   el mundo '$mundo' no existe: ni en sim_gazebo/worlds ni en la carpeta"
        echo "   externa de mundos (robotic_arm_external/barc/worlds). No lanzo nada."
        exit 2
    fi

    echo "== Simulador (Gazebo + MoveIt2, mundo $mundo)"
    # Desapegado con setsid: quien lo pide -- el lanzador, link_manager, una
    # consola -- puede irse sin llevarse la pila. Se baja con `down`, nunca
    # porque se cerro un terminal.
    #
    # Sin ventana se pisa gz_args para pedir el servidor solo (-s). Con ventana
    # NO se pasa gz_args: el del propio launch trae la ventana y su
    # --gui-config, que es la que deja la escena encuadrada; escribirlo aqui
    # seria la segunda copia de esa ruta.
    #
    # El inicio del reloj va en los dos: la razon esta en la cabecera (D16.1).
    local inicio
    inicio=$(date +%s)
    echo "   reloj simulado desde el segundo de pared $inicio"
    if [ -n "$ventana" ]; then
        setsid ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false world:="$mundo" \
            initial_sim_time:="$inicio" >> "$LOG" 2>&1 < /dev/null &
    else
        setsid ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false world:="$mundo" \
            gz_args:="-s -r -v1" initial_sim_time:="$inicio" >> "$LOG" 2>&1 < /dev/null &
    fi

    # Se espera a que las dos acciones de las que vive el movimiento tengan
    # SERVIDOR. Tres trampas medidas aqui, cada una con la pila sin subir y la
    # espera saliendo 0 al primer vistazo:
    #
    # - move_action sola no basta: move_group no depende de Gazebo. Con un
    #   mundo roto, Gazebo se muere al leerlo, move_group sube igual y
    #   move_action aparece a los 3 s. El servidor de
    #   arm_controller/follow_joint_trajectory, en cambio, vive DENTRO de
    #   Gazebo (gz_ros2_control) y solo existe cuando el spawner ha cargado los
    #   controladores: verlo es ver que el brazo simulado existe.
    # - `ros2 action list` no vale para eso: lista tambien las acciones que
    #   solo tienen CLIENTE. move_group es cliente del arm_controller, asi que
    #   con Gazebo muerto la accion salia listada igual. Y con el resto del
    #   sistema en pie (link_manager abriendo el puerto) motion_controller es
    #   cliente de move_action. Por eso `ros2 action info` y sus
    #   "Action servers".
    # - El demonio de ros2 recuerda lo que vio aunque ya no exista: con la pila
    #   recien bajada por `down` seguia contestando el arm_controller del
    #   Gazebo matado con KILL. Se tira aqui, y el siguiente `ros2` lo vuelve a
    #   arrancar limpio, con lo que ve la red de ahora.
    #
    # El plazo se cuenta en reloj de pared (SECONDS) y no sumando los sleep:
    # cada consulta tarda lo suyo, la primera tras tirar el demonio unos
    # segundos, y sumando solo los sleep el tiempo anunciado sale menor que el
    # que paso.
    ros2 daemon stop >/dev/null 2>&1
    local desde=$SECONDS
    until accion_servida move_action &&
          accion_servida arm_controller/follow_joint_trajectory; do
        sleep 2
        if [ $((SECONDS - desde)) -ge "$ESPERA_MAX" ]; then
            echo "   Gazebo/MoveIt no levantaron en $((ESPERA_MAX / 60)) minutos. El log:"
            tail -20 "$LOG"
            exit 1
        fi
    done
    echo "   simulador en pie: move_action y arm_controller servidos a los $((SECONDS - desde)) s"
    return 0
}

bajar_pila() {   # bajar_pila <senal>
    local senal=$1 patron
    # Se listan antes de matarlos: estos patrones casan con cualquier workspace
    # de la maquina, y esta lista es la unica prueba de que se los llevo este
    # script. La pasada de -KILL muestra ademas quien no obedecio al -TERM.
    listar_pila "ajeno ${senal#-}"
    echo "$PILA_SIM" | tr '|' '\n' | while read -r patron; do
        [ -n "$patron" ] && pkill "$senal" -f -- "$patron" 2>/dev/null
    done
    sleep 2
    return 0
}

bajar() {
    bajar_pila -TERM
    # Lo que siga en pie despues de un SIGTERM no va a salir solo.
    bajar_pila -KILL
    # Se comprueba en vez de darlo por hecho, como en stop.sh.
    if pgrep -f -- "$PILA_SIM" >/dev/null 2>&1; then
        echo "NO se pudo bajar del todo el simulador, sigue en pie:"
        listar_pila "queda"
        exit 1
    fi
    echo "simulador abajo"
}

estado() {
    if esta_activo_sim; then
        echo "   [si] simulador (Gazebo + MoveIt2)"
    else
        echo "   [no] simulador (Gazebo + MoveIt2)"
    fi
    # Tambien con [no]: una pila a medias (Gazebo sin move_group, un
    # robot_state_publisher huerfano) es justo lo que hay que ver.
    listar_pila "pila"
}

case "${1:-}" in
    up)          shift; subir "$@" ;;
    down)        bajar ;;
    estado)      estado ;;
    --ayuda|-h)  ayuda ;;
    *)           ayuda; exit 1 ;;
esac
