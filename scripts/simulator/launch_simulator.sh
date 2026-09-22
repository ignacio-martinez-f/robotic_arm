#!/bin/bash
# launch_simulator.sh — Levanta el simulador del brazo: Gazebo + MoveIt2, la
# capa de aplicacion, y los nodos que se elijan.
#
# Los perifericos SON opcionales de verdad: el sistema entero funciona sin
# ninguno. Poder elegirlos no es un capricho de arranque, es la consecuencia de
# que input_router sea una puerta -- una instalacion sin pantalla que reciba
# ordenes por HTTP, o un equipo remoto por ssh, no quiere ni GUI ni mando.
#
# NO LEVANTA NADA QUE YA ESTE EN PIE
# Un lanzador que arranca a ciegas deja dos GUIs hablando con el mismo brazo, o
# dos motion_controller mandando a la vez, y el segundo no falla: se pelea con
# el primero. Aqui cada nodo se comprueba antes, y lo que ya corre se deja como
# esta y se dice.
#
# El efecto buscado es que para reiniciar algo haya que BAJARLO primero. Este
# script no mata nada, nunca: eso es stop.sh. Asi no hay forma de relanzar
# encima sin darse cuenta de que lo anterior seguia vivo.
#
# NI DA POR LEVANTADO LO QUE NO HA VISTO EN PIE
# Lanzar no es levantar: lo que falla al arrancar se muere en el primer segundo
# y el `&` se queda igual de contento. Por eso cada nodo se comprueba tambien
# DESPUES, y el recuento del final nombra lo que no llego -- opcionales
# incluidos -- y dice en que fichero esta escrito el porque.
#
# Y haberlo visto en pie UNA vez tampoco basta. Cada nodo se apunta al vencer su
# propio margen, que son dos o tres segundos, y por delante le queda todo el
# arranque de los que vienen detras para morirse sin testigos. Por eso el
# recuento del final no repasa solo a los que tardaban: rehace la lista de
# levantados mirando quien sigue en pie AHORA.

set -u

# Rutas relativas al propio script: asi el lanzador se mueve con el repo y no
# hay que tocar nada al llevarlo a otra maquina.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/simulator/ros2_ws"
LOG=/tmp/arm_launch.log

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "No encuentro el workspace compilado en:"
    echo "   $WS/install"
    echo "Compilalo antes:  cd $WS && colcon build --symlink-install"
    exit 1
fi

# Que se quiere en pie. Los cuatro que el vigilante trata como opcionales.
QUIERO_GUI=""
QUIERO_MANDO=""
QUIERO_RUTAS=1
QUIERO_HERRAMIENTA=1
SOLO_ESTADO=""
PREGUNTAR=1
# SIN ventana por defecto. Con la vista 3D dentro de la interfaz y esta
# maximizada, la ventana de Gazebo no tiene donde caber, y el servidor solo
# cuesta bastante menos maquina. Cuando hace falta ver la escena del simulador
# se abre desde el menu Extras de la interfaz, que llama a gazebo_gui.sh.
VENTANA_GZ=""
# Cual de las dos interfaces se abre. Vacio: barc_gui, la de C++, que es la que
# empotra la vista 3D. sim_gui sigue disponible mientras siga en el arbol.
GUI_VIEJA=""

ayuda() {
    echo "uso: $(basename "$0") [opciones]"
    echo ""
    echo "  --gui | --mando | --ambos | --ninguno   que perifericos se quieren"
    echo "  --sin-rutas                            no levantar route_manager"
    echo "  --sin-herramienta                      no levantar tool_manager"
    echo "  --sin-ventana                          Gazebo sin su ventana 3D (por defecto)"
    echo "  --con-ventana                          Gazebo con su ventana 3D desde el arranque"
    echo "  --gui-vieja                            sim_gui (Python) en vez de barc_gui"
    echo "  --estado                               solo decir que hay en pie"
    echo "  --ayuda"
    echo ""
    echo "Sin opciones de periferico, pregunta."
    echo ""
    echo "Lo que ya este corriendo NO se toca ni se duplica. Para reiniciar"
    echo "algo, bajalo primero:  $SCRIPT_DIR/stop.sh"
    echo ""
    echo "ARM_LANG=es|en   idioma con el que abre la interfaz (por defecto es)"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --gui)             QUIERO_GUI=1; PREGUNTAR="" ;;
        --mando)           QUIERO_MANDO=1; PREGUNTAR="" ;;
        --ambos)           QUIERO_GUI=1; QUIERO_MANDO=1; PREGUNTAR="" ;;
        --ninguno)         PREGUNTAR="" ;;
        --sin-rutas)       QUIERO_RUTAS="" ;;
        --sin-herramienta) QUIERO_HERRAMIENTA="" ;;
        --sin-ventana)     VENTANA_GZ="" ;;
        --con-ventana)     VENTANA_GZ=1 ;;
        --gui-vieja)       GUI_VIEJA=1; QUIERO_GUI=1; PREGUNTAR="" ;;
        --estado)          SOLO_ESTADO=1; PREGUNTAR="" ;;
        --ayuda|-h)        ayuda; exit 0 ;;
        *) echo "argumento no reconocido: $1  (prueba --ayuda)"; exit 1 ;;
    esac
    shift
done

if [ -n "$PREGUNTAR" ]; then
    echo ""
    echo "Que perifericos arranco?"
    echo "  1) GUI y mando"
    echo "  2) solo la GUI"
    echo "  3) solo el mando"
    echo "  4) ninguno   (para mandar ordenes desde otro sitio: ssh, HTTP...)"
    echo ""
    read -rp "Opcion [1/2/3/4]: " opcion
    case "$opcion" in
        1) QUIERO_GUI=1; QUIERO_MANDO=1 ;;
        2) QUIERO_GUI=1 ;;
        3) QUIERO_MANDO=1 ;;
        4) ;;
        *) echo "opcion no valida"; exit 1 ;;
    esac
fi

export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
# El sufijo cambia en cada inicio de sesion grafica, asi que se descubre.
XAUTH=$(ls -t "$XDG_RUNTIME_DIR"/.mutter-Xwaylandauth.* 2>/dev/null | head -1)
[ -n "$XAUTH" ] && export XAUTHORITY="$XAUTH"
export DISPLAY="${DISPLAY:-:0}"
export QT_QPA_PLATFORM=xcb

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

# ---------------------------------------------------------------- estado
NODOS_APP="mode_manager motion_controller input_router"
NODOS_OPC="route_manager tool_manager gamepad_driver barc_gui sim_gui barc_translator"

estado() {
    echo ""
    echo "En pie ahora mismo:"
    if esta_activo_sim; then
        echo "   [si] simulador (Gazebo + MoveIt2)"
    else
        echo "   [no] simulador (Gazebo + MoveIt2)"
    fi
    for n in $NODOS_APP $NODOS_OPC system_watchdog; do
        local cuantos
        cuantos=$(cuantos_activos "$n")
        if [ "$cuantos" -eq 0 ]; then
            echo "   [no] $n"
        elif [ "$cuantos" -eq 1 ]; then
            echo "   [si] $n"
        else
            echo "   [!!] $n  -- $cuantos instancias, deberia haber una"
        fi
    done
    echo ""
}


# Un nodo por tipo, o ninguno. Dos motion_controller no fallan: se pelean, y el
# sintoma no se parece a la causa. Esto no lo arregla -- no mata nada, nunca --
# pero lo dice antes de que alguien pase media tarde buscandolo.
avisar_duplicados() {
    local n cuantos hay=""
    for n in $NODOS_APP $NODOS_OPC system_watchdog; do
        cuantos=$(cuantos_activos "$n")
        [ "$cuantos" -gt 1 ] && hay="$hay $n($cuantos)"
    done
    [ -z "$hay" ] && return 0
    echo ""
    echo "   AVISO: hay mas de una instancia de:$hay"
    echo "   Deberia haber una de cada. Bajalo todo y relanza:"
    echo "      $SCRIPT_DIR/stop.sh"
    echo ""
}

if [ -n "$SOLO_ESTADO" ]; then
    estado
    avisar_duplicados
    echo "Para bajarlo todo:  $SCRIPT_DIR/stop.sh"
    exit 0
fi

# ---------------------------------------------------------------- arranque
SALTADOS=""
LEVANTADOS=""
# Lo que se lanzo y al vencer su margen todavia no se veia; lo que no llego a
# aparecer nunca; lo que estaba en pie al empezar y ya no lo esta; y lo que se
# vio en pie y se cayo despues. Las cuatro se reparten en el recuento del final,
# y cada una tiene su propia cura, que es la razon de no juntarlas.
PENDIENTES=""
FALLIDOS=""
CAIDOS=""
MURIERON=""

# En pie o no. El simulador no es un paquete de este arbol -- son dos procesos
# ajenos, Gazebo y MoveIt -- asi que se pregunta por el aparte. Aqui lleva el
# mismo nombre que en las listas, y asi se recorren todas con un solo bucle.
en_pie() {
    if [ "$1" = "simulador" ]; then
        esta_activo_sim
    else
        esta_activo "$1"
    fi
}

# levantar <paquete> <texto> <segundos de margen> -- <orden...>
levantar() {
    local paquete=$1 texto=$2 margen=$3
    shift 4                       # descarta tambien el --
    if esta_activo "$paquete"; then
        echo "   ya en pie, no lo toco: $texto"
        SALTADOS="$SALTADOS $paquete"
        return 0
    fi
    echo "== $texto"
    "$@" >> "$LOG" 2>&1 &
    sleep "$margen"
    # Un nodo lanzado NO es un nodo levantado. Lo que falla al arrancar -- una
    # dependencia que no esta, un parametro mal escrito, una pantalla que no
    # existe -- se muere en el primer segundo, y el `&` no se entera de nada.
    # Apuntar aqui el paquete sin mirar es lo que hacia que el resumen final
    # anunciara "Levantados: ... barc_gui" para una interfaz muerta un segundo
    # antes, y sin una palabra mas.
    #
    # El margen, eso si, no es un plazo de diagnostico: se eligio por lo que el
    # SIGUIENTE nodo necesita que este lleve andando. Lo que aun no se ve no se
    # declara muerto aqui, se apunta y se vuelve a mirar al final, cuando por
    # delante le han corrido ademas los margenes de todos los que vienen detras.
    if esta_activo "$paquete"; then
        LEVANTADOS="$LEVANTADOS $paquete"
    else
        PENDIENTES="$PENDIENTES $paquete"
    fi
}

: > "$LOG"
avisar_duplicados
echo ""

if esta_activo_sim; then
    echo "   ya en pie, no lo toco: simulador (Gazebo + MoveIt2)"
    SALTADOS="$SALTADOS simulador"
else
    echo "== Simulador (Gazebo + MoveIt2)"
    # Sin gz_args se usa el del propio launch, que trae la ventana. Se pisa para
    # pedir headless, que es lo normal ahora: la ventana se abre despues desde
    # el menu Extras de la interfaz, y por eso no hace falta al arrancar.
    if [ -n "$VENTANA_GZ" ]; then
        ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false >> "$LOG" 2>&1 &
    else
        ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false gz_args:="-s -r -v1 arm_world.sdf" >> "$LOG" 2>&1 &
    fi
    espera=0
    until ros2 action list 2>/dev/null | grep -q move_action; do
        sleep 2; espera=$((espera + 2))
        if [ "$espera" -ge 120 ]; then
            echo "   Gazebo/MoveIt no levantaron en 2 minutos. El log:"
            tail -20 "$LOG"
            exit 1
        fi
    done
    LEVANTADOS="$LEVANTADOS simulador"
fi

# Orden: quien publica el estado primero, quien lo consulta despues.
levantar mode_manager "mode_manager" 2 -- ros2 run mode_manager mode_manager

if [ -n "$QUIERO_HERRAMIENTA" ]; then
    levantar tool_manager "tool_manager" 3 -- ros2 launch tool_manager tool_manager.launch.py fitted_tool:=ar4_gripper
fi

if [ -n "$QUIERO_RUTAS" ]; then
    levantar route_manager "route_manager" 3 -- ros2 launch route_manager route_manager.launch.py
fi

levantar input_router "input_router" 3 -- ros2 run input_router input_router
levantar motion_controller "motion_controller" 3 -- ros2 run motion_controller motion_controller --ros-args -p use_sim_time:=true

if [ -n "$QUIERO_MANDO" ]; then
    levantar gamepad_driver "mando" 3 -- ros2 launch gamepad_driver gamepad_driver.launch.py joy:=true
fi

if [ -n "$QUIERO_GUI" ]; then
    # Va con la interfaz porque es de la interfaz: traduce lo que dicen los
    # demas nodos para quien lo va a mostrar. Sin el, la GUI ensena el texto
    # original y no pasa nada, asi que se lanza antes y sin esperarlo.
    levantar barc_translator "traductor" 2 -- ros2 run barc_translator barc_translator

    # El boton "reiniciar la capa" de las alarmas necesita saber como se
    # reinicia ESTA instalacion. Se le pasa el propio script.
    #
    # El idioma sale del entorno y no de un fichero de ajustes escondido: quien
    # quiera la interfaz en ingles pone ARM_LANG=en en su perfil y se acabo.
    # Tambien se cambia en caliente desde el menu; esto solo decide con cual
    # abre.
    # Dos interfaces mientras sim_gui siga en el arbol. La de por defecto es
    # barc_gui: tiene los mismos paneles y ademas la vista 3D dentro de la
    # ventana, que es lo que sim_gui no podia hacer desde Python.
    if [ -z "$GUI_VIEJA" ]; then
        levantar barc_gui "interfaz (C++)" 3 -- ros2 run barc_gui barc_gui --ros-args -p restart_command:="$SCRIPT_DIR/restart_app.sh" -p language:="${ARM_LANG:-es}" -p deployment:=sim -p stop_command:="$SCRIPT_DIR/stop.sh" -p stop_gui_command:="$SCRIPT_DIR/stop_gui.sh" -p gazebo_gui_command:="$SCRIPT_DIR/gazebo_gui.sh"
    else
        levantar sim_gui "interfaz" 3 -- ros2 run sim_gui sim_gui --ros-args -p restart_command:="$SCRIPT_DIR/restart_app.sh" -p language:="${ARM_LANG:-es}" -p deployment:=sim -p stop_command:="$SCRIPT_DIR/stop.sh" -p stop_gui_command:="$SCRIPT_DIR/stop_gui.sh"
    fi
fi

# ---------------------------------------------------------------- recuento
# Segunda mirada a TODO lo que se lanzo, no solo a lo que no se veia al vencer
# su margen. Aqui ya ha pasado por delante todo lo que se lanzo despues, asi que
# el lento ha tenido su oportunidad y lo que sigue sin aparecer es que no esta.
if [ -n "$PENDIENTES" ]; then
    # Al ultimo que se lanzo no le ha corrido detras el margen de nadie. Estos
    # dos segundos son suyos y no retrasan el encadenado: cuelgan del final, y
    # solo se pagan cuando falta algo. En un arranque limpio la lista esta
    # vacia y aqui no se espera nada. restart_app.sh cierra igual, con su
    # propio margen antes de pasar lista.
    sleep 2
fi
# Los ya apuntados como levantados se apuntaron al vencer SU margen, y ahi se
# quedaban para siempre. mode_manager es el primero y tiene margen 2: en un
# arranque completo le quedan por delante los veinte segundos de margenes de
# todos los demas para morirse sin que nadie vuelva a mirar. Cuando pasaba, la
# misma pantalla anunciaba "Levantados: mode_manager ..." y remataba con "Todo
# arriba" teniendolo muerto. Asi que la lista se vacia y se rehace con quien
# siga en pie ahora. No cuesta tiempo -- son comprobaciones de proceso, no
# esperas -- y de paso vuelve a mirar el simulador, que entro en la lista en
# cuanto aparecio move_action y no se habia comprobado desde entonces.
VISTOS="$LEVANTADOS"
LEVANTADOS=""
for n in $VISTOS; do
    if en_pie "$n"; then
        LEVANTADOS="$LEVANTADOS $n"
    else
        MURIERON="$MURIERON $n"
    fi
done
for n in $PENDIENTES; do
    if en_pie "$n"; then
        LEVANTADOS="$LEVANTADOS $n"
    else
        FALLIDOS="$FALLIDOS $n"
    fi
done
# Lo que ya estaba en pie tampoco se da por hecho. Si algo se cayo mientras se
# levantaba el resto, quien lea "Ya estaban" se lo va a creer.
for n in $SALTADOS; do
    en_pie "$n" || CAIDOS="$CAIDOS $n"
done

# El recuento sale por las dos puertas de salida -- con vigilante y sin el --
# asi que se escribe una sola vez: duplicado, una de las dos se acaba quedando
# sin decir lo que falto.
resumen() {
    echo "Levantados: ${LEVANTADOS:-nada}"
    echo "Ya estaban:${SALTADOS:- nada}"
    if [ -n "$FALLIDOS" ]; then
        echo ""
        echo "   NO ARRANCARON:$FALLIDOS"
        echo "   Se lanzaron y no aparecieron, ni con los margenes de los demas"
        echo "   por delante. El motivo esta en el log de este lanzamiento:"
        echo "      $LOG"
    fi
    if [ -n "$MURIERON" ]; then
        echo ""
        echo "   ARRANCARON Y SE CAYERON:$MURIERON"
        echo "   Se les vio en pie al vencer su margen y ya no estan: se murieron"
        echo "   mientras se levantaba el resto. Los arranco este lanzamiento, asi"
        echo "   que lo que dijeron al morir SI esta en el log:"
        echo "      $LOG"
    fi
    if [ -n "$CAIDOS" ]; then
        echo ""
        echo "   SE CAYERON POR EL CAMINO:$CAIDOS"
        echo "   Estaban en pie al empezar, asi que este lanzador no los toco"
        echo "   ni los volvio a arrancar. Su rastro no esta en $LOG, que solo"
        echo "   recoge lo de este lanzamiento: lo escribio quien los arranco."
        echo "   Para volver a tenerlos, bajalo todo y relanza:"
        echo "      $SCRIPT_DIR/stop.sh"
    fi
    return 0
}

# ---------------------------------------------------------------- vigilante
# El ultimo: juzga si los demas estan vivos, y arrancar antes seria juzgar un
# sistema a medio levantar.
#
# Su lista de opcionales se construye MIRANDO lo que hay, no lo que se pidio:
# un nodo que se quiso levantar y no arranco no debe figurar como esperado --
# el vigilante alarmaria por su ausencia sin que nadie sepa que nunca llego.
#
# Es la misma mirada que la del recuento de arriba y no hay nada entre medias
# que arranque ni pare nada, asi que las dos ven lo mismo. Mientras el recuento
# se fiaba de lo apuntado, un opcional muerto tarde se quedaba fuera de esta
# lista y a la vez salia en "Levantados": la pantalla se contradecia sola.
OPCIONALES=""
for n in $NODOS_OPC; do
    if esta_activo "$n"; then
        if [ -z "$OPCIONALES" ]; then OPCIONALES="$n"; else OPCIONALES="$OPCIONALES,$n"; fi
    fi
done

echo ""

if esta_activo system_watchdog; then
    echo "   ya en pie, no lo toco: vigilante"
    echo ""
    echo "   OJO: conserva la lista de opcionales con la que arranco, que puede"
    echo "   no ser la de ahora ($OPCIONALES). Si has cambiado la seleccion,"
    echo "   bajalo todo y relanza:  $SCRIPT_DIR/stop.sh"
    echo ""
    resumen
    exit 0
fi

resumen
echo ""
echo "== Vigilante  (opcionales: [$OPCIONALES])"
echo ""
# "Todo arriba" solo cuando lo esta: dicho con algo caido, tapa el aviso de
# unas lineas mas arriba, que es justo lo unico que hay que leer.
if [ -n "$FALLIDOS$CAIDOS$MURIERON" ]; then
    echo "Arriba lo que dice el recuento, NO todo. Ctrl+C para cerrar el"
    echo "vigilante; el resto sigue en marcha."
else
    echo "Todo arriba. Ctrl+C para cerrar el vigilante; el resto sigue en marcha."
fi
echo "Para parar todo:  $SCRIPT_DIR/stop.sh"
echo ""
ros2 run system_watchdog system_watchdog --ros-args -p optional_nodes:="[$OPCIONALES]"
