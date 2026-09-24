#!/bin/bash
# launch_barc.sh — Levanta la capa de aplicacion del brazo y los nodos que se
# elijan. Con --puerto, ademas, pide a link_manager que abra ese puerto.
#
# NO CONECTA A NADA POR SU CUENTA
# Hasta ahora el paso 1 de este lanzador era subir el simulador, y el resto de
# la capa nacia en su reloj. Con el selector de puerto eso deja de ser asi: la
# capa entera sube en reloj de pared y queda SIN PUERTO, y conectar es siempre
# un acto posterior -- el selector de la interfaz, `connect` por la puerta, o
# --puerto aqui, que es un atajo para hacer ese mismo acto nada mas subir. Un
# solo camino para conectar, no dos: quien abre y cierra el puerto es
# link_manager, con sim_stack.sh, y este script solo le dice cual con
# initial_port. Sin --puerto, nada: ni Gazebo ni agente.
#
# Por eso motion_controller y tool_manager ya no llevan use_sim_time: sin nadie
# publicando /clock, el reloj simulado se queda en cero, sus temporizadores no
# disparan y nacen mudos. Nacen en pared, y link_manager los reinicia en el
# reloj del puerto cuando lo abre (restart_clock_nodes.sh).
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
# script no mata nada por su cuenta: eso es stop.sh, tambien cuando se cierra
# el lanzador (abajo). Asi no hay forma de relanzar encima sin darse cuenta de
# que lo anterior seguia vivo.
#
# CTRL+C CIERRA EL PROGRAMA ENTERO
# Esta terminal es la consola del programa: Ctrl+C en ella, o cerrar su
# ventana, baja TODO -- nodos, Gazebo, move_group --, durante el arranque y
# despues. Decision del dueno: hasta ahora Ctrl+C cerraba solo al vigilante y
# dejaba el resto en pie, y quien cierra la consola de un programa espera que
# el programa se cierre. El cierre no es un SIGINT repartido a todos (antes de
# que los nodos fueran con setsid, Gazebo y move_group ni siquiera caian con
# el): el lanzador se CONVIERTE en stop.sh, que baja cada cosa en su orden y
# comprueba que no queda nada (cerrar_todo(), justo antes del arranque).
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
#
# TRES LOGS, UNO POR QUIEN ESCRIBE (E-11 y E-12 de la auditoria del selector)
#   /tmp/arm_launch.log        los nodos: los que lanza este script y los que
#                              lanzan los scripts (Gazebo, move_group, los dos
#                              nodos del reloj)
#   /tmp/arm_link_manager.log  lo que dicen los scripts que lanza link_manager
#                              (sim_stack.sh, restart_clock_nodes.sh), cada uno
#                              con su cabecera de hora
#   /tmp/barc_gui.log          la interfaz, que es la unica que escribe cientos
#                              de lineas de su toolkit y tapaba a los demas
# Los tres se vacian al empezar: cada uno cuenta este lanzamiento y nada mas,
# y los errores de link_manager nombran el que toca. El vigilante sigue en
# esta terminal.

set -u

# Rutas relativas al propio script: asi el lanzador se mueve con el repo y no
# hay que tocar nada al llevarlo a otra maquina.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
LOG=/tmp/arm_launch.log
# Los mismos nombres que usan link_manager (procesos.py) y la cabecera de arriba.
LOG_ENLACE=/tmp/arm_link_manager.log
LOG_GUI=/tmp/barc_gui.log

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
# El puerto que link_manager abre nada mas subir, y su opcion (en SIM, el
# mundo). Vacio: ninguno, la capa queda SIN PUERTO. usb y wifi se aceptan aqui
# sin mirar nada mas: si esta maquina no puede ofrecerlos, link_manager lo dice
# con su motivo, que es el mismo que daria al pedirlo desde la interfaz.
PUERTO_INICIAL=""
OPCION_INICIAL=""

ayuda() {
    echo "uso: $(basename "$0") [opciones]"
    echo ""
    echo "  --gui | --mando | --ambos | --ninguno   que perifericos se quieren"
    echo "  --puerto sim[:mundo] | usb | wifi      abrir ese puerto nada mas subir"
    echo "                                         (sin esto no se conecta a nada)"
    echo "  --sin-rutas                            no levantar route_manager"
    echo "  --sin-herramienta                      no levantar tool_manager"
    echo "  --estado                               solo decir que hay en pie"
    echo "  --ayuda"
    echo ""
    echo "Sin opciones de periferico, pregunta."
    echo ""
    echo "Sin --puerto la capa sube en reloj de pared y queda SIN PUERTO: ni"
    echo "Gazebo ni agente. Se conecta despues desde el selector de la interfaz o"
    echo "por la puerta:  {action: connect, argument: 'sim'}"
    echo "El mundo va detras de los dos puntos:  --puerto sim:arm_world_cubo.sdf"
    echo ""
    echo "Gazebo abre siempre sin ventana. La ventana se abre despues desde el"
    echo "menu Extras de la interfaz (gazebo_gui.sh), o con la pila a mano:"
    echo "   $SCRIPT_DIR/sim_stack.sh up --ventana"
    echo ""
    echo "Lo que ya este corriendo NO se toca ni se duplica. Para reiniciar"
    echo "algo, bajalo primero:  $SCRIPT_DIR/stop.sh"
    echo "Ctrl+C en la terminal del lanzador, o cerrarla, lo baja todo igual."
    echo ""
    echo "ARM_LANG=es|en   idioma con el que abre la interfaz (por defecto es)"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --gui)             QUIERO_GUI=1; PREGUNTAR="" ;;
        --mando)           QUIERO_MANDO=1; PREGUNTAR="" ;;
        --ambos)           QUIERO_GUI=1; QUIERO_MANDO=1; PREGUNTAR="" ;;
        --ninguno)         PREGUNTAR="" ;;
        --puerto)
            if [ $# -lt 2 ]; then
                echo "--puerto necesita un puerto: sim[:mundo], usb o wifi"; exit 1
            fi
            # sim:mundo se parte por el primer ':'. Sin ':' la opcion queda
            # vacia, que para link_manager es "la de por defecto".
            PUERTO_INICIAL="${2%%:*}"
            OPCION_INICIAL=""
            case "$2" in *:*) OPCION_INICIAL="${2#*:}" ;; esac
            case "$PUERTO_INICIAL" in
                sim|usb|wifi) ;;
                *) echo "puerto no reconocido: $PUERTO_INICIAL  (sim, usb o wifi)"; exit 1 ;;
            esac
            shift ;;
        --sin-rutas)       QUIERO_RUTAS="" ;;
        --sin-herramienta) QUIERO_HERRAMIENTA="" ;;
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
# link_manager es nucleo desde que el lanzador le delega la conexion: sin el
# nadie abre un puerto.
NODOS_APP='mode_manager link_manager motion_controller input_router'
NODOS_OPC="route_manager tool_manager gamepad_driver barc_gui barc_translator"

# Lo que dice /link_state lo lee leer_enlace, de nodos_comun.sh: restart_app.sh
# la necesita igual para saber en que reloj devolver la capa.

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
    # El enlace en una linea: puerto, fase y detalle, tal como los publica
    # link_manager. Sin link_manager no se pregunta: no habria quien contestase.
    if ! esta_activo link_manager; then
        echo "   enlace: sin link_manager, nadie publica /link_state"
    elif leer_enlace; then
        echo "   enlace: ${ENLACE_PUERTO:-sin puerto}, fase $ENLACE_FASE${ENLACE_DETALLE:+, \"$ENLACE_DETALLE\"}"
    else
        echo "   enlace: /link_state no contesta"
    fi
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

# levantar <paquete> <texto> <segundos de margen> [log] -- <orden...>
# Sin log, al de los nodos ($LOG).
levantar() {
    local paquete=$1 texto=$2 margen=$3 log="$LOG"
    shift 3
    if [ "$1" != "--" ]; then
        log=$1
        shift
    fi
    shift                         # el --
    if esta_activo "$paquete"; then
        echo "   ya en pie, no lo toco: $texto"
        SALTADOS="$SALTADOS $paquete"
        return 0
    fi
    echo "== $texto"
    # En su propia sesion (setsid), como la pila de link_manager y la ventana
    # de gazebo_gui.sh: fuera del grupo de procesos de esta terminal. Ctrl+C
    # SI tiene que llevarselos (la cabecera), pero en orden, de mano de
    # stop.sh (cerrar_todo()), y no con el SIGINT que la terminal manda al
    # grupo entero: rclpy (y el launch de ros2) ponen su propio manejador
    # aunque el `&` lo deje ignorado, y cada uno caia cuando y como le tocaba,
    # a la vez que los que le mandaban. No cambia como se les busca: la ruta
    # de instalacion sigue en su linea de ordenes, y stop.sh y --estado los
    # ven igual. El vigilante NO pasa por aqui (ver su seccion).
    setsid "$@" >> "$log" 2>&1 &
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

# ---------------------------------------------------------------- cierre
# Ctrl+C (INT), cerrar la ventana (HUP) o un TERM cierran el programa entero
# (la cabecera). Se arma aqui, antes de levantar el primer nodo y no al final:
# un Ctrl+C a media subida tambien tiene que dejarlo todo abajo, y sin trampa
# el lanzador moria dejando en pie lo ya levantado, y a link_manager subiendo
# la pila. Antes de aqui no hay nada que bajar, y Ctrl+C solo corta la
# pregunta de perifericos.
#
# Con exec y no llamando a stop.sh: si el lanzador siguiera vivo esperandolo,
# stop.sh lo cazaria como "un lanzador a medias" (E-15) y el cierre mataria a
# quien lo pidio, dejando a stop.sh huerfano en una terminal que ya no le
# espera. Con exec ya no hay lanzador: el proceso es "bash .../stop.sh", que
# el patron de lanzadores de stop.sh no casa. Y la terminal ve la salida del
# cierre y su codigo, como si se hubiera corrido stop.sh a mano. Si el
# lanzador venia del icono, el `read -p 'Enter para cerrar...'` del envoltorio
# espera despues (no muere con el Ctrl+C: bash solo se va detras de un hijo
# que murio por el SIGINT, y stop.sh acaba por su pie).
#
# INT y HUP se ignoran en stop.sh (lo ignorado sobrevive al exec): un segundo
# Ctrl+C impaciente, o el HUP que llega detras al morir el envoltorio del
# icono, lo cortarian a medias, que es justo dejar cosas en pie. TERM no, para
# que siga habiendo como pararlo.
#
# Si ya hay un stop.sh en marcha, el TERM es suyo: stop.sh caza a los
# lanzadores lo primero (E-15), sea a mano, desde el dialogo de la interfaz o
# desde la accion Parar del icono. Ahi el lanzador sale sin mas, como antes;
# otro stop.sh encima haria dos cierres a la vez. El patron casa con el
# proceso del guion ("bash .../stop.sh"), no con el de este lanzador.
PATRON_STOP='^[^ ]*bash [^ ]*stop\.s[h]( |$)'
cerrar_todo() {
    if pgrep -f -- "$PATRON_STOP" >/dev/null 2>&1; then
        exit 0
    fi
    trap '' INT HUP
    echo ""
    echo "== cerrando el programa entero (stop.sh)"
    exec "$SCRIPT_DIR/stop.sh"
}
trap cerrar_todo INT TERM HUP

: > "$LOG"
: > "$LOG_ENLACE"
[ -f "$LOG_GUI" ] && : > "$LOG_GUI"
avisar_duplicados
echo ""

# Orden: quien publica el estado primero, quien lo consulta despues.
levantar mode_manager "mode_manager" 2 -- ros2 run mode_manager mode_manager

# ---------------------------------------------------------------- vigilante
# El vigilante va SEGUNDO: detras de mode_manager y delante de link_manager
# (E-09 de la auditoria del selector). Iba el ultimo, "para no juzgar un
# sistema a medio levantar", detras de 21 s de margenes fijos. Pero es el unico
# que publica /link_ok y el que atiende expect_restart, y con --puerto
# link_manager no pasa al reinicio del reloj sin /link_ok: con la pila lista y
# /joint_states llegando, esperaba al vigilante 9-15 s en cada arranque por el
# icono (medido: 9,2 y 15,2 s).
#
# Lo de no juzgar a medias ya lo hace el propio vigilante: durante su gracia de
# arranque (startup_grace, 20 s) publica /link_ok pero no juzga a nadie, y los
# nucleo que vienen detras -- link_manager, input_router, motion_controller --
# se lanzan en los 12 s siguientes y laten antes de que acabe.
#
# Su lista de opcionales ya no puede salir de MIRAR lo que hay, porque aun no
# hay nada: sale de lo pedido, mas lo que ya estuviera en pie. Y un opcional
# pedido que no llega a arrancar no le hace alarmar: el vigilante solo echa en
# falta a un NUCLEO que no ha latido nunca, y de un opcional solo habla si latio
# y se callo (_check_nodes en system_watchdog_node.py). Lo que no arranco lo
# sigue nombrando el recuento del final.
#
# Corre en segundo plano, con su salida en esta terminal como cuando iba en
# primer plano, y el lanzador le espera al final. Es el UNICO nodo que se
# queda en el grupo de procesos de la terminal (los demas van con setsid,
# levantar()), asi que el SIGINT de Ctrl+C le llega a el ademas de al
# lanzador; no estorba al cierre, que empieza por el de todos modos (stop.sh
# lo baja el primero de los nodos).
pedido() {   # pedido <paquete>   -> 0 si este lanzamiento lo levanta
    case "$1" in
        route_manager)            [ -n "$QUIERO_RUTAS" ] ;;
        tool_manager)             [ -n "$QUIERO_HERRAMIENTA" ] ;;
        gamepad_driver)           [ -n "$QUIERO_MANDO" ] ;;
        barc_gui|barc_translator) [ -n "$QUIERO_GUI" ] ;;
        *)                        return 1 ;;
    esac
}
OPCIONALES=""
for n in $NODOS_OPC; do
    if pedido "$n" || esta_activo "$n"; then
        if [ -z "$OPCIONALES" ]; then OPCIONALES="$n"; else OPCIONALES="$OPCIONALES,$n"; fi
    fi
done
# Los nucleo salen de la misma lista que --estado, separados por comas.
NUCLEO=$(echo $NODOS_APP | tr ' ' ',')

PID_VIGILANTE=""
if esta_activo system_watchdog; then
    echo "   ya en pie, no lo toco: vigilante"
    SALTADOS="$SALTADOS system_watchdog"
else
    echo "== vigilante  (nucleo: [$NUCLEO]; opcionales: [$OPCIONALES])"
    ros2 run system_watchdog system_watchdog --ros-args -p core_nodes:="[$NUCLEO]" -p optional_nodes:="[$OPCIONALES]" &
    PID_VIGILANTE=$!
    # Un segundo: link_manager no lo necesita hasta que su pila esta lista,
    # a mas de diez segundos de aqui. Se comprueba como a los demas.
    sleep 1
    if esta_activo system_watchdog; then
        LEVANTADOS="$LEVANTADOS system_watchdog"
    else
        PENDIENTES="$PENDIENTES system_watchdog"
    fi
fi

# link_manager justo detras del vigilante: con --puerto abre la pila nada mas
# nacer, y Gazebo, que tarda lo que tarda, carga en paralelo con el resto de la
# capa. El reinicio de reloj espera el solo a que existan los dos nodos que
# reinicia, y para entonces el vigilante lleva mas de diez segundos en pie.
# Los parametros solo se pasan con --puerto: un `-p initial_port:=`
# vacio no es una cadena vacia para ROS, es un valor nulo.
ARGS_ENLACE=()
if [ -n "$PUERTO_INICIAL" ]; then
    ARGS_ENLACE=(--ros-args -p "initial_port:=$PUERTO_INICIAL")
    [ -n "$OPCION_INICIAL" ] && ARGS_ENLACE+=(-p "initial_option:=$OPCION_INICIAL")
fi
levantar link_manager "link_manager${PUERTO_INICIAL:+ (abre $PUERTO_INICIAL)}" 2 -- ros2 run link_manager link_manager "${ARGS_ENLACE[@]}"

# tool_manager y motion_controller nacen en reloj de pared: sin puerto no hay
# /clock, y con use_sim_time sin /clock nacerian mudos. link_manager los pasa
# al reloj del puerto cuando lo abre.
if [ -n "$QUIERO_HERRAMIENTA" ]; then
    levantar tool_manager "tool_manager" 3 -- ros2 launch tool_manager tool_manager.launch.py fitted_tool:=ar4_gripper
fi

if [ -n "$QUIERO_RUTAS" ]; then
    levantar route_manager "route_manager" 3 -- ros2 launch route_manager route_manager.launch.py
fi

levantar input_router "input_router" 3 -- ros2 run input_router input_router
levantar motion_controller "motion_controller" 3 -- ros2 run motion_controller motion_controller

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
    #
    # A su propio log: con el de los nodos compartido, sus lineas tapaban las
    # de todos los demas (E-12).
    levantar barc_gui "interfaz" 3 "$LOG_GUI" -- ros2 run barc_gui barc_gui --ros-args -p restart_command:="$SCRIPT_DIR/restart_app.sh" -p language:="${ARM_LANG:-es}" -p stop_command:="$SCRIPT_DIR/stop.sh" -p gazebo_gui_command:="$SCRIPT_DIR/gazebo_gui.sh"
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
# esperas.
VISTOS="$LEVANTADOS"
LEVANTADOS=""
for n in $VISTOS; do
    if esta_activo "$n"; then
        LEVANTADOS="$LEVANTADOS $n"
    else
        MURIERON="$MURIERON $n"
    fi
done
for n in $PENDIENTES; do
    if esta_activo "$n"; then
        LEVANTADOS="$LEVANTADOS $n"
    else
        FALLIDOS="$FALLIDOS $n"
    fi
done
# Lo que ya estaba en pie tampoco se da por hecho. Si algo se cayo mientras se
# levantaba el resto, quien lea "Ya estaban" se lo va a creer.
for n in $SALTADOS; do
    esta_activo "$n" || CAIDOS="$CAIDOS $n"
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
        echo "      $LOG   (la interfaz: $LOG_GUI)"
    fi
    if [ -n "$MURIERON" ]; then
        echo ""
        echo "   ARRANCARON Y SE CAYERON:$MURIERON"
        echo "   Se les vio en pie al vencer su margen y ya no estan: se murieron"
        echo "   mientras se levantaba el resto. Los arranco este lanzamiento, asi"
        echo "   que lo que dijeron al morir SI esta en el log:"
        echo "      $LOG   (la interfaz: $LOG_GUI)"
    fi
    if [ -n "$CAIDOS" ]; then
        echo ""
        echo "   SE CAYERON POR EL CAMINO:$CAIDOS"
        echo "   Estaban en pie al empezar, asi que este lanzador no los toco"
        echo "   ni los volvio a arrancar. Su rastro no esta en $LOG ni en $LOG_GUI,"
        echo "   que solo recogen lo de este lanzamiento: lo escribio quien los arranco."
        echo "   Para volver a tenerlos, bajalo todo y relanza:"
        echo "      $SCRIPT_DIR/stop.sh"
    fi
    if [ -n "$NO_ABRIO" ]; then
        echo ""
        echo "   link_manager NO abrio $PUERTO_INICIAL: sigue sin puerto. El motivo esta"
        echo "   en $LOG y en /ui/event_log."
    fi
    return 0
}

# Donde esta cada log, en las dos salidas del final (ver la cabecera).
donde_logs() {
    echo "Logs:  nodos $LOG"
    echo "       scripts de link_manager (sim_stack.sh, reloj) $LOG_ENLACE"
    [ -n "$QUIERO_GUI" ] && echo "       interfaz $LOG_GUI"
    return 0
}

# What --puerto came to, told from what link_manager publishes and not from
# what was asked: a port this machine cannot offer is refused with its reason
# and the layer stays with no port, and a port that is already up is connected,
# not connecting.
QUE_PUERTO="sin puerto"
NO_ABRIO=""
if [ -n "$PUERTO_INICIAL" ]; then
    if leer_enlace && [ "$ENLACE_FASE" = "NO_PORT" ]; then
        NO_ABRIO=1
    elif [ "$ENLACE_FASE" = "CONNECTED" ]; then
        QUE_PUERTO="connected via $PUERTO_INICIAL"
    else
        QUE_PUERTO="connecting via $PUERTO_INICIAL"
    fi
fi

# ---------------------------------------------------------------- final
echo ""

if [ -z "$PID_VIGILANTE" ]; then
    # No lo lanzo este lanzamiento: ya estaba, y no hay a quien esperar.
    echo "   OJO: el vigilante ya estaba en pie y conserva la lista de opcionales"
    echo "   con la que arranco, que puede no ser la de ahora ($OPCIONALES). Si"
    echo "   has cambiado la seleccion, bajalo todo y relanza:  $SCRIPT_DIR/stop.sh"
    echo ""
    resumen
    echo ""
    donde_logs
    exit 0
fi

resumen
echo ""
# "Todo arriba" solo cuando lo esta: dicho con algo caido, tapa el aviso de
# unas lineas mas arriba, que es justo lo unico que hay que leer.
if [ -n "$FALLIDOS$CAIDOS$MURIERON" ]; then
    echo "Arriba lo que dice el recuento, NO todo; $QUE_PUERTO."
else
    echo "Todo arriba; $QUE_PUERTO."
fi
echo "Ctrl+C cierra el programa entero (stop.sh)."
echo "Para parar todo:  $SCRIPT_DIR/stop.sh"
donde_logs
echo ""

anything_up() {   # anything_up -> 0 if a program node, Gazebo or move_group is still up
    local n
    pgrep -f -- "$PATRON_GZ_SERVIDOR" >/dev/null 2>&1 && return 0
    pgrep -f -- "$PATRON_MOVEIT" >/dev/null 2>&1 && return 0
    for n in $NODOS_APP $NODOS_OPC system_watchdog; do
        esta_activo "$n" && return 0
    done
    return 1
}

# The launcher waits on the watchdog, so this terminal stays the program's
# console. Ctrl+C, or closing the window, interrupts the wait and cerrar_todo()
# turns the launcher into stop.sh; a stop.sh from elsewhere makes it just leave
# (see cerrar_todo()).
#
# The wait can also return with the trap never run: a launcher that inherited
# SIGINT as ignored (started from a script with `&`) cannot trap it, and the
# Ctrl+C then kills only the watchdog, whose rclpy sets its own handler. Or the
# watchdog just dies. Either way, whatever is left up is a program with no
# console and nobody watching it, so it is closed exactly as Ctrl+C closes it.
wait "$PID_VIGILANTE"
if anything_up; then
    cerrar_todo
fi
exit 0
