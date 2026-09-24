#!/bin/bash
# stop.sh — Baja el simulador entero: perifericos, capa de aplicacion, Gazebo.
#
# Esto vive en un script y no en un alias por una razon concreta: `pkill -f`
# casa contra la linea de comandos COMPLETA de cada proceso, y la del shell que
# lo invoca contiene el propio patron. Escrito a mano en una sesion ssh, se mata
# a si mismo. Dentro de un script, el patron no esta en la linea del shell padre.
#
# Como se eligen los patrones, y por que no vale el nombre a secas: nodos_comun.sh
#
# Es la pareja de launch_barc.sh, que no mata nada nunca. Para reiniciar
# algo hay que pasar por aqui, y esa es la idea: asi no se relanza encima de lo
# que seguia vivo.
#
# RADIO DE ACCION -- LEELO SI TIENES OTRO WORKSPACE EN PIE
# Los nodos de este repo se cazan por su ruta de instalacion, `/lib/<paquete>/`,
# que solo aparece en la linea del nodo de ESTE workspace. Lo ajeno no tiene esa
# proteccion: robot_state_publisher, rviz2, joy_node y parameter_bridge se matan
# por el nombre a secas, porque el robot_state_publisher del simulador no lleva
# en su linea de ordenes ninguna marca del workspace con la que distinguirlo del
# de otro. Asi que si tienes test_bench, brazo_urdf_ws o urdf_v3_test corriendo,
# bajar el simulador se los lleva por delante, y lo primero que veras alli es un
# RViz sin TF sin haber tocado nada.
#
# No hay forma fiable de acotarlo, asi que en vez de disimularlo el script
# imprime cada proceso ajeno que encuentra, con su PID, justo antes de bajarlo.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPT_DIR/../.." && pwd)/projects/barc/ros2_ws"

# Los setup.bash de ROS leen variables sin definir, asi que `set -u` los mata
# nada mas empezar. Se afloja solo para eso y se vuelve a apretar.
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodos_comun.sh"

# Lo ajeno que no es simulador. La parte de simulador (Gazebo, MoveIt,
# robot_state_publisher, el puente, RViz) la baja sim_stack.sh, al final: es la
# pila del puerto SIM, y bajarla es cosa suya tambien cuando se cierra el
# puerto con el resto del sistema en pie. El agente micro-ROS es la pila de USB
# y WiFi: hoy no lo lanza nadie y el patron no casa con nada, pero un paro
# total tiene que llevarselo el dia que exista.
AJENOS="joy_node|$PATRON_AGENTE"

# Los guiones que levantan nodos por su cuenta, lo PRIMERO de cada pasada
# (E-15 de la auditoria del selector). No son nodos, matar_nodo no los ve y no
# mueren con quien los lanzo:
#   - los dos que link_manager lanza en su propia sesion (procesos.py): un
#     restart_clock_nodes.sh parado durante "ajustando el reloj" seguia su
#     espera de /clock y relanzaba motion_controller y tool_manager unos 19 s
#     despues, con todo lo demas ya abajo; un sim_stack.sh up a medias seguia
#     subiendo la pila;
#   - los dos lanzadores, launch_barc.sh y restart_app.sh, si estan a medias:
#     un stop durante el arranque (con --puerto, la pila sube mientras el
#     lanzador sigue con sus margenes) dejaba en pie input_router y
#     motion_controller, lanzados despues de la pasada que tenia que bajarlos.
#     Visto al probar este arreglo.
# Antes que los nodos, porque lo que relanzan son nodos; y en las dos pasadas,
# porque link_manager sigue vivo hasta la mitad de la primera y podria lanzar
# otro. Lo que ya hubieran levantado cae con los nodos, y la pila, con
# sim_stack.sh down al final.
#
# Los lanzadores se cazan como PROCESO del guion ("bash .../launch_barc.sh"),
# no por su nombre en cualquier linea: el icono del escritorio los corre dentro
# de un `bash -c ".../launch_barc.sh ...; read -p 'Enter para cerrar...'"`, y
# matar ese envoltorio cerraria la terminal sin dejar leer como acabo. Al
# cerrarlo con Ctrl+C, el lanzador no llama a stop.sh: se convierte en el con
# exec (cerrar_todo() en launch_barc.sh), y ese proceso ya es "bash
# .../stop.sh", que este patron no casa. Asi stop.sh no se lleva a quien lo
# pidio, que es el mismo.
PATRON_LANZADORES='^[^ ]*bash [^ ]*(launch_bar[c]|restart_ap[p])\.sh'
bajar_ayudantes() {
    local senal=$1
    pkill "$senal" -f -- "$PATRON_LANZADORES" 2>/dev/null
    pkill "$senal" -f -- "$PATRON_AYUDA_RELOJ" 2>/dev/null
    pkill "$senal" -f -- "$PATRON_AYUDA_PILA" 2>/dev/null
    return 0
}

# Orden inverso al arranque: primero los que piden, luego los que obedecen. Al
# reves, motion_controller recibe ordenes de un mando que se esta muriendo.
bajar() {
    local senal=$1 patron
    bajar_ayudantes "$senal"
    matar_nodo "$senal" system_watchdog run
    matar_nodo "$senal" barc_gui run
    matar_nodo "$senal" barc_translator run
    matar_nodo "$senal" gamepad_driver launch
    sleep 1

    matar_nodo "$senal" input_router run
    matar_nodo "$senal" motion_controller run
    matar_nodo "$senal" route_manager launch
    matar_nodo "$senal" tool_manager launch
    # link_manager antes que su pila (sim_stack.sh, al final): si la viera caer
    # estando vivo, se pondria a relanzarla.
    matar_nodo "$senal" link_manager run
    matar_nodo "$senal" mode_manager run
    sleep 1

    # Se listan antes de matarlos porque aqui es donde el script puede pasarse
    # de largo: estos patrones casan con cualquier workspace de la maquina, no
    # solo con el nuestro. Si manana falta un nodo en test_bench, esta lista es
    # la unica prueba de que se lo llevo este stop y no se murio solo. La
    # segunda pasada, la de -KILL, muestra ademas quien no obedecio al -TERM.
    pgrep -a -f -- "$AJENOS" 2>/dev/null | while read -r pid orden; do
        echo "  ajeno ${senal#-} -> PID $pid: $orden"
    done

    echo "$AJENOS" | tr '|' '\n' | while read -r patron; do
        [ -n "$patron" ] && pkill "$senal" -f -- "$patron" 2>/dev/null
    done
    sleep 2
    return 0
}

bajar -TERM
# Lo que siga en pie despues de un SIGTERM no va a salir solo.
bajar -KILL

# El simulador, el ultimo: lo que lo usaba ya esta abajo. Hace su propio TERM y
# KILL e imprime cada proceso ajeno con su PID antes de bajarlo. Su codigo de
# salida no se mira aqui: la comprobacion de abajo pregunta por Gazebo y
# move_group igual que antes.
"$SCRIPT_DIR/sim_stack.sh" down

# El demonio cachea nodos muertos y luego `ros2 node list` miente durante
# minutos. Tirarlo aqui evita diagnosticar un fantasma en el proximo arranque.
ros2 daemon stop >/dev/null 2>&1

# Se comprueba en vez de darlo por hecho: un stop que dice "detenido" con algo
# todavia en pie es como se acaba relanzando encima.
# link_manager tambien (E-15): faltaba en esta lista, y un link_manager vivo
# tras el stop es justo el que vuelve a subir la pila.
QUEDAN=""
for n in mode_manager link_manager motion_controller input_router route_manager tool_manager gamepad_driver barc_gui barc_translator system_watchdog; do
    esta_activo "$n" && QUEDAN="$QUEDAN $n"
done
pgrep -f -- "$PATRON_AYUDA_RELOJ" >/dev/null 2>&1 && QUEDAN="$QUEDAN restart_clock_nodes.sh"
pgrep -f -- "$PATRON_AYUDA_PILA" >/dev/null 2>&1 && QUEDAN="$QUEDAN sim_stack.sh(up)"
pgrep -f -- "$PATRON_GAZEBO" >/dev/null 2>&1 && QUEDAN="$QUEDAN gazebo"
pgrep -f -- "$PATRON_MOVEIT" >/dev/null 2>&1 && QUEDAN="$QUEDAN move_group"

if [ -n "$QUEDAN" ]; then
    echo "NO se pudo bajar del todo, siguen en pie:$QUEDAN"
    exit 1
fi
echo "simulador detenido"
