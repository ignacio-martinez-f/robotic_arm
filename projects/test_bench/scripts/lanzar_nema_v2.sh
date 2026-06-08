#!/bin/bash
# lanzar_nema_v2.sh — Arranca el sistema completo: agente micro-ROS + NEMA digital twin V2
# Pregunta el modo de transporte antes de iniciar.
#
# Reset del firmware al boot: ~/ros2_scripts/reset_p4.sh ANTES del agente,
# usando el modo correspondiente al transporte elegido. Esto garantiza estado
# limpio en cada launch — uniforme USB y WiFi, y robusto a estado XRCE
# colgado del firmware en runs previos.
#
# Opt-out: si el P4 ya está corriendo bien y solo querés conectar el agente
# y los nodos sin perder ~5-15s de reboot, exportá NO_RESET=1:
#     NO_RESET=1 ~/ros2_scripts/lanzar_nema_v2.sh
#
# El system_watchdog recibe el transporte como parámetro y lo usa también
# para auto-recovery (reset_p4.sh $transport cuando link DOWN >5s).

# 1. Entorno base ROS2
source /opt/ros/jazzy/setup.bash
source /home/ignacio-martinez/microros_ws/install/local_setup.bash

# 2. Selección de transporte
echo ""
echo "Selecciona el transporte micro-ROS:"
echo "  1) Serial USB S3   (/dev/ttyUSB0 @ 921600 — CP210x)"
echo "  2) WiFi UDP        (puerto 8888)"
echo "  3) Serial USB P4   (/dev/ttyACM1 @ 115200 — CH343P, con stty -hupcl)"
echo ""
read -rp "Opción [1/2/3]: " opcion

case "$opcion" in
    1)
        TRANSPORT=usb
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600"
        ;;
    2)
        TRANSPORT=wifi
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888"
        ;;
    3)
        if [ ! -e /dev/ttyACM1 ]; then
            echo "ERROR: /dev/ttyACM1 no existe. ¿El P4 está conectado?"
            exit 1
        fi
        TRANSPORT=usb
        # stty -hupcl OBLIGATORIO en CH343P (feedback_uros_setup regla 8)
        echo "[0/3] Configurando termios CH343P (stty -hupcl)..."
        stty -F /dev/ttyACM1 115200 cs8 -cstopb -parenb -crtscts -ixon -ixoff -hupcl raw -echo
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200"
        ;;
    *)
        echo "Opción no válida. Saliendo."
        exit 1
        ;;
esac

# 3. Reset firmware ANTES de levantar el agente (saltable con NO_RESET=1)
if [ "${NO_RESET:-0}" = "1" ]; then
    echo "[1/4] Reset firmware SKIP (NO_RESET=1)"
else
    echo "[1/4] Reset firmware (~/ros2_scripts/reset_p4.sh $TRANSPORT)..."
    ~/ros2_scripts/reset_p4.sh "$TRANSPORT" || {
        echo "ADVERTENCIA: reset_p4.sh falló — continuando igual"
    }
fi

# 4. Agente micro-ROS — primero limpiar cualquier instancia previa para
# evitar EADDRINUSE (errno 98) en el bind del :8888/udp o del puerto serial.
# Cubre: agentes background (start_agent_bg.sh), runs previos no cerrados,
# o procesos colgados de una sesión anterior.
pkill -f 'micro_ros_agent ' 2>/dev/null
rm -f /tmp/agente.pid
sleep 0.3

echo "[2/4] Iniciando agente micro-ROS ($TRANSPORT)..."
$AGENT_CMD &
AGENT_PID=$!
sleep 0.5

# 5. Workspace del proyecto
source /home/ignacio-martinez/pruebas/nema_digital_twin_v2/ros2_ws/install/setup.bash

# 6. Launch del proyecto (transport propagado al watchdog para auto-recovery)
echo "[3/4] Lanzando NEMA digital twin V2 (transport=$TRANSPORT)..."
ros2 launch my_robot_controller_v2 nema_twin.launch.py transport:=$TRANSPORT

# 7. Cleanup al cerrar
echo "[4/4] Cerrando agente micro-ROS..."
kill $AGENT_PID 2>/dev/null
echo "Sistema apagado."
