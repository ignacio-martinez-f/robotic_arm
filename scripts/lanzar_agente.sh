#!/bin/bash
# lanzar_agente.sh — Arranca el agente micro-ROS
# Pregunta el modo de transporte: Serial S3 (CP210x), Serial P4 (CH343P), o WiFi (UDP)

source /opt/ros/jazzy/setup.bash
source /home/ignacio-martinez/microros_ws/install/local_setup.bash

echo ""
echo "Selecciona el transporte micro-ROS:"
echo "  1) Serial USB S3   (/dev/ttyUSB0 @ 921600 — CP210x)"
echo "  2) WiFi UDP        (puerto 8888)"
echo "  3) Serial USB P4   (/dev/ttyACM1 @ 115200 — CH343P, con stty -hupcl)"
echo ""
read -rp "Opción [1/2/3]: " opcion

case "$opcion" in
    1)
        echo "[micro-ROS Agent] Iniciando en Serial USB S3 (/dev/ttyUSB0 @ 921600)..."
        ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
        ;;
    2)
        echo "[micro-ROS Agent] Iniciando en WiFi UDP (puerto 8888)..."
        ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
        ;;
    3)
        # P4 + CH343P: el agente al abrir el puerto toggle DTR y resetea el P4 en loop.
        # Pre-aplicar stty -hupcl evita el reset y permite que el handshake XRCE complete.
        # Ver feedback_uros_setup memoria reglas 8 y 9.
        if [ ! -e /dev/ttyACM1 ]; then
            echo "ERROR: /dev/ttyACM1 no existe. ¿El P4 está conectado?"
            exit 1
        fi
        echo "[micro-ROS Agent] Configurando termios CH343P (stty -hupcl)..."
        stty -F /dev/ttyACM1 115200 cs8 -cstopb -parenb -crtscts -ixon -ixoff -hupcl raw -echo
        echo "[micro-ROS Agent] Iniciando en Serial USB P4 (/dev/ttyACM1 @ 115200)..."
        ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200
        ;;
    *)
        echo "Opción no válida. Saliendo."
        exit 1
        ;;
esac
