#!/bin/bash
# start_agent_bg.sh — Levanta micro_ros_agent en background, sobrevive a SSH.
# Uso: ~/ros2_scripts/start_agent_bg.sh [verbose_level]
# Default verbose=4. Log en /tmp/agente.log. PID en /tmp/agente.pid.

VERB=${1:-4}

# Matar instancia previa si existe
if [ -f /tmp/agente.pid ]; then
    OLD=$(cat /tmp/agente.pid 2>/dev/null)
    if [ -n "$OLD" ] && kill -0 "$OLD" 2>/dev/null; then
        kill -9 "$OLD" 2>/dev/null
        sleep 0.3
    fi
fi
pkill -9 -f 'micro_ros_agent udp4' 2>/dev/null
sleep 0.3

rm -f /tmp/agente.log

setsid bash -c "
    source /opt/ros/jazzy/setup.bash
    source ~/microros_ws/install/setup.bash
    exec ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v$VERB
" < /dev/null > /tmp/agente.log 2>&1 &

AGENT_LAUNCHER_PID=$!
echo "$AGENT_LAUNCHER_PID" > /tmp/agente.pid
disown

# Pequeña espera para que el agente bindee el socket
sleep 2

# Confirmar
if pgrep -fa 'micro_ros_agent udp4' >/dev/null 2>&1; then
    echo "agente OK (launcher PID $AGENT_LAUNCHER_PID, log /tmp/agente.log)"
    pgrep -fa 'micro_ros_agent udp4' | grep -v pgrep
else
    echo "ERROR: agente no arrancó. Ver /tmp/agente.log"
    tail -5 /tmp/agente.log
    exit 1
fi
