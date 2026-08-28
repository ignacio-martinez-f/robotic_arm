#!/bin/bash
# CPU instantaneo: delta de utime+stime en /proc sobre una ventana de 5 s.
HZ=$(getconf CLK_TCK)
declare -A a
pids=$(pgrep -f "install/(motion_controller|mode_manager|route_manager|tool_manager)/lib")
for p in $pids; do
    r=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null); a[$p]=${r:-0}
done
sleep 5
for p in $pids; do
    r=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null)
    [ -z "$r" ] && continue
    pct=$(echo "scale=1; (($r - ${a[$p]}) / $HZ) / 5 * 100" | bc)
    name=$(tr '\0' ' ' < /proc/$p/cmdline | grep -oE "(motion_controller|mode_manager|route_manager|tool_manager)" | head -1)
    printf "%-20s %6s %% CPU\n" "$name" "$pct"
done
