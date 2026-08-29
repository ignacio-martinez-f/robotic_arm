#!/bin/bash
# instalar_lanzador.sh — Pone el simulador en el escritorio.
#
# El archivo .desktop se GENERA en vez de venir hecho, y no por comodidad: la
# especificacion freedesktop exige que `Exec` sea una ruta absoluta o algo que
# este en el PATH. No admite rutas relativas. Guardar uno hecho en el repo
# significaria guardar la ruta de esta maquina, y en la siguiente no arranca.
#
# Asi el repo no contiene ninguna ruta absoluta y el escritorio si, que es
# donde tiene que estar.

set -eu

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

ESCRITORIO="$HOME/Desktop"
[ -d "$HOME/Escritorio" ] && ESCRITORIO="$HOME/Escritorio"
DESTINO="$ESCRITORIO/simulador-brazo.desktop"

cat > "$DESTINO" <<DESKTOP
[Desktop Entry]
Version=1.0
Type=Application
Name=Simulador brazo
Comment=Gazebo + MoveIt2 + capa de aplicacion; pregunta que perifericos arrancar
Exec=bash -c "$SCRIPT_DIR/launch_simulator.sh; read -p 'Enter para cerrar...'"
Path=$SCRIPT_DIR
Terminal=true
Icon=applications-engineering
Categories=Development;Engineering;
Actions=Ambos;SoloGUI;SoloMando;Ninguno;Parar;

[Desktop Action Ambos]
Name=GUI y mando
Exec=bash -c "$SCRIPT_DIR/launch_simulator.sh --ambos; read -p 'Enter para cerrar...'"

[Desktop Action SoloGUI]
Name=Solo la GUI
Exec=bash -c "$SCRIPT_DIR/launch_simulator.sh --gui; read -p 'Enter para cerrar...'"

[Desktop Action SoloMando]
Name=Solo el mando
Exec=bash -c "$SCRIPT_DIR/launch_simulator.sh --mando; read -p 'Enter para cerrar...'"

[Desktop Action Ninguno]
Name=Sin perifericos
Exec=bash -c "$SCRIPT_DIR/launch_simulator.sh --ninguno; read -p 'Enter para cerrar...'"

[Desktop Action Parar]
Name=Parar el simulador
Exec=bash -c "$SCRIPT_DIR/stop.sh; read -p 'Enter para cerrar...'"
DESKTOP

chmod +x "$DESTINO"
# GNOME no arranca un lanzador que no venga marcado como de confianza, y falla
# en silencio: el icono aparece y al doble clic no pasa nada.
gio set "$DESTINO" metadata::trusted true 2>/dev/null || true

echo "lanzador instalado en: $DESTINO"
echo "clic derecho para elegir perifericos sin que pregunte."
