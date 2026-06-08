#!/bin/bash
# =============================================================================
# setup_toolchain.sh — Instala el entorno de desarrollo para Raspberry Pi Pico
# Arthos-IX / Ubuntu 24.04
# =============================================================================

set -e

PICO_DIR="$HOME/pico"
SDK_PATH="$PICO_DIR/pico-sdk"
PROFILE_FILE="$HOME/.bashrc"

echo "=== [1/4] Instalando dependencias del sistema ==="
sudo apt update
sudo apt install -y \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    libstdc++-arm-none-eabi-newlib \
    build-essential \
    cmake \
    git \
    python3 \
    python3-pip \
    minicom

echo ""
echo "=== [2/4] Clonando pico-sdk ==="
mkdir -p "$PICO_DIR"
if [ -d "$SDK_PATH" ]; then
    echo "pico-sdk ya existe en $SDK_PATH, actualizando..."
    cd "$SDK_PATH"
    git pull
    git submodule update --init --recursive
else
    git clone https://github.com/raspberrypi/pico-sdk "$SDK_PATH" --recurse-submodules
fi

echo ""
echo "=== [3/4] Configurando variable de entorno PICO_SDK_PATH ==="
if ! grep -q "PICO_SDK_PATH" "$PROFILE_FILE"; then
    echo "" >> "$PROFILE_FILE"
    echo "# Raspberry Pi Pico SDK" >> "$PROFILE_FILE"
    echo "export PICO_SDK_PATH=$SDK_PATH" >> "$PROFILE_FILE"
    echo "PICO_SDK_PATH agregado a $PROFILE_FILE"
else
    echo "PICO_SDK_PATH ya está en $PROFILE_FILE"
fi
export PICO_SDK_PATH="$SDK_PATH"

echo ""
echo "=== [4/4] Verificación ==="
arm-none-eabi-gcc --version
cmake --version
echo "SDK path: $PICO_SDK_PATH"
echo "pico_sdk_import.cmake: $SDK_PATH/external/pico_sdk_import.cmake"

echo ""
echo "============================================================"
echo "Setup completo."
echo "Ejecuta: source ~/.bashrc"
echo "Luego ve a fase_1_blink/ y ejecuta: ./build.sh"
echo "============================================================"
