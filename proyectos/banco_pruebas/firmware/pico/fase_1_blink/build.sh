#!/bin/bash
# build.sh — Compila el proyecto Pico y genera el .uf2 para flashear
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

# Verificar que PICO_SDK_PATH esté definido
if [ -z "$PICO_SDK_PATH" ]; then
    echo "ERROR: PICO_SDK_PATH no está definido."
    echo "Ejecuta: export PICO_SDK_PATH=~/pico/pico-sdk"
    exit 1
fi

# Copiar pico_sdk_import.cmake si no existe
IMPORT_CMAKE="$SCRIPT_DIR/pico_sdk_import.cmake"
if [ ! -f "$IMPORT_CMAKE" ]; then
    echo "Copiando pico_sdk_import.cmake desde el SDK..."
    cp "$PICO_SDK_PATH/external/pico_sdk_import.cmake" "$IMPORT_CMAKE"
fi

echo "=== Configurando con CMake ==="
cmake -B "$BUILD_DIR" -S "$SCRIPT_DIR" -DCMAKE_BUILD_TYPE=Release

echo ""
echo "=== Compilando ==="
cmake --build "$BUILD_DIR" -j$(nproc)

echo ""
echo "=== Resultado ==="
ls -lh "$BUILD_DIR"/*.uf2 2>/dev/null || echo "No se generó .uf2"
ls -lh "$BUILD_DIR"/*.bin 2>/dev/null || echo "No se generó .bin"

echo ""
echo "Para flashear:"
echo "  1. Mantén presionado BOOTSEL en el Pico"
echo "  2. Conecta el USB"
echo "  3. Aparecerá como unidad 'RPI-RP2'"
echo "  4. Copia el archivo .uf2: cp $BUILD_DIR/blink.uf2 /media/\$USER/RPI-RP2/"
