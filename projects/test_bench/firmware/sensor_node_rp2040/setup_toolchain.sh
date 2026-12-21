#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# =============================================================================
# setup_toolchain.sh — Installs the development environment for the Raspberry Pi Pico
# Arthos-IX / Ubuntu 24.04
# =============================================================================

set -e

PICO_DIR="$HOME/pico"
SDK_PATH="$PICO_DIR/pico-sdk"
PROFILE_FILE="$HOME/.bashrc"

# ---- 1. System dependencies (ARM toolchain, build tools, serial terminal) ----
echo "=== [1/4] Installing system dependencies ==="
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
# ---- 2. Pico SDK checkout under ~/pico ----
echo "=== [2/4] Cloning pico-sdk ==="
mkdir -p "$PICO_DIR"
if [ -d "$SDK_PATH" ]; then
    echo "pico-sdk already exists at $SDK_PATH, updating..."
    cd "$SDK_PATH"
    git pull
    git submodule update --init --recursive
else
    git clone https://github.com/raspberrypi/pico-sdk "$SDK_PATH" --recurse-submodules
fi

echo ""
# ---- 3. PICO_SDK_PATH in ~/.bashrc, added once ----
echo "=== [3/4] Configuring the PICO_SDK_PATH environment variable ==="
if ! grep -q "PICO_SDK_PATH" "$PROFILE_FILE"; then
    echo "" >> "$PROFILE_FILE"
    echo "# Raspberry Pi Pico SDK" >> "$PROFILE_FILE"
    echo "export PICO_SDK_PATH=$SDK_PATH" >> "$PROFILE_FILE"
    echo "PICO_SDK_PATH added to $PROFILE_FILE"
else
    echo "PICO_SDK_PATH is already in $PROFILE_FILE"
fi
export PICO_SDK_PATH="$SDK_PATH"

echo ""
# ---- 4. Verification: print tool versions and paths ----
echo "=== [4/4] Verification ==="
arm-none-eabi-gcc --version
cmake --version
echo "SDK path: $PICO_SDK_PATH"
echo "pico_sdk_import.cmake: $SDK_PATH/external/pico_sdk_import.cmake"

echo ""
echo "============================================================"
echo "Setup complete."
echo "Run: source ~/.bashrc"
echo "Then build the firmware: mkdir -p build && cd build && cmake .. && make"
echo "============================================================"
