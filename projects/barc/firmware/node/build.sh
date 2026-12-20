#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Build the node's firmware into node/build (barc_node.uf2, .elf, .bin).
#
#   build.sh
#
# PICO_SDK_PATH from the environment, or ~/pico/pico-sdk. This script only
# builds; flashing is a later step (PLAN.md).
set -eu

NODE_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SDK=${PICO_SDK_PATH:-$HOME/pico/pico-sdk}

cmake -S "$NODE_DIR" -B "$NODE_DIR/build" -DPICO_SDK_PATH="$SDK" "$@"
cmake --build "$NODE_DIR/build" -j "$(nproc)"
ls -l "$NODE_DIR/build/barc_node.uf2"
