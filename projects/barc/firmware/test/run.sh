#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Build and run the host unit tests (gcc, no board) in test/build.
set -eu
TEST_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cmake -S "$TEST_DIR" -B "$TEST_DIR/build"
cmake --build "$TEST_DIR/build" -j "$(nproc)"
ctest --test-dir "$TEST_DIR/build" --output-on-failure
