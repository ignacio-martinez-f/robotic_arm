# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Sourced by the tools: where arm_interfaces lives in the repo.
# shellcheck shell=bash
ARM_INTERFACES_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../ros2_ws/src/arm_interfaces" && pwd)
export ARM_INTERFACES_DIR
