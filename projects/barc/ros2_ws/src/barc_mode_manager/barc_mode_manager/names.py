# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""How modes and alarm causes are named in logs and status texts; shared by
several mixins.
"""

from barc_interfaces.msg import SystemState


# How each mode is named in the log and in status_message. Machine vocabulary,
# the same in every language: barc_translator leaves these words alone.
MODE_NAMES = {
    SystemState.MODE_IDLE:  "IDLE",
    SystemState.MODE_JOG:   "JOG",
    SystemState.MODE_MOVE:  "MOVE",
    SystemState.MODE_ARRIVED: "ARRIVED",
    SystemState.MODE_UNREACHABLE: "UNREACHABLE",
    SystemState.MODE_AUTO:  "AUTO",
    SystemState.MODE_ESTOP: "ESTOP",
    SystemState.MODE_ALARM: "ALARM",
    SystemState.MODE_TEACH: "TEACH",
    SystemState.MODE_NO_PORT: "NO_PORT",
    SystemState.MODE_DISCONNECTED: "DISCONNECTED",
    SystemState.MODE_TOOL_CHANGE: "TOOL_CHANGE",
    SystemState.MODE_DISABLED: "DISABLED",
}

# The cause by name, for the log and for an alarm raised without a detail.
ALARM_NAMES = {
    SystemState.ALARM_NONE:             "none",
    SystemState.ALARM_TILT:             "base tilt",
    SystemState.ALARM_JOINT_LIMIT:      "joint outside its travel",
    SystemState.ALARM_ENCODER_MISMATCH: "encoder mismatch",
    SystemState.ALARM_HOMING_FAILED:    "homing failed",
    SystemState.ALARM_ROUTINE_INVALID:    "routine holds unreachable points",
    SystemState.ALARM_OTHER:            "fault",
    SystemState.ALARM_ENCODER_LOST:     "encoder not reading",
    SystemState.ALARM_ENCODER_BUS:      "encoder bus down",
    SystemState.ALARM_DRIVER_FAULT:     "driver de-energised for no reason",
    SystemState.ALARM_ROUTINE_FAILED:   "routine failed",
}
