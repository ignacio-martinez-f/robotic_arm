# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of the central firmware, in each language.

The lines the central board sends unasked (ConsoleLine `seq 0`): its own,
from `tell()` in `firmware/central/main/arm_hw.c`, and the node board's
events, which travel over CAN as codes and which the central puts into words
(`node_words()` in `node_words.c`). arm_control writes each to the event log
as it comes, and the GUI asks for it here like any other line.

The key of each entry is the line exactly as the firmware builds it, with `{}`
where it drops a number or a free value in; a word the firmware picks from a
fixed set is written out, one entry per word. test_firmware_lines.py reads
those two sources and fails when a line the firmware can send has no entry
here, or an entry here is not a line it sends. The matcher tries these entries
before any other table's patterns (matcher.py), so a firmware line never falls
into a general pattern of a node.
"""

from barc_translator.tables.entry import _e

ENTRIES = [
    # arm_hw.c: the central's own lines (hardware variant).
    _e("STOP button pressed", "boton de PARO presionado"),
    _e("STOP button released", "boton de PARO liberado"),
    _e("CAN link with the node up", "enlace CAN con el nodo arriba"),
    _e("CAN link with the node lost", "enlace CAN con el nodo perdido"),
    _e("CAN link back", "enlace CAN de vuelta"),
    _e("the node speaks CAN protocol {}, the central {}: not accepted",
       "el nodo habla el protocolo CAN {}, la central el {}: no se acepta"),
    _e("host silent for 3 s: silent stop", "host en silencio por 3 s: paro silencioso"),
    _e("host heard again", "host escuchado de nuevo"),
    _e("CAN bus silent with a driver on: silent stop",
       "bus CAN en silencio con un driver encendido: paro silencioso"),
    _e("J{} does not follow its order ({} deg apart): silent stop",
       "J{} no sigue su orden ({} grados de diferencia): paro silencioso"),
    _e("J{}'s following fault forgotten: the stop was released",
       "falla de seguimiento de J{} olvidada: se libero el paro"),
    # arm_hw.c: a calibration test, when it starts and when it ends.
    _e("calibration: reduction test on J{} ({} s)",
       "calibracion: prueba de reduccion en J{} ({} s)"),
    _e("calibration: backlash test on J{} ({} s)",
       "calibracion: prueba de holgura en J{} ({} s)"),
    _e("calibration: step test on J{} ({} s)", "calibracion: prueba de escalon en J{} ({} s)"),
    _e("calibration: sweep test on J{} ({} s)", "calibracion: prueba de barrido en J{} ({} s)"),
    _e("calibration: J{}'s encoder is on the motor: the test checks the steps against the "
       "motor, not the gearbox",
       "calibracion: el encoder de J{} esta en el motor: la prueba compara los pasos con el "
       "motor, no con la reductora"),
    _e("calibration: cal done", "calibracion: cal terminada"),
    _e("calibration: cal aborted: disarmed", "calibracion: cal abortada: desarmado"),
    _e("calibration: cal aborted: stopped from the console",
       "calibracion: cal abortada: detenida desde la consola"),
    _e("calibration: cal aborted: a trajectory arrived",
       "calibracion: cal abortada: llego una trayectoria"),
    _e("calibration: cal aborted: the joint's encoder does not read",
       "calibracion: cal abortada: el encoder de la junta no lee"),
    _e("calibration: cal aborted: no measurement in 5 min",
       "calibracion: cal abortada: sin medicion en 5 min"),
    _e("calibration: aborted by a stop", "calibracion: abortada por un paro"),
    _e("braked: drivers cut but J2, J3 and J5", "frenado: drivers cortados salvo J2, J3 y J5"),
    _e("braked: the drivers stay as they are", "frenado: los drivers quedan como estaban"),
    # node_words.c: the node's events, in the central's words.
    _e("node: J{} zero set (button)", "nodo: cero de J{} fijado (boton)"),
    _e("node: J{} zero set (command)", "nodo: cero de J{} fijado (comando)"),
    _e("node: J{} zero refused: the arm is armed",
       "nodo: cero de J{} rechazado: el brazo esta armado"),
    _e("node: J{} zero refused: the arm is moving",
       "nodo: cero de J{} rechazado: el brazo se esta moviendo"),
    _e("node: J{} zero refused: its encoder does not read",
       "nodo: cero de J{} rechazado: su encoder no lee"),
    _e("node: J{} zero refused: no such joint", "nodo: cero de J{} rechazado: no existe esa junta"),
    _e("node: J{} zero refused: the CAN link is down",
       "nodo: cero de J{} rechazado: el enlace CAN esta caido"),
    _e("node: J{} zero refused: unknown reason",
       "nodo: cero de J{} rechazado: razon desconocida"),
    _e("node: {} is not a valid combination", "nodo: {} no es una combinacion valida"),
    _e("node: tool safe mode applied", "nodo: modo seguro de la herramienta aplicado"),
    _e("node: tool safe mode refused: the arm is armed",
       "nodo: modo seguro de la herramienta rechazado: el brazo esta armado"),
    _e("node: tool safe mode not defined for this tool",
       "nodo: esta herramienta no tiene modo seguro"),
    _e("node: J{} encoder magnet out of range", "nodo: iman del encoder de J{} fuera de rango"),
    _e("node: J{} encoder magnet back in range", "nodo: iman del encoder de J{} de vuelta en rango"),
    _e("node: J{} encoder lost", "nodo: encoder de J{} perdido"),
    _e("node: J{} encoder back", "nodo: encoder de J{} de vuelta"),
    _e("node: tilt sensor lost", "nodo: sensor de inclinacion perdido"),
    _e("node: tilt sensor back", "nodo: sensor de inclinacion de vuelta"),
    _e("node: temperature normal", "nodo: temperatura normal"),
    _e("node: temperature high", "nodo: temperatura alta"),
    _e("node: temperature critical", "nodo: temperatura critica"),
    _e("node: CAN link up", "nodo: enlace CAN arriba"),
    _e("node: I2C bus fault", "nodo: falla del bus I2C"),
    _e("node: tool T{} configuration incomplete, sent again",
       "nodo: configuracion de T{} incompleta, enviada de nuevo"),
    _e("node: tool T{} outputs incomplete, sent again",
       "nodo: salidas de T{} incompletas, enviadas de nuevo"),
    _e("node: tool T{} outputs refused (link down or no configuration)",
       "nodo: salidas de T{} rechazadas (enlace caido o sin configuracion)"),
    _e("node: tool T{} unknown reason", "nodo: orden de T{} rechazada por razon desconocida"),
    _e("node: tool configuration incomplete, sent again",
       "nodo: configuracion de la herramienta incompleta, enviada de nuevo"),
    _e("node: tool outputs incomplete, sent again",
       "nodo: salidas de la herramienta incompletas, enviadas de nuevo"),
    _e("node: tool outputs refused (link down or no configuration)",
       "nodo: salidas de la herramienta rechazadas (enlace caido o sin configuracion)"),
    _e("node: tool unknown reason",
       "nodo: orden de la herramienta rechazada por razon desconocida"),
    _e("node: event {}", "nodo: evento {}"),
]
