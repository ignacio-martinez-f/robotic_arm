# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The firmware driver's pure side: a sheet in the RAW values the node handles.

The tool's ten ports are the RP2040 node's GP6..GP15, T1..T10 of the contract
(arm_interfaces ToolConfig, ToolOutputs, ToolStatus): T1..T5 are BARC's
output1..output5, T6..T10 its input1..input5. Which port is which pin is
read from tool_ports.yaml (`gp`), not written here, so the file stays the one
place that says it.

The firmware knows no tool and no unit: microseconds of pulse, per-mille of
duty, Hz, 0/1. The sheet's calibration turns its physical values into those
and back, here; tool_manager_node sends and reads the messages.

  build_config   the fitted sheet as a ToolConfig: per port its mode,
                 frequency, raw limits and what it does on the stop, on a CAN
                 loss and in the safe mode
  outputs_msg    one `set` as a ToolOutputs: the raw values and the mask
  read_inputs    a ToolStatus's raw inputs in the sheet's units

Like tool_schema, it reads no files and talks to no ROS graph: the tests run it
bare.
"""

import math

from arm_interfaces.msg import ToolConfig, ToolOutputs

from barc_tool_manager import tool_schema as schema

# The first pin of the tool connector: port T(i+1) is GP(GP_FIRST + i).
GP_FIRST = 6
PORTS = ToolConfig.PORTS
UINT16_MAX = 65535
# The sheet writes a PWM duty in percent; the firmware takes per-mille.
PERMILLE_PER_PERCENT = 10.0

OUTPUT_MODES = {
    "servo": ToolConfig.MODE_SERVO,
    "pwm": ToolConfig.MODE_PWM,
    "digital": ToolConfig.MODE_DIGITAL_OUT,
}
INPUT_MODES = {
    "digital": ToolConfig.MODE_DIGITAL_IN,
    "pwm_in": ToolConfig.MODE_PWM_IN,
    "frequency": ToolConfig.MODE_FREQUENCY_IN,
}


def port_indices(ports):
    """{port name: index 0..9 of the contract's arrays}, from each port's `gp`.

    ports: tool_schema.parse_ports(tool_ports.yaml). Raises ValueError when a
    port has no gp, a gp outside GP6..GP15, or two ports share one: the
    firmware driver cannot work without knowing which pin is which.
    """
    out = {}
    taken = {}
    for block in ("outputs", "inputs"):
        for name, spec in (ports.get(block) or {}).items():
            gp = (spec or {}).get("gp")
            if not isinstance(gp, int) or isinstance(gp, bool):
                raise ValueError(f"tool_ports.yaml: {name} has no gp")
            index = gp - GP_FIRST
            if not 0 <= index < PORTS:
                raise ValueError(f"tool_ports.yaml: {name} is GP{gp}; the tool's ports "
                                 f"are GP{GP_FIRST} to GP{GP_FIRST + PORTS - 1}")
            if index in taken:
                raise ValueError(f"tool_ports.yaml: {name} and {taken[index]} are both "
                                 f"GP{gp}")
            taken[index] = name
            out[name] = index
    return out


# ----------------------------------------------------------------------
# Raw and physical
# ----------------------------------------------------------------------
def _cal(ch):
    """The channel's Calibration, or the identity of its signal when it has none."""
    return schema.Calibration(ch.get("calibration")
                              or schema.identity_calibration(ch.get("signal")))


def _u16(v):
    return int(min(max(int(round(v)), 0), UINT16_MAX))


def raw_limits(ch):
    """(raw_min, raw_max) an output may be driven to: its `range` through its
    calibration, and for a servo never past `pulse_us`. Digital: 0 and 1."""
    signal = ch.get("signal")
    if signal == "digital":
        return 0, 1
    cal = _cal(ch)
    rng = ch.get("range") or [min(cal.phys), max(cal.phys)]
    lo, hi = sorted(cal.to_raw(v) for v in rng)
    if signal == "servo":
        plo, phi = ch.get("pulse_us", list(schema.SERVO_PULSE))
        lo = max(int(round(lo)), int(math.ceil(plo)))
        hi = min(int(round(hi)), int(math.floor(phi)))
        return _u16(lo), _u16(max(lo, hi))
    lo, hi = lo * PERMILLE_PER_PERCENT, hi * PERMILLE_PER_PERCENT
    return _u16(lo), _u16(hi)


def output_raw(ch, value):
    """An output's physical value (its unit; true/false or 0/1 for a digital
    one) as the raw value the firmware drives, inside raw_limits."""
    signal = ch.get("signal")
    if signal == "digital":
        return 1 if value else 0
    raw = _cal(ch).to_raw(float(value))
    if signal == "pwm":
        raw *= PERMILLE_PER_PERCENT
    lo, hi = raw_limits(ch)
    return min(max(_u16(raw), lo), hi)


def output_physical(ch, raw):
    """What an output driven at `raw` is, in its unit (digital: 0.0 or 1.0)."""
    signal = ch.get("signal")
    if signal == "digital":
        return 1.0 if raw else 0.0
    if signal == "pwm":
        raw = float(raw) / PERMILLE_PER_PERCENT
    return _cal(ch).to_physical(float(raw))


def input_physical(ch, raw):
    """What an input reading `raw` means, in its unit.

    digital: the level read (0/1), turned into 1.0 = active by the sheet's
    `active` (high, the default, or low); pwm_in: per-mille, through the
    calibration's percent; frequency: Hz, through the calibration.
    """
    signal = ch.get("signal")
    if signal == "digital":
        level = 1 if raw else 0
        if ch.get("active", "high") == "low":
            level = 1 - level
        return float(level)
    if signal == "pwm_in":
        raw = float(raw) / PERMILLE_PER_PERCENT
    return _cal(ch).to_physical(float(raw))


def fallback(ch, v):
    """(action, raw value) of an output's on_estop, on_can_loss or safe_mode
    entry as the sheet writes it: hold, off, or a value in its unit."""
    signal = ch.get("signal")
    v = schema.estop_value(schema.DEFAULT_FALLBACK if v is None else v, signal)
    if v == "hold":
        return ToolConfig.ACTION_HOLD, 0
    if v == "off":
        return ToolConfig.ACTION_OFF, 0
    if signal == "digital":
        return ToolConfig.ACTION_VALUE, 1 if v else 0
    lo, hi = ch["range"]
    return ToolConfig.ACTION_VALUE, output_raw(ch, min(max(float(v), lo), hi))


# ----------------------------------------------------------------------
# The messages
# ----------------------------------------------------------------------
def config_arrays(sheet, indices):
    """The ToolConfig of a sheet as plain lists, one entry per port T1..T10.

    sheet: the fitted tool's (checked) sheet; None for no tool. A port the
    sheet does not use, every port with no tool, and every port of an
    external tool (its node drives its own hardware) is MODE_OFF.
    """
    a = {k: [0] * PORTS for k in ("mode", "frequency_hz", "raw_min", "raw_max",
                                  "on_estop", "estop_value", "on_can_loss",
                                  "can_loss_value", "safe_mode", "safe_value")}
    if not isinstance(sheet, dict) or "driver" in sheet:
        return a
    safe = sheet.get("safe_mode") or {}
    for name, ch in (sheet.get("outputs") or {}).items():
        i = indices[ch["port"]]
        signal = ch["signal"]
        a["mode"][i] = OUTPUT_MODES[signal]
        if signal == "servo":
            a["frequency_hz"][i] = int(schema.SERVO_HZ)
        elif signal == "pwm":
            a["frequency_hz"][i] = _u16(ch["freq_hz"])
        a["raw_min"][i], a["raw_max"][i] = raw_limits(ch)
        a["on_estop"][i], a["estop_value"][i] = fallback(ch, ch.get("on_estop"))
        a["on_can_loss"][i], a["can_loss_value"][i] = fallback(ch, ch.get("on_can_loss"))
        a["safe_mode"][i], a["safe_value"][i] = fallback(ch, safe.get(name))
    for _name, ch in (sheet.get("inputs") or {}).items():
        a["mode"][indices[ch["port"]]] = INPUT_MODES[ch["signal"]]
    return a


def build_config(sheet, indices, seq):
    """The ToolConfig for the fitted sheet (None: no tool), numbered `seq`."""
    msg = ToolConfig()
    for key, values in config_arrays(sheet, indices).items():
        setattr(msg, key, values)
    msg.seq = int(seq)
    return msg


def outputs_arrays(outputs, indices, targets):
    """(values, mask) of one `set`: targets {output: physical value} of the
    sheet's `outputs` block, raw, each at its port; the mask has bit p for
    port T(p+1) of every output set, and only those."""
    values = [0] * PORTS
    mask = 0
    for name, value in targets.items():
        ch = outputs[name]
        i = indices[ch["port"]]
        values[i] = output_raw(ch, value)
        mask |= 1 << i
    return values, mask


def outputs_msg(outputs, indices, targets, seq):
    msg = ToolOutputs()
    msg.value, msg.mask = outputs_arrays(outputs, indices, targets)
    msg.seq = int(seq)
    return msg


def read_inputs(inputs, indices, values):
    """{input: physical value} from a ToolStatus's raw `value` (T1..T10)."""
    values = list(values)
    return {name: input_physical(ch, values[indices[ch["port"]]])
            for name, ch in (inputs or {}).items()}


def read_outputs(outputs, indices, values):
    """{output: physical value} from a ToolStatus's raw `value`: what the node
    drives, for when it moved them on its own (CAN loss, safe mode)."""
    values = list(values)
    return {name: output_physical(ch, values[indices[ch["port"]]])
            for name, ch in (outputs or {}).items()}
