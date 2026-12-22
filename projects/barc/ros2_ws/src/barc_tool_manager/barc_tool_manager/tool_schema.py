# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A tool's sheet: what it may say, what it means, and whether it is right.

A tool is one YAML file in the tool library, made of blocks that always come
in the same order and always mean the same thing:

    info      what it is, and the supply it takes        (required)
    mount     where it sits on the flange: TCP, mass...  (required)
    model     its 3D model, a URDF beside the sheet      (optional)
    driver    a tool with a node of its own: type, node, (optional)
              start, ready_timeout; then it has no
              outputs, inputs, streams or safe_mode
    outputs   what it MOVES or SWITCHES, one per port    (optional)
    inputs    what it MEASURES or DETECTS, one per port  (optional)
    safe_mode what the outputs do when the node's E1+E6  (optional)
              run the tool's safe mode with the bus down
    streams   sensors with a ROS driver of their own     (optional)
    actions   what the menu's buttons and a routine ask    (optional)

The ports a sheet may name are not written here: they are the arm's, in
projects/barc/config/tool_ports.yaml, and another arm or another board says
what it has there without a line of this module changing.

WHY RAW AND PHYSICAL
  The firmware only ever sees RAW values -- a pulse in microseconds, a duty in
  percent, a bit -- and never knows which tool is fitted. What a raw value
  MEANS (millimetres of jaw, kPa of vacuum, "part held") is the sheet's: each
  channel carries a calibration, points [raw, physical] joined by straight
  lines. That is what lets a new tool be a new file and nothing else.

WHY SO STRICT
  Sheets are written by copying blocks from other sheets. A misspelt field
  copied from a wrong example would otherwise be ignored in silence and the
  tool would do something else than what its author reads. So a field that is
  not one of a block's fields is an error, with the name of the block.

WHY ONE FILE
  This module is the one definition of the sheet format: pure (no ROS, no
  files), and every section of it serves that one interface. The node, firmware.py
  and the tests all reach it as `schema.<name>` (validate, action_arg,
  resolve_steps, dump, add_action, migrate_legacy, Calibration, if_text, ...),
  so it stays one sectioned file: dividing it would mean a facade that
  re-exports every name, or rewriting every caller.

WHAT IT DOES NOT DO
  Read or write files, or talk to ROS. It takes text and dictionaries and
  returns dictionaries and messages, so the tests can run it bare.

WHERE THINGS ARE (sections of this file, in order)
  The arm's ports       parse_ports
  Calibration           Calibration, identity_calibration
  Reading a sheet       load_text, validate and its _check_* functions. Among
                        them sit helpers that are not checks: estop_value
                        (called by stop.py and firmware.py: on_estop with
                        YAML's `off` undone), if_text (called by messages.py:
                        the `if` text at a value) and fallback_ok (used by
                        the checks: hold, off or a value the channel takes).
  Running an action     action_arg, resolve_set, resolve_steps, squeezed
  Writing               dump, add_action
  tools.yaml            is_legacy, migrate_legacy (the single-file format)
  Templates             TEMPLATES, for the editor
"""

import math
import re

import yaml

from barc_tool_sdk import sheet as external_sheet

BLOCKS = ("info", "mount", "model", "driver", "outputs", "inputs", "safe_mode", "streams",
          "actions")
# Entries of `actions` that are not actions but say which of them BARC does on
# its own: `toggle` (the two the tool key alternates between) and `initial`
# (the one done when the port connects and when the tool is fitted, so BARC and
# the tool start in the same, known state). They stay the last of the block.
RESERVED = ("toggle", "initial")
BLOCK_LIST = "info, mount, model, driver, outputs, inputs, safe_mode, streams, actions"
NAME = re.compile(r"^[A-Za-z0-9_-]+$")

OUTPUT_SIGNALS = ("servo", "pwm", "digital")
INPUT_SIGNALS = ("digital", "pwm_in", "frequency")
MEASURING = ("pwm_in", "frequency")

# A hobby servo's pulse [us], and the frequency every servo listens at [Hz].
SERVO_PULSE = (500.0, 2500.0)
SERVO_HZ = 50.0
# The frequency a pwm output may be given (freq_hz), lowest and highest [Hz].
PWM_HZ = (1.0, 40000.0)
# The raw range of a frequency input [Hz].
FREQ_HZ = (0.0, 100000.0)

# Raw range of each signal: what a calibration's raw side may cover.
RAW_RANGE = {"pwm": (0.0, 100.0), "pwm_in": (0.0, 100.0), "frequency": FREQ_HZ,
             "digital": (0.0, 1.0)}

FIELDS = {
    "info": {"description", "supply_v"},
    "mount": {"tcp_mm", "rpy_deg", "mass_kg", "com_mm"},
    "model": {"urdf", "xyz_mm", "rpy_deg"},
    ("output", "servo"): {"port", "signal", "pulse_us", "unit", "calibration", "range", "if",
                          "speed", "on_estop", "on_can_loss", "joint", "description"},
    ("output", "pwm"): {"port", "signal", "freq_hz", "unit", "calibration", "range", "if",
                        "on_estop", "on_can_loss", "joint", "description"},
    "joint": {"name", "per_unit", "offset"},
    ("output", "digital"): {"port", "signal", "when_active", "when_inactive", "on_estop",
                            "on_can_loss", "description"},
    ("input", "digital"): {"port", "signal", "pull", "active", "when_active",
                           "when_inactive", "description"},
    ("input", "pwm_in"): {"port", "signal", "unit", "calibration", "range", "if", "description"},
    ("input", "frequency"): {"port", "signal", "unit", "calibration", "range", "if",
                             "description"},
    "stream": {"topic", "type", "description"},
    "action": {"arg", "set", "then", "squeeze_us", "wait", "until", "timeout", "description",
               "saved"},
    "arg": {"unit", "range", "default", "description"},
}

# How long an action waits for its `until` when it gives no `timeout` [s].
DEFAULT_TIMEOUT = 2.0
# How near a value has to be to one of its `if` values to be said to be there,
# as a share of the channel's range: a servo trusted to arrive, or a reading
# that wobbles, is "at 40" a hair either side of it.
IF_TOLERANCE = 0.005
CONDITION = re.compile(r"^\s*(<=|>=|<|>|==)\s*(-?\d+(\.\d+)?)\s*$")


# ----------------------------------------------------------------------
# The arm's ports
# ----------------------------------------------------------------------
def parse_ports(data):
    """tool_ports.yaml, already loaded, as {supply, payload_kg, outputs, inputs}.

    Raises ValueError with the reason when the file cannot describe a wrist:
    without it no sheet can be checked, and saying so beats checking against
    nothing.
    """
    if not isinstance(data, dict):
        raise ValueError("tool_ports.yaml is not a set of blocks")
    supply = [float(v) for v in (data.get("supply_v") or [])]
    outputs = dict(data.get("outputs") or {})
    inputs = dict(data.get("inputs") or {})
    if not supply or not outputs or not inputs:
        raise ValueError("tool_ports.yaml needs supply_v, outputs and inputs")
    return {
        "supply": supply,
        "payload_kg": float(data.get("payload_kg", 0.0) or 0.0),
        "outputs": {k: dict(v or {}) for k, v in outputs.items()},
        "inputs": {k: dict(v or {}) for k, v in inputs.items()},
    }


# ----------------------------------------------------------------------
# Calibration
# ----------------------------------------------------------------------
class Calibration:
    """Points [raw, physical] joined by straight lines, both ways.

    Outside the first and last point the value is held at the end: a
    calibration says what it knows, and a jaw does not open further because a
    number ran off the table.
    """

    def __init__(self, points):
        pts = sorted((float(r), float(p)) for r, p in points)
        self.raw = [r for r, _ in pts]
        self.phys = [p for _, p in pts]

    @staticmethod
    def _interp(xs, ys, x):
        """`x` on the line through the points (xs, ys), held at the ends."""
        if xs[0] > xs[-1]:
            xs, ys = xs[::-1], ys[::-1]
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        for i in range(1, len(xs)):
            if x <= xs[i]:
                t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
                return ys[i - 1] + t * (ys[i] - ys[i - 1])
        return ys[-1]

    def to_physical(self, raw):
        return self._interp(self.raw, self.phys, float(raw))

    def to_raw(self, physical):
        return self._interp(self.phys, self.raw, float(physical))


def identity_calibration(signal):
    """The calibration of a channel that declares none: raw equals physical.

    Two points over the signal's raw range; a signal with no raw range
    declared is taken as 0 to 1.
    """
    lo, hi = RAW_RANGE.get(signal, (0.0, 1.0))
    return [[lo, lo], [hi, hi]]


# ----------------------------------------------------------------------
# Reading a sheet
# ----------------------------------------------------------------------
def load_text(text):
    """(sheet, errors): the YAML of one tool, or why it is not one."""
    try:
        data = yaml.safe_load(text) if text and text.strip() else None
    except yaml.YAMLError as exc:
        mark = getattr(exc, "problem_mark", None)
        what = getattr(exc, "problem", None) or exc
        if mark is None:
            return None, [f"the sheet is not valid YAML: {what}"]
        return None, [f"the sheet is not valid YAML (line {mark.line + 1}): {what}"]
    if not isinstance(data, dict):
        return None, [f"the sheet must be a set of blocks: {BLOCK_LIST}"]
    return data, []


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _vec(v, n):
    return isinstance(v, list) and len(v) == n and all(_num(x) for x in v)


class _Check:
    """Collects the errors of one sheet, each with where it is."""

    def __init__(self):
        self.errors = []

    def err(self, where, text):
        self.errors.append(f"{where}: {text}" if where else text)

    def fields(self, where, block, allowed):
        if not isinstance(block, dict):
            self.err(where, "must be a block of fields")
            return False
        for key in block:
            if key not in allowed:
                self.err(where, f"unknown field '{key}'; the fields here are "
                                f"{', '.join(sorted(allowed))}")
        return True

    def number(self, where, value, lo=None, hi=None, required=True):
        """Check a number, optionally within [lo, hi]; True when it is right.

        A missing value is an error only when `required`.
        """
        if value is None:
            if required:
                self.err(where, "is missing")
            return False
        if not _num(value):
            self.err(where, "must be a number")
            return False
        if (lo is not None and value < lo) or (hi is not None and value > hi):
            self.err(where, f"must be between {_fmt(lo)} and {_fmt(hi)}")
            return False
        return True


def _fmt(v):
    return f"{v:g}" if isinstance(v, float) else str(v)


def validate(name, sheet, ports, others=()):
    """The errors of one tool's sheet, in English; empty when it is right.

    `others` are the names already in the library, for a NEW name only: a
    sheet saved over its own name is not a clash.
    """
    c = _Check()
    if not name or not NAME.match(name):
        c.err("", "a tool's name is letters, digits, - and _")
    elif name in others:
        c.err("", f"the name '{name}' is already in the library")
    if not isinstance(sheet, dict):
        c.err("", f"the sheet must be a set of blocks: {BLOCK_LIST}")
        return c.errors
    for key in sheet:
        if key not in BLOCKS:
            c.err("", f"unknown block '{key}'; the blocks are {', '.join(BLOCKS)}")

    _check_info(c, sheet.get("info"), ports)
    _check_mount(c, sheet.get("mount"), ports)
    _check_model(c, sheet.get("model"))
    if "driver" in sheet:
        # A tool with a node of its own: no pins, its driver block and its
        # actions read as barc_tool_sdk reads them (check, and the node's side).
        for e in external_sheet.errors(sheet):
            c.err("", e)
        if "safe_mode" in sheet:
            c.err("safe_mode", "is for a tool on pins: an external tool has no outputs "
                               "of BARC's, its node decides what it does")
        return c.errors
    used = {}
    outputs = _check_channels(c, "outputs", "output", sheet.get("outputs"), ports, used)
    _check_joints(c, sheet.get("outputs"), "model" in sheet)
    inputs = _check_channels(c, "inputs", "input", sheet.get("inputs"), ports, used)
    _check_safe_mode(c, sheet.get("safe_mode"), outputs, "safe_mode" in sheet)
    _check_pairs(c, outputs, ports)
    _check_streams(c, sheet.get("streams"))
    _check_actions(c, sheet.get("actions"), outputs, inputs)
    return c.errors


def _check_info(c, info, ports):
    """`info`: required, with only its fields, and a supply the arm has."""
    if info is None:
        c.err("info", "the block is missing")
        return
    if not c.fields("info", info, FIELDS["info"]):
        return
    if c.number("info.supply_v", info.get("supply_v")):
        if not any(abs(info["supply_v"] - s) < 1e-6 for s in ports["supply"]):
            c.err("info.supply_v", "must be one of the arm's supplies: "
                  + ", ".join(f"{s:g}" for s in ports["supply"]) + " V")


def _check_mount(c, mount, ports):
    """Check the `mount` block: TCP, orientation and centre of mass as three
    numbers each, and a mass within what the arm can carry."""
    if mount is None:
        c.err("mount", "the block is missing")
        return
    if not c.fields("mount", mount, FIELDS["mount"]):
        return
    for key in ("tcp_mm", "rpy_deg", "com_mm"):
        if key not in mount:
            c.err(f"mount.{key}", "is missing")
        elif not _vec(mount[key], 3):
            c.err(f"mount.{key}", "must be a list of 3 numbers")
    if c.number("mount.mass_kg", mount.get("mass_kg"), 0.0):
        swl = ports.get("payload_kg") or 0.0
        if swl and mount["mass_kg"] > swl:
            c.err("mount.mass_kg", f"{mount['mass_kg']:g} kg is more than the arm can "
                                   f"carry ({swl:g} kg)")
    if "mesh" in mount:
        c.err("mount.mesh", "is now the block model, with the tool's URDF in "
                            "model.urdf")


def _check_model(c, model):
    """The block only: whether the URDF is there and right is tool_manager's
    (barc_utils.tool_model), which reads files and this module does not."""
    if model is None:
        return
    if not c.fields("model", model, FIELDS["model"]):
        return
    urdf = model.get("urdf")
    if urdf is None:
        c.err("model.urdf", "is missing")
    elif not isinstance(urdf, str) or not urdf.endswith(".urdf"):
        c.err("model.urdf", "must be the name of a .urdf file, from the tool library's "
                            "folder, e.g. my_tool/my_tool.urdf")
    for key in ("xyz_mm", "rpy_deg"):
        if key in model and not _vec(model[key], 3):
            c.err(f"model.{key}", "must be a list of 3 numbers")


def _check_joints(c, outputs, has_model):
    """Each output's `joint`: which joint of the model it moves, and how far."""
    if not isinstance(outputs, dict):
        return
    seen = {}
    for name, ch in outputs.items():
        if not isinstance(ch, dict) or "joint" not in ch:
            continue
        where = f"outputs.{name}.joint"
        j = ch["joint"]
        if not has_model:
            c.err(where, "needs the block model: the joint is one of the model's")
        if not c.fields(where, j, FIELDS["joint"]):
            continue
        jn = j.get("name")
        if not isinstance(jn, str) or not jn:
            c.err(f"{where}.name", "must be the name of a joint of the model")
        elif jn in seen:
            c.err(f"{where}.name", f"'{jn}' is already moved by '{seen[jn]}'")
        else:
            seen[jn] = name
        if c.number(f"{where}.per_unit", j.get("per_unit")) and j["per_unit"] == 0:
            c.err(f"{where}.per_unit", "cannot be 0")
        c.number(f"{where}.offset", j.get("offset"), required=False)


def _check_calibration(c, where, ch, signal, raw_lo, raw_hi):
    """The calibration and the range of a measured or proportional channel."""
    if "unit" in ch and not isinstance(ch["unit"], str):
        c.err(f"{where}.unit", "must be a text, e.g. mm or kPa")
    cal = ch.get("calibration")
    if cal is None:
        c.err(f"{where}.calibration", "is missing")
        return None
    if (not isinstance(cal, list) or len(cal) < 2
            or not all(_vec(p, 2) for p in cal)):
        c.err(f"{where}.calibration", "needs at least two points [raw, physical]")
        return None
    raws = [p[0] for p in cal]
    phys = [p[1] for p in cal]
    if len(set(raws)) != len(raws) or len(set(phys)) != len(phys):
        c.err(f"{where}.calibration", "two points share a raw or a physical value")
        return None
    pairs = sorted(zip(raws, phys))
    steps = [b[1] - a[1] for a, b in zip(pairs, pairs[1:])]
    if not (all(s > 0 for s in steps) or all(s < 0 for s in steps)):
        c.err(f"{where}.calibration", "must keep going one way: the physical value "
                                      "rises, or falls, all along")
        return None
    for r in raws:
        if r < raw_lo or r > raw_hi:
            c.err(f"{where}.calibration", f"raw value {_fmt(r)} is outside the signal's "
                                          f"range {_fmt(raw_lo)} to {_fmt(raw_hi)}")
            return None
    rng = ch.get("range")
    if rng is None:
        c.err(f"{where}.range", "is missing")
        return None
    if not _vec(rng, 2) or rng[0] >= rng[1]:
        c.err(f"{where}.range", "must be [min, max] with min < max")
        return None
    lo, hi = min(phys), max(phys)
    if rng[0] < lo - 1e-9 or rng[1] > hi + 1e-9:
        c.err(f"{where}.range", f"goes beyond what the calibration covers "
                                f"({_fmt(lo)} to {_fmt(hi)})")
        return None
    return (float(rng[0]), float(rng[1]))


def estop_value(v, signal):
    """on_estop as written, with YAML's reading of `off` undone.

    YAML 1.1 reads a bare off as false and on as true. For a proportional
    channel false can only have meant off; for a digital one true and false
    are values in their own right, and false is the same as off anyway.
    """
    if v is False and signal != "digital":
        return "off"
    return v


# What an output does when something goes wrong, said the same way in all
# three places a sheet says it: `on_estop` and `on_can_loss` of each output,
# and its entry in `safe_mode`. Unsaid, it holds (DEFAULT_FALLBACK).
DEFAULT_FALLBACK = "hold"
FALLBACK_ERROR = ("must be hold, off or a value inside the channel's range "
                  "(true or false for a digital output)")


def fallback_ok(v, signal, rng):
    """Whether `v` is hold, off, or a value the channel can take."""
    v = estop_value(v, signal)
    if v in ("hold", "off"):
        return True
    if signal == "digital":
        return isinstance(v, bool)
    return rng is not None and _num(v) and rng[0] <= v <= rng[1]


def _check_safe_mode(c, block, outputs, given):
    """`safe_mode`: per output, what it does when the node runs the tool's
    safe mode (E1+E6 held with the bus down). Outputs it does not name hold."""
    if not given:
        return
    if not isinstance(block, dict) or not block:
        c.err("safe_mode", "must name outputs and what each does, e.g. {jaw: 27.7}; "
                           "leave the block out for a tool with no safe mode")
        return
    for name, v in block.items():
        if name not in outputs:
            c.err("safe_mode", f"'{name}' is not one of the tool's outputs")
        elif not fallback_ok(v, outputs[name]["signal"], outputs[name]["range"]):
            c.err(f"safe_mode.{name}", FALLBACK_ERROR)


def _check_if(c, where, ch, rng):
    """`if`: values of the channel, each with the text the menu says there."""
    if "if" not in ch:
        return
    marks = ch["if"]
    if not isinstance(marks, dict) or not marks:
        c.err(f"{where}.if", "must give values and their texts, e.g. 40: max limit")
        return
    for value, text in marks.items():
        if not _num(value):
            c.err(f"{where}.if", f"'{value}' is not a value of the channel")
        elif rng is not None and not rng[0] <= value <= rng[1]:
            c.err(f"{where}.if", f"{_fmt(value)} is outside the channel's range "
                                 f"{_fmt(rng[0])} to {_fmt(rng[1])}")
        if not isinstance(text, str):
            c.err(f"{where}.if", f"the text at {value} must be a text")


def if_text(ch, value):
    """The `if` text of a channel at this value, or empty."""
    marks = ch.get("if") or {}
    rng = ch.get("range") or [0.0, 1.0]
    tol = max(1e-9, IF_TOLERANCE * abs(float(rng[1]) - float(rng[0])))
    for at, text in marks.items():
        if _num(at) and abs(float(value) - float(at)) <= tol:
            return str(text)
    return ""


def _check_digital_labels(c, where, ch):
    for key in ("when_active", "when_inactive"):
        if key in ch and not isinstance(ch[key], str):
            c.err(f"{where}.{key}", "must be a text")


def _check_channels(c, block_name, kind, block, ports, used):
    """Each output or input; returns {name: {signal, range, hz, port}}.

    range is None where there is none (digital) or it is wrong; port is None
    when it is not one of the arm's.
    """
    out = {}
    if block is None:
        return out
    if not isinstance(block, dict):
        c.err(block_name, "must be a block with one entry per channel")
        return out
    table = ports[block_name]
    for name, ch in block.items():
        where = f"{block_name}.{name}"
        if not isinstance(ch, dict):
            c.err(where, "must be a block of fields")
            continue
        signal = ch.get("signal")
        allowed = OUTPUT_SIGNALS if kind == "output" else INPUT_SIGNALS
        if signal not in allowed:
            c.err(f"{where}.signal", f"must be one of {', '.join(allowed)}")
            continue
        c.fields(where, ch, FIELDS[(kind, signal)])
        port = ch.get("port")
        if port is None:
            c.err(f"{where}.port", "is missing")
        elif port not in table:
            c.err(f"{where}.port", f"'{port}' is not one of the arm's {block_name}: "
                                   f"{', '.join(table)}")
        elif port in used and used[port] != name:
            c.err(f"{where}.port", f"'{port}' is already used by '{used[port]}'")
        else:
            used[port] = name
            if signal in MEASURING and not table[port].get("measure"):
                c.err(f"{where}.port", f"{signal} can only be read on "
                      + ", ".join(p for p, v in table.items() if v.get("measure")))
        rng = None
        if signal == "servo":
            pulse = ch.get("pulse_us", list(SERVO_PULSE))
            if (not _vec(pulse, 2) or pulse[0] >= pulse[1]
                    or pulse[0] < SERVO_PULSE[0] or pulse[1] > SERVO_PULSE[1]):
                c.err(f"{where}.pulse_us", f"must be [min, max] within "
                                           f"{SERVO_PULSE[0]:g} to {SERVO_PULSE[1]:g}")
                pulse = list(SERVO_PULSE)
            rng = _check_calibration(c, where, ch, signal, pulse[0], pulse[1])
            if "speed" in ch:
                c.number(f"{where}.speed", ch["speed"], 0.0)
        elif signal == "pwm":
            c.number(f"{where}.freq_hz", ch.get("freq_hz"), *PWM_HZ)
            rng = _check_calibration(c, where, ch, signal, *RAW_RANGE["pwm"])
        elif signal in MEASURING:
            rng = _check_calibration(c, where, ch, signal, *RAW_RANGE[signal])
        else:
            _check_digital_labels(c, where, ch)
            if kind == "input":
                if ch.get("pull", "none") not in ("up", "down", "none"):
                    c.err(f"{where}.pull", "must be up, down or none")
                if ch.get("active", "high") not in ("high", "low"):
                    c.err(f"{where}.active", "must be high or low")
        if kind == "output":
            for key in ("on_estop", "on_can_loss"):
                if key in ch and not fallback_ok(ch[key], signal, rng):
                    c.err(f"{where}.{key}", FALLBACK_ERROR)
        if signal != "digital":
            _check_if(c, where, ch, rng)
        hz = None
        if signal == "servo":
            hz = SERVO_HZ
        elif signal == "pwm" and _num(ch.get("freq_hz")):
            hz = float(ch["freq_hz"])
        out[name] = {"signal": signal, "range": rng, "hz": hz,
                     "port": port if port in table else None, "unit": ch.get("unit")}
    return out


def _check_pairs(c, outputs, ports):
    """Outputs that share a PWM pair share its frequency.

    A digital output has no frequency of its own: it is the pair's at 0 or
    100 %, so it goes with anything.
    """
    table = ports["outputs"]
    freq = {}
    for name, ch in outputs.items():
        pair = table.get(ch["port"], {}).get("pair")
        if pair is None or ch["hz"] is None:
            continue
        if pair in freq and abs(freq[pair][1] - ch["hz"]) > 1e-6:
            c.err(f"outputs.{name}", f"shares its PWM pair with '{freq[pair][0]}' and "
                  f"needs the same frequency ({ch['hz']:g} Hz against "
                  f"{freq[pair][1]:g} Hz)")
        else:
            freq.setdefault(pair, (name, ch["hz"]))


def _check_streams(c, streams):
    """Check the `streams` block: each stream names a topic and a message type."""
    if streams is None:
        return
    if not isinstance(streams, dict):
        c.err("streams", "must be a block with one entry per stream")
        return
    for name, st in streams.items():
        where = f"streams.{name}"
        if not c.fields(where, st, FIELDS["stream"]):
            continue
        if not isinstance(st.get("topic"), str) or not isinstance(st.get("type"), str):
            c.err(where, "a stream needs topic and type, e.g. /wrist_cam/image_raw and "
                         "sensor_msgs/Image")


def _condition_ok(signal, value):
    if signal == "digital":
        return isinstance(value, bool)
    return isinstance(value, str) and CONDITION.match(value) is not None


def _check_actions(c, actions, outputs, inputs):
    """Check the `actions` block.

    Each action's fields, argument, `set`/`then` steps, squeeze, `until`,
    `wait` and `timeout`; then the reserved `toggle` pair and `initial`
    entry, which must name actions that can run without a value.
    """
    if actions is None:
        return
    if not isinstance(actions, dict):
        c.err("actions", "must be a block with one entry per action")
        return
    names = [a for a in actions if a not in RESERVED]
    for name in names:
        act = actions[name]
        where = f"actions.{name}"
        if not c.fields(where, act, FIELDS["action"]):
            continue
        if not any(k in act for k in ("set", "wait", "until")):
            c.err(where, "an action needs set, wait or until")
        if "saved" in act and not isinstance(act["saved"], bool):
            c.err(f"{where}.saved", "true (added with Save as action) or false")
        _check_arg(c, where, act, outputs)
        for key in ("set", "then"):
            if act.get(key) is not None:
                _check_set(c, f"{where}.{key}", act, act[key], outputs)
        if "then" in act and act.get("set") is None:
            c.err(f"{where}.then", "comes after a set: the action has none")
        _check_squeeze(c, where, act, outputs)
        until = act.get("until")
        if until is not None:
            if not isinstance(until, dict) or not until:
                c.err(f"{where}.until", "must name inputs and what to wait for")
            else:
                for ch, v in until.items():
                    if ch not in inputs:
                        c.err(f"{where}.until", f"'{ch}' is not one of the tool's inputs")
                    elif not _condition_ok(inputs[ch]["signal"], v):
                        c.err(f"{where}.until", f"{ch}: true or false for a digital "
                                                f"input, or '< 40', '> 12.5' for a measure")
        for key in ("wait", "timeout"):
            if key in act:
                c.number(f"{where}.{key}", act[key], 0.0, 60.0)
    toggle = actions.get("toggle")
    if toggle is not None and (not isinstance(toggle, list) or len(toggle) != 2
                               or not all(t in names for t in toggle)):
        c.err("actions.toggle", "must name two of the tool's actions, e.g. [close, open]")
    elif toggle is not None:
        for t in toggle:
            a = actions.get(t)
            arg = a.get("arg") if isinstance(a, dict) else None
            if isinstance(arg, dict) and "default" not in arg:
                c.err("actions.toggle", f"'{t}' takes a value and has no default: the tool "
                                        "key gives none")
    initial = actions.get("initial")
    if initial is not None:
        a = actions.get(initial) if isinstance(initial, str) else None
        if initial not in names:
            c.err("actions.initial", "must name one of the tool's actions, e.g. open")
        elif isinstance(a, dict) and isinstance(a.get("arg"), dict) \
                and "default" not in a["arg"]:
            c.err("actions.initial", f"'{initial}' takes a value and has no default: "
                                     "BARC gives it none")


def _check_set(c, w, act, sets, outputs):
    """One `set` (or `then`): outputs of the tool, at values each can take."""
    if not isinstance(sets, dict) or not sets:
        c.err(w, "must name outputs and their values")
        return
    for ch, v in sets.items():
        if ch not in outputs:
            c.err(w, f"'{ch}' is not one of the tool's outputs")
            continue
        signal, rng = outputs[ch]["signal"], outputs[ch]["range"]
        if v == ARG:
            if "arg" not in act:
                c.err(w, f"{ch} takes the argument, and the action declares none: add arg")
            elif signal == "digital":
                c.err(w, f"{ch} is digital: it cannot take an argument")
        elif signal == "digital":
            if not isinstance(v, bool):
                c.err(w, f"{ch} is digital: true or false")
        elif not _num(v):
            c.err(w, f"{ch} needs a number")
        elif rng is not None and not rng[0] <= v <= rng[1]:
            c.err(w, f"{ch} {_fmt(v)} is outside its range {_fmt(rng[0])} to {_fmt(rng[1])}")


def _check_squeeze(c, where, act, outputs):
    """`squeeze_us`: servos the action moves, pushed on by so many us at the end."""
    sq = act.get("squeeze_us")
    if sq is None:
        return
    w = f"{where}.squeeze_us"
    if not isinstance(sq, dict) or not sq:
        c.err(w, "must name servos and how many us to push on, e.g. {jaw: -166}")
        return
    moved = set()
    for key in ("set", "then"):
        if isinstance(act.get(key), dict):
            moved |= set(act[key])
    span = SERVO_PULSE[1] - SERVO_PULSE[0]
    for ch, v in sq.items():
        if ch not in outputs or outputs[ch]["signal"] != "servo":
            c.err(w, f"'{ch}' is not one of the tool's servos")
        elif ch not in moved:
            c.err(w, f"{ch} is not set by the action: the squeeze goes on from where it sets it")
        elif not _num(v) or v == 0 or abs(v) > span:
            c.err(w, f"{ch} needs a number of us, not 0, within ±{_fmt(span)}")


def _check_arg(c, where, act, outputs):
    """An action's `arg`: its unit, range and default, against the outputs that take it."""
    arg = act.get("arg")
    takers = [ch for ch, v in _arg_sets(act) if ch in outputs]
    if arg is None:
        return
    w = f"{where}.arg"
    if not c.fields(w, arg, FIELDS["arg"]):
        return
    unit = arg.get("unit")
    if not isinstance(unit, str) or not unit:
        c.err(f"{w}.unit", "must be the unit of the value: the channel's, e.g. mm, or %")
        return
    if not takers:
        c.err(w, "no output takes it: write arg as the value of an output in set")
        return
    pct = unit == "%"
    if not pct:
        for ch in takers:
            if outputs[ch].get("unit") != unit:
                c.err(f"{w}.unit", f"is {unit} and {ch} is in "
                                   f"{outputs[ch].get('unit') or 'no unit'}: use its unit, or %")
                return
    rng = arg.get("range")
    if rng is not None:
        if not _vec(rng, 2) or rng[0] >= rng[1]:
            c.err(f"{w}.range", "must be [min, max] with min < max")
            return
        outer = [[0.0, 100.0]] if pct else [outputs[ch]["range"] for ch in takers
                                             if outputs[ch]["range"] is not None]
        for lo, hi in outer:
            if rng[0] < lo or rng[1] > hi:
                c.err(f"{w}.range", f"goes beyond what the output can take "
                                    f"({_fmt(lo)} to {_fmt(hi)} {unit})")
                return
    if "default" in arg:
        spec = action_arg(act, outputs)
        d = arg["default"]
        if not _num(d):
            c.err(f"{w}.default", "must be a number")
        elif spec is not None and not spec["lo"] <= d <= spec["hi"]:
            c.err(f"{w}.default", f"{_fmt(d)} is outside {_fmt(spec['lo'])} to "
                                  f"{_fmt(spec['hi'])} {unit}")


# ----------------------------------------------------------------------
# Running an action with its argument
# ----------------------------------------------------------------------
ARG = "arg"
ARG_TOLERANCE = 1e-9


def _arg_sets(act):
    """(output, "arg") for each output that takes the argument, in set or then."""
    out = []
    for key in ("set", "then"):
        sets = act.get(key) if isinstance(act, dict) else None
        if isinstance(sets, dict):
            out += [(ch, v) for ch, v in sets.items() if v == ARG]
    return out


def action_arg(act, outputs):
    """An action's argument, resolved: None when it takes none, else
    {unit, lo, hi, default (None if none), percent}.

    `outputs` maps each output to a block with its `range` (a sheet's outputs,
    or the checked ones). Without a range of its own the argument covers the
    outputs that take it: 0 to 100 for %, else where all their ranges meet.
    """
    if not isinstance(act, dict) or not isinstance(act.get("arg"), dict):
        return None
    a = act["arg"]
    pct = a.get("unit") == "%"
    rng = a.get("range")
    if not _vec(rng, 2):
        if pct:
            rng = [0.0, 100.0]
        else:
            # A checked output's range is a tuple, a sheet's a list.
            rngs = [list((outputs.get(ch) or {}).get("range") or [])
                    for ch, _v in _arg_sets(act)]
            rngs = [r for r in rngs if _vec(r, 2)]
            rng = ([max(r[0] for r in rngs), min(r[1] for r in rngs)] if rngs
                   else [0.0, 0.0])
    d = a.get("default")
    return {"unit": str(a.get("unit", "")), "lo": float(rng[0]), "hi": float(rng[1]),
            "default": float(d) if _num(d) else None, "percent": pct}


def resolve_set(act, outputs, value=None):
    """(targets, error): the outputs an action sets, with its argument put in.

    value: the argument, in its unit; None for "not given", which takes the
    default. An action that takes no argument gets its `set` as written and
    `value` is not looked at (whether a value may be given to it is the
    caller's to say). With unit % the value spreads over each output's range.
    """
    steps, why = resolve_steps(act, outputs, value)
    if steps is None:
        return None, why
    return (steps[0] if steps else {}), ""


def resolve_steps(act, outputs, value=None):
    """(steps, error): what an action sets, in order -- its `set`, then its
    `then` if it has one -- each a {output: value} with the argument put in.
    No set: no steps. The squeeze (`squeeze_us`) is not here: it needs the
    outputs' calibrations (squeezed)."""
    act = act or {}
    arg = action_arg(act, outputs)
    if arg is not None:
        if value is None:
            if arg["default"] is None:
                return None, f"needs a value in {arg['unit']}: it has no default"
            value = arg["default"]
        value = float(value)
        if not arg["lo"] - ARG_TOLERANCE <= value <= arg["hi"] + ARG_TOLERANCE:
            return None, (f"{_fmt(value)} {arg['unit']} is outside {_fmt(arg['lo'])} to "
                          f"{_fmt(arg['hi'])} {arg['unit']}")
    steps = []
    for key in ("set", "then"):
        sets = act.get(key)
        if not isinstance(sets, dict) or not sets:
            continue
        out = {}
        for ch, v in sets.items():
            if v == ARG and arg is not None:
                if arg["percent"]:
                    lo, hi = outputs[ch]["range"]
                    out[ch] = lo + (hi - lo) * value / 100.0
                else:
                    out[ch] = value
            else:
                out[ch] = v
        steps.append(out)
    return steps, ""


def squeezed(ch, value, offset_us):
    """Where a servo set at `value` (its unit) ends when pushed on by
    `offset_us`: the pulse moved that much, kept inside `pulse_us` and the
    calibration, and read back in the unit. A gripper set at the part's width
    and squeezed past it: the servo pushes against the part, and stops at the
    end of its pulse if the part gives way."""
    cal = Calibration(ch.get("calibration") or identity_calibration(ch.get("signal")))
    lo, hi = ch.get("pulse_us", list(SERVO_PULSE))
    lo, hi = max(lo, min(cal.raw)), min(hi, max(cal.raw))
    raw = min(max(cal.to_raw(value) + float(offset_us), lo), hi)
    return cal.to_physical(raw)


# ----------------------------------------------------------------------
# Writing
# ----------------------------------------------------------------------
class _FlowDict(dict):
    """A mapping written on one line: an action, as the example sheets have them."""


class _Dumper(yaml.SafeDumper):
    """Blocks on their own lines, lists and actions on one."""


_Dumper.add_representer(
    list, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True))
_Dumper.add_representer(
    _FlowDict, lambda d, v: d.represent_mapping("tag:yaml.org,2002:map", v,
                                                flow_style=True))


def dump(sheet):
    """A sheet as YAML, its blocks in the order they are always read in."""
    ordered = {k: sheet[k] for k in BLOCKS if k in sheet}
    if isinstance(ordered.get("actions"), dict):
        ordered["actions"] = {k: (_FlowDict(v) if isinstance(v, dict) else v)
                              for k, v in ordered["actions"].items()}
    text = yaml.dump(ordered, Dumper=_Dumper, sort_keys=False, allow_unicode=True,
                     default_flow_style=False, width=100)
    # A blank line between blocks, as a person writes them.
    return re.sub(r"\n(?=[A-Za-z_]+:)", "\n\n", text)


def add_action(text, name, values):
    """The sheet's text with one more action, `name: {set: values, saved: true}`.

    `saved` marks it as added afterwards, not one of the sheet's own: the GUI
    shows these below the sheet's, with less weight.

    Written as a line at the end of the actions block when that block is the
    last one, which is where the sheets keep it: the operator's comments and
    layout stay as they were. Otherwise the sheet is written out again whole,
    and the second item of the answer says so (comments are lost).
    """
    flow = yaml.safe_dump({name: {"set": values, "saved": True}}, default_flow_style=True,
                          allow_unicode=True, width=1000).strip()
    if flow.startswith("{") and flow.endswith("}"):
        flow = flow[1:-1]
    lines = text.rstrip("\n").split("\n")
    tops = [i for i, ln in enumerate(lines) if re.match(r"^[A-Za-z_]+\s*:", ln)]
    blocks = [lines[i].split(":")[0].strip() for i in tops]
    if "actions" not in blocks:
        return text.rstrip("\n") + f"\n\nactions:\n  {flow}\n", True
    if blocks[-1] == "actions":
        start = tops[-1]
        indent = "  "
        for ln in lines[start + 1:]:
            m = re.match(r"^(\s+)\S", ln)
            if m and not ln.strip().startswith("#"):
                indent = m.group(1)
                break
        # Before the toggle or initial line, if there is one, so they stay the last.
        body = lines[start + 1:]
        at = len(lines)
        for j, ln in enumerate(body):
            if any(ln.strip().startswith(f"{r}:") for r in RESERVED):
                at = start + 1 + j
                break
        lines.insert(at, f"{indent}{flow}")
        return "\n".join(lines) + "\n", True
    sheet, _ = load_text(text)
    sheet.setdefault("actions", {})
    kept = {r: sheet["actions"].pop(r) for r in RESERVED if r in sheet["actions"]}
    sheet["actions"][name] = {"set": values, "saved": True}
    sheet["actions"].update(kept)
    return dump(sheet), False


# ----------------------------------------------------------------------
# The single-file format (tools.yaml)
# ----------------------------------------------------------------------
LEGACY_KEYS = {"tcp_offset", "tcp_rotation_rpy", "com_offset"}


# NOT WIRED IN. Only a test calls this. It was meant to tell a tool of the
# single-file tools.yaml format from a sheet before migrating it. Missing: a
# caller in the library's migration (_prepare_library) that skips entries that
# are already sheets.
def is_legacy(spec):
    """Whether `spec` is a tool in the single-file format: it has its keys
    (tcp_offset, ...) and no `mount` block."""
    return isinstance(spec, dict) and bool(LEGACY_KEYS & set(spec)) and "mount" not in spec


def migrate_legacy(spec, supply=5.0):
    """A tool of the single-file tools.yaml format as a sheet.

    That format declares no signals: an action is a name and a time. So the
    sheet that comes out has no outputs, and each action only waits its
    duration; the outputs are for the operator to add.
    """
    off = spec.get("tcp_offset") or [0.0, 0.0, 0.0]
    rpy = spec.get("tcp_rotation_rpy") or [0.0, 0.0, 0.0]
    sheet = {
        "info": {"description": str(spec.get("description", "")), "supply_v": supply},
        "mount": {
            "tcp_mm": [round(float(v) * 1000.0, 3) for v in off],
            "rpy_deg": [round(math.degrees(float(v)), 3) for v in rpy],
            "mass_kg": float(spec.get("mass", 0.0) or 0.0),
            "com_mm": [round(float(spec.get("com_offset", 0.0) or 0.0) * 1000.0, 3), 0.0, 0.0],
        },
    }
    actions = {}
    for name, act in (spec.get("actions") or {}).items():
        act = act or {}
        entry = {"wait": float(act.get("duration", 0.5))}
        if act.get("description"):
            entry["description"] = str(act["description"])
        actions[name] = entry
    toggle = [t for t in (spec.get("toggle") or []) if t in actions]
    if len(toggle) == 2:
        actions["toggle"] = toggle
    if actions:
        sheet["actions"] = actions
    return sheet


# ----------------------------------------------------------------------
# Templates for the editor
# ----------------------------------------------------------------------
# NOT WIRED IN. Only the tests use this. It was meant as blocks the sheet
# editor could paste: the whole sheet of a tool, or one entry of a block,
# indented as it goes under its block's line. The tests keep them right.
# Missing: the editor (the GUI has its own templates) reading them, for
# example through /tool_library, instead of carrying a copy.
TEMPLATES = {
    "tool": """\
# A tool of BARC. Blocks: info, mount, model, outputs, inputs, safe_mode, streams,
# actions.
# See README.md in this folder for what each field means.
info:
  description: What the tool is
  supply_v: 5.0                 # [V] 3.3 or 5.0

mount:
  tcp_mm: [100.0, 0.0, 0.0]     # [mm] working point, from the flange
  rpy_deg: [0.0, 0.0, 0.0]      # [deg] its orientation
  mass_kg: 0.100                # [kg]
  com_mm: [40.0, 0.0, 0.0]      # [mm] centre of mass, from the flange

outputs:

inputs:

actions:
""",
    "output_servo": """\
  jaw:
    port: output1
    signal: servo               # 50 Hz
    pulse_us: [500, 2500]       # [us] never sent beyond this
    unit: mm
    calibration: [[1000, 0.0], [2000, 40.0]]    # [pulse us, mm]
    range: [0, 40]
    speed: 80                   # [mm/s]
    on_estop: hold              # hold | off | a value
    on_can_loss: hold           # hold | off | a value (the node alone, bus silent)
""",
    "output_pwm": """\
  pump:
    port: output3
    signal: pwm
    freq_hz: 20000
    unit: "%"
    calibration: [[0, 0], [100, 100]]           # [duty %, %]
    range: [0, 100]
    on_estop: hold
""",
    "output_digital": """\
  light:
    port: output5
    signal: digital
    when_active: lit
    when_inactive: dark
    on_estop: off
""",
    "input_digital": """\
  part:
    port: input2
    signal: digital
    pull: up                    # up | down | none
    active: low                 # high | low
    when_active: part held
    when_inactive: empty
""",
    "input_pwm_in": """\
  distance:
    port: input3                # input3 or input5
    signal: pwm_in
    unit: mm
    calibration: [[10, 20], [90, 400]]          # [duty %, mm]
    range: [20, 400]
""",
    "input_frequency": """\
  flow:
    port: input5                # input3 or input5
    signal: frequency
    unit: l/min
    calibration: [[0, 0], [100, 10]]            # [Hz, l/min]
    range: [0, 10]
""",
    "safe_mode": """\
  jaw: 40                       # a value | hold | off; an output not named holds
""",
    "stream": """\
  camera:
    topic: /wrist_cam/image_raw
    type: sensor_msgs/Image
""",
    "action_arg": """\
  close_to:
    arg: {unit: mm, range: [0, 40], default: 20}   # the value a step or a button gives
    set: {jaw: arg}
    description: close to an opening
""",
    "action": """\
  close: {set: {jaw: 0}, until: {part: true}, timeout: 1.5}
""",
}
