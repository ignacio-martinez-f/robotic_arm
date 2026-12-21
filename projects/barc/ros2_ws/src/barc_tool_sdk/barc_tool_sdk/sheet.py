# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The part of a tool's sheet that is an external tool's: `driver` and its actions.

One reading, shared: barc_tool_manager's tool_schema checks an external sheet
with it, and `check` starts and tests a tool from it. The format is in
config/tools/README.md, "External tools". This module only reads and checks
the sheet; starting processes is processes.py, and it does not touch ROS.

    driver:
      type: external
      node: /gripper_adapter          # <node>/execute, <node>/state
      start:                          # optional: what the tool needs running, in order
        - name: driver                # optional label (default: from the entry)
          launch: {package: robotiq_driver, file: gripper.launch.py}
          args: {com_port: /dev/ttyUSB0}       # launch arguments
          ready: {action: /robotiq/gripper_cmd}
        - run: {package: my_tool, executable: gripper_adapter}
          params: {gripper_action: /robotiq/gripper_cmd}   # node parameters
          args: [--log-level, debug]           # more command-line arguments
        - command: [python3, ~/tools/cam_server.py, --port, "5000"]
          env: {CAM_ID: "2"}
          ready: {alive: 2.0}
      ready_timeout: 15               # [s] all of it up and the node ready

    actions:
      close_to:
        arg: {unit: mm, range: [0, 85], default: 20}
        timeout: 5                    # mandatory
        results: {opening: mm, gripped: ""}
        description: close until an opening is reached
      toggle: [close_to, open]        # what one press of "the tool" alternates
      initial: open                   # optional: done on connecting and on fitting

Errors come back as "where: what", in English, the way tool_schema says them.
"""

import re

# The fields a sheet may have; anything else is reported as unknown.
ENTRY_KINDS = ("run", "launch", "command")      # exactly one per start entry
READY_KINDS = ("node", "action", "topic", "service", "alive")
ENTRY_FIELDS = set(ENTRY_KINDS) | {"name", "params", "args", "env", "ready"}
DRIVER_FIELDS = {"type", "node", "start", "ready_timeout"}
ACTION_FIELDS = {"arg", "timeout", "results", "description"}
ARG_FIELDS = {"unit", "range", "default"}
# Fields of a tool whose own pins BARC drives: not allowed here, the node
# drives the hardware.
PIN_BLOCKS = ("outputs", "inputs", "streams")
PIN_ACTION_FIELDS = ("set", "then", "squeeze_us", "until", "wait")
DEFAULT_READY_TIMEOUT = 15.0          # [s] when the driver has no ready_timeout
DEFAULT_ALIVE = 1.0                   # [s] an entry without `ready`: still running after this
# A full ROS name: /a/b, with no trailing slash.
ROS_NAME = re.compile(r"^(/[A-Za-z_][A-Za-z0-9_]*)+$")


def is_external(sheet):
    """Whether the sheet's driver is `type: external` (the sheet may be any YAML)."""
    driver = sheet.get("driver") if isinstance(sheet, dict) else None
    return isinstance(driver, dict) and driver.get("type") == "external"


class Entry:
    """One entry of `start`: what to run, and how to know it is up."""

    def __init__(self, spec, index):
        self.kind = next(k for k in ENTRY_KINDS if k in spec)
        self.what = spec[self.kind]
        self.params = dict(spec.get("params") or {})
        self.args = spec.get("args")
        self.env = {str(k): str(v) for k, v in (spec.get("env") or {}).items()}
        ready = spec.get("ready") or {"alive": DEFAULT_ALIVE}
        self.ready_kind, self.ready_what = next(iter(ready.items()))
        self.name = str(spec.get("name") or self._default_name(index))

    def _default_name(self, index):
        """Label of an entry that has no `name`: its executable or file, else command<N>."""
        if self.kind == "run":
            return str(self.what.get("executable"))
        if self.kind == "launch":
            return str(self.what.get("file"))
        return f"command{index + 1}"

    def describe(self):
        """One line for the operator: what it runs."""
        if self.kind == "run":
            return f"ros2 run {self.what['package']} {self.what['executable']}"
        if self.kind == "launch":
            return f"ros2 launch {self.what['package']} {self.what['file']}"
        cmd = self.what if isinstance(self.what, list) else [self.what]
        return " ".join(str(c) for c in cmd)


def start_entries(sheet):
    """The `start` list as Entry objects (the sheet must have no errors)."""
    return [Entry(spec, i) for i, spec in enumerate(sheet["driver"].get("start") or [])]


def node_name(sheet):
    """The tool node's full name, e.g. /gripper_adapter."""
    return sheet["driver"]["node"]


def ready_timeout(sheet):
    """[s] the whole `start` list and the node have to be ready within."""
    return float(sheet["driver"].get("ready_timeout", DEFAULT_READY_TIMEOUT))


def actions(sheet):
    """(the actions with a spec, in order, {name: spec}; the toggles, {name: [a, b]}).

    `initial`, which names one of the actions, is in neither.
    """
    specs, toggles = {}, {}
    for name, spec in (sheet.get("actions") or {}).items():
        if name == "initial":
            continue
        if isinstance(spec, list):
            toggles[str(name)] = spec
        else:
            specs[str(name)] = spec or {}
    return specs, toggles


# ----------------------------------------------------------------------
# Checking
# ----------------------------------------------------------------------
def _number(v):
    """Whether v is a number (a bool is not)."""
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _str_map(errs, where, value):
    """Add an error unless `value` is a mapping.

    Returns a bool (True when it is a mapping) that no caller reads.
    """
    if not isinstance(value, dict):
        errs.append(f"{where}: must be a set of name: value")
        return False
    return True


def errors(sheet):
    """What is wrong with an external sheet's driver and actions; [] when nothing."""
    errs = []
    for block in PIN_BLOCKS:
        if block in sheet:
            errs.append(f"{block}: an external tool has no {block}: its node drives "
                        "the hardware (driver: external)")
    _check_driver(errs, sheet.get("driver"))
    _check_actions(errs, sheet.get("actions"))
    return errs


def _check_driver(errs, driver):
    """Add the errors of the `driver` block: its fields, node, ready_timeout and start list."""
    if not isinstance(driver, dict):
        errs.append("driver: must be a block: type, node, start, ready_timeout")
        return
    for key in driver:
        if key not in DRIVER_FIELDS:
            errs.append(f"driver.{key}: unknown field; the fields are "
                        + ", ".join(sorted(DRIVER_FIELDS)))
    if driver.get("type") != "external":
        errs.append("driver.type: must be external")
    node = driver.get("node")
    if not isinstance(node, str) or not ROS_NAME.match(node):
        errs.append("driver.node: must be the node's full name, like /gripper_adapter")
    if "ready_timeout" in driver and not (_number(driver["ready_timeout"])
                                          and driver["ready_timeout"] > 0):
        errs.append("driver.ready_timeout: must be a number of seconds above 0")
    start = driver.get("start")
    if start is None:
        return
    if not isinstance(start, list) or not start:
        errs.append("driver.start: must be a list of what to run (or left out)")
        return
    names = set()
    for i, spec in enumerate(start):
        where = f"driver.start[{i + 1}]"
        if not isinstance(spec, dict):
            errs.append(f"{where}: must be a block with run, launch or command")
            continue
        _check_entry(errs, where, spec)
        if not any(e.startswith(where) for e in errs):
            name = Entry(spec, i).name
            if name in names:
                errs.append(f"{where}.name: '{name}' is already the name of another entry")
            names.add(name)


def _check_entry(errs, where, spec):
    """Add the errors of one `start` entry: its kind, what it runs, env and ready."""
    for key in spec:
        if key not in ENTRY_FIELDS:
            errs.append(f"{where}.{key}: unknown field; the fields are "
                        + ", ".join(sorted(ENTRY_FIELDS)))
    kinds = [k for k in ENTRY_KINDS if k in spec]
    if len(kinds) != 1:
        errs.append(f"{where}: must have exactly one of run, launch, command")
        return
    kind = kinds[0]
    what = spec[kind]
    if kind == "run":
        if not (isinstance(what, dict) and isinstance(what.get("package"), str)
                and isinstance(what.get("executable"), str)):
            errs.append(f"{where}.run: must be {{package: ..., executable: ...}}")
        if "args" in spec and not (isinstance(spec["args"], list)
                                   and all(isinstance(a, str) for a in spec["args"])):
            errs.append(f"{where}.args: for run, a list of command-line arguments")
    elif kind == "launch":
        if not (isinstance(what, dict) and isinstance(what.get("package"), str)
                and isinstance(what.get("file"), str)):
            errs.append(f"{where}.launch: must be {{package: ..., file: ...}}")
        if "args" in spec:
            _str_map(errs, f"{where}.args", spec["args"])
        if "params" in spec:
            errs.append(f"{where}.params: a launch file takes args, not params")
    else:
        if isinstance(what, str):
            ok = bool(what.strip())
        else:
            ok = isinstance(what, list) and what and all(isinstance(c, (str, int, float))
                                                          for c in what)
        if not ok:
            errs.append(f"{where}.command: must be the program and its arguments, a list")
        if "args" in spec or "params" in spec:
            errs.append(f"{where}: a command carries its arguments in command itself")
    if "params" in spec and kind == "run":
        _str_map(errs, f"{where}.params", spec["params"])
    if "env" in spec:
        _str_map(errs, f"{where}.env", spec["env"])
    ready = spec.get("ready")
    if ready is not None:
        if not (isinstance(ready, dict) and len(ready) == 1
                and next(iter(ready)) in READY_KINDS):
            errs.append(f"{where}.ready: must be one of " + ", ".join(
                f"{{{k}: ...}}" for k in READY_KINDS))
        else:
            kind_r, value = next(iter(ready.items()))
            if kind_r == "alive":
                if not (_number(value) and value > 0):
                    errs.append(f"{where}.ready.alive: must be a number of seconds above 0")
            elif not (isinstance(value, str) and ROS_NAME.match(value)):
                errs.append(f"{where}.ready.{kind_r}: must be a full name, like /x/y")


def _check_actions(errs, acts):
    """Add the errors of the `actions` block, including `toggle` and `initial`."""
    if not isinstance(acts, dict) or not acts:
        errs.append("actions: an external tool needs at least one action")
        return
    plain = {n for n, s in acts.items() if not isinstance(s, list) and n != "initial"}
    for name, spec in acts.items():
        where = f"actions.{name}"
        if name == "initial":
            if not isinstance(spec, str) or spec not in plain:
                errs.append(f"{where}: must name one of the tool's actions, e.g. open")
            elif isinstance(acts[spec], dict) and isinstance(acts[spec].get("arg"), dict) \
                    and "default" not in acts[spec]["arg"]:
                errs.append(f"{where}: '{spec}' takes a value and has no default: "
                            "BARC gives it none")
            continue
        if isinstance(spec, list):
            if name != "toggle":
                errs.append(f"{where}: only `toggle` is a list; an action is a block")
            elif len(spec) != 2 or not all(a in plain for a in spec):
                errs.append(f"{where}: a toggle is a list of two other actions")
            continue
        if name == "toggle":
            errs.append(f"{where}: must be a list of two other actions")
            continue
        if not isinstance(spec, dict):
            errs.append(f"{where}: must be a block: arg, timeout, results, description")
            continue
        for key in spec:
            if key in PIN_ACTION_FIELDS:
                errs.append(f"{where}.{key}: an external tool's action has no {key}: "
                            "its node does the work")
            elif key not in ACTION_FIELDS:
                errs.append(f"{where}.{key}: unknown field; the fields are "
                            + ", ".join(sorted(ACTION_FIELDS)))
        t = spec.get("timeout")
        if t is None:
            errs.append(f"{where}.timeout: is missing: how long it may take, in s")
        elif not (_number(t) and t > 0):
            errs.append(f"{where}.timeout: must be a number of seconds above 0")
        if "arg" in spec:
            _check_arg(errs, f"{where}.arg", spec["arg"])
        if "results" in spec:
            res = spec["results"]
            if not isinstance(res, dict) or not all(
                    isinstance(u, str) for u in res.values()):
                errs.append(f"{where}.results: must be name: unit (\"\" for none)")
        if "description" in spec and not isinstance(spec["description"], str):
            errs.append(f"{where}.description: must be text")


def _check_arg(errs, where, arg):
    """Add the errors of an action's `arg`: unit, range [low, high] and default."""
    if not isinstance(arg, dict):
        errs.append(f"{where}: must be {{unit, range, default}}")
        return
    for key in arg:
        if key not in ARG_FIELDS:
            errs.append(f"{where}.{key}: unknown field; the fields are unit, range, default")
    if not isinstance(arg.get("unit"), str) or not arg.get("unit"):
        errs.append(f"{where}.unit: is missing: the value's unit (mm, N·m, %...)")
    rng = arg.get("range")
    if rng is None and arg.get("unit") != "%":
        # The Tool tab's box and every check need bounds; % has them (0 to 100).
        errs.append(f"{where}.range: is missing: [low, high] in its unit")
    elif rng is not None and not (isinstance(rng, list) and len(rng) == 2
                                  and all(_number(x) for x in rng) and rng[0] < rng[1]):
        errs.append(f"{where}.range: must be [low, high]")
        rng = None
    if "default" in arg:
        d = arg["default"]
        if not _number(d):
            errs.append(f"{where}.default: must be a number")
        elif rng is not None and not rng[0] <= d <= rng[1]:
            errs.append(f"{where}.default: {d:g} is outside the range")
