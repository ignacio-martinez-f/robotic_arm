# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""An external sheet's driver and actions, read and checked; the command each entry runs."""

import copy

import pytest
import yaml

from barc_tool_sdk import processes
from barc_tool_sdk import sheet

# A sheet that passes. The `description:` texts are free operator text, so any
# language goes there (this one is Spanish); no code reads them.
GOOD = yaml.safe_load("""
info: {description: x, supply_v: 5.0}
mount: {tcp_mm: [0, 0, 80], rpy_deg: [0, 0, 0], mass_kg: 0.2, com_mm: [0, 0, 35]}
driver:
  type: external
  node: /gripper_adapter
  start:
    - name: driver
      launch: {package: vendor, file: gripper.launch.py}
      args: {com_port: /dev/ttyUSB0}
      ready: {action: /vendor/gripper_cmd}
    - run: {package: my_tool, executable: gripper_adapter}
      params: {gripper_action: /vendor/gripper_cmd, max_effort: 20.0, fast: true}
      args: [--log-level, debug]
      env: {LANG: C}
    - command: [python3, ~/tools/cam_server.py, --port, "5000"]
      ready: {alive: 2.0}
  ready_timeout: 30
actions:
  close_to:
    arg: {unit: mm, range: [0, 80], default: 40}
    timeout: 5
    results: {opening: mm, gripped: ""}
    description: cerrar hasta una apertura
  open: {timeout: 5}
  toggle: [close_to, open]
""")


def test_a_good_sheet_has_no_errors():
    assert sheet.is_external(GOOD)
    assert sheet.errors(GOOD) == []
    specs, toggles = sheet.actions(GOOD)
    assert list(specs) == ["close_to", "open"] and toggles == {"toggle": ["close_to", "open"]}
    assert sheet.node_name(GOOD) == "/gripper_adapter"
    assert sheet.ready_timeout(GOOD) == 30.0


def test_entries_and_their_defaults():
    driver, adapter, cam = sheet.start_entries(GOOD)
    assert (driver.name, driver.kind, driver.ready_kind) == ("driver", "launch", "action")
    assert (adapter.name, adapter.ready_kind, adapter.ready_what) == (
        "gripper_adapter", "alive", sheet.DEFAULT_ALIVE)
    assert cam.name == "command3" and cam.ready_what == 2.0


def test_what_barc_passes_to_each_entry():
    driver, adapter, cam = sheet.start_entries(GOOD)
    assert processes.command_line(driver, True, "grip") == [
        "ros2", "launch", "vendor", "gripper.launch.py", "simulated:=true", "tool:=grip",
        "com_port:=/dev/ttyUSB0"]
    assert processes.command_line(adapter, False, "grip") == [
        "ros2", "run", "my_tool", "gripper_adapter", "--log-level", "debug",
        "--ros-args", "-p", "simulated:=false", "-p", "tool:=grip",
        "-p", "gripper_action:=/vendor/gripper_cmd", "-p", "max_effort:=20.0",
        "-p", "fast:=true"]
    cmd = processes.command_line(cam, True, "grip")
    assert cmd[0] == "python3" and not cmd[1].startswith("~") and cmd[-1] == "5000"


@pytest.mark.parametrize("change, expected", [
    (lambda s: s.update(outputs={}), "outputs: an external tool has no outputs"),
    (lambda s: s["driver"].update(type="pins"), "driver.type: must be external"),
    (lambda s: s["driver"].update(node="gripper"), "driver.node: must be the node's full name"),
    (lambda s: s["driver"].update(start=[{"run": {"package": "x"}}]), "driver.start[1].run:"),
    (lambda s: s["driver"].update(start=[{"run": {"package": "x", "executable": "y"},
                                          "launch": {"package": "x", "file": "y"}}]),
     "driver.start[1]: must have exactly one of run, launch, command"),
    (lambda s: s["driver"]["start"][0].update(ready={"alive": 0}), "ready.alive: must be"),
    (lambda s: s["driver"]["start"][0].update(params={"a": 1}),
     "driver.start[1].params: a launch file takes args"),
    (lambda s: s["driver"]["start"][1].update(name="driver"), "is already the name"),
    (lambda s: s["actions"]["open"].pop("timeout"), "actions.open.timeout: is missing"),
    (lambda s: s["actions"]["open"].update(set={"jaw": 1}), "actions.open.set: an external"),
    (lambda s: s["actions"]["close_to"]["arg"].update(default=90), "is outside the range"),
    (lambda s: s["actions"].update(toggle=["open", "nope"]), "actions.toggle: a toggle"),
    (lambda s: s["actions"]["close_to"].update(results={"opening": 3}), "results: must be"),
    (lambda s: s["actions"].update(both=["open", "close_to"]), "only `toggle` is a list"),
    (lambda s: s["actions"]["close_to"]["arg"].pop("range"), "arg.range: is missing"),
])
def test_what_is_wrong_is_said_where(change, expected):
    bad = copy.deepcopy(GOOD)
    change(bad)
    errs = sheet.errors(bad)
    assert any(expected in e for e in errs), errs


def test_start_may_be_left_out():
    s = copy.deepcopy(GOOD)
    del s["driver"]["start"]
    assert sheet.errors(s) == [] and sheet.start_entries(s) == []


def test_the_initial_action_of_an_external_tool():
    s = copy.deepcopy(GOOD)
    s["actions"]["initial"] = "open"
    assert sheet.errors(s) == []
    specs, toggles = sheet.actions(s)
    assert list(specs) == ["close_to", "open"] and "initial" not in toggles
    s["actions"]["initial"] = "wave"
    assert any(e.startswith("actions.initial") for e in sheet.errors(s))
    del s["actions"]["close_to"]["arg"]["default"]
    s["actions"]["initial"] = "close_to"
    assert any("has no default" in e for e in sheet.errors(s))
