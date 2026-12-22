# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The firmware driver's pure side: a sheet as the node's ports, in raw values.

ToolConfig built from a sheet (modes, frequencies, raw limits, on_estop,
on_can_loss, safe_mode and their defaults), the raw conversion both ways, the
masks of ToolOutputs, and the sheet keys for the firmware checked like the others.
Read against the repo's own tool_ports.yaml and example sheets, as
test_tool_schema does.
"""

import os

import pytest
import yaml

from arm_interfaces.msg import ToolConfig

from barc_tool_manager import firmware
from barc_tool_manager import tool_schema as schema

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      *([os.pardir] * 4), "config")
EXAMPLES = os.path.join(CONFIG, "tools")

HOLD, VALUE, OFF = ToolConfig.ACTION_HOLD, ToolConfig.ACTION_VALUE, ToolConfig.ACTION_OFF


@pytest.fixture(scope="module")
def ports():
    with open(os.path.join(CONFIG, "tool_ports.yaml"), encoding="utf-8") as fh:
        return schema.parse_ports(yaml.safe_load(fh))


@pytest.fixture(scope="module")
def indices(ports):
    return firmware.port_indices(ports)


def checked(text, ports):
    data, errors = schema.load_text(text)
    assert errors == []
    assert schema.validate("t", data, ports) == []
    return data


def errors_of(text, ports):
    data, errors = schema.load_text(text)
    assert errors == []
    return schema.validate("t", data, ports)


BASE = """
info: {description: x, supply_v: 5.0}
mount: {tcp_mm: [100, 0, 0], rpy_deg: [0, 0, 0], mass_kg: 0.1, com_mm: [10, 0, 0]}
"""
# A servo mirrored (more pulse = less opening), a pump, a light, and the three
# kinds of input, one on every kind of port.
FULL = BASE + """
outputs:
  jaw: {port: output1, signal: servo, pulse_us: [600, 2400], unit: mm,
        calibration: [[2000, 0], [1000, 40]], range: [5, 40], speed: 80,
        on_estop: hold, on_can_loss: 30}
  pump: {port: output3, signal: pwm, freq_hz: 20000, unit: "%",
         calibration: [[10, 0], [90, 100]], range: [0, 100], on_estop: off}
  light: {port: output5, signal: digital, on_estop: true, on_can_loss: off}
inputs:
  part: {port: input2, signal: digital, active: low}
  distance: {port: input3, signal: pwm_in, unit: mm, calibration: [[10, 20], [90, 400]],
             range: [20, 400]}
  flow: {port: input5, signal: frequency, unit: l/min, calibration: [[0, 0], [100, 10]],
         range: [0, 10]}
safe_mode:
  jaw: 40
  pump: off
"""


def test_the_ports_are_t1_to_t10(indices):
    assert indices == {"output1": 0, "output2": 1, "output3": 2, "output4": 3,
                       "output5": 4, "input1": 5, "input2": 6, "input3": 7,
                       "input4": 8, "input5": 9}
    assert len(indices) == ToolConfig.PORTS


def test_ports_that_are_not_the_connectors_are_refused(ports):
    bad = {"outputs": {"output1": {"gp": 5}}, "inputs": {}}
    with pytest.raises(ValueError, match="GP5"):
        firmware.port_indices(bad)
    twice = {"outputs": {"output1": {"gp": 6}}, "inputs": {"input1": {"gp": 6}}}
    with pytest.raises(ValueError, match="both"):
        firmware.port_indices(twice)
    with pytest.raises(ValueError, match="no gp"):
        firmware.port_indices({"outputs": {"output1": {}}, "inputs": {}})


def test_no_tool_and_an_external_tool_leave_every_port_off(indices):
    for sheet in (None, {"driver": {"type": "external"}}):
        msg = firmware.build_config(sheet, indices, 7)
        assert list(msg.mode) == [ToolConfig.MODE_OFF] * 10
        assert list(msg.on_estop) == [HOLD] * 10
        assert list(msg.safe_mode) == [HOLD] * 10
        assert msg.seq == 7


def test_the_config_of_a_full_sheet(ports, indices):
    msg = firmware.build_config(checked(FULL, ports), indices, 3)
    assert list(msg.mode) == [
        ToolConfig.MODE_SERVO, ToolConfig.MODE_OFF, ToolConfig.MODE_PWM, ToolConfig.MODE_OFF,
        ToolConfig.MODE_DIGITAL_OUT, ToolConfig.MODE_OFF, ToolConfig.MODE_DIGITAL_IN,
        ToolConfig.MODE_PWM_IN, ToolConfig.MODE_OFF, ToolConfig.MODE_FREQUENCY_IN]
    assert list(msg.frequency_hz) == [50, 0, 20000, 0, 0, 0, 0, 0, 0, 0]
    # jaw: range 5..40 mm is 1875..1000 us, inside pulse_us; pump: 10..90 % = 100..900 per mille
    assert (msg.raw_min[0], msg.raw_max[0]) == (1000, 1875)
    assert (msg.raw_min[2], msg.raw_max[2]) == (100, 900)
    assert (msg.raw_min[4], msg.raw_max[4]) == (0, 1)
    # inputs and unused ports drive nothing
    assert all(msg.raw_max[i] == 0 for i in (1, 3, 5, 6, 7, 8, 9))
    # the stop: jaw holds, pump off, light lit
    assert (msg.on_estop[0], msg.on_estop[2]) == (HOLD, OFF)
    assert (msg.on_estop[4], msg.estop_value[4]) == (VALUE, 1)
    # a CAN loss: jaw to 30 mm (1250 us), pump holds (unsaid), light off --
    # which YAML reads as false, and a digital output's false is its 0
    assert (msg.on_can_loss[0], msg.can_loss_value[0]) == (VALUE, 1250)
    assert msg.on_can_loss[2] == HOLD
    assert (msg.on_can_loss[4], msg.can_loss_value[4]) == (VALUE, 0)
    # the safe mode: jaw open (40 mm, 1000 us), pump off, light holds (not named)
    assert (msg.safe_mode[0], msg.safe_value[0]) == (VALUE, 1000)
    assert msg.safe_mode[2] == OFF
    assert msg.safe_mode[4] == HOLD
    assert msg.seq == 3


def test_the_defaults_hold(ports, indices):
    """Nothing said: the stop holds, a CAN loss holds (decision 9) and the
    tool has no safe mode (hold on every port)."""
    text = BASE + """
outputs:
  jaw: {port: output1, signal: servo, unit: mm, calibration: [[1000, 0], [2000, 40]],
        range: [0, 40]}
"""
    msg = firmware.build_config(checked(text, ports), indices, 1)
    assert (msg.on_estop[0], msg.on_can_loss[0], msg.safe_mode[0]) == (HOLD, HOLD, HOLD)
    assert (msg.raw_min[0], msg.raw_max[0]) == (1000, 2000)


def test_the_shipped_gripper(ports, indices):
    with open(os.path.join(EXAMPLES, "ar4_gripper.yaml"), encoding="utf-8") as fh:
        sheet = checked(fh.read(), ports)
    msg = firmware.build_config(sheet, indices, 1)
    assert msg.mode[0] == ToolConfig.MODE_SERVO and msg.frequency_hz[0] == 50
    assert (msg.raw_min[0], msg.raw_max[0]) == (500, 1166)
    assert msg.on_estop[0] == HOLD and msg.on_can_loss[0] == HOLD
    jaw = sheet["outputs"]["jaw"]
    assert firmware.output_raw(jaw, 27.7) == 1166
    assert firmware.output_raw(jaw, 9.0) == 722


def test_raw_both_ways(ports):
    sheet = checked(FULL, ports)
    jaw, pump, light = (sheet["outputs"][k] for k in ("jaw", "pump", "light"))
    assert firmware.output_raw(jaw, 20.0) == 1500
    assert firmware.output_physical(jaw, 1500) == pytest.approx(20.0)
    # held inside raw_limits even if asked past the range
    assert firmware.output_raw(jaw, 0.0) == 1875
    assert firmware.output_raw(pump, 50.0) == 500             # 50 % of 10..90 = 50 % duty
    assert firmware.output_physical(pump, 500) == pytest.approx(50.0)
    assert firmware.output_raw(light, True) == 1
    assert firmware.output_raw(light, 0.0) == 0
    ins = sheet["inputs"]
    assert firmware.input_physical(ins["part"], 0) == 1.0      # active low
    assert firmware.input_physical(ins["part"], 1) == 0.0
    assert firmware.input_physical(ins["distance"], 500) == pytest.approx(210.0)
    assert firmware.input_physical(ins["flow"], 50) == pytest.approx(5.0)


def test_a_set_is_one_message_with_its_mask(ports, indices):
    sheet = checked(FULL, ports)
    msg = firmware.outputs_msg(sheet["outputs"], indices, {"jaw": 20.0, "light": True}, 9)
    assert msg.mask == 0b10001
    assert msg.value[0] == 1500 and msg.value[4] == 1
    assert all(v == 0 for i, v in enumerate(msg.value) if i not in (0, 4))
    assert msg.seq == 9
    values, mask = firmware.outputs_arrays(sheet["outputs"], indices, {"pump": 100.0})
    assert mask == 0b100 and values[2] == 900
    assert firmware.outputs_arrays(sheet["outputs"], indices, {}) == ([0] * 10, 0)


def test_the_status_read_in_units(ports, indices):
    sheet = checked(FULL, ports)
    raw = [1250, 0, 900, 0, 1, 0, 0, 500, 0, 50]
    assert firmware.read_inputs(sheet["inputs"], indices, raw) == pytest.approx(
        {"part": 1.0, "distance": 210.0, "flow": 5.0})
    outs = firmware.read_outputs(sheet["outputs"], indices, raw)
    assert outs == pytest.approx({"jaw": 30.0, "pump": 100.0, "light": 1.0})


def test_on_can_loss_is_checked_like_on_estop(ports):
    servo = BASE + """
outputs:
  jaw: {port: output1, signal: servo, unit: mm, calibration: [[1000, 0], [2000, 40]],
        range: [0, 40], on_can_loss: %s}
"""
    for good in ("hold", "off", "20"):
        assert errors_of(servo % good, ports) == [], good
    for bad in ("50", "open", "true"):
        errs = errors_of(servo % bad, ports)
        assert any("outputs.jaw.on_can_loss" in e for e in errs), bad
    digital = BASE + "outputs:\n  light: {port: output5, signal: digital, on_can_loss: %s}\n"
    for good in ("true", "false", "hold", "off"):
        assert errors_of(digital % good, ports) == [], good
    assert any("on_can_loss" in e for e in errors_of(digital % "3", ports))


def test_safe_mode_is_checked(ports):
    head = BASE + """
outputs:
  jaw: {port: output1, signal: servo, unit: mm, calibration: [[1000, 0], [2000, 40]],
        range: [0, 40]}
  light: {port: output5, signal: digital}
"""
    assert errors_of(head + "safe_mode: {jaw: 40, light: false}\n", ports) == []
    assert errors_of(head + "safe_mode: {jaw: hold, light: off}\n", ports) == []
    errs = errors_of(head + "safe_mode: {jaw: 41}\n", ports)
    assert any(e.startswith("safe_mode.jaw:") for e in errs)
    errs = errors_of(head + "safe_mode: {claw: 10}\n", ports)
    assert any("'claw' is not one of the tool's outputs" in e for e in errs)
    errs = errors_of(head + "safe_mode: {}\n", ports)
    assert any(e.startswith("safe_mode:") for e in errs)
    errs = errors_of(head + "safe_mode: open\n", ports)
    assert any(e.startswith("safe_mode:") for e in errs)


def test_safe_mode_is_not_for_an_external_tool(ports):
    with open(os.path.join(EXAMPLES, os.pardir, os.pardir, "ros2_ws", "src",
                           "barc_tool_examples", "sheets", "example_gripper.yaml"),
              encoding="utf-8") as fh:
        text = fh.read()
    assert errors_of(text, ports) == []
    errs = errors_of(text + "\nsafe_mode: {jaw: 40}\n", ports)
    assert any(e.startswith("safe_mode:") and "pins" in e for e in errs)


def test_safe_mode_keeps_actions_last_when_written(ports):
    sheet = checked(FULL + "actions:\n  open: {set: {jaw: 40}}\n", ports)
    text = schema.dump(sheet)
    blocks = [ln.split(":")[0] for ln in text.splitlines() if ln and not ln[0].isspace()]
    assert blocks[-2:] == ["safe_mode", "actions"]


def test_dump_puts_a_blank_line_before_every_block(ports):
    sheet = checked(FULL + "actions:\n  open: {set: {jaw: 40}}\n", ports)
    lines = schema.dump(sheet).splitlines()
    tops = [i for i, ln in enumerate(lines) if ln and not ln[0].isspace()]
    assert "safe_mode:" in [lines[i] for i in tops]
    assert all(lines[i - 1] == "" for i in tops[1:])


def test_the_safe_mode_template_is_right(ports):
    text = (schema.TEMPLATES["tool"].replace("outputs:\n", "outputs:\n"
                                             + schema.TEMPLATES["output_servo"])
            + "\nsafe_mode:\n" + schema.TEMPLATES["safe_mode"])
    assert errors_of(text, ports) == []


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def manager(sheet, ports, real):
    """A ToolManager with only what the driver reads: no node, no ROS."""
    import threading
    from barc_tool_manager.tool_manager_node import ToolManager
    tm = ToolManager.__new__(ToolManager)
    tm._lock = threading.RLock()
    tm._fitted, tm._spec = "t", sheet
    tm._out, tm._in, tm._forced = {}, {}, set()
    tm._real, tm._sim = real, not real
    tm._indices = firmware.port_indices(ports)
    tm._cfg_seq = tm._outs_seq = 0
    tm._status_at, tm._situation = None, None
    tm._cfg_pub, tm._outs_pub = _Pub(), _Pub()
    tm._log = lambda level, text: None
    tm._publish_state = lambda: None
    return tm


def test_the_driver_sends_one_message_per_set_on_a_real_port_only(ports):
    sheet = checked(FULL, ports)
    tm = manager(sheet, ports, real=True)
    tm._set_outputs({"jaw": 20.0, "pump": 50.0})
    tm._set_outputs({"light": True})
    assert [m.mask for m in tm._outs_pub.sent] == [0b101, 0b10000]
    assert [m.seq for m in tm._outs_pub.sent] == [1, 2]
    # the stop is the board's: only written down here
    tm._set_outputs({"jaw": 30.0}, send=False)
    assert len(tm._outs_pub.sent) == 2
    assert tm._out_target("jaw") == 30.0
    sim = manager(sheet, ports, real=False)
    sim._set_outputs({"jaw": 20.0})
    assert sim._outs_pub.sent == [] and sim._out_target("jaw") == 20.0


def test_the_config_grows_and_says_no_tool(ports):
    tm = manager(checked(FULL, ports), ports, real=True)
    tm._send_config()
    tm._fitted, tm._spec = None, None
    tm._send_config()
    first, second = tm._cfg_pub.sent
    assert (first.seq, second.seq) == (1, 2)
    assert first.mode[0] == ToolConfig.MODE_SERVO
    assert list(second.mode) == [ToolConfig.MODE_OFF] * 10


def test_the_inputs_come_from_the_status(ports):
    from arm_interfaces.msg import ToolStatus
    tm = manager(checked(FULL, ports), ports, real=True)
    status = ToolStatus()
    status.value = [1250, 0, 900, 0, 1, 0, 0, 500, 0, 50]
    status.situation = ToolStatus.SITUATION_NORMAL
    tm._on_tool_status(status)
    assert tm._in == pytest.approx({"part": 1.0, "distance": 210.0, "flow": 5.0})
    assert tm._out == {}                      # where the outputs are stays BARC's
    status.situation = ToolStatus.SITUATION_SAFE_MODE
    tm._on_tool_status(status)
    assert tm._out_target("jaw") == pytest.approx(30.0)
    # on the simulated driver the board is not listened to
    sim = manager(checked(FULL, ports), ports, real=False)
    sim._on_tool_status(status)
    assert sim._in == {}
