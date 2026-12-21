# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The bridge in simulated mode: pins in, topics out, and back."""

import pytest
import rclpy
import yaml
from std_msgs.msg import Bool, String

from barc_signal_examples.serial_bridge import SerialBridge

# ROS domain of this file. Each test file of the repository uses its own, so
# that tests running side by side never hear one another.
ISOLATED_DOMAIN = 110

PINS = {"board": "uno", "pins": [
    {"name": "deadman", "pin": 7, "mode": "in_pullup", "topic": "/cell/deadman", "invert": True},
    {"name": "level", "pin": 14, "mode": "analog", "topic": "/cell/level"},
    {"name": "lamp", "pin": 13, "mode": "out", "topic": "/cell/lamp"},
    {"name": "fan", "pin": 9, "mode": "pwm", "topic": "/cell/fan"},
]}


class Sent:
    def __init__(self):
        self.values = []

    def publish(self, msg):
        self.values.append(round(msg.data, 3) if isinstance(msg.data, float) else msg.data)


def make(tmp_path, doc):
    path = tmp_path / "pins.yaml"
    path.write_text(yaml.safe_dump(doc))
    from rclpy.parameter import Parameter
    return SerialBridge(parameter_overrides=[Parameter("pins_file", value=str(path))])


@pytest.fixture
def ros():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    yield
    rclpy.shutdown()


def test_inputs_outputs_and_silence(ros, tmp_path):
    node = make(tmp_path, PINS)
    try:
        dead, level = Sent(), Sent()
        node._pubs = {7: dead, 14: level}
        node._poll(0.0)                              # HELLO -> READY -> CFG
        assert not node.ready
        node._poll(0.01)
        assert node.ready
        fake = node.link.fake
        assert fake.modes == {7: "IN_PULLUP", 14: "ANALOG", 13: "OUT", 9: "PWM"}
        node._poll(0.06)                             # the 50 ms report
        assert dead.values[-1] is False and level.values[-1] == 0.0   # pull-up: released
        node._on_simulate(String(data="deadman=0"))  # pressed: the pin goes to ground
        node._on_simulate(String(data="level=512"))
        node._poll(0.07)
        assert dead.values[-1] is True and level.values[-1] == 0.5
        node._on_output(node._by_name["lamp"], Bool(data=True))
        node._on_output(node._by_name["fan"], type("M", (), {"data": 0.5})())
        assert fake.outputs == {13: 1, 9: 128}
        for k in range(1, 30):                       # 3 s: refreshed, never dropped
            node._poll(0.07 + 0.1 * k)
        assert fake.outputs == {13: 1, 9: 128}
        fake.alive = False                           # the cable is pulled
        n = len(dead.values)
        for k in range(1, 8):
            node._poll(3.0 + 0.1 * k)
        assert not node.ready and len(dead.values) == n
        fake.alive = True                            # back: hello again, ready again
        for k in range(1, 15):
            node._poll(3.8 + 0.1 * k)
        assert node.ready and len(dead.values) > n
    finally:
        node.destroy_node()


def test_a_bad_pin_file_starts_nothing(ros, tmp_path):
    node = make(tmp_path, {"board": "uno", "pins": [
        {"name": "x", "pin": 7, "mode": "in", "topic": "/barc/x"}]})
    try:
        assert node.pins == [] and node._pubs == {}
    finally:
        node.destroy_node()


def test_serial_mode_refuses_a_tty_name(ros, tmp_path):
    from rclpy.parameter import Parameter
    path = tmp_path / "pins.yaml"
    path.write_text(yaml.safe_dump(PINS))
    node = SerialBridge(parameter_overrides=[
        Parameter("pins_file", value=str(path)), Parameter("mode", value="serial"),
        Parameter("port", value="/dev/ttyACM0")])
    try:
        node._poll(0.0)
        assert node.link is None                     # nothing was opened
    finally:
        node.destroy_node()
