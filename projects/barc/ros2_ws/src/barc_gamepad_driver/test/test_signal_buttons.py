# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Buttons as signals: parsed, refused on BARC's own topics, sent with /joy."""

import pytest
import rclpy
from sensor_msgs.msg import Joy

from barc_gamepad_driver.controls import BUTTONS
from barc_gamepad_driver.gamepad_driver_node import GamepadDriver
from barc_gamepad_driver.signals import parse_signal_buttons

# Chosen away from the other packages' test domains.
ISOLATED_DOMAIN = 109


def test_parse():
    ok, problems = parse_signal_buttons(["L1=/pad/deadman", "R1 = /pad/go"], BUTTONS)
    assert ok == {"L1": "/pad/deadman", "R1": "/pad/go"} and problems == []
    _, problems = parse_signal_buttons(
        ["L1", "ZZ=/a", "L1=pad", "L1=/barc/x", "L1=/joy", "R1=/a", "R1=/b"], BUTTONS)
    text = "\n".join(problems)
    for why in ["CONTROL=/topic", "\x27ZZ\x27 is not a button", "not an absolute topic",
                "/barc/x is one of BARC", "/joy is one of BARC", "R1 is given twice"]:
        assert why in text, why


@pytest.fixture
def driver(tmp_path, monkeypatch):
    """A GamepadDriver in a domain of its own, with profiles in a temporary folder."""
    monkeypatch.setenv("BARC_CONTROLLER_PROFILES", str(tmp_path / "profiles.yaml"))
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = GamepadDriver()
    yield node
    node.destroy_node()
    rclpy.shutdown()


class Sent:
    """Stands in for a Bool publisher and keeps the values published."""

    def __init__(self):
        self.values = []

    def publish(self, msg):
        self.values.append(msg.data)


def test_a_signal_button_goes_out_with_every_joy(driver):
    sent = Sent()
    driver._signal_pubs = {"L1": sent}
    buttons = [0] * 16
    msg = Joy(axes=[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], buttons=buttons)
    driver._on_joy(msg)
    buttons[BUTTONS["L1"]] = 1
    driver._on_joy(Joy(axes=msg.axes, buttons=buttons))
    driver._on_joy(Joy(axes=msg.axes, buttons=buttons))
    assert sent.values == [False, True, True]
