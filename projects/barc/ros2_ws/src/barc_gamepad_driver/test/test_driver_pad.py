# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The driver reads the plugged-in pad through its layout, and drops a pad that goes quiet.

The real GamepadDriver in a domain of its own, with /joy messages handed to
_on_joy by hand and the device list read from a file of the test's.

  An Xbox over Bluetooth is read with xbox_bt: its Xbox key (12) is HOME, and
  the copy on ~/joy is in the canonical order.

  A pad that stops sending while armed with a stick pushed: the stick reads
  at rest, the pad disarms, and no step goes out after that.
"""

import time

import pytest
import rclpy
from sensor_msgs.msg import Joy

from barc_interfaces.msg import SystemState
from barc_gamepad_driver.gamepad_driver_node import GamepadDriver

# Chosen away from the other packages' test domains.
ISOLATED_DOMAIN = 104

XBOX_BT = """I: Bus=0005 Vendor=045e Product=0b13 Version=0523
N: Name="Xbox Wireless Controller"
H: Handlers=kbd event15 js0
"""


@pytest.fixture
def driver(tmp_path, monkeypatch):
    """A GamepadDriver with a fake device list; its log, jog and action calls are recorded."""
    monkeypatch.setenv("BARC_CONTROLLER_PROFILES", str(tmp_path / "profiles.yaml"))
    devices = tmp_path / "devices"
    devices.write_text(XBOX_BT)
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = GamepadDriver()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    node._devices_file = str(devices)
    node.logged = []
    node._log = lambda level, text: node.logged.append(text)
    node.steps = []
    node._jog_pub.publish = node.steps.append
    node.asked = []
    node._ask = lambda action, argument="", quiet=False: node.asked.append(action)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _joy(axes=None, buttons=None):
    msg = Joy()
    msg.axes = axes if axes is not None else [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]
    msg.buttons = buttons if buttons is not None else [0] * 16
    return msg


def _jog_allowed(node):
    st = SystemState()
    st.mode = SystemState.MODE_IDLE
    st.base_mode = SystemState.MODE_IDLE
    st.allow_jog = True
    node._on_state(st)


def test_xbox_is_read_with_its_layout(driver):
    """An Xbox over Bluetooth is read with xbox_bt and republished in canonical order."""
    sent = []
    driver._joy_pub.publish = sent.append
    driver._on_joy(_joy())
    assert driver._layout == "xbox_bt"
    assert driver._pad_name == "Xbox Wireless Controller"
    assert "pad 'Xbox Wireless Controller', xbox_bt layout" in driver.logged

    buttons = [0] * 16
    buttons[12] = 1                  # the Xbox key
    driver._on_joy(_joy(buttons=buttons))
    assert driver._buttons[15] == 1  # canonical HOME
    assert driver._buttons[12] == 0
    assert list(sent[-1].buttons) == driver._buttons


def test_the_xbox_key_goes_home(driver):
    driver._on_joy(_joy())
    driver._toggle_arm()
    buttons = [0] * 16
    buttons[12] = 1
    driver._on_joy(_joy(buttons=buttons))
    assert driver.asked == ["home"]


def test_a_quiet_pad_stops_and_disarms(driver):
    """A pad that stops sending while jogging is braked and disarmed, and sends no step after."""
    _jog_allowed(driver)
    driver._on_joy(_joy())
    driver._toggle_arm()
    # The left stick pushed: mid-travel first, so the axis is live.
    driver._on_joy(_joy(axes=[0.5, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]))
    driver._on_joy(_joy(axes=[1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]))
    driver._tick()
    assert len(driver.steps) == 1

    # Then nothing more arrives: the pad is gone, stick and all.
    driver._joy_at = time.monotonic() - 2.0
    driver._state.mode = SystemState.MODE_JOG
    driver._tick()
    assert not driver._armed
    assert "the pad went quiet: jog stopped and pad disarmed" in driver.logged
    assert driver.asked == ["stop"]      # the step in flight braked
    driver._tick()
    driver._tick()
    assert len(driver.steps) == 1        # and no step after it


def test_a_quiet_disarmed_pad_says_nothing(driver):
    driver._on_joy(_joy())
    driver._joy_at = time.monotonic() - 2.0
    driver._tick()
    assert not any("went quiet" in t for t in driver.logged)


def _press(node, raw_button):
    """One press and release of a raw Xbox button."""
    buttons = [0] * 16
    buttons[raw_button] = 1
    node._on_joy(_joy(buttons=buttons))
    node._on_joy(_joy())


def test_disarmed_moves_nothing_but_does_the_rest(driver):
    """Disarmed, motion waits for arming; settings and the emergency stop work."""
    driver._on_joy(_joy())
    assert not driver._armed
    # The Xbox key is home: motion, so it waits for arming, and says why.
    _press(driver, 12)
    assert driver.asked == []
    assert "'Home' moves the arm: arm the pad first (Menu)" in driver.logged
    # B switches the jog space: nothing moves, so it works disarmed.
    space = driver._space
    _press(driver, 1)
    assert driver._space != space
    # The d-pad's up is the speed.
    speed = driver._speed
    driver._on_joy(_joy(axes=[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0]))
    driver._on_joy(_joy())
    assert driver._speed == speed + 1
    # View is the emergency stop, armed or not.
    _press(driver, 10)
    assert driver.asked == ["estop"]
    # And arming lets home through.
    driver._toggle_arm()
    time.sleep(0.3)                      # past the debounce of the first press
    _press(driver, 12)
    assert driver.asked == ["estop", "home"]


@pytest.mark.parametrize("name", ["NEW_PAD.md", "NEW_PAD.es.md"])
def test_the_guides_are_next_to_the_profiles(driver, tmp_path, name):
    # NEW_PAD.md (English) and NEW_PAD.es.md (Spanish), the operator's guides
    # to a new pad and to the profiles, are written next to the profiles file,
    # and put back when they differ.
    guide = tmp_path / name
    assert guide.is_file()
    text = guide.read_text(encoding="utf-8")
    assert "controller_profiles.yaml" in text and "layouts.py" in text
    guide.write_text("edited", encoding="utf-8")
    driver._write_guide()
    assert guide.read_text(encoding="utf-8") == text
