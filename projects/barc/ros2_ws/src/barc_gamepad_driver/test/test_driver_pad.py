"""The driver reads the plugged-in pad through its layout, and drops a pad that goes quiet.

The real GamepadDriver in a domain of its own, with /joy messages handed to
_on_joy by hand and the device list read from a file of the test's.

  An Xbox over Bluetooth is read with xbox_bt: its Xbox key (12) is HOME, and
  the copy on ~/joy is in the canonical order.

  A pad that stops sending while armed with a stick pushed: the stick reads
  at rest, the pad disarms, and no step goes out after that.

El driver lee el mando conectado con su tabla, y suelta un mando que se calla.
"""

import time

import pytest
import rclpy
from sensor_msgs.msg import Joy

from barc_interfaces.msg import SystemState
from barc_gamepad_driver.gamepad_driver_node import GamepadDriver

# Away from the other packages' 77, 78 and 100 to 103.
ISOLATED_DOMAIN = 104

XBOX_BT = """I: Bus=0005 Vendor=045e Product=0b13 Version=0523
N: Name="Xbox Wireless Controller"
H: Handlers=kbd event15 js0
"""


@pytest.fixture
def driver(tmp_path, monkeypatch):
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
