# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Every pad is read in one order, picked from the device that is plugged in.

The device lists below are /proc/bus/input/devices as arthos-IX wrote it, cut
to the blocks that matter: the Xbox Wireless Controller over Bluetooth, the
touchpad (no js handler: not a pad) and a pad nobody has a layout for.

Cada mando se lee en un mismo orden, elegido por el dispositivo conectado.
"""

import pytest

from barc_gamepad_driver.layouts import (CANONICAL_AXES, CANONICAL_BUTTONS, DEFAULT_LAYOUT,
                                         LAYOUTS, N_AXES, N_BUTTONS, parse_input_devices,
                                         pick_layout, to_canonical)

TOUCHPAD = """I: Bus=0018 Vendor=04f3 Product=0c00 Version=0100
N: Name="ELAN0791:00 04F3:0C00 Touchpad"
H: Handlers=mouse1 event7
B: EV=1b
"""

XBOX_BT = """I: Bus=0005 Vendor=045e Product=0b13 Version=0523
N: Name="Xbox Wireless Controller"
P: Phys=d8:c0:a6:21:93:92
S: Sysfs=/devices/virtual/misc/uhid/0005:045E:0B13.0002/input/input20
U: Uniq=68:6c:e6:90:cb:9e
H: Handlers=kbd event15 js0
B: EV=20001b
"""

OTHER = """I: Bus=0003 Vendor=1234 Product=abcd Version=0111
N: Name="Some Pad"
H: Handlers=event16 js1
"""


def test_parse_keeps_joysticks_only_in_js_order():
    pads = parse_input_devices("\n".join([OTHER, TOUCHPAD, XBOX_BT]))
    assert [p["js"] for p in pads] == [0, 1]
    assert pads[0] == {"name": "Xbox Wireless Controller", "bus": "0005",
                       "vendor": "045e", "product": "0b13", "js": 0}
    assert pads[1]["name"] == "Some Pad"


def test_parse_nothing():
    assert parse_input_devices("") == []
    assert parse_input_devices(TOUCHPAD) == []


def test_pick_the_xbox_over_bluetooth():
    layout, pad, why = pick_layout(parse_input_devices(TOUCHPAD + "\n" + XBOX_BT))
    assert (layout, why) == ("xbox_bt", "matched")
    assert pad["name"] == "Xbox Wireless Controller"


def test_the_bus_is_part_of_the_match():
    # The same pad on USB is read by another kernel driver, which numbers its
    # controls differently: it is not the Bluetooth layout.
    usb = XBOX_BT.replace("Bus=0005", "Bus=0003")
    assert pick_layout(parse_input_devices(usb))[::2] == (DEFAULT_LAYOUT, "unknown")


@pytest.mark.parametrize("devices, forced, expected", [
    (OTHER, "auto", (DEFAULT_LAYOUT, "unknown")),
    ("", "auto", (DEFAULT_LAYOUT, "none")),
    (XBOX_BT, "glap", ("glap", "forced")),
    (XBOX_BT, "nonsense", (DEFAULT_LAYOUT, "bad")),
])
def test_pick_fallbacks(devices, forced, expected):
    layout, _, why = pick_layout(parse_input_devices(devices), forced)
    assert (layout, why) == expected


def test_glap_is_the_identity():
    # The canonical order is the glap's: the first pad reads as it always did.
    axes = [0.1 * i for i in range(N_AXES)]
    buttons = [1 if i % 2 else 0 for i in range(N_BUTTONS)]
    out_axes, out_buttons = to_canonical("glap", axes, buttons)
    assert out_axes == pytest.approx(axes)
    # Every button it has a name for, where it was; the rest (2, 5, 12: none
    # of them ever had a function) read released.
    known = set(LAYOUTS["glap"]["buttons"].values())
    assert out_buttons == [b if i in known else 0 for i, b in enumerate(buttons)]


def test_xbox_home_and_share():
    # Measured on the pad: the Xbox key is 12 and Share 15; in canonical
    # order they are HOME and CAPTURE.
    raw = [0] * 16
    raw[12] = 1
    _, out = to_canonical("xbox_bt", [0.0] * 8, raw)
    assert out[CANONICAL_BUTTONS["HOME"]] == 1
    assert sum(out) == 1
    raw = [0] * 16
    raw[15] = 1
    _, out = to_canonical("xbox_bt", [0.0] * 8, raw)
    assert out[CANONICAL_BUTTONS["CAPTURE"]] == 1
    assert out[CANONICAL_BUTTONS["HOME"]] == 0


def test_missing_controls_read_at_rest():
    # The Xbox has no digital trigger clicks; a short message has no triggers.
    _, out = to_canonical("xbox_bt", [0.0] * 8, [1] * 16)
    assert out[CANONICAL_BUTTONS["L2D"]] == 0 and out[CANONICAL_BUTTONS["R2D"]] == 0
    axes, _ = to_canonical("xbox_bt", [0.5, 0.5], [])
    assert axes[CANONICAL_AXES["LX"]] == 0.5
    assert axes[CANONICAL_AXES["L2"]] == 1.0 and axes[CANONICAL_AXES["R2"]] == 1.0
    assert axes[CANONICAL_AXES["RX"]] == 0.0


def test_every_layout_is_whole():
    # Every index in range, none used twice, only canonical names.
    for name, layout in LAYOUTS.items():
        assert set(layout["axes"]) <= set(CANONICAL_AXES), name
        assert set(layout["buttons"]) <= set(CANONICAL_BUTTONS), name
        assert len(set(layout["buttons"].values())) == len(layout["buttons"]), name
        assert len(set(layout["axes"].values())) == len(layout["axes"]), name
        assert DEFAULT_LAYOUT in LAYOUTS


def test_key_names():
    # Messages name the key as it is printed on the pad in hand.
    from barc_gamepad_driver.layouts import key_name
    assert key_name("xbox_bt", "PLAY") == "Menu"
    assert key_name("xbox_bt", "HOME") == "Xbox"
    assert key_name("glap", "PLAY") == "+"
    assert key_name("glap", "A") == "A"
    assert key_name("nonsense", "PLAY") == "PLAY"
