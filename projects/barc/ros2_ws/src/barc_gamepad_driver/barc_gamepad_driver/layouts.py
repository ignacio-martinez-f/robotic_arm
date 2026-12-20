# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which pad is plugged in, and where each of its controls is in /joy.

ONE ORDER INSIDE, ONE TABLE PER PAD OUTSIDE
  `joy` reports a pad's axes and buttons by index, and every model numbers
  them its own way. So the driver reads /joy through a LAYOUT -- a table from
  each control's name to the index this model gives it -- into one fixed
  order, the CANONICAL one, and everything after that (the jog, the profiles,
  the GUI's pad map) only ever sees that order. A new pad is a new entry in
  LAYOUTS, and nothing else changes.

  The canonical order is the glap.play p/1's, the first pad of BARC, so with
  that pad the translation is the identity and nothing it did changes.

WHICH LAYOUT
  Picked from the device itself: /proc/bus/input/devices names every input
  device with its bus, vendor and product, and a joystick is one with a `jsN`
  handler. The same model can number its controls differently over USB and
  over Bluetooth (a different kernel driver reads it), which is why the bus
  is part of the match. A pad no entry matches is read with DEFAULT_LAYOUT,
  and the log says so: a pad that half works is worse than one that says it
  is unknown.

PURE
  No ROS here: the node reads the file and calls these, and the tests call
  them with text of their own.
"""

import re

# The canonical order: the indices the driver and the GUI's pad map use.
CANONICAL_AXES = {
    "LX": 0, "LY": 1,          # left stick; joy reads left and up positive
    "RX": 2, "RY": 3,          # right stick
    "R2": 4, "L2": 5,          # analogue triggers: +1 at rest, -1 pressed
    "PADX": 6, "PADY": 7,      # d-pad as two axes: left and up positive
}
CANONICAL_BUTTONS = {
    "A": 0, "B": 1, "X": 3, "Y": 4,
    "L1": 6, "R1": 7,
    "L2D": 8, "R2D": 9,        # the triggers' digital click, on pads that have one
    "SELECT": 10, "PLAY": 11,  # the small keys left and right of centre
    "CAPTURE": 12,             # the small key under the centre one
    "L3": 13, "R3": 14,        # the sticks, clicked
    "HOME": 15,                # the round key in the centre
}
N_AXES = 8
N_BUTTONS = 16

# What a canonical axis reads when the pad has no such control: at rest.
AXIS_REST = {"R2": 1.0, "L2": 1.0}

# Measured with the pads in hand (`joy` 's joy_node, one control at a time).
LAYOUTS = {
    # BARC's first pad. Its ids were never recorded, so it matches nothing
    # and is the default: before layouts existed it was the only table, and
    # every pad was read with it.
    "glap": {
        "title": "glap.play p/1",
        "match": [],
        "names": {"SELECT": "-", "PLAY": "+"},
        "axes": dict(CANONICAL_AXES),
        "buttons": {name: idx for name, idx in CANONICAL_BUTTONS.items()
                    if name != "CAPTURE"},
    },
    # Xbox Wireless Controller (Series X|S) over Bluetooth, kernel driver
    # hid-microsoft; measured 2026-11-25. The same as the glap except that
    # it has no digital trigger clicks, the Xbox key is 12 and Share is 15.
    "xbox_bt": {
        "title": "Xbox Wireless Controller",
        "match": [{"bus": "0005", "vendor": "045e", "product": "0b13"}],
        # What is printed on the keys, for the operator's messages.
        "names": {"SELECT": "View", "PLAY": "Menu", "HOME": "Xbox", "CAPTURE": "Share",
                  "L1": "LB", "R1": "RB", "L2": "LT", "R2": "RT"},
        "axes": dict(CANONICAL_AXES),
        "buttons": {
            "A": 0, "B": 1, "X": 3, "Y": 4,
            "L1": 6, "R1": 7,
            "SELECT": 10, "PLAY": 11,      # View, Menu
            "HOME": 12,                    # the Xbox key
            "L3": 13, "R3": 14,
            "CAPTURE": 15,                 # Share
        },
    },
}
DEFAULT_LAYOUT = "glap"

_BLOCK_FIELDS = re.compile(r"Bus=(\w+)\s+Vendor=(\w+)\s+Product=(\w+)")
_JS = re.compile(r"\bjs(\d+)\b")


def parse_input_devices(text):
    """The joysticks in /proc/bus/input/devices, in jsN order.

    Each is a dict with `name`, `bus`, `vendor`, `product` (lowercase hex, as
    the file writes them) and `js`, the N of its /dev/input/jsN.
    """
    pads = []
    for block in text.split("\n\n"):
        name = bus = vendor = product = None
        js = None
        for line in block.splitlines():
            if line.startswith("I:"):
                m = _BLOCK_FIELDS.search(line)
                if m:
                    bus, vendor, product = (v.lower() for v in m.groups())
            elif line.startswith("N:"):
                name = line.partition("Name=")[2].strip().strip('"')
            elif line.startswith("H:"):
                m = _JS.search(line)
                if m:
                    js = int(m.group(1))
        if js is not None:
            pads.append({"name": name or "", "bus": bus or "", "vendor": vendor or "",
                         "product": product or "", "js": js})
    pads.sort(key=lambda p: p["js"])
    return pads


def match_layout(pad):
    """The name of the layout whose `match` fits this pad, or None."""
    for name, layout in LAYOUTS.items():
        for m in layout["match"]:
            if all(pad.get(k) == v for k, v in m.items()):
                return name
    return None


def pick_layout(pads, forced="auto"):
    """Which layout to read /joy with: (layout name, the pad or None, why).

    `why` is one of:
      "forced"   the parameter named a layout that exists;
      "matched"  the first joystick is one LAYOUTS knows;
      "unknown"  there is one, and nothing matches it;
      "none"     there is no joystick at all;
      "bad"      the parameter named a layout that does not exist.
    The first joystick is the one joy_node opens with its default device_id.
    In every case but the two first, the layout is DEFAULT_LAYOUT.
    """
    pad = pads[0] if pads else None
    if forced and forced != "auto":
        if forced in LAYOUTS:
            return forced, pad, "forced"
        return DEFAULT_LAYOUT, pad, "bad"
    if pad is None:
        return DEFAULT_LAYOUT, None, "none"
    name = match_layout(pad)
    if name is None:
        return DEFAULT_LAYOUT, pad, "unknown"
    return name, pad, "matched"


def key_name(layout_name, control):
    """A control as it is printed on this pad's key ("Menu" for PLAY on an Xbox)."""
    return LAYOUTS.get(layout_name, {}).get("names", {}).get(control, control)


def to_canonical(layout_name, axes, buttons):
    """The pad's raw /joy arrays, in the canonical order.

    A control the pad does not have reads at rest; an index the pad did not
    send (a shorter message) reads at rest as well.
    """
    layout = LAYOUTS[layout_name]
    out_axes = [0.0] * N_AXES
    for name, idx in CANONICAL_AXES.items():
        raw = layout["axes"].get(name)
        if raw is not None and raw < len(axes):
            out_axes[idx] = float(axes[raw])
        else:
            out_axes[idx] = AXIS_REST.get(name, 0.0)
    out_buttons = [0] * N_BUTTONS
    for name, idx in CANONICAL_BUTTONS.items():
        raw = layout["buttons"].get(name)
        if raw is not None and raw < len(buttons):
            out_buttons[idx] = int(buttons[raw])
    return out_axes, out_buttons
