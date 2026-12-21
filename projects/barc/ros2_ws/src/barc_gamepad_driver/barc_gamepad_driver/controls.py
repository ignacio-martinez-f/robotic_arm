# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The pad's controls by name, in the canonical order.

Holds the AXIS_* indices and BUTTONS, which the node, pad.py and jog.py share.
No ROS here; they come from the tables in layouts.py.
"""

from barc_gamepad_driver.layouts import CANONICAL_AXES, CANONICAL_BUTTONS


# The axes and buttons in the CANONICAL order (layouts.py): /joy is read
# through the plugged-in pad's layout into this order first, so nothing below
# knows which pad it is. Read with `joy`, NOT joy_linux: it reconnects over
# Bluetooth and joy_linux does not. A different pad is an entry in
# layouts.LAYOUTS, not a change here.
AXIS_LX, AXIS_LY = CANONICAL_AXES["LX"], CANONICAL_AXES["LY"]
AXIS_RX, AXIS_RY = CANONICAL_AXES["RX"], CANONICAL_AXES["RY"]
AXIS_R2, AXIS_L2 = CANONICAL_AXES["R2"], CANONICAL_AXES["L2"]
AXIS_PADX, AXIS_PADY = CANONICAL_AXES["PADX"], CANONICAL_AXES["PADY"]

# The buttons by the name the profiles use, so a profile file never carries a
# raw index.
BUTTONS = CANONICAL_BUTTONS
