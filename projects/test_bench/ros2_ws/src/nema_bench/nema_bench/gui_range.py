# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The angle that the slider and the position bar map to their ends.

No ROS and no Qt in this module. gui_render.py and gui_commands.py read the
constant, so they share one value without importing each other.
"""

import math

# Angle at either end of the slider and of the position bar [rad]. The bench
# works over ±180°, so the full scale is ±pi.
MAX_POS_RAD = math.pi
