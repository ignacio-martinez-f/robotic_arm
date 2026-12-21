# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Arming the pad, and disarming it after a period of quiet.

A pad moves nothing until it is armed by hand, and disarms itself after
`disarm_timeout` seconds without input.

READS (node attributes)
  _armed, _last_input, _disarm_after

WRITES (node attributes)
  _armed, _last_input

CALLS
  _log (the node's event logger), _publish_bindings (ProfilesMixin)
"""

import time

from barc_interfaces.msg import EventLog


class ArmingMixin:
    """Arming the pad, and disarming it after a period of quiet."""

    # ---- Arming ----
    def _toggle_arm(self):
        """Arm the pad if it is disarmed and the other way round (the `arm_button` press)."""
        self._armed = not self._armed
        self._last_input = time.monotonic()
        if self._armed:
            self._log(EventLog.LEVEL_INFO,
                      f"pad armed; it disarms itself after {self._disarm_after:.0f} s "
                      "unused")
        else:
            self._log(EventLog.LEVEL_INFO, "pad disarmed")
        self._publish_bindings()

    # ---- Disarming after quiet ----
    def _housekeeping(self):
        """Once-a-second timer: disarm a pad unused for `disarm_timeout` s, and publish
        the bindings so the countdown on /controller_bindings stays current."""
        if self._armed and time.monotonic() - self._last_input > self._disarm_after:
            self._armed = False
            self._log(EventLog.LEVEL_INFO, "pad disarmed through inactivity")
        self._publish_bindings()
