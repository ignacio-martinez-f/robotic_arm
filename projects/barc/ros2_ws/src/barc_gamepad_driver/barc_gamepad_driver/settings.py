# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The pad's own jog space and speed, kept for the session.

Keeps the jog space and the speed in the state file, restores them at start,
and changes them on the pad's `space_next`, `speed_up` and `speed_down`.

READS (node attributes)
  _state_file, _lin_step, _ang_step, _space, _speed

WRITES (node attributes)
  _space, _speed

CALLS
  _log (the node's event logger), get_logger (Node),
  _publish_bindings (ProfilesMixin)
"""

import json
import math
import os

from barc_interfaces.msg import EventLog, JogStep


# The jog spaces `space_next` switches between, with the word the log shows:
# the two the interface's jog has. Cartesian is where the pad starts. Joints
# stay because the way out of a straight wrist -- where a cartesian turn of
# the tool is refused -- is a jog of J5, and the pad must be able to take it.
# Cylindrical and spherical are frozen, and not offered.
SPACES = [
    (JogStep.SPACE_CARTESIAN, "cartesian"),
    (JogStep.SPACE_JOINT, "joint"),
]

# Multipliers on the steps, stepped by `speed_up` and `speed_down`. With the
# default steps, at x4 a full deflection asks for 4 mm, or 4 degrees, per step;
# at x10, 10.
SPEEDS = [0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0]


class SettingsMixin:
    """The pad's own jog space and speed, kept for the session."""

    # ---- Keeping the settings across starts ----
    def _restore_settings(self):
        """Take the speed and the space the last driver of this session left.

        A file that is not there is a new session; one that cannot be read,
        or that names a speed or a space this driver does not have, is
        ignored whole and said once: half a setting restored is a pad that
        does something nobody chose.
        """
        if not self._state_file or not os.path.exists(self._state_file):
            return
        try:
            with open(self._state_file, encoding="utf-8") as f:
                data = json.load(f)
            speed = SPEEDS.index(float(data["speed"]))
            space = [name for _, name in SPACES].index(data["space"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._log(EventLog.LEVEL_WARN,
                      f"pad settings not restored ({exc}); starting at x1, cartesian")
            return
        self._speed, self._space = speed, space
        self._log(EventLog.LEVEL_INFO,
                  f"pad settings restored: speed x{SPEEDS[speed]:g}, "
                  f"jog {SPACES[space][1]}")

    def _save_settings(self):
        """Write the speed and the space for the next driver of this session."""
        if not self._state_file:
            return
        try:
            with open(self._state_file, "w", encoding="utf-8") as f:
                json.dump({"speed": SPEEDS[self._speed],
                           "space": SPACES[self._space][1]}, f)
        except OSError as exc:
            self.get_logger().warning(f"could not save the pad settings: {exc}",
                                      throttle_duration_sec=30.0)

    # ---- Changing the settings ----
    def _cycle_space(self):
        """Switch to the next jog space (`space_next`), keep it and republish the bindings."""
        self._space = (self._space + 1) % len(SPACES)
        self._log(EventLog.LEVEL_INFO, f"jog {SPACES[self._space][1]}")
        self._save_settings()
        self._publish_bindings()

    def _change_speed(self, step):
        """Move the speed `step` places along SPEEDS (+1 or -1, clamped), keep it and republish."""
        self._speed = min(max(self._speed + step, 0), len(SPEEDS) - 1)
        s = SPEEDS[self._speed]
        self._log(EventLog.LEVEL_INFO,
                  f"speed x{s:g} ({self._lin_step * 1000.0 * s:g} mm, "
                  f"{math.degrees(self._ang_step) * s:g} degrees per step)")
        self._save_settings()
        self._publish_bindings()
