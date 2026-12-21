# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The outputs and inputs of the fitted sheet and where each output is: clamping,
travel time, setting outputs (the driver's common entry).

READS   _lock _out _spec
WRITES  _out
CALLS   _send_outputs (FirmwareDriverMixin)
"""

from barc_tool_manager import tool_schema as schema
from barc_tool_manager.motion import _Motion


# How long a set takes when nothing says.
DEFAULT_MOVE = 0.1


class ChannelsMixin:
    """The fitted sheet's channels and the outputs' motion."""

    # ---- The channels of the sheet ----
    def _outputs(self):
        return (self._spec or {}).get("outputs") or {}

    def _inputs(self):
        return (self._spec or {}).get("inputs") or {}

    @staticmethod
    def _cal(ch):
        """The calibration of a channel (physical value <-> raw), as a Calibration.

        A channel with none declared gets the identity of its signal type.
        """
        return schema.Calibration(ch.get("calibration")
                                  or schema.identity_calibration(ch.get("signal")))

    # ---- Where an output is ----
    def _clamp(self, ch, value):
        """`value` held inside the channel's range; a digital one is 0.0 or 1.0."""
        if ch.get("signal") == "digital":
            return 1.0 if value else 0.0
        lo, hi = ch["range"]
        return min(max(float(value), lo), hi)

    def _out_now(self, name):
        """Where an output is now, in its unit; None if never set or off."""
        motion = self._out.get(name)
        return None if motion is None else motion.value()

    def _out_target(self, name):
        motion = self._out.get(name)
        return None if motion is None else motion.target

    # ---- Travel time and setting outputs ----
    def _travel(self, name, value):
        """How long an output takes from where it is to `value`."""
        ch = self._outputs()[name]
        now = self._out_now(name)
        speed = ch.get("speed")
        if ch.get("signal") == "servo" and speed and now is not None:
            return abs(value - now) / float(speed)
        return 0.0

    def _move_time(self, targets):
        """How long setting `targets` takes: its slowest servo at its speed."""
        return max([DEFAULT_MOVE] + [self._travel(n, v) for n, v in targets.items()])

    def _set_outputs(self, targets, send=True):
        """The driver: send the outputs to these physical values, all at once.

        Each goes from where it is at its speed (_Motion): a servo is trusted
        to go where it is sent, on either driver. The firmware's also sends
        the raw values of all of them in ONE ToolOutputs, so two servos start
        together (send=False: only the bookkeeping, for what the board does
        on its own, the stop).
        """
        with self._lock:
            for name, value in targets.items():
                now = self._out_now(name)
                self._out[name] = _Motion(value if now is None else now, value,
                                          self._travel(name, value))
            if send and targets:
                self._send_outputs(targets)
