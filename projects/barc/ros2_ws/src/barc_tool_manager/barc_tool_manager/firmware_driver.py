# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The firmware driver's ROS side: /arm_tool_config, /arm_tool_outputs, reading
/arm_tool_status, inputs going stale (the pure side is firmware.py).

READS   _cfg_pub _cfg_seq _fitted _in _indices _lock _log _outs_pub _outs_seq _real _situation
        _spec _status_at
WRITES  _cfg_seq _in _out _outs_seq _situation _status_at
CALLS   _inputs (ChannelsMixin), _is_external (FittingMixin), _outputs (ChannelsMixin),
        _publish_state (MessagesMixin)
"""

import time

from barc_interfaces.msg import EventLog
from arm_interfaces.msg import ToolStatus

from barc_tool_manager import firmware
from barc_tool_manager.motion import _Motion


# The firmware driver: the board's status comes at 10 Hz; older than this,
# the inputs are not known any more [s].
STATUS_STALE = 1.0
# The ToolStatus situations, said once each time the board changes to one.
SITUATIONS = {
    ToolStatus.SITUATION_NORMAL: "following BARC",
    ToolStatus.SITUATION_ESTOP: "the stop holds: each output did its on_estop; the "
                                "tool can still be worked by hand from BARC",
    ToolStatus.SITUATION_CAN_LOSS: "the node lost the central: each output did its "
                                   "on_can_loss",
    ToolStatus.SITUATION_SAFE_MODE: "E1+E6 ran the tool's safe mode",
}


class FirmwareDriverMixin:
    """Talking to the board through arm_control."""

    # ---- Sending to the board ----
    def _on_pins(self):
        """Whether the fitted tool's ports are BARC's to drive: a tool on pins."""
        return bool(self._fitted) and not self._is_external()

    def _send_config(self):
        """The ports for the tool fitted now on /arm_tool_config, latched.

        On every fit and removal (no tool: every port MODE_OFF), on the port
        becoming USB or WiFi and on the arm being enabled; arm_control keeps
        the last and gives it to every new session of the firmware. Sent on
        any port, so the latched message is always the fitted tool's.
        """
        if self._indices is None:
            return
        with self._lock:
            self._cfg_seq += 1
            msg = firmware.build_config(self._spec if self._fitted else None,
                                        self._indices, self._cfg_seq)
        self._cfg_pub.publish(msg)

    def _send_outputs(self, targets):
        """One `set` as one ToolOutputs, raw, on the firmware driver only."""
        if not self._real or not self._on_pins() or self._indices is None:
            return
        self._outs_seq += 1
        self._outs_pub.publish(firmware.outputs_msg(self._outputs(), self._indices,
                                                    targets, self._outs_seq))

    # ---- Reading the board's status ----
    def _on_tool_status(self, msg):
        """The board's ports: the inputs read, and what it did on its own."""
        if not self._real or self._indices is None:
            return
        changed = False
        with self._lock:
            self._status_at = time.monotonic()
            situation = msg.situation
            if situation != self._situation:
                self._situation = situation
                text = SITUATIONS.get(situation, f"situation {situation}")
                level = (EventLog.LEVEL_INFO if situation == ToolStatus.SITUATION_NORMAL
                         else EventLog.LEVEL_WARN)
                self._log(level, f"the tool's node: {text}")
                if situation in (ToolStatus.SITUATION_CAN_LOSS,
                                 ToolStatus.SITUATION_SAFE_MODE) and self._on_pins():
                    # Moved by the node with BARC out of the loop: where it
                    # put them is what the board drives now.
                    for name, value in firmware.read_outputs(
                            self._outputs(), self._indices, msg.value).items():
                        self._out[name] = _Motion(value, value, 0.0)
                    changed = True
            if self._on_pins():
                read = firmware.read_inputs(self._inputs(), self._indices, msg.value)
                if any(self._in.get(k) != v for k, v in read.items()):
                    self._in.update(read)
                    changed = True
        if changed:
            self._publish_state()

    def _check_status_age(self):
        """On the firmware driver, inputs not heard for STATUS_STALE are unknown."""
        if not self._real or self._status_at is None:
            return
        if time.monotonic() - self._status_at <= STATUS_STALE:
            return
        with self._lock:
            self._status_at = None
            self._situation = None
            for name in self._inputs():
                self._in[name] = None
        self._log(EventLog.LEVEL_WARN, "no status from the tool's node for "
                  f"{STATUS_STALE:g} s: its inputs are not known")
        self._publish_state()
