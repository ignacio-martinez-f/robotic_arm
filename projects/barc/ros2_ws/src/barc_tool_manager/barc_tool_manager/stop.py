# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Following /system_state: the stop latching (each output's on_estop, a running
action ends) and the arm being enabled.

READS   _enabled _estop _ext _fitted _lock
WRITES  _enabled _estop _initial_due _mode _out _stop_count
CALLS   _cal (ChannelsMixin), _clamp (ChannelsMixin), _outputs (ChannelsMixin),
        _publish_state (MessagesMixin), _send_config (FirmwareDriverMixin),
        _set_outputs (ChannelsMixin), _try_initial (InitialMixin)
"""

from barc_tool_manager import tool_schema as schema


class StopMixin:
    """The stop and the arm's state, as the tool sees them."""

    # ---- Following /system_state ----
    def _on_state(self, msg):
        """/system_state callback: apply the stop when it latches, and notice
        the arm being enabled (the tool's ports and `initial` action follow)."""
        self._mode = msg.mode
        latched = bool(msg.estop_latched)
        if latched and not self._estop and self._fitted:
            self._apply_estop()
        self._estop = latched
        enabled = bool(msg.drives_enabled)
        if enabled and not self._enabled:
            self._initial_due = True      # ENABLE: the power-on protocol's step
            self._send_config()           # the arm armed: the board gets the ports again
        self._enabled = enabled
        self._try_initial()

    # ---- The stop latching ----
    def _apply_estop(self):
        """Each output does what its sheet says when the stop latches, once.

        The stop STOPS the tool, it does not lock it: an action running ends
        (_run sees _stop_count change), and any later command is obeyed -- the
        operator may open the gripper from BARC. On the firmware driver the
        node does the on_estop on its own (ToolConfig) and obeys ToolOutputs
        again afterwards: here only where the outputs are is written down."""
        with self._lock:
            self._stop_count += 1
        if self._ext is not None:
            self._ext.cancel()        # its node stops by itself too
        targets = {}
        with self._lock:
            for name, ch in self._outputs().items():
                v = schema.estop_value(ch.get("on_estop", "hold"), ch.get("signal"))
                if v == "hold":
                    continue
                if v == "off":
                    if ch.get("signal") == "servo":
                        self._out[name] = None     # no pulse: the servo goes limp
                    elif ch.get("signal") == "pwm":
                        targets[name] = self._cal(ch).to_physical(0.0)
                    else:
                        targets[name] = 0.0
                else:
                    targets[name] = self._clamp(ch, v)
        if targets:
            self._set_outputs(targets, send=False)
        self._publish_state()
