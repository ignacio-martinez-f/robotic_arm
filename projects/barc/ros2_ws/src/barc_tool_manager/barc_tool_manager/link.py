# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Following /link_state: which driver (simulated or firmware), whether inputs may
be forced, the external node's `simulated`.

READS   _lock _port_heard _real _reloading _sim
WRITES  _connected _forced _in _initial_due _port_heard _real _reloading _sim _situation
        _status_at
CALLS   _default_inputs (FittingMixin), _is_external (FittingMixin),
        _publish_state (MessagesMixin), _send_config (FirmwareDriverMixin),
        _start_external (FittingMixin), _stop_external (FittingMixin),
        _try_initial (InitialMixin)
"""

from barc_interfaces.msg import LinkState


class LinkMixin:
    """The port the arm is on, and what that means for the tool."""

    # ---- Following /link_state ----
    def _on_link(self, msg):
        """/link_state callback: note whether the arm is connected or reloading,
        follow the port, and try the sheet's `initial` action."""
        connected = msg.phase == LinkState.PHASE_CONNECTED
        if connected and self._reloading and not msg.reloading:
            self._initial_due = True      # the simulator gave the arm back
        self._connected, self._reloading = connected, bool(msg.reloading)
        self._on_link_port(msg)
        self._try_initial()

    def _on_link_port(self, msg):
        sim = msg.port == LinkState.SIM
        real = msg.port in (LinkState.USB, LinkState.WIFI)
        first = not self._port_heard
        self._port_heard = True
        if self._is_external() and (first or sim != self._sim):
            # Its node is told whether it runs in the simulator: started now,
            # or again when that changed.
            self._stop_external()
            self._sim = sim
            self._start_external()
        rising = real and not self._real
        if sim == self._sim and real == self._real and not first:
            return
        with self._lock:
            self._sim = sim
            # The driver: the firmware's on a real arm, the simulated one
            # otherwise. What was forced belonged to the simulator, and what
            # the board said, to the board.
            self._real = real
            self._status_at = None
            self._situation = None
            self._forced = set()
            self._in = {}
            self._default_inputs()
        if rising:
            self._send_config()
        self._publish_state()
