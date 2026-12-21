# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Talking to the firmware: position target, calls, and the position and link caches.

READS: self._last_link_ms, self._last_link_ms_t, self._state, self._tunables,
  self.cli_esp32_set_pos
WRITES: self._current_target_rad, self._last_link_ms, self._last_link_ms_t,
  self._mode, self._motor_pos_rad
CALLS: self._set_state (SafetyMixin), self.get_logger (Node)
"""

import time

from nema_bench_interfaces.srv import Esp32SetPositionTarget
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

from .controller_states import MODE_POSITION, ST_OPERATIONAL, ST_PAUSED


class FirmwareLinkMixin:
    """Calls to the firmware services and the caches of its answers."""

    # ---- Link health ----

    # NOT WIRED IN. Nothing calls this. It was meant to tell the controller
    # whether the firmware is reachable, from the link ping the watchdog
    # publishes, so it could refuse commands or raise an event when the link is
    # down. Missing: a caller in the intent handlers or a timer, a decision on
    # what the controller does when it returns False, and a test.
    def _motor_is_connected(self) -> bool:
        """
        Return True if the watchdog reported the link OK recently.

        The source is /esp32/link_ping_ms from system_watchdog: -1.0 means DOWN.
        If the watchdog sends nothing for encoder_alive_timeout_s, it is taken
        as dead and the motor as disconnected.
        """
        if self._last_link_ms_t == 0.0:
            return False  # boot, no measurement yet
        stale = (time.monotonic() - self._last_link_ms_t
                 > self._tunables['encoder_alive_timeout_s'])
        if stale:
            return False
        return self._last_link_ms is not None and self._last_link_ms > 0

    # ---- Calls to the firmware ----

    def _call_esp32(self, client, request, label: str):
        """
        Call a firmware service without waiting, and log a failure.

        Called by the handlers that command the firmware. If the service is not
        ready the command is lost and a warning says so.
        """
        if not client.service_is_ready():
            self.get_logger().warn(f'service {label} unavailable — command lost')
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._log_esp32_response(f, label))

    def _log_esp32_response(self, future, label: str):
        """Log a warning if the firmware refused a call, an error if it raised."""
        try:
            resp = future.result()
            ok = getattr(resp, 'accepted', None)
            if ok is None:
                ok = getattr(resp, 'success', True)
            if not ok:
                msg = getattr(resp, 'reason', None) or getattr(resp, 'message', '?')
                self.get_logger().warn(f'firmware {label} rejected: {msg}')
        except Exception as e:
            self.get_logger().error(f'firmware {label} exception: {e}')

    # ---- Caches filled by subscriptions ----

    def _on_joint_state(self, msg: JointState):
        """Cache the motor angle from /joint_states (joint `nema_joint`)."""
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self._motor_pos_rad = msg.position[idx]

    def _on_link_ping_ms(self, msg: Float32):
        """Cache the link round trip [ms] from the watchdog and when it arrived."""
        self._last_link_ms = float(msg.data)
        self._last_link_ms_t = time.monotonic()

    # ---- Position target ----

    def _set_position_target(self, target_rad: float, force: bool = False):
        """
        Send the position target [rad] to the firmware.

        Called by the move action, the fine increment and the PLAY resume. Takes
        the controller out of PAUSED, records the target and sets the mode to
        position.

        force=True: the firmware resets the velocity and enters position mode at
        once, overriding any velocity. Use it for explicit operator actions (HOME,
        slider, Go degrees through the MoveToPosition action).

        force=False (default): the firmware refuses while g_motor_moving=1. Use it
        for steps that assume the motor is stopped.

        Why: if the operator overshoots a limit in velocity mode, motor.c sets
        s_vel_rpm=0 and continues without switching to position mode
        (g_motor_moving stays 1). A HOME with force=False would then be refused,
        the action would wait for a target that never applies and end in timeout.
        """
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'new pos target')
        self._current_target_rad = target_rad
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(target_rad)
        req.force = bool(force)
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos')
        self._mode = MODE_POSITION
