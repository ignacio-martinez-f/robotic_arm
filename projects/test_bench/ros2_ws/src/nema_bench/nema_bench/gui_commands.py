# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
What the on-screen controls send: safety service, moves, CW/CCW with hold and repeat.

Each handler turns a click into one request through NemaNode (self.node): the
safety service, the pos_incr service, refresh_status, or a MoveToPosition goal.
The motion_controller and the watchdog publish the operator-facing result to
/ui/event_log, so nothing is logged here except an invalid angle.

READS: self._fine, self.angle_input, self.lbl_slider, self.node, self.slider
WRITES: self._fine (the 'held', 'prev', 'press_t' and 'last_t' items of each button)
CALLS: self._log (NemaGui), self._t (NemaGui)
"""

import math
import time

from nema_bench_interfaces.srv import SafetyAction
from std_srvs.srv import Trigger

from .gui_range import MAX_POS_RAD

# On-screen CW/CCW buttons (the gamepad D-pad has its own values in its profile).
FINE_STEP_DEG = 15.0   # one step [deg]
FINE_HOLD_S = 0.40     # hold time before auto-repeat starts [s]
FINE_REPEAT_S = 0.30   # interval between auto-repeats [s]


class CommandsMixin:
    """Sends the commands of the on-screen controls."""

    # ---- Service calls ----

    def _on_estop_clicked(self):
        """Ask the controller to toggle ESTOP (ESTOP button)."""
        # Only fires the service. The motion_controller publishes the
        # user-friendly event to /ui/event_log that the GUI shows in its widget.
        self.node.call_safety(SafetyAction.Request.ESTOP_TOGGLE)

    def _on_play_clicked(self):
        """Ask the controller to toggle PLAY/PAUSE (PLAY button)."""
        self.node.call_safety(SafetyAction.Request.PLAY_TOGGLE)

    def _on_zero(self):
        """Ask the controller to zero the encoder (ZERO button)."""
        self.node.call_safety(SafetyAction.Request.ZERO)

    def _on_req_status(self):
        """Ask the watchdog for the STATUS line (STATUS button)."""
        # The watchdog composes the STATUS line and publishes it to /ui/event_log.
        # The on-screen button and the gamepad's A button follow the same path.
        if self.node.cli_refresh.service_is_ready():
            self.node.cli_refresh.call_async(Trigger.Request())

    # ---- Move goals: HOME, slider, angle field ----

    def _on_home(self):
        """Move to angle 0 (HOME button)."""
        self._send_move(0.0)

    def _on_slider_dragged(self, value: int):
        """Show the angle under the slider handle while it is dragged."""
        pos = (value / 100.0) * MAX_POS_RAD
        self.lbl_slider.setText(f'  {math.degrees(pos):+.1f}°  ({pos:+.3f} rad)')

    def _on_slider_committed(self):
        """Move to the slider's angle when the operator releases it."""
        pos = (self.slider.value() / 100.0) * MAX_POS_RAD
        self._send_move(pos)

    def _on_angle_input(self):
        """Move to the angle typed in degrees, clamped to +-180, and clear the field."""
        try:
            deg = float(self.angle_input.text())
        except ValueError:
            self._log(self._t('log_invalid_input'))
            return
        deg = max(-180.0, min(180.0, deg))
        self._send_move(math.radians(deg))
        self.angle_input.clear()

    def _send_move(self, target_rad: float):
        """Send a MoveToPosition goal [rad]."""
        # The motion_controller publishes the goal events to /ui/event_log
        # (move started, move completed, and so on).
        self.node.send_move_goal(target_rad)

    # ---- On-screen CW/CCW buttons (hold and repeat) ----

    def _on_fine_press(self, key: str):
        """Mark a CW/CCW button as held; _tick_fine_gui acts on it."""
        self._fine[key]['held'] = True

    def _on_fine_release(self, key: str):
        """Mark a CW/CCW button as released."""
        self._fine[key]['held'] = False

    def _send_increment(self, sign: float):
        """Send one increment of FINE_STEP_DEG, positive for CW and negative for CCW."""
        # The motion_controller publishes the "Increment ±X° → target Y°" event
        # to /ui/event_log, which the panel shows; nothing is logged here.
        self.node.call_pos_incr(sign * math.radians(FINE_STEP_DEG))

    def _tick_fine_gui(self, key: str, direction_sign: float):
        """
        Run once per tick for each CW/CCW button: step on press, repeat while held.

        The first step goes out on the press; after FINE_HOLD_S held, one more
        every FINE_REPEAT_S.
        """
        f = self._fine[key]
        now = time.monotonic()
        if f['held'] and not f['prev']:
            self._send_increment(direction_sign)
            f['press_t'] = now
            f['last_t'] = now
        elif f['held']:
            if now - f['press_t'] > FINE_HOLD_S and now - f['last_t'] > FINE_REPEAT_S:
                self._send_increment(direction_sign)
                f['last_t'] = now
        f['prev'] = f['held']
