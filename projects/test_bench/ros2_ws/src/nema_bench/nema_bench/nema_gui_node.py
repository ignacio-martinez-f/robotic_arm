#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The operator panel of the test bench: a PyQt5 window that shows the state and sends intents.

WHY IT EXISTS
  The operator needs to see the bench and drive it without a gamepad. The panel
  is a pure view: it takes no decision and holds no state machine. The
  motion_controller decides what happens, the input_router turns the gamepad
  into the same intents, and the panel only displays what it reads and sends the
  operator's clicks as intents.

WHAT IT READS (all through NemaNode, in gui_ros.py; names are relative to the
namespace)
  joy (Joy), ui/intent/velocity (Float32, signed RPM): displayed only.
  joint_states (JointState): the motor position.
  control_status (ControlStatus, latched): the encoder and the magnet.
  controller_state (ControllerState): ESTOP, PAUSED, mode and target.
  esp32/link_ping_ms (Float32): round trip to the firmware in ms, -1.0 = down.
  ui/event_log (String): operator lines, drained into the log widget each tick.
  input_router/active_profile (RouterProfile, latched): dead zone and speed
  zones that the stick indicator draws.
  system_config/get, once at start-up, through i18n.read_language(): the
  language (ui.language).

WHAT IT PUBLISHES
  Nothing.

WHAT IT SERVES
  Nothing.

WHAT IT CALLS
  ui/intent/safety (SafetyAction): ESTOP, PLAY, ZERO.
  ui/intent/pos_incr (PositionIncrement): the on-screen CW/CCW buttons.
  ui/intent/refresh_status (Trigger): the STATUS button.
  ui/intent/move_to_position (MoveToPosition action): the slider on release,
  the "Go" angle field and HOME.

ROS PARAMETERS
  None. The window position and size come from the environment variables
  NEMA_GUI_X, NEMA_GUI_Y, NEMA_GUI_W and NEMA_GUI_H (defaults 0, 0, 420, 1080).

WHAT IT DOES NOT DO
  It does not read the gamepad to act on it (the input_router does), it keeps
  no ESTOP/PAUSE state (the motion_controller does) and it publishes no
  velocity. A timeout only changes the display.

WHERE THINGS ARE
  gui_ros.py       NemaNode: every subscription and client, the caches they
                   fill and the request helpers the window calls.
  gui_range.py     MAX_POS_RAD, the angle at the end of the slider and the bar.
  gui_layout.py    LayoutMixin: builds the widgets.
  gui_render.py    RenderMixin: paints the cached state on the widgets.
  gui_commands.py  CommandsMixin: what the on-screen controls send.
  i18n.py          The operator texts in English and Spanish.
"""

import sys
import time

from nema_bench.i18n import read_language, tr
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QMainWindow
import rclpy

from .gui_commands import CommandsMixin
from .gui_layout import LayoutMixin
from .gui_render import RenderMixin
from .gui_ros import NemaNode

# No /joint_states for this long: the motor is shown as disconnected [s].
MOTOR_TIMEOUT = 2.0
# No /joy for this long: the gamepad is shown as disconnected [s]. The joystick
# values are zeroed with it, so a stale stick position is not displayed.
JOY_TIMEOUT = 1.0


class NemaGui(LayoutMixin, RenderMixin, CommandsMixin, QMainWindow):
    """The Qt window. Its ROS side is the NemaNode it is given."""

    # ---- Wiring: language, connection-log flags, CW/CCW button state, widgets, timer ----
    def __init__(self, node: NemaNode):
        super().__init__()
        self.node = node

        # Operator language (ui.language from system_config, English fallback).
        # Read once at start-up; relaunch to change.
        self._lang = read_language(self.node)

        # Each flag stops a connection line from being logged on every tick.
        self._motor_log_sent = False
        self._ctrl_log_sent = False
        self._joy_log_sent = False

        # State of the on-screen CW/CCW buttons (prev: held on the last tick,
        # press_t / last_t: monotonic time of the press and of the last step).
        # The gamepad D-pad has its own copy in the input_router.
        self._fine: dict[str, dict] = {
            'cw': {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
            'ccw': {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
        }

        self._build_ui()
        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self._tick)
        self.ros_timer.start(10)  # period [ms]: 100 Hz

    # Widgets are built in gui_layout.py, painted in gui_render.py and wired to
    # the services and the action in gui_commands.py.

    # ---- UI helpers ----

    def _t(self, key):
        """Translate a text key into the operator's language."""
        return tr(self._lang, key)

    def _log(self, msg):
        """Append a line to the log widget, keeping the last 50 lines."""
        self.log.append(f'> {msg}')
        if self.log.document().blockCount() > 50:
            cur = self.log.textCursor()
            cur.movePosition(cur.Start)
            cur.select(cur.BlockUnderCursor)
            cur.removeSelectedText()
            cur.deleteChar()
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    # ---- Main loop, 100 Hz: spin ROS, log events, apply timeouts, render ----

    def _tick(self):
        """Run one cycle: serve ROS callbacks, drain events, expire timeouts, paint."""
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0)

        # Drain pending events from the /ui/event_log bus into the log widget.
        # Done here because _log() touches Qt widgets and must run on the main thread.
        n_events = len(self.node.event_queue)
        if n_events:
            for evt in self.node.event_queue[:n_events]:
                self._log(evt)
            del self.node.event_queue[:n_events]

        n = self.node
        now = time.monotonic()

        # Timeouts (display only, no action). The controller timeout is 1.0 s.
        if n.joy_connected and (now - n.joy_last_seen > JOY_TIMEOUT):
            n.joy_connected = False
            n.joy_x = n.dpad_x = 0.0
            self._joy_log_sent = False

        if n.motor_connected and (now - n.motor_last_seen > MOTOR_TIMEOUT):
            n.motor_connected = False
            self._motor_log_sent = False
            self._log(self._t('log_motor_disc'))

        if n.ctrl_connected and (now - n.ctrl_last_seen > 1.0):
            n.ctrl_connected = False
            self._ctrl_log_sent = False
            self._log(self._t('log_mc_disc'))

        # Connection logs
        if n.joy_connected and not self._joy_log_sent:
            self._log(self._t('log_gamepad_conn'))
            self._joy_log_sent = True
        if n.motor_connected and not self._motor_log_sent:
            self._log(self._t('log_motor_conn'))
            self._motor_log_sent = True
        if n.ctrl_connected and not self._ctrl_log_sent:
            self._log(self._t('log_mc_conn'))
            self._ctrl_log_sent = True

        # On-screen CW/CCW buttons: the only control logic in the panel, and only
        # while the controller is neither in ESTOP nor paused.
        if not n.ctrl_estop_active and not n.ctrl_paused:
            self._tick_fine_gui('cw', +1.0)
            self._tick_fine_gui('ccw', -1.0)

        # Render
        self._render_safety(n)
        self._render_status(n)
        self._render_motor(n)
        self._sync_slider_with_target(n)
        self.move_progress.setValue(int(n.last_move_progress * 100))

    # ---- Lifecycle ----

    def closeEvent(self, event):
        """Stop the timer and shut ROS down when the window is closed."""
        self.ros_timer.stop()
        self.node.destroy_node()
        rclpy.shutdown()
        event.accept()


def main(args=None):
    """Build the node and the window, place it and run the Qt loop."""
    import os
    rclpy.init(args=args)
    node = NemaNode()
    app = QApplication(sys.argv)
    win = NemaGui(node)

    x = int(os.environ.get('NEMA_GUI_X', '0'))
    y = int(os.environ.get('NEMA_GUI_Y', '0'))
    w = int(os.environ.get('NEMA_GUI_W', '420'))
    h = int(os.environ.get('NEMA_GUI_H', '1080'))
    win.setGeometry(x, y, w, h)
    win.setFixedWidth(w)
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
