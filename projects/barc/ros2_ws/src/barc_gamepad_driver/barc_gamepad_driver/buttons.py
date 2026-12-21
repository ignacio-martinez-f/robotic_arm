# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Button presses: edges, pairs, arming checks, and where each action is sent.

A control goes down and up; this turns that into one press, checks it against
the profile and the arming, and sends the action either to the interface
(~/ui_request) or through input_router's door (`_ask`).

READS (node attributes)
  _debounce, _arm_button, _armed, _layout, _ui_pub, _action_cli

WRITES (node attributes)
  _last_input; _btn_prev and _btn_at (set items of the dicts); _in_pair
  (discards from it)

CALLS
  _log (the node's event logger), _profile (ProfilesMixin), _toggle_arm
  (ArmingMixin), _cycle_space and _change_speed (SettingsMixin)
"""

import time

from std_msgs.msg import String

from barc_interfaces.msg import EventLog
from barc_interfaces.srv import TriggerAction
from barc_gamepad_driver.layouts import key_name


# What works with the pad DISARMED: everything that moves neither the arm nor
# the tool. Arming exists so that a pad knocked or picked up cannot move
# anything; saving a point, walking the points or the steps, switching the
# jog space or the speed, setting a zero, pausing or stopping a routine and
# clearing an alarm move nothing, and making them wait for arming only costs
# the operator a press. An ALLOW list, not a block list: an action bound in a
# profile needs arming until it is put here on purpose. The emergency
# stop is here too.
ALLOWED_DISARMED = {
    "estop",
    "point_save", "point_prev", "point_next",
    "teach_save", "teach_cursor_prev", "teach_cursor_next",
    "work_space_prev", "work_space_next", "set_zero",
    "space_next", "speed_up", "speed_down",
    "pause", "stop", "clear_alarm",
}

# WHAT THE PAD ASKS OF THE INTERFACE, not of the system. The points of the
# Goals box live in the interface -- they are its session's -- so saving one,
# walking them and going to one are the interface's own buttons, and these
# actions press them: they travel on ~/ui_request, the interface does what its
# button does, and whatever moves the arm goes through the door from there.
# With no interface open they have nothing to press, and say so.
GUI_ACTIONS = {"point_save", "point_prev", "point_next", "point_go"}


class ButtonsMixin:
    """Button presses: edges, pairs, arming checks, and where each action is sent."""

    # ---- Presses: edges, pairs, debounce, arming check ----
    def _edge_shared(self, control: str, down: bool):
        """A control that is also half of a pair: it acts on the way UP.

        Pressed, it waits: the other half may be about to land. Let go without
        the pair having been made, it is a press of its own.
        """
        was = self._btn_prev.get(control, False)
        self._btn_prev[control] = down
        if down and not was:
            self._in_pair.discard(control)
        elif was and not down and control not in self._in_pair:
            self._press(control)

    def _edge(self, control: str, down: bool):
        """A press, once: act on the rising edge, debounced, if the profile binds it."""
        was = self._btn_prev.get(control, False)
        self._btn_prev[control] = down
        if not down or was:
            return
        self._press(control)

    def _press(self, control: str):
        """One press of a control: debounced, and done if the profile binds it."""
        now = time.monotonic()
        if now - self._btn_at.get(control, 0.0) < self._debounce:
            return
        self._btn_at[control] = now

        if control == self._arm_button:
            self._toggle_arm()
            return

        binding = self._profile().get(control)
        if not binding:
            return
        action = binding.get("action", "")

        # Arming guards MOTION: what moves the arm or the tool needs it, and
        # said so when it is pressed disarmed, since a key that does nothing
        # without a word cannot be told from a dead pad. What does not move
        # anything works either way (ALLOWED_DISARMED), the stop above all.
        if not self._armed and action not in ALLOWED_DISARMED:
            self._log(EventLog.LEVEL_WARN,
                      f"'{binding.get('label', action)}' moves the arm: arm the pad "
                      f"first ({key_name(self._layout, self._arm_button)})")
            return

        self._last_input = now

        # Three of them never leave this node: the jog space, the step scale
        # and how fast the sticks move are properties of THIS pad, not of the
        # arm. A GUI jogging at the same time has its own, and asking the system
        # to hold one shared value would make two interfaces fight over a
        # setting neither of them owns.
        if action == "space_next":
            self._cycle_space()
        elif action == "speed_up":
            self._change_speed(+1)
        elif action == "speed_down":
            self._change_speed(-1)
        elif action in GUI_ACTIONS:
            self._ask_interface(action, binding.get("label", action))
        else:
            self._ask(action, binding.get("argument", ""))

    # ---- Asking the interface ----
    def _ask_interface(self, action: str, label: str):
        """Press one of the interface's own buttons (GUI_ACTIONS).

        The interface is the only reader of ~/ui_request. With none, the
        button has nothing to press, and it says so every time: a key that
        does nothing without a word is what an operator cannot tell from a
        dead pad.
        """
        if self._ui_pub.get_subscription_count() == 0:
            self._log(EventLog.LEVEL_WARN,
                      f"'{label}' needs the interface, and it is not open")
            return
        msg = String()
        msg.data = action
        self._ui_pub.publish(msg)

    # ---- Asking, through the door ----
    def _ask(self, action: str, argument: str = "", quiet: bool = False):
        """Send one action to input_router and forget it.

        Not awaited: this runs in a joy callback at pad rate, and blocking on a
        round trip would stall the next frame of input. The refusal comes back
        on a callback and goes to the event log, so a button that did nothing
        says why -- which is the whole difference between not awaiting a result
        and not reading one. `quiet` keeps a refusal off the log, for what
        the pad asks by itself rather than at a press (_brake).
        """
        if not self._action_cli.service_is_ready():
            if not quiet:
                self._log(EventLog.LEVEL_WARN, "input_router is not answering")
            return

        req = TriggerAction.Request()
        req.action = action
        req.argument = argument

        def done(fut):
            res = fut.result()
            if res is not None and not res.success and not quiet:
                self._log(EventLog.LEVEL_WARN,
                          f"{action} refused: {res.message}" if res.message
                          else f"{action}: refused")

        self._action_cli.call_async(req).add_done_callback(done)
