# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The orders to the arm: emergency stop, drives, the power cut's release, and
retrying a stop the arm has not confirmed.

READS   _estop_commanded _power_cut _power_cut_seen _drives_commanded
        _arm_estop_pending _arm_estop_cli _arm_drives_cli _log
WRITES  _state _estop_commanded _power_cut _power_cut_seen
        _drives_commanded _arm_estop_pending
CALLS   _real_port (SeamsMixin)
"""

import threading

from std_srvs.srv import SetBool

from barc_interfaces.msg import EventLog, SystemState
from barc_interfaces.srv import SetDrives


# How long arm_control may take to answer an order of the emergency stop [s].
# It answers as soon as the order has gone out towards the firmware, in
# milliseconds; a second without an answer is a node that is not there or not
# turning, and saying so then beats waiting on it.
ARM_ESTOP_TIMEOUT = 1.0
# Every driver on (arm_interfaces/Drives.DRIVES_ALL): the arming, or all six on
# by hand with the arm DISABLED. Only for the log's words: armed is
# mode_manager's state (SystemState.drives_enabled), not this mask.
ALL_DRIVERS = 63


class ArmBridgeMixin:
    """The orders sent to the arm through arm_control."""

    # ---- Following mode_manager's state ----
    def _on_state(self, msg: SystemState):
        """Callback of /system_state: order the stop and drives it shows.

        Called on every state mode_manager publishes.
        """
        self._state = msg
        cut_over = self._follow_power_cut(msg)
        # The other half of the estop protocol: a virtual stop is COMMANDED by
        # watching estop_sw here, not by a service call. Going through the
        # state topic is what keeps the hardware and the reported state from
        # disagreeing -- if the GUI could de-energise the arm without
        # mode_manager knowing, the two would drift apart in the one
        # situation where they must not.
        if msg.estop_sw != self._estop_commanded:
            self._estop_commanded = msg.estop_sw
            # Rearming does not undo a power cut whose alarm still stands.
            if msg.estop_sw or not self._power_cut:
                self._command_arm_estop(msg.estop_sw)
        elif cut_over and not msg.estop_sw:
            self._command_arm_estop(False)
        # The drives, the same way: commanded by watching the drivers ordered
        # on (SystemState.drives: all when armed, none when disarmed, another
        # mask after one changed by hand, all six too) and whether that is the
        # arming (drives_enabled: energised is not armed). Off by a stop needs
        # no order of its own (the stop cuts them), but it is sent all the
        # same, so the firmware keeps them off after the release.
        drives = (msg.drives, bool(msg.drives_enabled))
        if drives != self._drives_commanded:
            self._drives_commanded = drives
            self._command_arm_drives(*drives)

    def _follow_power_cut(self, msg):
        """Whether the power cut of a DEENERGISE alarm has just ended.

        It ends when mode_manager stops showing the alarm (cleared, or dropped
        with the port) after having shown it, or on a rearm. Having shown it
        first matters: a state published before mode_manager took the alarm
        would otherwise release the arm right after cutting it.
        """
        if not self._power_cut:
            return False
        if msg.alarm_severity == SystemState.SEVERITY_DEENERGISE:
            self._power_cut_seen = True
            return False
        rearmed = self._estop_commanded and not msg.estop_sw
        if not (self._power_cut_seen or rearmed):
            return False
        self._power_cut = self._power_cut_seen = False
        return True

    def _arm_stop_wanted(self):
        """Whether the arm should be held stopped: estop_sw, or a power cut."""
        return self._estop_commanded or self._power_cut

    # ---- The emergency stop ----
    def _retry_arm_estop(self):
        """Send again a STOP the arm has not confirmed, once it can be.

        An arm_control that is not there -- not started yet on a port just
        opened, or restarting -- starts with no stop of its own, so its
        absence is enough to send the stop again when it comes back.
        """
        if not (self._real_port() and self._arm_stop_wanted()):
            self._arm_estop_pending = False
            return
        if not self._arm_estop_cli.service_is_ready():
            self._arm_estop_pending = True
            return
        if self._arm_estop_pending:
            self._arm_estop_pending = False
            self._command_arm_estop(True, again=True)

    # ------------------------------------------------------------------
    # The bridge to the arm
    # ------------------------------------------------------------------
    def _command_arm_estop(self, engage: bool, again=False):
        """Tell the arm to de-energise and stop, or release it.

        THE SEAM. On the real arm the order has to reach the firmware, which
        does what the physical button does in hardware: brake every joint at
        its maximum deceleration (not along the path), empty its ring, cut
        the drivers but J2, J3 and J5, and stay stopped until released.
        Over USB and WiFi it goes through arm_control's ~/estop, because
        arm_control is the only node that talks to the firmware; it sends the
        order as arm_interfaces/Estop and repeats it while it holds. In
        simulation there is nothing to send it to, so it is logged and no
        more.

        It never blocks: the call goes out with call_async, and the line is
        written when arm_control answers, or ARM_ESTOP_TIMEOUT later saying it
        did not. Unanswered, the MOTION still stops: motion_controller holds
        the arm on the estop edge, and mode_manager refuses every motion until
        the rearm. The power cut waits: _check sends the STOP again as soon as
        arm_control is there, for as long as the stop stands, and `again`
        keeps those retries quiet until one is answered. A release that goes
        unanswered leaves the arm stopped, and arm_control refuses every goal
        saying so until the next stop and rearm.

        The order says STOP. It does not say which joints to de-energise -- that
        is firmware policy and must never travel as a ROS message. J2, J3 and J5
        hold the arm against gravity, and a stale config that dropped them would
        turn a safety stop into a fall.
        """
        what = "STOP" if engage else "stop release"
        name = self._real_port()
        if not name:
            self._log(EventLog.LEVEL_WARN,
                      f"[sim] would be sent to the arm: {what} (no firmware "
                      "connected)")
            return
        if not self._arm_estop_cli.service_is_ready():
            self._arm_estop_unanswered(what, name, engage, again)
            return
        future = self._arm_estop_cli.call_async(SetBool.Request(data=engage))
        # The answer and the timeout race on different threads; the first one
        # writes the line and the other one stays quiet.
        claimed = threading.Lock()

        def answered(fut):
            if fut.cancelled() or not claimed.acquire(blocking=False):
                return
            res = fut.result()
            if res is None or not res.success:
                if engage:
                    self._arm_estop_pending = True
                if again:
                    return
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN,
                          f"{what} not sent to the arm over {name}: {why}")
            elif engage:
                self._log(EventLog.LEVEL_WARN, f"{what} sent to the arm over {name}")
            else:
                self._log(EventLog.LEVEL_INFO, f"{what} sent to the arm over {name}")

        def expired():
            if future.done() or not claimed.acquire(blocking=False):
                return
            self._arm_estop_cli.remove_pending_request(future)
            self._arm_estop_unanswered(what, name, engage, again)

        future.add_done_callback(answered)
        timer = threading.Timer(ARM_ESTOP_TIMEOUT, expired)
        timer.daemon = True
        timer.start()

    def _arm_estop_unanswered(self, what, name, engage, again=False):
        """Mark a STOP as pending and log that arm_control did not answer.

        Called when arm_control is absent or too slow. A quiet retry
        (`again`) marks the STOP but logs nothing.
        """
        if engage:
            self._arm_estop_pending = True
        if again:
            return
        if engage:
            then = "the motion is held through motion_controller"
        else:
            then = "the arm stays stopped: stop and rearm again"
        self._log(EventLog.LEVEL_WARN,
                  f"{what} not sent to the arm over {name}: arm_control did not "
                  f"answer; {then}")

    # ---- The drives ----
    def _command_arm_drives(self, mask: int, armed: bool = False):
        """Turn the arm's drivers on or off, as mode_manager's state says.

        The stop's seam (_command_arm_estop), for the power-on protocol and
        for one driver by hand: over USB and WiFi to arm_control's
        ~/set_drives, which sends arm_interfaces/Drives (a mask); in the
        simulator logged and no more. Not retried: a refusal or no answer is
        logged, and with the drives off the arm does not follow the HOME that
        comes next -- motion_controller's goal fails, saying so, and the
        operator disables and enables again.
        """
        if mask == ALL_DRIVERS and armed:
            what = "drives on"
        elif mask == ALL_DRIVERS:
            what = "every driver on by hand"
        elif mask == 0:
            what = "drives off"
        else:
            on = ", ".join(f"J{j + 1}" for j in range(6) if mask & (1 << j))
            what = f"drivers {on} on, the rest off"
        name = self._real_port()
        if not name:
            self._log(EventLog.LEVEL_INFO,
                      f"[sim] would be sent to the arm: {what} (no firmware connected)")
            return
        if not self._arm_drives_cli.service_is_ready():
            self._log(EventLog.LEVEL_WARN,
                      f"{what} not sent to the arm over {name}: arm_control is not "
                      "answering")
            return

        def answered(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN,
                          f"{what} not sent to the arm over {name}: {why}")
            else:
                self._log(EventLog.LEVEL_INFO, f"{what} sent to the arm over {name}")

        self._arm_drives_cli.call_async(
            SetDrives.Request(mask=mask, armed=armed)).add_done_callback(answered)
