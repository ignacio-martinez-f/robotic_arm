# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The stop latch and its two sources: the button, ~/estop, the silent stops
and the release.

READS   _latched _estop_hw _enabled _log _estop_sw _alarm_cause _armed_at_stop
        _rearm_due _status _readiness
WRITES  _latched _base _status _estop_sw _armed_at_stop _estop_hw _rearm_due
        _readiness
CALLS   _drives_off (DrivesMixin) _transition_explained (SystemStateMixin)
        _publish_state (SystemStateMixin) _link_blocks_motion (LinkMixin)
        _blocking (AlarmsMixin) _no_port (LinkMixin) _disconnected (LinkMixin)
        _clear_alarm_fields (AlarmsMixin) _real_arm (LinkMixin)
"""

from std_msgs.msg import Bool

from barc_interfaces.msg import SystemState, EventLog

from .names import ALARM_NAMES


# arm_interfaces/ExecStatus' silent stop sources, as /arm_readiness carries them.
STOP_HOST_SILENT = 4
STOP_CAN_SILENT = 8
STOP_FOLLOWING = 16


class EstopMixin:
    """The emergency stop latch and how it is set and released."""

    # ---- The latch ----
    def _estop_latched(self):
        """Whether the stop is latched, from the button or from ~/estop."""
        return self._latched

    def _enter_estop(self, reason: str):
        """Latch the stop, with `reason` as the status text.

        Called by ~/estop, ~/set_mode, a link lost mid-motion and a silent
        stop. Cuts the drives, drops the base state to IDLE and logs the
        reason once, when the stop was not latched already.
        """
        already = self._estop_latched()
        # With the button down the stop is the button's: a virtual stop adds
        # nothing, and must not outlive the button's release.
        if not self._estop_hw:
            self._estop_sw = True
        if not self._latched:
            self._armed_at_stop = self._enabled
        self._latched = True
        # The stop cuts the drives (not all of them: which is the firmware's)
        # and the arm may move meanwhile. Released, it stays DISABLED; arming
        # it again is the rearm, whose HOME is the first: from wherever it is,
        # without the soft limits (_srv_rearm, _srv_enable).
        self._drives_off()
        # Drop the base state too: whatever session was open does not survive a
        # stop, for the same reason rearming does not resume one.
        self._base = SystemState.MODE_IDLE
        self._status = reason
        self._transition_explained()
        self._publish_state()
        if not already:
            self._log(EventLog.LEVEL_ERROR, f"ESTOP: {reason}")

    # ---- The button: /estop_button ----
    def _on_estop_button(self, msg: Bool):
        """Mirror the physical button. This node observes it, it never sets it.

        By the time this arrives the arm has already stopped: the button is wired
        to the firmware and resolved there, without ROS, precisely so that the
        stop does not depend on the health of the software it is stopping. What
        happens here is bookkeeping -- the state catches up with a machine that
        is already safe.
        """
        if msg.data == self._estop_hw:
            return
        self._estop_hw = msg.data
        if msg.data:
            if not self._latched:
                self._armed_at_stop = self._enabled
            self._latched = True
            # The button takes command: a virtual stop already latched follows
            # it, so releasing the button releases the whole stop.
            # system_watchdog sees estop_sw fall and releases the host's stop
            # in the firmware, which the button still holds.
            self._estop_sw = False
            self._drives_off()
            self._base = SystemState.MODE_IDLE
            self._status = "physical emergency stop"
            self._transition_explained()
            self._publish_state()
            self._log(EventLog.LEVEL_ERROR,
                      "physical ESTOP: the button is pressed")
        elif self._latched and not self._estop_sw:
            # Released, the button releases the stop it holds (the virtual one
            # follows it): the arm stays DISABLED, J2, J3 and J5 holding it, and
            # nothing restarts -- arming it again, the rearm, is the operator's
            # own act, with the arming's check and its first HOME.
            self._release_stop("button released")
        else:
            # A virtual stop latched after the button was released again, or
            # no stop at all: the button had nothing of its own to release.
            self._publish_state()

    # ---- The virtual stop and its release: ~/estop, ~/rearm ----
    def _srv_estop(self, req, res):
        """~/estop: latch the virtual stop."""
        self._enter_estop("emergency stop requested")
        res.success, res.message = True, "estop engaged"
        return res

    def _srv_rearm(self, req, res):
        """~/rearm: release the stop, leaving the arm DISABLED.

        Refused with a blocking alarm (an encoder mismatch is cleared by the
        release), with no link, or while the physical button is down: then
        only the virtual source is cleared.
        """
        # Rearming is for estops. An alarm has its own exit, so that clearing a
        # detected fault is never something that happens by reflex on the way
        # out of a stop.
        #
        # A NOTICE does not count, and the difference is not academic: an
        # optional node going away raises one, so testing for any alarm at all
        # would leave an operator who closed a window and then pressed the
        # stop with an arm that cannot be rearmed until somebody clears a
        # notice about a window shut on purpose. A severity that restricts
        # nothing must not restrict this either. `_permissions()` reads it the
        # same way; this is the same question asked in the same words.
        #
        # Except one: a joint that did not follow its order. That alarm comes
        # from the stop itself (the firmware's silent stop, STOP_FOLLOWING),
        # the firmware forgets the joint when the stop is released, and so the
        # release is what clears it. Refusing the release until the alarm is
        # cleared would loop: the firmware raises it again every few seconds
        # while the stop stays latched.
        mismatch = self._alarm_cause == SystemState.ALARM_ENCODER_MISMATCH
        if self._blocking() and not mismatch:
            res.success = False
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "use clear_alarm")
            return res

        # Rearming asserts that the arm is fit to move, and without a link it
        # cannot be seen. The latched stop stays underneath and is rearmed on
        # reconnecting, which is what status_message says meanwhile.
        if self._no_port() or self._disconnected():
            res.success = False
            res.message = "no link to the arm: cannot rearm"
            return res

        if not self._estop_latched():
            res.success, res.message = True, "nothing to rearm"
            return res

        # THE asymmetry, and the reason the two sources cannot clash: this
        # releases the software latch and nothing else. A physical button is
        # released by hand, and a screen that claimed otherwise would report a
        # ready machine with the mushroom still down.
        if self._estop_hw:
            self._estop_sw = False        # the software source does clear
            self._publish_state()
            res.success = False
            res.message = ("the physical stop is still engaged: release the "
                           "emergency button on the arm")
            return res

        blocked = self._link_blocks_motion()
        if blocked:
            res.success, res.message = False, f"cannot rearm: {blocked}"
            return res

        if mismatch:
            self._clear_alarm_fields()
            self._log(EventLog.LEVEL_WARN, "alarm cleared with the stop's release (encoder mismatch)")
        self._release_stop("stop released")
        res.success, res.message = True, "stop released; DISABLED"
        return res

    def _release_stop(self, what):
        """Release the latched stop: the arm stays DISABLED.

        Called by ~/rearm (the virtual stop's release) and by the physical
        button's release. Clears the latch and drops the base state to IDLE,
        never back into a session that was open: resuming has to be a
        deliberate act.
        """
        self._estop_sw = False
        self._latched = False
        self._base = SystemState.MODE_IDLE
        # Released, the arm stays DISABLED: the stop cut every driver but J2,
        # J3 and J5, which keep holding it, and where it is now is anybody's
        # guess. Arming it again is a step of its own,
        # the rearm, which is the first arming's protocol: the check, every
        # driver on, the first HOME (~/enable). rearm_due only tells the
        # interface to call it Rearm.
        self._rearm_due = self._armed_at_stop
        self._armed_at_stop = False
        self._status = (f"{what}, DISABLED: rearm to work" if self._rearm_due
                        else f"{what}, DISABLED")
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, self._status)

    # ---- Silent stops: /arm_readiness ----
    def _on_readiness(self, msg):
        """Follow /arm_readiness from arm_control.

        Keeps the last message, which gates arming, and latches the stop when
        a silent stop source (host, CAN bus, following) appears on a real arm.
        """
        before = self._readiness.stop if self._readiness is not None else 0
        self._readiness = msg
        # A silent stop: the firmware lost the host or the CAN bus to its node
        # for 3 s and stopped, cutting no driver -- a loss of information, not
        # a physical risk. It follows a stop's sequence all the same: latched
        # here, released (the GUI's "Release stop"), and the rearm's check is
        # what makes sure every subsystem, the CAN bus included, is back.
        new = msg.stop & ~before & (STOP_HOST_SILENT | STOP_CAN_SILENT | STOP_FOLLOWING)
        if new and self._real_arm():
            if new & STOP_FOLLOWING:
                # Which joint: ArmFault FAULT_FOLLOWING, in the watchdog's alarm.
                self._enter_estop("silent stop: a joint does not follow its order")
            else:
                what = ("the CAN bus to the encoders' node" if new & STOP_CAN_SILENT
                        else "the host")
                self._enter_estop(f"silent stop: the arm lost {what} for 3 s")
