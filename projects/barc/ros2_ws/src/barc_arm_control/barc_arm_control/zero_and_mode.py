# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The encoder's zero and the control mode, answered by the firmware in EncoderState.

ONE RESPONSIBILITY
  The two requests the firmware answers through EncoderState: set one
  encoder's zero (~/zero_joint) and set each joint open or closed loop
  (~/set_control_mode). Each is sent with a new seq, waits for the EncoderState
  that reports that seq, and answers the caller with the firmware's result or
  with a timeout. The EncoderState relay to /arm_encoders lives here too,
  because it is what carries the answers.

WHY A PARTIAL CLASS
  ZeroModeMixin is part of ArmControl, not an object of its own: it needs the
  firmware's identity, the status and the goals on the arm to judge whether
  the arm may take the request, all through the node's state. It has no
  constructor; ArmControl creates every attribute. The two services wait with
  `await`, so the wiring puts them in a reentrant callback group of their own.

WHAT LANDS HERE FROM THE WIRING
  <firmware_node>/encoders            _on_encoders
  ~/zero_joint service                _srv_zero_joint
  ~/set_control_mode service          _srv_set_control_mode

NODE ATTRIBUTES IT READS
  _info                               who the firmware is (FirmwareInfo)
  _armed                              whether BARC's arming holds
  _status, _status_at,
  _status_timeout                     the firmware's last ExecStatus and when
  _run, _waiting                      the goals on the arm
  _encoders                           whether the firmware reports its encoders
  _zero_pub, _mode_pub,
  _encoders_pub                       publishers it calls
  _log, create_timer(),
  destroy_timer()                     event log and the node's timers

NODE ATTRIBUTES IT WRITES
  _encoders                           the last EncoderState
  _zero_seq, _zero_waiting            seq of the zero orders, and those waiting
  _mode_seq, _mode_waiting            the same for the control mode
"""

import time

from rclpy.task import Future

from arm_interfaces.msg import ControlMode, Drives, EncoderState, ZeroJoint

from barc_interfaces.msg import EventLog

from barc_arm_control import readiness
from barc_arm_control.contract import BUSY, ID_MAX

# How long a ZeroJoint may take to come back in EncoderState [s]. Past it the
# service answers that the arm did not answer.
ZERO_TIMEOUT = 3.0
# What each ZeroJoint result in EncoderState means, for the operator.
ZERO_RESULT = {
    EncoderState.ZERO_DONE: "set and saved",
    # The board obeys and reports: whether the arm is armed is BARC's to
    # decide, so this code means the arm is not at rest.
    EncoderState.ZERO_REFUSED_ARMED: "refused: the arm is moving",
    EncoderState.ZERO_REFUSED_ENCODER: "refused: that encoder is not reading",
    EncoderState.ZERO_REFUSED_CAN: "refused: the CAN bus to the encoders' node is down",
    EncoderState.ZERO_REFUSED_JOINT: "refused: no such joint",
}
# How long a ControlMode may take to come back in EncoderState [s]: the
# firmware writes its flash before it answers, and EncoderState comes at 5 Hz
# and at once on a change.
MODE_TIMEOUT = 3.0
# What each ControlMode refusal in EncoderState means, for the operator.
MODE_REFUSED = {
    EncoderState.MODE_REFUSED_ARMED: "the arm is moving",
    EncoderState.MODE_REFUSED_FLASH: "the board could not write its flash",
}


def mode_words(mask):
    """A closed-loop mask in words, for the operator.

    'every joint open loop', 'every joint closed loop', or the two lists:
    'closed loop J1, J2, J3, J5; open loop J4, J6'.
    """
    mask &= Drives.DRIVES_ALL
    if mask == 0:
        return "every joint open loop"
    if mask == Drives.DRIVES_ALL:
        return "every joint closed loop"
    closed = readiness.driver_words(mask)
    opened = readiness.driver_words(~mask & Drives.DRIVES_ALL)
    return f"closed loop {closed}; open loop {opened}"


class ZeroModeMixin:
    """The zero and control mode requests: see the module docstring."""

    # ---- The answers: EncoderState from the firmware ----
    def _on_encoders(self, msg):
        """Relay the EncoderState to /arm_encoders and wake the request it answers.

        Called for every EncoderState (5 Hz, and at once on a change). It
        completes the zero or the control mode waiting for the seq it reports.
        """
        self._encoders = msg
        self._encoders_pub.publish(msg)
        waiting = self._zero_waiting.pop(msg.zero_seq, None)
        if waiting is not None and not waiting[0].done():
            waiting[0].set_result(msg.zero_result)
        waiting = self._mode_waiting.pop(msg.mode_seq, None)
        if waiting is not None and not waiting[0].done():
            waiting[0].set_result(msg.mode_result)

    # ---- The zero of one encoder ----
    async def _srv_zero_joint(self, req, res):
        """Set one encoder's zero (the GUI asked "are you sure?" first).

        Sent as ZeroJoint with a new seq; answered when the firmware reports
        that seq in EncoderState, or after ZERO_TIMEOUT.
        """
        joint = int(req.joint)
        if not 1 <= joint <= readiness.JOINTS:
            res.success, res.message = False, f"no joint {joint}: 1 to {readiness.JOINTS}"
            return res
        # BARC's rule: at rest, armed or not -- the zeros are set with the
        # arm holding the posture, jogged there. Only refused while it moves
        # (the board refuses then too, and takes its step counts to the new
        # reading once the joint reads again).
        if self._moving():
            res.success = False
            res.message = f"J{joint} zero refused: the arm is moving, wait until it is still"
            self._log(EventLog.LEVEL_WARN, res.message)
            return res
        self._zero_seq = (self._zero_seq + 1) & ID_MAX
        seq = self._zero_seq
        future = Future()
        self._zero_waiting[seq] = (future, joint)
        self._zero_pub.publish(ZeroJoint(joint=joint, seq=seq))

        def expire():
            timer.cancel()
            if not future.done():
                self._zero_waiting.pop(seq, None)
                future.set_result(None)
        timer = self.create_timer(ZERO_TIMEOUT, expire)
        result = await future
        timer.cancel()
        self.destroy_timer(timer)
        if result is None:
            res.success = False
            res.message = f"J{joint} zero: the arm did not answer in {ZERO_TIMEOUT:.0f} s"
        else:
            res.success = result == EncoderState.ZERO_DONE
            res.message = f"J{joint} zero " + ZERO_RESULT.get(result, f"result {result}")
        self._log(EventLog.LEVEL_INFO if res.success else EventLog.LEVEL_WARN, res.message)
        return res

    # ---- The control mode of the joints ----
    def _mode_refused(self):
        """Why a ControlMode cannot go out now, in words, or None if it can.

        BARC's rule: not while the arm
        is armed -- BARC's arming, SetDrives.armed, not the drivers' mask: all
        six on by hand is not armed -- nor while it moves, and never to a
        firmware that has not said who it is, speaks another contract or has
        not reported its encoders. The board obeys, and refuses only what it
        physically cannot do (moving, the flash).
        """
        if self._info is None:
            return "the arm's firmware has not said who it is (no FirmwareInfo)"
        if self._info.contract_version != readiness.CONTRACT_VERSION:
            return (f"the arm's firmware speaks contract {self._info.contract_version}, "
                    f"this BARC speaks {readiness.CONTRACT_VERSION}: flash a matching "
                    "firmware")
        if self._encoders is None:
            return "the arm has not reported its encoders yet"
        fresh = (self._status is not None
                 and time.monotonic() - self._status_at <= self._status_timeout)
        if self._armed:
            return "the arm is armed, disarm it first"
        if self._moving(fresh):
            return "the arm is moving: wait until it is still"
        return None

    # ---- Whether the arm is moving (both requests ask) ----
    def _moving(self, fresh=None):
        """A trajectory of ours running or waiting, or the board busy with one."""
        if fresh is None:
            fresh = (self._status is not None
                     and time.monotonic() - self._status_at <= self._status_timeout)
        return self._run is not None or self._waiting is not None or (
            fresh and self._status.state in BUSY)

    async def _srv_set_control_mode(self, req, res):
        """Each joint open or closed loop (contract 3), saved in the board.

        Sent as ControlMode with a new seq, unless refused here first;
        answered when the firmware reports that seq in EncoderState, or
        after MODE_TIMEOUT.
        """
        mask = int(req.closed_mask) & Drives.DRIVES_ALL
        why = self._mode_refused()
        if why is not None:
            res.success, res.message = False, f"control mode refused: {why}"
            self._log(EventLog.LEVEL_WARN, res.message)
            return res
        self._mode_seq = (self._mode_seq + 1) & ID_MAX
        seq = self._mode_seq
        future = Future()
        self._mode_waiting[seq] = (future, mask)
        self._mode_pub.publish(ControlMode(closed_mask=mask, seq=seq))

        def expire():
            timer.cancel()
            if not future.done():
                self._mode_waiting.pop(seq, None)
                future.set_result(None)
        timer = self.create_timer(MODE_TIMEOUT, expire)
        result = await future
        timer.cancel()
        self.destroy_timer(timer)
        if result is None:
            res.success = False
            res.message = f"control mode: the arm did not answer in {MODE_TIMEOUT:.0f} s"
        elif result == EncoderState.MODE_DONE:
            res.success = True
            res.message = f"control mode saved: {mode_words(mask)}"
        else:
            res.success = False
            res.message = "control mode refused: " + MODE_REFUSED.get(
                result, f"result {result}")
        self._log(EventLog.LEVEL_INFO if res.success else EventLog.LEVEL_WARN, res.message)
        return res
