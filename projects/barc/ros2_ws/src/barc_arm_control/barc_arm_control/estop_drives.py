# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The host's emergency stop and the drives order on their way to the firmware.

ONE RESPONSIBILITY
  Forward what system_watchdog orders (the stop, the drivers on) to the
  firmware with a seq the firmware can order by, repeat it while it holds,
  say in words who holds the arm stopped, and write a line to the event log
  when the arm's own stop or drives change. It decides nothing.

WHY A PARTIAL CLASS
  EstopDrivesMixin is part of ArmControl, not an object of its own: the stop
  and the drives are read by the trajectory block (a stop ends the goals) and
  by the readiness and the zero blocks, all through the node's state. It has
  no constructor; ArmControl creates every attribute.

WHAT LANDS HERE FROM THE WIRING
  ~/estop service                     _srv_estop
  ~/set_drives service                _srv_set_drives
  estop_repeat timer                  _repeat_estop
  _on_status                          _note_arm_stop

NODE ATTRIBUTES IT READS
  _estop, _estop_seq                  the host's stop and the seq of its order
  _drives, _drives_seq                the drives as last ordered, and its seq
  _status, _status_at,
  _status_timeout                     the firmware's last ExecStatus and when
  _firmware                           the firmware node's name, for the lines
  _estop_pub, _drives_pub             publishers to the firmware
  _log, get_logger()                  event log and the node's logger

NODE ATTRIBUTES IT WRITES
  _estop, _estop_seq                  engaged or released, and the new seq
  _drives, _drives_seq                the ordered mask, and the new seq
  _armed                              whether BARC's arming holds the drives on
  _arm_stop                           (stop, drives) of the last status

CALLS INTO OTHER BLOCKS
  TrajectoryMixin._pump               so a stop ends the goals at once
  Used by TrajectoryMixin: _stop_why (is the arm stopped, and by whom).
"""

import time

from arm_interfaces.msg import Drives, Estop, ExecStatus

from barc_interfaces.msg import EventLog

from barc_arm_control import readiness
from barc_arm_control.contract import ID_MAX


class EstopDrivesMixin:
    """The host's stop and drives forwarding: see the module docstring."""

    # ---- Orders from system_watchdog: the stop and the drives ----
    def _srv_estop(self, req, res):
        """Engage (true) or release (false) the host's stop on the arm.

        Forwarded, never decided here: system_watchdog calls it from
        mode_manager's estop_sw. A new order gets a new seq; engaging a stop
        that already holds sends it again with the same one. A release is
        always sent, also with no stop held here: a stop left in the firmware
        by an earlier run of this node goes with the next rearm.
        """
        engage = bool(req.data)
        if engage != self._estop or not engage:
            # Above the last one, and never below the wall clock in seconds:
            # a restarted node starts above every seq the one before it sent,
            # unless that one sent more than one order a second.
            self._estop_seq = max(self._estop_seq + 1, int(time.time())) & ID_MAX
        self._estop = engage
        self._send_estop()
        what = "stop" if engage else "stop release"
        self.get_logger().info(f"{what} sent to {self._firmware} (seq {self._estop_seq})")
        # The goals end now, not when the firmware reports the stop.
        self._pump()
        res.success = True
        res.message = f"{what} sent to {self._firmware}"
        return res

    def _srv_set_drives(self, req, res):
        """Which drivers are on (a mask): the power-on protocol, and one by hand.

        Forwarded, never decided here, like the stop: system_watchdog calls it
        from mode_manager's SystemState.drives (63 armed, 0 disarmed, another
        mask after a driver changed by hand). A new order gets a new seq; the
        same order again is sent with the same one. It answers at once; what
        the arm did about it comes back in ExecStatus.drives (logged on a
        change) and, when it refused, ExecStatus.checks_failed says why
        (/arm_readiness).
        """
        mask = int(req.mask) & Drives.DRIVES_ALL
        self._armed = bool(req.armed)
        if mask != self._drives:
            self._drives_seq = max(self._drives_seq + 1, int(time.time())) & ID_MAX
        self._drives = mask
        self._send_drives()
        what = f"drives {readiness.driver_words(mask)} on" if mask else "drives off"
        self.get_logger().info(f"{what} sent to {self._firmware} (seq {self._drives_seq})")
        res.success = True
        res.message = f"{what} sent to {self._firmware}"
        return res

    # ---- Sending and repeating the orders ----
    def _send_drives(self):
        """Publish the drives order as last given, with its seq."""
        self._drives_pub.publish(Drives(mask=self._drives, seq=self._drives_seq))

    def _repeat_estop(self):
        """Send the stop and the drives again while they hold.

        Called by the estop_repeat timer. The firmware keeps neither across a
        session that is rebuilt, and treats a silent host as a stop of its own.
        """
        if self._estop:
            self._send_estop()
        # The last order again, the same seq: the firmware only confirms it
        # (DRIVES_REPEATED, nothing changes) and hears the host. Also while
        # the ARM reports a driver on that the host did not order -- J2, J3 and J5
        # holding after a stop, the host's order NONE: without it, 3 s after
        # the stop's release the firmware would find the host silent with J2,
        # J3 and J5 on, and stop again (STOP_HOST_SILENT).
        arm_on = self._status is not None and self._status.drives != Drives.DRIVES_NONE
        if self._drives != Drives.DRIVES_NONE or arm_on:
            self._send_drives()

    def _send_estop(self):
        """Publish the host's stop (engaged or released) as last ordered, with its seq."""
        self._estop_pub.publish(Estop(engage=self._estop, seq=self._estop_seq))

    # ---- Who holds the arm stopped, and what the arm reports ----
    def _stop_why(self, now):
        """Who holds the arm stopped, in words, or None if nobody does.

        The host's own order counts from the moment it is given; the
        firmware's word only while its status is fresh: a silent link is
        reported as silence, not as a stop.
        """
        stop = ExecStatus.STOP_HOST if self._estop else ExecStatus.STOP_NONE
        if self._status is not None and now - self._status_at <= self._status_timeout:
            stop |= self._status.stop
        if stop == ExecStatus.STOP_NONE:
            return None
        return readiness.stop_words(stop)

    def _note_arm_stop(self, st):
        """A line when the arm's stop or its drives change, as it reports them."""
        before = self._arm_stop or (ExecStatus.STOP_NONE, Drives.DRIVES_ALL)
        self._arm_stop = (st.stop, st.drives)
        if st.stop != before[0]:
            if st.stop == ExecStatus.STOP_NONE:
                self._log(EventLog.LEVEL_INFO, "the arm's stop is released")
            else:
                self._log(EventLog.LEVEL_WARN,
                          f"the arm is stopped ({readiness.stop_words(st.stop)})")
        if st.drives != before[1]:
            on = readiness.driver_words(st.drives)
            if st.drives == Drives.DRIVES_ALL:
                self._log(EventLog.LEVEL_INFO, "the arm's drives are energised")
            elif st.drives == Drives.DRIVES_NONE:
                self._log(EventLog.LEVEL_WARN, "the arm's drives are de-energised")
            else:
                self._log(EventLog.LEVEL_WARN, f"the arm's drivers energised: {on} only")
