# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Who the firmware is, the arm's readiness, and the tool and console relays.

ONE RESPONSIBILITY
  Know the firmware of the current session (FirmwareInfo), judge from it and
  from the status whether the arm may be armed and publish that as
  /arm_readiness, and carry the tool configuration and the console between
  the host's fixed topics (/arm_*) and the firmware's private ones.

WHY A PARTIAL CLASS
  FirmwareSessionMixin is part of ArmControl, not an object of its own: the
  firmware's identity and the readiness are read by the zero and control mode
  block and refreshed by every status, all through the node's state. It has
  no constructor; ArmControl creates every attribute.

WHAT LANDS HERE FROM THE WIRING
  <firmware_node>/firmware_info       _on_info
  0.5 s timer, and _on_status         _publish_readiness
  /arm_tool_config                    _on_tool_config
  /arm_console_in                     _on_console_in
  <firmware_node>/console_out         _on_console_out

NODE ATTRIBUTES IT READS
  _status, _status_at,
  _status_timeout                     the firmware's last ExecStatus and when
  _info                               who the firmware is (read by _publish_readiness)
  _tool_config                        the tool configuration to send again
  _readiness_pub, _tool_config_pub,
  _console_pub, _console_out_pub      publishers it calls
  _log, get_clock()                   event log and the node's clock

NODE ATTRIBUTES IT WRITES
  _info                               who the firmware is this session
  _readiness                          the readiness last published
  _tool_config                        the tool configuration last received
  _console_seq                        seq of the console lines sent
"""

import time

from arm_interfaces.msg import ConsoleLine
from std_msgs.msg import String

from barc_interfaces.msg import ArmReadiness, EventLog

from barc_arm_control import readiness
from barc_arm_control.contract import ID_MAX

# The firmware's own lines (ConsoleLine seq 0) that are warnings: the rest
# go to the event log as information.
FIRMWARE_WARN_WORDS = ("refused", "lost", "silent", "does not follow", "fault",
                       "critical", "high", "out of range", "pressed", "not accepted",
                       "incomplete", "not a valid", "cut")


class FirmwareSessionMixin:
    """The firmware session, readiness and relays: see the module docstring."""

    # ---- Who the firmware is, and the readiness ----
    def _on_info(self, msg):
        """A session opened: who the firmware is. What a new session needs."""
        self._info = msg
        words = readiness.firmware_words(msg)
        if msg.contract_version != readiness.CONTRACT_VERSION:
            self._log(EventLog.LEVEL_ERROR,
                      f"the arm's firmware is {words}; this BARC speaks contract "
                      f"{readiness.CONTRACT_VERSION}: it will not be armed")
        else:
            self._log(EventLog.LEVEL_INFO, f"the arm's firmware is {words}")
        # A firmware that rebooted knows nothing of the tool.
        if self._tool_config is not None:
            self._tool_config_pub.publish(self._tool_config)
        self._publish_readiness()

    def _publish_readiness(self):
        """/arm_readiness, latched, on every change of what it says."""
        fresh = (self._status is not None
                 and time.monotonic() - self._status_at <= self._status_timeout)
        ready, reason, checks = readiness.judge(self._info, self._status, fresh)
        msg = ArmReadiness()
        msg.firmware_known = self._info is not None
        msg.contract_expected = readiness.CONTRACT_VERSION
        if self._info is not None:
            msg.firmware = readiness.firmware_words(self._info)
            msg.contract_version = self._info.contract_version
            msg.contract_ok = self._info.contract_version == readiness.CONTRACT_VERSION
        msg.checks_failed = checks
        msg.drives = self._status.drives if (fresh and self._status is not None) else 0
        msg.stop = self._status.stop if (fresh and self._status is not None) else 0
        msg.ready = ready
        msg.reason = reason
        key = (msg.firmware_known, msg.contract_ok, msg.firmware, tuple(checks),
               msg.drives, msg.stop, ready, reason)
        if key == self._readiness:
            return
        self._readiness = key
        msg.header.stamp = self.get_clock().now().to_msg()
        self._readiness_pub.publish(msg)

    # ---- Relay: the tool's configuration ----
    def _on_tool_config(self, msg):
        """tool_manager's configuration of the ports: to the firmware, and kept."""
        self._tool_config = msg
        self._tool_config_pub.publish(msg)

    # ---- Relay: the console ----
    def _on_console_in(self, msg):
        """A console command (/arm_console_in) as one ConsoleLine, cut to its size."""
        data = msg.data.encode("ascii", "replace")[:ConsoleLine.MAX_LENGTH]
        self._console_seq = (self._console_seq + 1) & ID_MAX
        line = ConsoleLine(seq=self._console_seq, length=len(data))
        line.text = list(data) + [0] * (ConsoleLine.MAX_LENGTH - len(data))
        self._console_pub.publish(line)

    def _on_console_out(self, msg):
        """Pass a console line to /arm_console_out; the firmware's own go to the event log.

        Called for every line the firmware prints. A line with seq 0 is one
        nobody asked for, so it is also written to the event log.
        """
        n = min(int(msg.length), ConsoleLine.MAX_LENGTH)
        text = bytes(msg.text[:n]).decode("ascii", "replace")
        self._console_out_pub.publish(String(data=text))
        if msg.seq == 0:
            # The firmware speaking on its own: what the node did or saw,
            # the CAN link, the stops it made.
            level = (EventLog.LEVEL_WARN if any(w in text for w in FIRMWARE_WARN_WORDS)
                     else EventLog.LEVEL_INFO)
            self._log(level, text)
