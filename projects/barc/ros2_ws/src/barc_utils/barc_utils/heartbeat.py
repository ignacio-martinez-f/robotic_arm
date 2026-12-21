# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The heartbeat every node in this system publishes.

Usage::

    from barc_utils.heartbeat import Heartbeat

    self._hb = Heartbeat(self)                  # in __init__, after the name
    self._hb.degraded("no /joint_states")       # when something is wrong
    self._hb.ok()                               # when it is not

WHY
  Shared rather than copied because copies drift, and a drifted heartbeat is a
  watchdog that trusts the wrong thing: a node whose period quietly grew past
  the timeout looks dead, and one whose timer was never started looks alive to
  `ps` and dead to nothing at all.

  The timer lives inside, so a node that forgets everything else still says it
  is alive. That matters: the whole point is to catch a node that has stopped
  doing things, and a heartbeat that depends on the node remembering to send
  it would go quiet for the same reasons the node did.

WHY THE STEADY CLOCK
  The heartbeat tells an idle node from a hung one, and the question it
  answers is whether the node's executor is still turning, which has nothing
  to do with whether /clock is moving. On the node's clock, a node launched
  with use_sim_time would look hung whenever Gazebo is paused or absent: a
  pause of 10 s is enough to raise a HALT for healthy nodes. On the
  steady clock a paused simulator is not a fault.

  Only the heartbeat runs on it. Every other timer in a use_sim_time node
  (motion_controller's activity publisher and jog-expiry check, tool_manager's
  state publisher) follows the node's clock and stops with /clock. That is why
  the base of the system starts on the wall clock, and why only the nodes
  bound to the simulator's clock are restarted when a /clock appears or goes
  away.

  The stamp in the message stays on the node's clock on purpose.
  system_watchdog judges freshness by when a heartbeat arrives, with
  time.monotonic(), never by the stamp, so the stamp is free to go on saying
  which clock the node lives on.

WHAT IT OWNS
  The node's timer on the steady clock, and its status and detail.

PUBLISHES
  /node_heartbeat   Heartbeat, every `period` seconds and at once on a change

WHAT IT DOES NOT DO
  Raise alarms. A node reports a symptom here; system_watchdog decides whether
  it is a fault.
"""

from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from barc_interfaces.msg import Heartbeat as HeartbeatMsg


class Heartbeat:
    """Publishes /node_heartbeat on a timer for the node that owns it.

    `period` is the publishing period [s]; `callback_group` is the group of the
    timer, for a node on a MultiThreadedExecutor.
    """

    def __init__(self, node: Node, period: float = 1.0, callback_group=None):
        self._node = node
        self._status = HeartbeatMsg.STATUS_OK
        self._detail = ""

        # One shared topic rather than one per node, so system_watchdog takes a
        # single subscription and can name a node it has never heard of. A
        # per-node topic would mean the watchdog only watches what it was told
        # to look for, and a node added later would be invisible by default.
        self._pub = node.create_publisher(HeartbeatMsg, "/node_heartbeat", 10)
        # Steady clock, not the node's (see the module docstring): on the
        # node's clock a paused or absent /clock would silence this timer and
        # a healthy node would be declared dead.
        self._timer = node.create_timer(
            period, self._tick, callback_group=callback_group,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._tick()

    def ok(self):
        """Nothing to report."""
        self._set(HeartbeatMsg.STATUS_OK, "")

    def busy(self, detail: str = ""):
        """Working, and possibly slow to answer. NOT a fault.

        Kept apart from degraded so that a long plan or a routine in flight does
        not read as a fault. A watchdog that could not tell those apart would
        either raise alarms on ordinary work or learn to ignore real ones.
        """
        self._set(HeartbeatMsg.STATUS_BUSY, detail)

    def degraded(self, detail: str):
        """Something is wrong. Say what, in words an operator can act on.

        This REPORTS, it does not raise an alarm: system_watchdog decides
        whether a symptom is a fault, after debouncing it. A node raising its
        own alarms would be setting policy from inside the thing being watched,
        and a single bad reading would stop the arm.
        """
        self._set(HeartbeatMsg.STATUS_DEGRADED, detail)

    def _set(self, status, detail):
        changed = (status != self._status or detail != self._detail)
        self._status, self._detail = status, detail
        if changed:
            self._tick()          # do not wait up to a second to report a change

    def _tick(self):
        msg = HeartbeatMsg()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.node = self._node.get_name()
        msg.status = self._status
        msg.detail = self._detail
        self._pub.publish(msg)
