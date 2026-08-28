"""The heartbeat every node in this system publishes.

Shared rather than copied because five copies would drift, and a drifted
heartbeat is a watchdog that trusts the wrong thing: a node whose period
quietly grew past the timeout looks dead, and one whose timer was never
started looks alive to `ps` and dead to nothing at all.

Usage is two lines::

    from sim_common.heartbeat import Heartbeat

    self._hb = Heartbeat(self)                  # in __init__, after the name
    self._hb.degraded("no llega /joint_states") # when something is wrong
    self._hb.ok()                               # when it is not

The timer lives inside, so a node that forgets everything else still says it is
alive. That matters: the whole point is to catch a node that has stopped doing
things, and a heartbeat that depends on the node remembering to send it would
go quiet for the same reasons the node did.
"""

from rclpy.node import Node

from sim_interfaces.msg import Heartbeat as HeartbeatMsg


class Heartbeat:
    """Publishes /node_heartbeat on a timer for the node that owns it."""

    def __init__(self, node: Node, period: float = 1.0, callback_group=None):
        self._node = node
        self._status = HeartbeatMsg.STATUS_OK
        self._detail = ""

        # One shared topic rather than one per node, so system_watchdog takes a
        # single subscription and can name a node it has never heard of. A
        # per-node topic would mean the watchdog only watches what it was told
        # to look for, and a node added later would be invisible by default.
        self._pub = node.create_publisher(HeartbeatMsg, "/node_heartbeat", 10)
        self._timer = node.create_timer(period, self._tick,
                                        callback_group=callback_group)
        self._tick()

    def ok(self):
        self._set(HeartbeatMsg.STATUS_OK, "")

    def busy(self, detail: str = ""):
        """Working, and possibly slow to answer. NOT a fault.

        Kept apart from degraded so that a long plan or a route in flight does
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
