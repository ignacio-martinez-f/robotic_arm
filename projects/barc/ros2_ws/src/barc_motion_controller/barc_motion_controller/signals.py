# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The signals of the routine that is running: its topics, while it runs.

A routine declares in its header the topics it reads and writes
(barc_interfaces/SignalDecl). When it starts, SignalManager subscribes and
creates the publishers; when it ends -- finished, failed or stopped -- close()
removes every one of them. Nothing outlives the routine but the last message
it published, which is the last message.

Each value read is kept with the time it arrived (the wall clock: a `stale` is
seconds for the operator, like a dwell), so a signal that has not been heard
from for its `stale` reads as UNKNOWN. Before the first message every signal
is UNKNOWN.

AT START, AGAINST THE GRAPH, refused before anything moves:
  - a `pub` topic someone already publishes with another type;
  - a `pub` topic one of BARC's own nodes listens to (its command paths are
    not for routines: no signal arms, releases a stop or changes a mode).
And said in the log, without refusing:
  - a `pub` topic other nodes already publish: the routine injects into it;
  - a `sub` whose publishers' reliability will not match the subscription.
"""

import threading
import time

from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from barc_interfaces.msg import SignalDecl
from barc_routine_logic import fields as F
from barc_routine_logic.expr import UNKNOWN
from barc_routine_logic.program import forbidden_pub

# BARC's nodes, by name: a topic one of them subscribes to is a command or
# state path of BARC's, and a routine does not write into it.
BARC_NODES = ("mode_manager", "motion_controller", "input_router", "routine_manager",
              "tool_manager", "arm_control", "link_manager", "system_watchdog",
              "gamepad_driver", "barc_gui", "translator", "barc_link_mock")


def qos_of(code):
    if code == SignalDecl.QOS_BEST_EFFORT:
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                          reliability=ReliabilityPolicy.BEST_EFFORT)
    if code == SignalDecl.QOS_LATCHED:
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                      reliability=ReliabilityPolicy.RELIABLE)




class SignalManager:
    """Subscribe and publish a routine's signals; read their values."""

    def __init__(self, node, decls, joint_names, callback_group=None,
                 clock=time.monotonic, on_message=None):
        """`decls` are the routine's SignalDecl; `clock` is injectable for tests;
        `on_message(arrival_time)` is called after each message read."""
        self._node = node
        self._decls = {d.name: d for d in decls}
        self._joints = list(joint_names)
        self._cb = callback_group
        self._clock = clock
        # Called with the arrival time of every message read, after its value
        # is kept: the node checks the watches and a guarded move on it.
        self._on_message = on_message
        self._lock = threading.Lock()
        self._values = {}           # name -> (value, arrived at)
        self._sent = {}             # name -> the last value published (pub)
        self._subs = []
        self._pubs = {}             # name -> (publisher, class)
        self._classes = {}

    # -- before starting ----------------------------------------------------
    def check(self):
        """(problems, notes): what refuses the routine, what is only said."""
        problems, notes = [], []
        for d in self._decls.values():
            try:
                self._classes[d.name] = F.load_type(d.type)
            except F.FieldError as exc:
                problems.append(f"signal '{d.name}': {exc}")
                continue
            if d.direction == SignalDecl.DIR_PUB:
                why = forbidden_pub(d.topic, d.type)
                if why:
                    problems.append(f"signal '{d.name}': {why}")
                    continue
                pubs = self._node.get_publishers_info_by_topic(d.topic)
                other = sorted({p.topic_type for p in pubs if p.topic_type != d.type})
                if other:
                    problems.append(f"signal '{d.name}': {d.topic} is already published as "
                                    f"{other[0]}, not {d.type}")
                    continue
                listeners = sorted({s.node_name for s in
                                    self._node.get_subscriptions_info_by_topic(d.topic)
                                    if s.node_name in BARC_NODES})
                if listeners:
                    problems.append(f"signal '{d.name}': {d.topic} is read by {listeners[0]}, "
                                    "one of BARC's own nodes: a routine does not write it")
                    continue
                if pubs:
                    names = sorted({p.node_name for p in pubs})
                    notes.append(f"signal '{d.name}' writes into {d.topic}, which "
                                 f"{', '.join(names)} also publish(es)")
            else:
                pubs = self._node.get_publishers_info_by_topic(d.topic)
                other = sorted({p.topic_type for p in pubs if p.topic_type != d.type})
                if other:
                    problems.append(f"signal '{d.name}': {d.topic} is published as "
                                    f"{other[0]}, not {d.type}")
                    continue
                if d.qos != SignalDecl.QOS_BEST_EFFORT and any(
                        p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                        for p in pubs):
                    notes.append(f"signal '{d.name}': {d.topic} is published best_effort and "
                                 "will not be heard with qos reliable: write qos: best_effort")
        return problems, notes

    # -- while it runs ------------------------------------------------------
    def start(self):
        for d in self._decls.values():
            cls = self._classes.get(d.name) or F.load_type(d.type)
            qos = qos_of(d.qos)
            if d.direction == SignalDecl.DIR_SUB:
                self._subs.append(self._node.create_subscription(
                    cls, d.topic, lambda msg, d=d: self._on_msg(d, msg), qos,
                    callback_group=self._cb))
            else:
                self._pubs[d.name] = (self._node.create_publisher(cls, d.topic, qos), cls)

    def _on_msg(self, d, msg):
        """Subscription callback of a sub signal `d`: keep the value with its arrival
        time and tell the node."""
        if d.value_type == SignalDecl.VALUE_POSE:
            v = F.pose_of(msg, d.type, self._joints, self._clock())
        else:
            v = F.extract(msg, d.field)
        arrived = self._clock()
        with self._lock:
            self._values[d.name] = (v, arrived)
        if self._on_message is not None:
            self._on_message(arrived)

    def value(self, name):
        """The signal's value, or UNKNOWN (never heard, or stale)."""
        d = self._decls.get(name)
        if d is None:
            return UNKNOWN
        with self._lock:
            got = self._values.get(name)
        if got is None:
            return UNKNOWN
        v, at = got
        if d.stale > 0.0 and self._clock() - at > d.stale:
            return UNKNOWN
        return v

    def publish(self, name, value):
        """Publish `value` on the pub signal `name` and remember it as the last sent."""
        pub, cls = self._pubs[name]
        d = self._decls[name]
        if d.value_type == SignalDecl.VALUE_POSE:
            msg = F.pose_msg(cls, d.type, value, self._joints)
            if d.type.endswith("PoseStamped"):
                msg.header.stamp = self._node.get_clock().now().to_msg()
        else:
            msg = F.build(cls, d.field, value)
            if hasattr(msg, "header") and d.field != "header":
                try:
                    msg.header.stamp = self._node.get_clock().now().to_msg()
                except AttributeError:
                    pass
        pub.publish(msg)
        with self._lock:
            self._sent[name] = value

    def snapshot(self):
        """[(name, is_pub, value)] in the order the file declares them: what
        a sub reads now (UNKNOWN if never heard or stale) and what a pub
        last sent (UNKNOWN before the first)."""
        out = []
        for name, d in self._decls.items():
            if d.direction == SignalDecl.DIR_SUB:
                out.append((name, False, self.value(name)))
            else:
                with self._lock:
                    out.append((name, True, self._sent.get(name, UNKNOWN)))
        return out

    def close(self):
        """Every subscription and publisher of the routine, gone."""
        for s in self._subs:
            self._node.destroy_subscription(s)
        for pub, _ in self._pubs.values():
            self._node.destroy_publisher(pub)
        self._subs, self._pubs = [], {}
        with self._lock:
            self._values.clear()
            self._sent.clear()
