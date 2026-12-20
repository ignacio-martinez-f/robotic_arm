# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine's signals on real topics (signals.py): subscribe, stale, publish,
and the checks against the graph that refuse a routine before it moves."""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from barc_interfaces.msg import SignalDecl
from barc_routine_logic.expr import UNKNOWN

from barc_motion_controller.signals import SignalManager

JOINTS = [f"joint_{i}" for i in range(1, 7)]


def decl(name, direction, topic, type_, vt, stale=0.0):
    return SignalDecl(name=name, direction=direction, topic=topic, type=type_,
                      field="data", value_type=vt, stale=stale,
                      qos=SignalDecl.QOS_RELIABLE)


def spin_until(nodes, done, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        for n in nodes:
            rclpy.spin_once(n, timeout_sec=0.02)
        if done():
            return True
    return False


# IN A DOMAIN OF ITS OWN, as barc_mode_manager's test_estop_qos explains: a
# bare rclpy.init() would put these topics -- and a node called mode_manager --
# into the graph of a BARC running on the same machine. Not 101, which that
# test takes, since packages are tested side by side.
ISOLATED_DOMAIN = 97


def setup_module():
    rclpy.init(domain_id=ISOLATED_DOMAIN)


def teardown_module():
    rclpy.shutdown()


def test_read_stale_publish_close():
    node = Node("test_signals_rw")
    now = [100.0]
    m = SignalManager(node, [
        decl("deadman", SignalDecl.DIR_SUB, "/test_sig/deadman", "std_msgs/msg/Bool",
             SignalDecl.VALUE_BOOLEAN, stale=0.5),
        decl("fan", SignalDecl.DIR_PUB, "/test_sig/fan", "std_msgs/msg/Float32",
             SignalDecl.VALUE_NUMBER)], JOINTS, clock=lambda: now[0])
    problems, _ = m.check()
    assert problems == []
    m.start()
    assert m.value("deadman") is UNKNOWN                      # nothing heard yet

    out = node.create_publisher(Bool, "/test_sig/deadman", 10)
    got = []
    node.create_subscription(Float32, "/test_sig/fan", got.append, 10)

    def heard():
        out.publish(Bool(data=True))
        return m.value("deadman") is True
    assert spin_until([node], heard)

    now[0] += 1.0                                             # past its stale
    assert m.value("deadman") is UNKNOWN

    assert spin_until([node], lambda: (m.publish("fan", 0.25), bool(got))[1])
    assert abs(got[0].data - 0.25) < 1e-6

    m.close()
    assert node.get_publishers_info_by_topic("/test_sig/fan") == []
    node.destroy_node()


def test_refused_against_the_graph():
    node = Node("test_signals_graph")
    other = Node("someone_else")
    barc = Node("mode_manager", namespace="/test_ns")
    other.create_publisher(String, "/test_sig/text_topic", 10)
    barc.create_subscription(Bool, "/test_sig/barc_reads", lambda m: None, 10)
    m = SignalManager(node, [
        decl("a", SignalDecl.DIR_PUB, "/test_sig/text_topic", "std_msgs/msg/Bool",
             SignalDecl.VALUE_BOOLEAN),
        decl("b", SignalDecl.DIR_PUB, "/test_sig/barc_reads", "std_msgs/msg/Bool",
             SignalDecl.VALUE_BOOLEAN)], JOINTS)

    found = {}

    def checked():
        found["p"] = "\n".join(m.check()[0])
        return "already published as std_msgs/msg/String" in found["p"] and \
            "read by mode_manager" in found["p"]
    assert spin_until([node, other, barc], checked), found.get("p")
    for n in (node, other, barc):
        n.destroy_node()
