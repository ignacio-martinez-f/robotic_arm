# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""barc_utils.eventlog and barc_utils.qos: what goes on the wire.

EventLogger is checked on a real publisher: a line logged by a node arrives on
/ui/event_log with the node's name as source, and the level and text as given.
LATCHED is checked field by field, because a profile that differs in one field
from the other end of a topic does not raise, it just never connects.

THE TEST RUNS IN ITS OWN DDS DOMAIN
  Tests are normally run with the system up. In the environment's domain, the
  node made here would appear in the live graph and its line in the operator's
  event panel. DDS does not discover across domains, so a domain of its own
  keeps the live system from ever seeing it. 100, next to the 101 that
  mode_manager's QoS test takes, so the two can run at the same time.
"""

import time

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from barc_utils.eventlog import EventLogger
from barc_utils.qos import LATCHED
from barc_interfaces.msg import EventLog

ISOLATED_DOMAIN = 100


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = rclpy.create_node("eventlog_test")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_latched_profile():
    assert LATCHED.depth == 1
    assert LATCHED.history == HistoryPolicy.KEEP_LAST
    assert LATCHED.reliability == ReliabilityPolicy.RELIABLE
    assert LATCHED.durability == DurabilityPolicy.TRANSIENT_LOCAL


def test_line_reaches_event_log_with_the_node_as_source(node):
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    got = []
    node.create_subscription(
        EventLog, "/ui/event_log",
        lambda m: got.append(m) if m.source == "eventlog_test" else None, 20)
    log = EventLogger(node).log

    deadline = time.monotonic() + 10.0
    while not got and time.monotonic() < deadline:
        # Discovery between the two ends takes a moment and the topic is
        # VOLATILE: a line sent before the subscription matched is gone, so
        # it is sent again until one arrives.
        log(EventLog.LEVEL_WARN, "a line for the operator")
        rclpy.spin_once(node, timeout_sec=0.2)

    assert got, "no line arrived on /ui/event_log in 10 s"
    assert got[0].level == EventLog.LEVEL_WARN
    assert got[0].text == "a line for the operator"
