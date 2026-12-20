# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which QoS the emergency stop is heard with, and which the link.

The test pins an asymmetry that no single line shows, and that "fixing" it by
eye breaks one thing or the other:

  /estop_button  its publisher speaks ONLY when the button changes, so the
                 only news that the mushroom is down is a retained sample. A
                 VOLATILE reader never gets it: mode_manager would start in
                 IDLE with estop_hw:false and the three permissions true,
                 authorising motion with the stop engaged.

  /link_ok       the watchdog republishes it EVERY cycle and its publisher is
                 VOLATILE. Asking for TRANSIENT_LOCAL here would make the two
                 QoS incompatible: nothing would connect, and the node would
                 lose all news of the link instead of getting better news.

  /link_state    like /estop_button: link_manager publishes it latched and
                 only on change. A VOLATILE reader that arrives late never gets
                 the port in use, and mode_manager would sit in NO_PORT, with
                 no permissions, while the simulator is connected.

The subscription as built is inspected, not the traffic: no other node has to
run to know which profile was asked for.

WHY THE TEST SHUTS ITSELF IN ITS OWN DOMAIN
  What is built here is a REAL ModeManager, not a double: reading the QoS the
  node really asks for means creating its subscriptions. A bare `rclpy.init()`
  leaves it in the environment's ROS_DOMAIN_ID, which is the running system's,
  because building and testing with the simulator up is the normal case.

  Left like that, `colcon test` puts a SECOND /mode_manager in the live graph,
  publishing /system_state -- latched, so whoever subscribes later keeps it
  too -- and serving ~/set_mode, ~/estop and ~/set_work_space alongside the
  real one. The GUI paints the state of whichever answers first and
  motion_controller obeys the permissions of whichever wins, not necessarily
  the same one. It is the danger the launcher warns about for
  motion_controller: two do not fail, they fight, and the symptom does not
  look like the cause. The arm's state flickers for a few seconds and nobody
  ties it to a unit test.

  ModeManager() takes no context -- it calls super().__init__("mode_manager")
  without passing one on -- so isolation cannot come in through the
  constructor. It comes in through the one place the test does control: the
  default context of THIS process is initialised with its own domain_id and
  the node is born inside it. DDS does not discover across domains, so the
  graph next door never learns this existed.
"""

import os

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from barc_mode_manager.mode_manager_node import ModeManager


# 101 is the last valid domain with the stock DDS configuration on Linux
# (0..101 with the default ephemeral port range). The ceiling on purpose: 0 is
# what an unset ROS_DOMAIN_ID gives, the usual case on a development machine,
# and low numbers are the ones handed out by hand when two machines are kept
# apart. The top end is the hardest to hit by accident, and if it is hit the
# test says so: further down it checks that the node is in THIS domain and not
# the environment's.
ISOLATED_DOMAIN = 101


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _subscription(node, topic):
    for sub in node.subscriptions:
        if sub.topic_name == topic:
            return sub
    raise AssertionError(f"mode_manager does not subscribe to {topic}")


def test_estop_button_latched_and_link_ok_volatile(node):
    # Isolation first, because if it fails the rest would be measured on top
    # of the real graph. Printed so it can be seen with `pytest -s`.
    env = os.environ.get("ROS_DOMAIN_ID", "<unset, that is 0>")
    print(f"node in domain {node.context.get_domain_id()}; "
          f"environment ROS_DOMAIN_ID = {env}")
    assert node.context.get_domain_id() == ISOLATED_DOMAIN

    estop = _subscription(node, "/estop_button").qos_profile
    assert estop.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert estop.reliability == ReliabilityPolicy.RELIABLE
    assert estop.history == HistoryPolicy.KEEP_LAST
    assert estop.depth == 1

    link = _subscription(node, "/link_ok").qos_profile
    assert link.durability == DurabilityPolicy.VOLATILE

    port = _subscription(node, "/link_state").qos_profile
    assert port.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert port.reliability == ReliabilityPolicy.RELIABLE
    assert port.history == HistoryPolicy.KEEP_LAST
    assert port.depth == 1
