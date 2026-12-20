# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The services that wait for the firmware do not hang arm_control.

~/zero_joint and ~/set_control_mode await the firmware's answer, which only
_on_encoders or their timeout timer can give. On 2026-12-14 they sat in the
node's default, mutually exclusive callback group: rclpy holds a coroutine's
group while it waits, so neither the answer nor the timeout ever ran, and
with them nothing else (trajectories, the stop, the relays) -- arm_control
hung for good on a zero. Here the real node is spun by a real executor and
called through the real service, as BARC calls it.
"""

import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from arm_interfaces.msg import EncoderState
from barc_interfaces.srv import SetControlMode, ZeroJoint

from barc_arm_control import arm_control_node
from barc_arm_control.arm_control_node import ArmControl

from test_contract_v3 import _ready, Sink

ISOLATED_DOMAIN = 78


@pytest.fixture
def nodes():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    arm = ArmControl()
    for name in ("_drives_pub", "_readiness_pub", "_tool_config_pub", "_mode_pub",
                 "_zero_pub", "_console_pub", "_console_out_pub", "_estop_pub",
                 "_command_pub"):
        setattr(arm, name, Sink())
    arm._log = lambda level, text: None
    caller = Node("test_caller")
    executor = SingleThreadedExecutor()
    executor.add_node(arm)
    executor.add_node(caller)
    yield arm, caller, executor
    executor.shutdown()
    caller.destroy_node()
    arm.destroy_node()
    rclpy.shutdown()


def _call(caller, executor, srv_type, name, request):
    client = caller.create_client(srv_type, name)
    deadline = time.monotonic() + 5.0
    while not client.service_is_ready() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    assert client.service_is_ready(), f"{name} never appeared"
    return client.call_async(request)


def _spin_until(executor, done, seconds):
    deadline = time.monotonic() + seconds
    while not done() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    return done()


def test_zero_without_an_answer_times_out(nodes, monkeypatch):
    arm, caller, executor = nodes
    monkeypatch.setattr(arm_control_node, "ZERO_TIMEOUT", 0.3)
    _ready(arm)
    future = _call(caller, executor, ZeroJoint, "/arm_control/zero_joint",
                   ZeroJoint.Request(joint=4))
    assert _spin_until(executor, future.done, 3.0), "arm_control hung on the zero"
    assert not future.result().success
    assert "did not answer" in future.result().message
    assert arm._zero_waiting == {}


def test_zero_answered_by_the_firmware(nodes):
    """The answer comes through the subscription, while the service waits."""
    arm, caller, executor = nodes
    _ready(arm)
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    firmware = caller.create_publisher(EncoderState, "/barc_link_mock/encoders", reliable)
    future = _call(caller, executor, ZeroJoint, "/arm_control/zero_joint",
                   ZeroJoint.Request(joint=4))
    assert _spin_until(executor, lambda: bool(arm._zero_pub.sent), 2.0)
    seq = arm._zero_pub.sent[-1].seq
    # Until the answer, the rest of the node runs: the relays and the timers.
    ticks = []
    caller.create_subscription(EncoderState, "/arm_encoders",
                               lambda msg: ticks.append(msg), reliable)
    arm._encoders_pub = arm.create_publisher(EncoderState, "/arm_encoders", reliable)
    firmware.publish(EncoderState(valid=0b111111, zero_seq=seq,
                                  zero_result=EncoderState.ZERO_DONE))
    assert _spin_until(executor, future.done, 2.0), "arm_control hung on the zero"
    assert future.result().success
    assert future.result().message == "J4 zero set and saved"
    assert _spin_until(executor, lambda: bool(ticks), 2.0), "the relay did not run"


def test_control_mode_without_an_answer_times_out(nodes, monkeypatch):
    arm, caller, executor = nodes
    monkeypatch.setattr(arm_control_node, "MODE_TIMEOUT", 0.3)
    _ready(arm)
    future = _call(caller, executor, SetControlMode, "/arm_control/set_control_mode",
                   SetControlMode.Request(closed_mask=0b000011))
    assert _spin_until(executor, future.done, 3.0), "arm_control hung on the mode"
    assert not future.result().success
    assert arm._mode_waiting == {}
