"""The node end to end: against the fake board on a pty (serial mode) and
against a TF of the tip (simulated mode). No real serial port is opened."""
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from barc_probe.fake_device import FakeDevice
from barc_probe.probe_node import ProbeNode


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Listener(Node):
    def __init__(self):
        super().__init__("probe_test_listener")
        self.last = {}
        self.count = {}
        for k in ("x", "y", "z", "contact", "ok"):
            self.create_subscription(Bool, f"/probe/{k}", self._cb(k), 10)
        from rclpy.qos import DurabilityPolicy, QoSProfile
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = ""
        self.create_subscription(String, "/probe/status", self._status, q)

    def _cb(self, k):
        def f(msg):
            self.last[k] = msg.data
            self.count[k] = self.count.get(k, 0) + 1
        return f

    def _status(self, msg):
        self.status = msg.data


def spin_until(ex, cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.02)
        if cond():
            return True
    return False


def make(params):
    return ProbeNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


def test_refuses_a_ttyacm_port(ros):
    with pytest.raises(SystemExit):
        make({"port": "/dev/ttyACM0"})
    with pytest.raises(SystemExit):
        make({"port": ""})


def test_serial_with_the_fake_board(ros):
    dev = FakeDevice(board="uno")
    node = make({"port": dev.path, "allow_any_port": True, "active_level": "high"})
    lis = Listener()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(lis)
    try:
        assert spin_until(ex, lambda: "connected: uno" in lis.status)
        # all high at rest with active_level high = all pressed
        assert spin_until(ex, lambda: lis.last.get("x") is True and lis.last.get("ok") is True)
        dev.set(0, False)
        assert spin_until(ex, lambda: lis.last.get("x") is False)
        assert lis.last.get("contact") is True       # y, z still high
        dev.set(1, False)
        dev.set(2, False)
        assert spin_until(ex, lambda: lis.last.get("contact") is False)
        dev.set(2, True)
        assert spin_until(ex, lambda: lis.last.get("z") is True and lis.last.get("contact") is True)
        # garbage is dropped, the state stands
        dev.garbage()
        n = lis.count.get("z", 0)
        assert spin_until(ex, lambda: lis.count.get("z", 0) > n + 3)   # heartbeat goes on
        assert lis.last["z"] is True
        # a hung board: ok goes false, the switches stop (stale)
        dev.silent = True
        assert spin_until(ex, lambda: lis.last.get("ok") is False, timeout=3.0)
        n = lis.count.get("z", 0)
        spin_until(ex, lambda: False, timeout=0.5)
        assert lis.count.get("z", 0) == n
    finally:
        node.destroy_node()
        lis.destroy_node()
        dev.close()


def test_active_low(ros):
    dev = FakeDevice(levels=0b111)
    node = make({"port": dev.path, "allow_any_port": True, "active_level": "low"})
    lis = Listener()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(lis)
    try:
        assert spin_until(ex, lambda: lis.last.get("contact") is False and lis.last.get("ok"))
        dev.set(1, False)
        assert spin_until(ex, lambda: lis.last.get("y") is True)
    finally:
        node.destroy_node()
        lis.destroy_node()
        dev.close()


def test_simulated_from_tf(ros):
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    node = make({"mode": "simulated", "position": "C"})
    lis = Listener()
    talker = Node("probe_test_tf")
    br = TransformBroadcaster(talker)
    tip = [0.20, -0.021, 0.100]          # 2 cm before X's disc

    def send():
        t = TransformStamped()
        t.header.stamp = talker.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.child_frame_id = "tcp"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = tip
        t.transform.rotation.w = 1.0
        br.sendTransform(t)

    talker.create_timer(0.01, send)
    ex = SingleThreadedExecutor()
    for n in (node, lis, talker):
        ex.add_node(n)
    try:
        assert spin_until(ex, lambda: lis.last.get("ok") is True and lis.last.get("x") is False)
        tip[0] = 0.2202 + 0.0006           # 0.6 mm into X's disc
        assert spin_until(ex, lambda: lis.last.get("x") is True)
        assert lis.last.get("y") is False and lis.last.get("z") is False
        tip[0] = 0.21
        assert spin_until(ex, lambda: lis.last.get("x") is False)
    finally:
        for n in (node, lis, talker):
            n.destroy_node()


def test_threads_end(ros):
    dev = FakeDevice()
    node = make({"port": dev.path, "allow_any_port": True})
    node.destroy_node()
    node.thread.join(timeout=3.0)
    dev.close()
    assert not node.thread.is_alive()
    assert threading.active_count() >= 1
