# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

from probe_tower.fake_device import FakeDevice
from probe_tower.probe_node import ProbeNode


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Listener(Node):
    """Subscribes to the node's Bool topics and status; keeps the last value and count of each."""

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
    """Spin the executor until cond() is true; False after `timeout` seconds."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.02)
        if cond():
            return True
    return False


def make(params):
    params = {"record": False, **params}     # the recording test turns it on, in tmp_path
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
        # spin 0.5 s (cond never true) to show that no switch message arrives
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
        from probe_tower import tower
        face_x = (tower.POSITIONS["C"][0] + tower.FACES["x"][0]) / 1000.0
        tip[0] = face_x + 0.0006           # 0.6 mm into X's disc
        assert spin_until(ex, lambda: lis.last.get("x") is True)
        assert lis.last.get("y") is False and lis.last.get("z") is False
        tip[0] = 0.21
        assert spin_until(ex, lambda: lis.last.get("x") is False)
    finally:
        for n in (node, lis, talker):
            n.destroy_node()


def test_a_capture_is_recorded(ros, tmp_path):
    """A routine's capture on Z's disc: a row with the error along the press
    direction, and the result on /probe/touch_error."""
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import Float32
    from tf2_ros import TransformBroadcaster
    RoutineCapture = pytest.importorskip("barc_interfaces.msg").RoutineCapture

    node = make({"mode": "simulated", "position": "C", "record": True,
                 "record_dir": str(tmp_path)})
    talker = Node("probe_test_routine")
    br = TransformBroadcaster(talker)
    cap = talker.create_publisher(RoutineCapture, "/routine_capture", 10)
    label = talker.create_publisher(String, "/probe/label", 10)
    got = []
    talker.create_subscription(Float32, "/probe/touch_error", lambda m: got.append(m.data), 10)
    # Z's face at C: (239.0, -5.0, top) mm, pressed down; it trips 0.5 mm in.
    from probe_tower import tower
    top = tower.FACES["z"][2] / 1000.0
    tip = [0.239, -0.005, top - 0.0007]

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
    for n in (node, talker):
        ex.add_node(n)
    try:
        assert spin_until(ex, lambda: (node.state or {}).get("z") is True)
        label.publish(String(data="C z pass 1"))
        spin_until(ex, lambda: node.label == "C z pass 1", 2.0)
        m = RoutineCapture(routine="probe_tower", name="touch", hit=True)
        m.pose.header.frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = 0.2392, -0.0049
        m.pose.pose.position.z = top - 0.0008             # 0.3 mm deeper than the trip
        m.pose.pose.orientation.w = 1.0
        m.joint_names = ["joint_1", "joint_2"]
        m.joints = [0.1, -0.2]
        assert spin_until(ex, lambda: cap.get_subscription_count() > 0, 2.0)
        cap.publish(m)
        assert spin_until(ex, lambda: got, 3.0)
        assert got[0] == pytest.approx(0.3, abs=1e-3)
        from probe_tower import touch_log
        rows = touch_log.read(node.log.path)
        assert len(rows) == 1
        r = rows[0]
        assert r["face"] == "z" and r["hit"] and r["label"] == "C z pass 1"
        assert r["error_mm"] == pytest.approx(0.3, abs=1e-3)
        assert r["across_mm"] == pytest.approx(0.224, abs=1e-2)
        assert r["joints_deg"].split()[0].startswith("5.7")
        m.hit = False
        cap.publish(m)
        assert spin_until(ex, lambda: len(touch_log.read(node.log.path)) == 2, 3.0)
        assert touch_log.read(node.log.path)[1]["face"] == ""
    finally:
        for n in (node, talker):
            n.destroy_node()


def test_threads_end(ros):
    dev = FakeDevice()
    node = make({"port": dev.path, "allow_any_port": True})
    node.destroy_node()
    node.thread.join(timeout=3.0)
    dev.close()
    assert not node.thread.is_alive()
    assert threading.active_count() >= 1
