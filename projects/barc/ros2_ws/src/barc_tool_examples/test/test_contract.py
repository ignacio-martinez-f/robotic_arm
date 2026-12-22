# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The examples, held to the contract as BARC sees it, in both languages.

Each test starts the example's executable as BARC would start a tool (a
process of its own, `simulated` set) and plays BARC: it reads <node>/state,
sends goals to <node>/execute, cancels them, and latches the stop on
/system_state. The same tests on the Python and the C++ screwdriver are the
proof that both SDKs keep the same contract; the gripper adapter is tested
with and without its driver (the stand-in: ros2_control on mock hardware).

In a domain of its own, so that it never meets a live BARC.
"""

import importlib.machinery
import importlib.util
import os
import signal
import subprocess
import threading
import time
import types

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from barc_interfaces.action import ToolAction
from barc_interfaces.msg import ExternalToolState, SystemState

DOMAIN = 104    # ROS domain of this file; each test file uses its own
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
EXAMPLES_LIB = os.environ.get("EXAMPLES_LIB", "")
EXAMPLES_SHARE = os.environ.get("EXAMPLES_SHARE", "")


class Barc:
    """What BARC does with an external tool, reduced to the contract."""

    def __init__(self, node_name="screwdriver"):
        self.node = rclpy.create_node("fake_barc")
        self.state = None
        self.node.create_subscription(ExternalToolState, f"/{node_name}/state",
                                      self._on_state, LATCHED)
        self.system = self.node.create_publisher(SystemState, "/system_state", LATCHED)
        self.client = ActionClient(self.node, ToolAction, f"/{node_name}/execute")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._spin = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin.start()

    def _on_state(self, msg):
        self.state = msg

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()

    def wait_for(self, predicate, timeout=20.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return False

    def stop(self, latched):
        """Publish the system state with the stop latched or released, as BARC would."""
        msg = SystemState()
        msg.mode = SystemState.MODE_ESTOP if latched else SystemState.MODE_IDLE
        msg.estop_latched = latched
        self.system.publish(msg)

    def send(self, action, value=None, timeout=0.0):
        """Send a goal; returns an object to wait on."""
        assert self.client.wait_for_server(timeout_sec=10.0), "no <node>/execute"
        goal = ToolAction.Goal()
        goal.action = action
        goal.has_value = value is not None
        goal.value = float(value or 0.0)
        goal.timeout = float(timeout)
        sent = _Sent()
        sent.future = self.client.send_goal_async(goal, feedback_callback=sent.on_feedback)
        return sent

    def run(self, action, value=None):
        return self.send(action, value).result()


class _Sent:
    def __init__(self):
        self.future = None
        self.feedback = []
        self._handle = None

    def on_feedback(self, msg):
        self.feedback.append(msg.feedback)

    def handle(self, timeout=10.0):
        if self._handle is None:
            end = time.monotonic() + timeout
            while not self.future.done():
                assert time.monotonic() < end, "the goal was never answered"
                time.sleep(0.02)
            self._handle = self.future.result()
            assert self._handle.accepted, "every goal is accepted, so a refusal can say why"
        return self._handle

    def cancel(self):
        self.handle().cancel_goal_async()

    def result(self, timeout=30.0):
        f = self.handle().get_result_async()
        end = time.monotonic() + timeout
        while not f.done():
            assert time.monotonic() < end, "the action never ended"
            time.sleep(0.02)
        r = f.result()
        return r.status, r.result


@pytest.fixture(params=["screwdriver_py", "screwdriver_cpp"])
def example(request):
    return request.param


@pytest.fixture
def ros():
    rclpy.init(domain_id=DOMAIN)
    yield
    rclpy.try_shutdown()


def _start(executable, simulated=True, tool="example_screwdriver"):
    path = os.path.join(EXAMPLES_LIB, executable)
    assert os.path.exists(path), f"{path} is not installed"
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN))
    return subprocess.Popen(
        [path, "--ros-args", "-p", f"simulated:={'true' if simulated else 'false'}",
         "-p", f"tool:={tool}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _end(proc):
    """Bring a tool down with SIGINT, as BARC does; fail the test if it does not end in 10 s."""
    proc.send_signal(signal.SIGINT)     # as BARC brings a tool down
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        pytest.fail("the node did not end on SIGINT within 10 s")


def _start_driver():
    """The gripper's driver, as a sheet's `launch` entry would start it.

    In a process group of its own, so that SIGINT reaches every node the
    launch file started, as BARC will stop a `start` entry.
    """
    path = os.path.join(EXAMPLES_SHARE, "gripper_driver", "gripper_driver.launch.py")
    assert os.path.exists(path), f"{path} is not installed"
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN))
    return subprocess.Popen(["ros2", "launch", path], env=env, start_new_session=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _end_driver(proc):
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        pytest.fail("the driver did not end on SIGINT within 20 s")


@pytest.fixture
def barc(ros, example):
    proc = _start(example)
    barc = Barc()
    assert barc.wait_for(lambda: barc.state is not None and barc.state.ready), \
        "the node never said it was ready"
    yield barc
    barc.close()
    _end(proc)


def test_the_state_says_what_it_is(barc):
    s = barc.state
    assert s.tool == "example_screwdriver"
    assert list(s.actions) == ["screw", "unscrew"]
    assert s.ready and not s.busy and s.simulated and s.fault == ""
    units = {v.name: v.unit for v in s.values}
    assert units == {"torque": "N·m", "turns": ""}


def test_the_state_comes_again_while_nothing_changes(barc):
    first = barc.state.header.stamp
    assert barc.wait_for(lambda: barc.state.header.stamp != first, timeout=2.0), \
        "silent for more than 1 s: BARC would take the node as gone"


def test_screw_reaches_the_torque(barc):
    sent = barc.send("screw", 1.0)
    status, result = sent.result()
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert result.success and result.message == ""
    values = {v.name: v for v in result.values}
    assert values["torque"].value >= 1.0 and values["torque"].unit == "N·m"
    assert values["turns"].value == pytest.approx(5.0)
    assert sent.feedback, "a long action says how far it is"
    assert all(0.0 <= f.progress <= 1.0 for f in sent.feedback)
    assert barc.wait_for(lambda: not barc.state.busy)


def test_an_unknown_action_is_refused_with_the_reason(barc):
    status, result = barc.run("drill")
    assert status == GoalStatus.STATUS_ABORTED
    assert not result.success
    assert result.message == "'drill' is not an action of this tool: screw, unscrew"


def test_one_action_at_a_time(barc):
    first = barc.send("screw", 1.0)
    assert barc.wait_for(lambda: barc.state.busy)
    status, result = barc.run("unscrew")
    assert status == GoalStatus.STATUS_ABORTED
    assert result.message == "another action is running"
    assert first.result()[0] == GoalStatus.STATUS_SUCCEEDED


def test_cancelling_stops_it(barc):
    sent = barc.send("screw", 1.5)
    assert barc.wait_for(lambda: barc.state.busy)
    time.sleep(0.3)
    sent.cancel()
    status, result = sent.result()
    assert status == GoalStatus.STATUS_CANCELED
    assert not result.success and result.message.startswith("stopped at")


def test_the_stop_ends_it_without_barc_cancelling(barc):
    sent = barc.send("screw", 1.5)
    assert barc.wait_for(lambda: barc.state.busy)
    time.sleep(0.3)
    barc.stop(True)
    status, result = sent.result(timeout=2.0)
    assert status == GoalStatus.STATUS_ABORTED
    assert result.message.startswith("stopped at")
    # While it is latched nothing runs ...
    status, result = barc.run("unscrew")
    assert status == GoalStatus.STATUS_ABORTED
    assert result.message == "the stop is latched"
    # ... and once released the tool works again. The release reaches the tool
    # over /system_state, so a goal sent right after it may still find the stop
    # latched: ask until the tool answers something else.
    barc.stop(False)
    end = time.monotonic() + 10.0
    while True:
        status, result = barc.run("unscrew")
        if result.message != "the stop is latched" or time.monotonic() > end:
            break
        time.sleep(0.05)
    assert status == GoalStatus.STATUS_SUCCEEDED, result.message
    assert result.values[0].name == "turns"


def test_without_its_hardware_it_says_why(ros, example):
    proc = _start(example, simulated=False)
    barc = Barc()
    try:
        assert barc.wait_for(lambda: barc.state is not None)
        assert not barc.state.ready
        assert "no real hardware" in barc.state.fault
        status, result = barc.run("screw", 1.0)
        assert status == GoalStatus.STATUS_ABORTED
        assert result.message.startswith("the tool has a fault: ")
    finally:
        barc.close()
        _end(proc)


# ----------------------------------------------------------------------
# The adapter: a gripper on a driver that already exists
# ----------------------------------------------------------------------
@pytest.fixture(params=["gripper_adapter_py", "gripper_adapter_cpp"])
def adapter(request):
    return request.param


def test_the_adapter_waits_for_its_driver(ros, adapter):
    proc = _start(adapter, tool="example_gripper")
    barc = Barc("gripper_adapter")
    try:
        assert barc.wait_for(lambda: barc.state is not None)
        time.sleep(1.0)
        assert not barc.state.ready
        assert barc.state.status.startswith("waiting for the driver")
        status, result = barc.run("open")
        assert status == GoalStatus.STATUS_ABORTED
        assert result.message == "the tool is not ready"
    finally:
        barc.close()
        _end(proc)


def test_the_adapter_drives_the_gripper(ros, adapter):
    driver = _start_driver()
    proc = _start(adapter, tool="example_gripper")
    barc = Barc("gripper_adapter")
    try:
        assert barc.wait_for(lambda: barc.state is not None and barc.state.ready, timeout=40),             "the adapter never saw its driver"
        assert list(barc.state.actions) == ["close", "close_to", "open"]
        live = {v.name: v for v in barc.state.values}
        assert live["opening"].value == pytest.approx(80.0) and live["opening"].unit == "mm"

        status, result = barc.run("close_to", 30.0)
        assert status == GoalStatus.STATUS_SUCCEEDED, result.message
        values = {v.name: v for v in result.values}
        assert values["opening"].value == pytest.approx(30.0, abs=0.5)
        assert values["opening"].unit == "mm"
        assert values["reached"].value == 1.0
        assert barc.wait_for(lambda: abs(
            {v.name: v.value for v in barc.state.values}["opening"] - 30.0) < 0.5),             "the live opening follows the driver"

        status, result = barc.run("open")
        assert status == GoalStatus.STATUS_SUCCEEDED, result.message
        assert {v.name: v.value for v in result.values}["opening"] == pytest.approx(80.0, abs=0.5)
    finally:
        barc.close()
        _end(proc)
        _end_driver(driver)


def test_the_adapter_notices_its_driver_gone(ros, adapter):
    driver = _start_driver()
    proc = _start(adapter, tool="example_gripper")
    barc = Barc("gripper_adapter")
    try:
        assert barc.wait_for(lambda: barc.state is not None and barc.state.ready, timeout=40)
        _end_driver(driver)
        assert barc.wait_for(lambda: not barc.state.ready, timeout=10),             "the adapter kept saying ready without its driver"
        assert barc.state.status.startswith("waiting for the driver")
    finally:
        barc.close()
        _end(proc)
        if driver.poll() is None:
            _end_driver(driver)


def test_the_python_adapter_answers_zero_with_no_position_and_no_joint_state():
    """No position in the result and no joint state heard: 0.0 mm, as in the C++ twin.

    Loads the installed script as a module and calls _move on an adapter built
    without its node (no ROS graph), with the driver's futures stubbed.
    """
    path = os.path.join(EXAMPLES_LIB, "gripper_adapter_py")
    loader = importlib.machinery.SourceFileLoader("gripper_adapter_under_test", path)
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)

    handle = types.SimpleNamespace(accepted=True,
                                   get_result_async=lambda: None)
    answer = types.SimpleNamespace(result=types.SimpleNamespace(
        reached_goal=True, stalled=False,
        state=types.SimpleNamespace(position=[])))
    waited = iter([handle, answer])
    adapter = object.__new__(module.GripperAdapter)
    adapter.joint = "finger"
    adapter.max_effort = 20.0
    adapter._opening = None
    adapter._running = None
    adapter.driver = types.SimpleNamespace(send_goal_async=lambda command: None)
    adapter.set_status = lambda status: None
    adapter._wait = lambda future, goal, cancel=None: next(waited)

    results = adapter._move(None, 40.0)

    assert results == {"opening": (0.0, "mm"), "gripped": False, "reached": True}
