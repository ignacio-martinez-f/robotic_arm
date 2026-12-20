# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What new_tool writes builds and runs, in both languages and both kinds.

Four packages are generated in a workspace of their own (Python and C++, from
scratch and adapter), built with colcon over the installed SDK, and each node
is started and read as BARC would: its state names the actions; the one from
scratch is ready and answers that an action is not written yet; the adapter
waits for its driver. In a domain of its own.
"""

import os
import signal
import subprocess
import threading
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from barc_interfaces.action import ToolAction
from barc_interfaces.msg import ExternalToolState
from barc_tool_sdk import new_tool

DOMAIN = 105
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
KINDS = {                      # package: (lang, adapter)
    "gen_py": ("python", False),
    "gen_cpp": ("cpp", False),
    "gen_py_adapter": ("python", True),
    "gen_cpp_adapter": ("cpp", True),
}


@pytest.fixture(scope="module")
def workspace(tmp_path_factory):
    ws = tmp_path_factory.mktemp("generated_ws")
    os.environ["BARC_DATA_DIR"] = str(ws / "data")
    for name, (lang, adapter) in KINDS.items():
        new_tool.generate(name, lang, adapter=adapter, actions=["open", "close_to"],
                          dest=ws / "src")
    build = subprocess.run(
        ["colcon", "build", "--base-paths", "src", "--build-base", "build",
         "--install-base", "install", "--event-handlers", "console_cohesion+"],
        cwd=ws, capture_output=True, text=True)
    assert build.returncode == 0, "the generated packages do not build:\n" + \
        build.stdout[-4000:] + build.stderr[-2000:]
    return ws


def _start(ws, name):
    setup = ws / "install" / "local_setup.bash"
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN))
    return subprocess.Popen(
        ["bash", "-c", f"source {setup} && exec ros2 run {name} {name}_node "
                       "--ros-args -p simulated:=true"],
        env=env, start_new_session=True,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _stop(proc):
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        pytest.fail("the generated node did not end on SIGINT")


@pytest.mark.parametrize("name", list(KINDS))
def test_the_generated_node_runs(workspace, name):
    _, adapter = KINDS[name]
    rclpy.init(domain_id=DOMAIN)
    node = rclpy.create_node("fake_barc")
    seen = {}
    node.create_subscription(ExternalToolState, f"/{name}/state",
                             lambda m: seen.update(state=m), LATCHED)
    client = ActionClient(node, ToolAction, f"/{name}/execute")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    proc = _start(workspace, name)
    try:
        end = time.monotonic() + 20
        while "state" not in seen and time.monotonic() < end:
            time.sleep(0.05)
        assert "state" in seen, "the generated node published no state"
        time.sleep(1.0)
        state = seen["state"]
        assert list(state.actions) == ["close_to", "open"]
        if adapter:
            assert not state.ready
            assert state.status.startswith("waiting for the driver")
            return
        assert state.ready and state.status == "idle"
        assert client.wait_for_server(timeout_sec=10)
        goal = ToolAction.Goal()
        goal.action = "open"
        sent = client.send_goal_async(goal)
        while not sent.done():
            time.sleep(0.02)
        result = sent.result().get_result_async()
        while not result.done():
            time.sleep(0.02)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert result.result().result.message == "'open' is not written yet"
    finally:
        _stop(proc)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
