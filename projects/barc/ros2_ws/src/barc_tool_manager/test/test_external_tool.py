# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""tool_manager with an external tool: fitted, asked, stopped, removed, and reaped.

The real tool_manager, as a process of its own, with a library holding the
example screwdriver's sheet (barc_tool_examples): fitting it starts its node
once the port is known, its actions go to that node and come back with its
results, the stop ends one halfway, removing it brings its node down, and a
tool_manager killed with SIGKILL leaves its tool's process group written down
for the next one to reap. In a ROS domain and a temp folder of its own.
"""

import os
import shutil
import signal
import subprocess
import threading
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from barc_interfaces.msg import LinkState, SystemState, ToolState
from barc_interfaces.srv import SetTool, ToolCommand
from barc_tool_sdk.processes import group_alive

DOMAIN = 106
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
SHEET = "example_screwdriver"


@pytest.fixture
def world(tmp_path):
    lib = tmp_path / "tools"
    lib.mkdir()
    share = get_package_share_directory("barc_tool_examples")
    shutil.copy(os.path.join(share, "sheets", f"{SHEET}.yaml"), lib)
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), BARC_DATA_DIR=str(tmp_path / "data"),
               TMPDIR=str(tmp_path))
    rclpy.init(domain_id=DOMAIN)
    w = World(lib, env, tmp_path)
    yield w
    w.close()
    rclpy.try_shutdown()


class World:
    def __init__(self, lib, env, tmp):
        self.lib, self.env, self.tmp = lib, env, tmp
        self.procs = []
        self.node = rclpy.create_node("fake_barc")
        self.tool = None
        self.node.create_subscription(ToolState, "/tool_state",
                                      lambda m: setattr(self, "tool", m), LATCHED)
        self.link = self.node.create_publisher(LinkState, "/link_state", LATCHED)
        self.system = self.node.create_publisher(SystemState, "/system_state", LATCHED)
        self.set_tool = self.node.create_client(SetTool, "/tool_manager/set_tool")
        self.command = self.node.create_client(ToolCommand, "/tool_manager/command")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.mode(SystemState.MODE_IDLE)

    @property
    def groups_file(self):
        return os.path.join(str(self.tmp), f"barc_tool_groups_{os.getuid()}")

    def start_tool_manager(self, fitted=SHEET):
        proc = subprocess.Popen(
            ["ros2", "run", "barc_tool_manager", "tool_manager", "--ros-args",
             # An empty parameter is written '' (a bare `name:=` does not parse).
             "-p", f"library_dir:={self.lib}", "-p", f"fitted_tool:={fitted or chr(39) * 2}"],
            env=self.env, start_new_session=True,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.procs.append(proc)
        return proc

    def port(self, port=LinkState.SIM):
        msg = LinkState()
        msg.port = port
        msg.phase = LinkState.PHASE_CONNECTED
        self.link.publish(msg)

    def mode(self, mode, latched=False):
        msg = SystemState()
        msg.mode = mode
        msg.estop_latched = latched
        self.system.publish(msg)

    def wait_for(self, predicate, timeout=30.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return predicate()

    def call(self, client, req, timeout=40.0):
        assert client.wait_for_service(timeout_sec=20.0), "tool_manager has no service"
        fut = client.call_async(req)
        assert self.wait_for(fut.done, timeout), "no answer"
        return fut.result()

    def run(self, action, value=None, wait=True):
        req = ToolCommand.Request()
        req.action = action
        req.has_value = value is not None
        req.value = float(value or 0.0)
        req.wait_for_completion = wait
        return self.call(self.command, req)

    def screwdriver_up(self):
        return bool(self.node.get_node_names_and_namespaces()) and any(
            n == "screwdriver" for n, _ in self.node.get_node_names_and_namespaces())

    def close(self):
        for p in self.procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
        # Whatever a killed tool_manager left: as stop.sh does.
        if os.path.exists(self.groups_file):
            for g in open(self.groups_file).read().split():
                try:
                    os.killpg(int(g), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.executor.shutdown()
        self.node.destroy_node()


def _ready(w):
    return w.tool is not None and w.tool.external and w.tool.node_ready


def test_fitted_it_starts_its_node_once_the_port_is_known(world):
    world.start_tool_manager()
    assert world.wait_for(lambda: world.tool is not None and world.tool.name == SHEET)
    time.sleep(1.0)
    assert world.tool.external and not world.tool.node_ready
    assert "port" in world.tool.node_status
    world.port(LinkState.SIM)
    assert world.wait_for(lambda: _ready(world)), world.tool.node_status
    assert list(world.tool.actions) == ["screw", "unscrew"]
    assert {v.name for v in world.tool.values} == {"torque", "turns"}
    assert os.path.exists(world.groups_file)


def test_an_action_goes_to_its_node_and_comes_back_with_results(world):
    world.start_tool_manager()
    world.port(LinkState.SIM)
    assert world.wait_for(lambda: _ready(world))
    res = world.run("screw", 1.2)
    assert res.success, res.message
    assert res.has_value and res.value == pytest.approx(1.2)
    got = {v.name: v for v in res.values}
    assert got["torque"].value >= 1.2 and got["torque"].unit == "N·m"
    assert "torque" in res.message
    assert world.wait_for(lambda: world.tool.last_action == "screw" and world.tool.last_action_ok)
    assert {v.name for v in world.tool.last_values} == {"torque", "turns"}
    # The sheet's range is checked here, before the node hears of it.
    res = world.run("screw", 5.0)
    assert not res.success and "outside" in res.message
    res = world.run("unscrew", 1.0)
    assert not res.success and res.message == "'unscrew' takes no value"


def test_the_stop_ends_an_action_and_the_tool_is_not_changed_while_latched(world):
    world.start_tool_manager()
    world.port(LinkState.SIM)
    assert world.wait_for(lambda: _ready(world))
    answer = {}
    t = threading.Thread(target=lambda: answer.update(r=world.run("screw", 2.0)))
    t.start()
    # Generous waits: with the whole suite running the machine is loaded.
    assert world.wait_for(lambda: world.tool.busy, 15.0)
    assert world.wait_for(lambda: world.tool.progress >= 0.0, 15.0), "no progress shown"
    world.mode(SystemState.MODE_ESTOP, latched=True)
    t.join(timeout=10)
    assert not answer["r"].success and "stopped" in answer["r"].message
    req = SetTool.Request()
    req.name = ""
    res = world.call(world.set_tool, req)
    assert not res.success and "release it first" in res.message
    assert world.screwdriver_up()


def test_removed_its_node_goes_down(world):
    world.start_tool_manager()
    world.port(LinkState.SIM)
    assert world.wait_for(lambda: _ready(world))
    req = SetTool.Request()
    req.name = ""
    res = world.call(world.set_tool, req)
    assert res.success, res.message
    assert world.wait_for(lambda: not world.screwdriver_up(), 15.0), "its node is still up"
    assert not os.path.exists(world.groups_file)
    assert world.wait_for(lambda: not world.tool.external)


def test_a_killed_tool_manager_leaves_it_for_the_next_to_reap(world):
    first = world.start_tool_manager()
    world.port(LinkState.SIM)
    assert world.wait_for(lambda: _ready(world))
    group = int(open(world.groups_file).read().split()[0])
    os.killpg(first.pid, signal.SIGKILL)
    first.wait(timeout=10)
    assert group_alive(group)                 # still there: nobody brought it down
    world.start_tool_manager(fitted="")       # the next one, with no tool
    # Gone, or only zombies left: where nothing reaps orphans (a container's
    # PID 1) they stay zombies, which are not running.
    assert world.wait_for(lambda: not group_alive(group), 20.0),         "the next tool_manager did not reap the orphaned group"
    # The reaped group is struck off right after it ends. The next one fits
    # again the tool that was on the arm (the fitted file) and starts its node
    # anew: a group of its own may be written down then, never the reaped one.

    def struck_off():
        try:
            return open(world.groups_file).read().split()[:1] != [str(group)]
        except FileNotFoundError:
            return True
    assert world.wait_for(struck_off, 10.0), "the reaped group is still written down"
