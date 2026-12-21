# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""BARC's side of an external tool's node, written once.

A tool whose logic is its own runs in its own ROS 2 node (config/tools/README.md,
"External tools"). This module is everything that node needs to be one BARC
can talk to; the programmer subclasses BarcTool and writes only the tool:

    from barc_tool_sdk import BarcTool, ToolError, run

    class Screwdriver(BarcTool):
        def __init__(self):
            super().__init__("screwdriver")       # the sheet's driver.node
            ...connect to the hardware...
            self.set_ready(True)

        @BarcTool.action("screw")                 # one method per sheet action
        def screw(self, goal):
            ...goal.value, goal.stopped, goal.feedback(...)...
            return {"torque": (1.2, "N·m")}

        def on_estop(self):                       # mandatory
            ...make the hardware safe now...

    def main():
        run(Screwdriver)

What it does for the node, so the node does not have to:

  ~/execute      the action server (barc_interfaces/action/ToolAction). Each
                 goal goes to the method registered for its action, in a
                 thread of its own; a goal for an unknown action, while
                 another runs, with the stop latched, with a fault or before
                 the node is ready is aborted with the reason.
  ~/state        barc_interfaces/msg/ExternalToolState, latched, again every
                 0.5 s and at every change: what set_ready / set_status /
                 set_value / set_fault said, the actions, busy, simulated.
  /system_state  the stop: when it latches, the running goal sees
                 goal.stopped and on_estop() is called -- without waiting for
                 BARC to cancel, in case BARC is the part that failed.
  simulated      the parameter BARC sets in the simulator: self.simulated.
  tool           the parameter naming the sheet: self.tool_name.

Everything else in the node is free: its imports, how it reaches the
hardware, its own topics, services, parameters and threads. The one rule: it
never moves the arm.
"""

import threading
import time
import traceback

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from barc_interfaces.action import ToolAction
from barc_interfaces.msg import ExternalToolState, NamedValue, SystemState

# What BARC's latched topics use: the last message waits for whoever joins late.
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# [s] the state again even when nothing changed: BARC takes more than 1 s of
# silence as the node being gone.
STATE_PERIOD = 0.5

# [s] how often goal.wait() looks at whether the goal was stopped.
WAIT_STEP = 0.02


class ToolError(Exception):
    """An action could not be done. Its text goes to the operator, in English."""


class Goal:
    """One action asked by BARC, as the tool's method sees it.

    action     the sheet's action name
    value      its argument in the sheet's unit, already checked against the
               sheet's range; None when the action takes none
    has_value  whether value was given
    timeout    [s] when BARC will cancel it; 0: no limit
    """

    def __init__(self, tool, handle):
        request = handle.request
        self.action = request.action
        self.has_value = bool(request.has_value)
        self.value = float(request.value) if request.has_value else None
        self.timeout = float(request.timeout)
        self._tool = tool
        self._handle = handle

    @property
    def stopped(self):
        """Whether the action must end now: cancelled, the stop, or shutting down.

        Look at it in every loop of a long action, and end raising ToolError.
        """
        return (self._handle.is_cancel_requested or self._tool.estop
                or not self._tool.context.ok())

    def feedback(self, progress=-1.0, status=""):
        """Tell BARC how far it is: progress 0..1 (negative: cannot tell)."""
        msg = ToolAction.Feedback()
        msg.progress = float(progress)
        msg.status = str(status)
        self._handle.publish_feedback(msg)

    def wait(self, seconds):
        """Sleep, but wake up as soon as the action is stopped.

        Returns True when the time passed, False when it was stopped: use it
        instead of time.sleep() inside an action.
        """
        end = time.monotonic() + seconds
        while True:
            if self.stopped:
                return False
            left = end - time.monotonic()
            if left <= 0:
                return True
            time.sleep(min(WAIT_STEP, left))


def _named_values(values):
    """What an action method returned, as NamedValue messages.

    A dict {name: v}, where v is a number or a bool (1 / 0), a (number, unit)
    pair, or a string (a value that is not a number). None: no values.
    """
    out = []
    for name, v in (values or {}).items():
        msg = NamedValue()
        msg.name = str(name)
        if isinstance(v, tuple):
            v, msg.unit = v[0], str(v[1])
        if isinstance(v, str):
            msg.text = v
        else:
            msg.value = float(v)
        out.append(msg)
    return out


class BarcTool(Node):
    """The base of an external tool's node. Subclass it; see the module's text."""

    @staticmethod
    def action(name):
        """Register the decorated method as the sheet's action `name`.

        The method takes a Goal and returns the action's results (a dict, see
        _named_values, or None), or raises ToolError when it could not.
        """
        def mark(method):
            method._barc_action = name
            return method
        return mark

    def __init__(self, node_name, **kwargs):
        # Before anything of ROS: forgetting on_estop fails at once, not on
        # the first stop.
        if type(self).on_estop is BarcTool.on_estop:
            raise TypeError(
                f"{type(self).__name__} must define on_estop(): what makes the "
                "tool safe, at once, when the stop latches")
        super().__init__(node_name, **kwargs)
        self._handlers = {}
        for attr in dir(type(self)):
            name = getattr(getattr(type(self), attr, None), "_barc_action", None)
            if name:
                self._handlers[name] = getattr(self, attr)

        self._lock = threading.Lock()
        self._ready = False
        self._busy = False
        self._estop = False
        self._status = ""
        self._fault = ""
        self._values = {}          # name -> NamedValue, in the order first set

        self.simulated = bool(self.declare_parameter("simulated", False).value)
        self.tool_name = str(self.declare_parameter("tool", "").value)

        group = ReentrantCallbackGroup()
        self._state_pub = self.create_publisher(ExternalToolState, "~/state", LATCHED)
        self._server = ActionServer(
            self, ToolAction, "~/execute",
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group)
        self.create_subscription(SystemState, "/system_state", self._on_system_state,
                                 LATCHED, callback_group=group)
        self.create_timer(STATE_PERIOD, self._publish_state, callback_group=group)

    # ------------------------------------------------------------------
    # For the tool's code
    # ------------------------------------------------------------------
    @property
    def estop(self):
        """Whether BARC's stop is latched now."""
        return self._estop

    def set_ready(self, ready=True):
        """Whether the tool can take an action now (hardware found, homed...)."""
        self._ready = bool(ready)
        self._publish_state()

    def set_status(self, status):
        """A short line for the operator: "homing", "idle"..."""
        self._status = str(status)
        self._publish_state()

    def set_value(self, name, value, unit=""):
        """A live reading for the Tool tab: a number, a bool or a string."""
        self._values[name] = _named_values({name: (value, unit)})[0]
        self._publish_state()

    def clear_value(self, name):
        """Stop showing the live reading `name`; nothing happens if it is not set."""
        self._values.pop(name, None)
        self._publish_state()

    def set_fault(self, fault):
        """Why the tool cannot work, in English; "" when it is fine again.

        While there is a fault, actions are refused with it.
        """
        self._fault = str(fault)
        self._publish_state()

    def on_estop(self):
        """Make the hardware safe, NOW: BARC's stop latched. Mandatory.

        Called once each time the stop latches, from the node's own thread. The
        running action, if any, also sees goal.stopped and must end.
        """
        raise NotImplementedError

    def on_shutdown(self):
        """The node is closing (BARC removed the tool, or Ctrl+C). Optional."""

    # ------------------------------------------------------------------
    # BARC's side
    # ------------------------------------------------------------------
    def _publish_state(self):
        """Publish ~/state from what the tool set. Called at every change and by the timer."""
        msg = ExternalToolState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.tool = self.tool_name
        msg.actions = sorted(self._handlers)
        msg.ready = self._ready and not self._fault
        msg.busy = self._busy
        msg.simulated = self.simulated
        msg.status = self._status
        msg.values = list(self._values.values())
        msg.fault = self._fault
        self._state_pub.publish(msg)

    def _refusal(self, action):
        """Why `action` cannot start now (text for the operator), or None if it can.

        The caller holds self._lock, so the check and setting busy are one step.
        """
        if action not in self._handlers:
            return (f"'{action}' is not an action of this tool: "
                    + ", ".join(sorted(self._handlers)))
        if self._estop:
            return "the stop is latched"
        if self._fault:
            return f"the tool has a fault: {self._fault}"
        if not self._ready:
            return "the tool is not ready"
        if self._busy:
            return "another action is running"
        return None

    def _execute(self, handle):
        """Action server callback: run the goal's method and report its result.

        Refuses what _refusal refuses; otherwise marks the tool busy, calls the
        registered method in this thread, and ends the goal as cancelled,
        succeeded or aborted. ToolError text and any other exception go to BARC
        as the result's message; the node stays up.
        """
        goal = Goal(self, handle)
        result = ToolAction.Result()
        with self._lock:
            why = self._refusal(goal.action)
            if why is None:
                self._busy = True
        if why is not None:
            handle.abort()
            result.success, result.message = False, why
            return result
        self._publish_state()
        try:
            values = self._handlers[goal.action](goal)
            result.success = True
            result.values = _named_values(values)
        except ToolError as e:
            result.success, result.message = False, str(e)
        except Exception as e:  # noqa: BLE001 -- the node stays up, BARC hears why
            self.get_logger().error(f"'{goal.action}' raised:\n{traceback.format_exc()}")
            result.success, result.message = False, f"'{goal.action}' failed: {e}"
        finally:
            with self._lock:
                self._busy = False
            self._publish_state()
        if handle.is_cancel_requested:
            handle.canceled()
            result.success = False
            result.message = result.message or "cancelled"
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    def _on_system_state(self, msg):
        """/system_state callback: follow the stop and call on_estop() when it latches."""
        latched = bool(msg.estop_latched)
        rising = latched and not self._estop
        self._estop = latched
        if rising:
            try:
                self.on_estop()
            except Exception:  # noqa: BLE001
                self.get_logger().error(f"on_estop raised:\n{traceback.format_exc()}")
        self._publish_state()


def run(tool_class, args=None):
    """Bring the node up and spin it until it is closed: the end of main()."""
    rclpy.init(args=args)
    node = None
    try:
        node = tool_class()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.on_shutdown()
            except Exception:  # noqa: BLE001
                traceback.print_exc()
            node.destroy_node()
        rclpy.try_shutdown()
