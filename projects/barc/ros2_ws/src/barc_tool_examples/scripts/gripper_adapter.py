#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A gripper on a ROS 2 driver that already exists: a BARC adapter.

The template of an adapter (barc_tool_sdk/NEW_TOOL_NODE.md). The gripper's
driver -- here ros2_control's parallel_gripper_controller, the interface of
Robotiq's, Franka's hand and many others -- stays as it is and knows nothing
of BARC. This node only translates: each BARC action becomes a goal of the
driver's control_msgs/action/ParallelGripperCommand, and the driver's answer
becomes the action's results. The lines marked BARC are the link with BARC;
the rest is this adapter's own.

Where the driver is comes in parameters, so that the sheet's `params` set it
for each installation without touching the code. Whether the gripper is real
or simulated is the driver's business: the sheet's `start` launches it one
way or the other (the stand-in driver of this package is always mock
hardware: gripper_driver/gripper_driver.launch.py).

    ros2 launch barc_tool_examples gripper_driver.launch.py
    ros2 run barc_tool_examples gripper_adapter_py
"""

import time

from control_msgs.action import ParallelGripperCommand
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState

from barc_tool_sdk import BarcTool, ToolError, run      # BARC: the link

POLL = 0.02            # [s] while waiting on the driver
LIVE_STEP_MM = 0.1     # the live opening is shown again when it moved this much
DRIVER_SILENCE = 1.0   # [s] without joint_states the driver is taken as gone: the
                       # ROS graph can take far longer to notice a dead process


class GripperAdapter(BarcTool):

    def __init__(self):
        super().__init__("gripper_adapter")             # BARC: the sheet's driver.node
        # Where the driver is: the sheet's `params`.
        self.action_name = self.declare_parameter(
            "gripper_action", "/example_gripper/gripper_controller/gripper_cmd").value
        self.joint = self.declare_parameter("joint", "gripper_finger_joint").value
        states = self.declare_parameter("joint_states", "/example_gripper/joint_states").value
        self.max_opening = float(self.declare_parameter("max_opening_mm", 80.0).value)
        self.max_effort = float(self.declare_parameter("max_effort", 20.0).value)

        # The driver's interface, in a reentrant group: its answers must come
        # in while an action waits for them in its own thread.
        group = ReentrantCallbackGroup()
        self.driver = ActionClient(self, ParallelGripperCommand, self.action_name,
                                   callback_group=group)
        self.create_subscription(JointState, states, self._on_joints, 10,
                                 callback_group=group)
        self.create_timer(0.5, self._watch_driver, callback_group=group)
        self._running = None      # the driver's goal now, to cancel on the stop
        self._opening = None      # [mm] what the driver reads
        self._heard = None        # time.monotonic() of its last joint_states
        self._up = None
        self._watch_driver()

    # --- BARC's actions, as the driver's goals ------------------------------
    @BarcTool.action("open")                            # BARC: one method per sheet action
    def open(self, goal):
        return self._move(goal, self.max_opening)

    @BarcTool.action("close")
    def close(self, goal):
        return self._move(goal, 0.0)

    @BarcTool.action("close_to")
    def close_to(self, goal):
        return self._move(goal, goal.value)             # mm, checked against the sheet's range

    def on_estop(self):                                 # BARC: mandatory
        # The driver stops where it is. A gripper holds what it has: the stop
        # does not open it.
        running = self._running
        if running is not None:
            running.cancel_goal_async()

    # --- the translation ------------------------------------------------------
    def _move(self, goal, opening_mm):
        command = ParallelGripperCommand.Goal()
        command.command.name = [self.joint]
        command.command.position = [opening_mm / 2000.0]   # each finger: half, in m
        command.command.effort = [self.max_effort]
        self.set_status(f"moving to {opening_mm:.1f} mm")
        handle = self._wait(self.driver.send_goal_async(command), goal)
        if not handle.accepted:
            raise ToolError("the gripper's driver refused the goal")
        self._running = handle
        try:
            answer = self._wait(handle.get_result_async(), goal, cancel=handle)
        finally:
            self._running = None
        result = answer.result
        if not (result.reached_goal or result.stalled):
            raise ToolError("the gripper's driver did not finish the move")
        opening = (2000.0 * result.state.position[0]
                   if result.state.position else self._opening)
        self.set_status("idle")
        return {"opening": (round(opening, 1), "mm"),
                "gripped": result.stalled,              # stopped by a part, before the goal
                "reached": result.reached_goal}

    def _wait(self, future, goal, cancel=None):
        while not future.done():
            if goal.stopped:                            # BARC: stop, E-stop, timeout, cancel
                if cancel is not None:
                    cancel.cancel_goal_async()
                self.set_status("stopped")
                raise ToolError("stopped before the gripper got there")
            goal.feedback(-1.0, "moving")
            time.sleep(POLL)
        return future.result()

    # --- the driver's state, as BARC's --------------------------------------
    def _on_joints(self, msg):
        if self.joint not in msg.name:
            return
        self._heard = time.monotonic()
        mm = 2000.0 * msg.position[msg.name.index(self.joint)]
        if self._opening is None or abs(mm - self._opening) >= LIVE_STEP_MM:
            self._opening = mm
            self.set_value("opening", round(mm, 1), "mm")   # BARC: live, in the Tool tab

    def _watch_driver(self):
        heard = self._heard is not None and time.monotonic() - self._heard < DRIVER_SILENCE
        up = self.driver.server_is_ready() and heard
        if up != self._up:
            self._up = up
            self.set_status("idle" if up else f"waiting for the driver ({self.action_name})")
            self.set_ready(up)                          # BARC: actions only with the driver


def main():
    run(GripperAdapter)                                 # BARC: spins it properly


if __name__ == "__main__":
    main()
