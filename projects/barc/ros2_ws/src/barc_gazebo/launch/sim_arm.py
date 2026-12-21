# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm in Gazebo, with the fitted tool: what gazebo.launch.py spawns at the
start and sim_respawn.launch.py spawns again when the tool changes.

Not a launch file itself (no .launch.py): both import it from this folder.

GAZEBO'S COPY CARRIES THE TOOL, robot_state_publisher's does not. The fitted
tool (barc_utils.fitted.sim_model) goes into the arm Gazebo spawns and
controls, with its joints free; the rest of the system keeps the bare arm on
/robot_description, and the tool is drawn and moved in RViz by tool_manager,
as with the real arm. The copy is held by a node of its own, sim_description:
a robot_state_publisher whose outputs go nowhere anyone listens, there only
to serve the model as a topic, which the spawn and the controller manager
read (arm.ros2_control.xacro remaps the manager's /robot_description to it).

Which tool Gazebo got is written down (fitted.set_gazebo_model), so that
link_manager can tell, when the tool changes, whether the arm has to be
spawned again or only move_group relaunched.

The arm's base correction (barc_utils.base_correction) goes into its model too.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

from barc_utils.base_correction import base_mappings, read_correction
from barc_utils.fitted import set_gazebo_model, sim_model, sim_model_id

# The spawners get time. Jazzy's spawner waits --service-call-timeout
# (10 s by default) for each answer of the controller manager and then
# CALLS AGAIN. While Gazebo, move_group and the rest start at once,
# load_controller can take longer than that: the second call then finds the
# controller already loaded ("A controller named ... was already loaded"),
# the spawner exits 1 and the controller stays loaded and inactive -- for the
# broadcaster, move_action up and no /joint_states for good. A call timeout
# well past any load leaves one call per service. --controller-manager-timeout
# bounds the wait for the manager's services to appear (0, the default, waits
# for ever): long, because they appear with the arm's entity, and bounded, so
# that a Gazebo that never loads its plugin ends the spawner instead of
# leaving it hanging. Both timeouts are in seconds. What still goes wrong -- a spawner that dies anyway --
# link_manager sees as a stack with move_action and no /joint_states, and
# relaunches it.
SPAWNER_ARGS = ["--controller-manager-timeout", "120", "--service-call-timeout", "60"]

# The arm's joints, in arm.ros2_control.xacro's order (initial_joints).
ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]


def initial_joints(names, positions, wanted=ARM_JOINTS):
    """The xacro argument initial_joints from a JointState: "q1 .. q6", or
    None if the message lacks one of the arm's joints (then the arm starts at
    its zeros). A tool's joints in the message are left out."""
    got = dict(zip(names, positions))
    if not all(n in got for n in wanted):
        return None
    return " ".join(f"{float(got[n]):.6f}" for n in wanted)


def read_joints(timeout=3.0):
    """Where the simulated arm is: initial_joints from one /joint_states, or
    None if none came in `timeout` s.

    In a context of its own, so that it neither needs nor disturbs the one
    launch_ros keeps for the launch's nodes.
    """
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import JointState

    ctx = Context()
    rclpy.init(context=ctx)
    try:
        node = rclpy.create_node("sim_respawn_posture", context=ctx)
        got = []
        node.create_subscription(JointState, "/joint_states", got.append, 10)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.1)
            for msg in got:
                joints = initial_joints(msg.name, msg.position)
                if joints is not None:
                    return joints
            got.clear()
        return None
    finally:
        rclpy.shutdown(context=ctx)


def arm_actions(joints=None):
    """sim_description, the spawn, and the controllers after it, in order.

    `joints`: initial_joints for the new arm (where the old one was), None
    for its zeros.
    """
    tool_map, tool_joints = sim_model()
    set_gazebo_model(sim_model_id())
    mappings = dict(tool_map)
    # The arm's base correction, the same the planner gets.
    mappings.update(base_mappings(read_correction()[0]))
    if joints:
        mappings["initial_joints"] = joints
    sim_xml = xacro.process_file(
        os.path.join(get_package_share_directory("barc_gazebo"), "urdf", "arm.gazebo.xacro"),
        mappings=mappings).toxml()
    sim_description = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        name="sim_description", output="screen",
        parameters=[{"robot_description": sim_xml, "use_sim_time": True,
                     "publish_frequency": 1.0}],
        remappings=[("/tf", "/sim_description/tf"),
                    ("/tf_static", "/sim_description/tf_static"),
                    ("robot_description", "/sim_description/robot_description"),
                    ("joint_states", "/sim_description/joint_states")])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "/sim_description/robot_description",
                            "-name", "arm", "-z", "0.0"])
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster"] + SPAWNER_ARGS, output="screen")
    arm_ctrl = Node(package="controller_manager", executable="spawner",
                    arguments=["arm_controller"] + SPAWNER_ARGS, output="screen")
    # The tool's, when it has joints that move: tool_manager drives them
    # (/tool_controller/joint_trajectory) and reads them back
    # (/tool_state_broadcaster/joint_states).
    tool_ctrl = [Node(package="controller_manager", executable="spawner",
                      arguments=["tool_state_broadcaster", "tool_controller"] + SPAWNER_ARGS,
                      output="screen")] if tool_joints else []
    return [
        sim_description, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm_ctrl] + tool_ctrl)),
    ]
