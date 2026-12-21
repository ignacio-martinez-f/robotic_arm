# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The real arm's stack on this side of the agent: robot_state_publisher, move_group
and arm_control.

What projects/barc/scripts/arm_stack.sh raises beside the micro-ROS agent for the USB
and WiFi ports, the counterpart of the simulator's sim_moveit.launch.py
without Gazebo:

  ros2 launch barc_link_manager real_stack.launch.py                    # all three
  ros2 launch barc_link_manager real_stack.launch.py rsp:=false move_group:=false
                                                                   # arm_control alone

The three switches exist so a piece that died can be relaunched on its own,
without a second copy of the ones left standing.

THE CONTROLLER
arm_control serves /arm_controller/follow_joint_trajectory, the action
motion_controller executes every planned trajectory, jog step and hold order
through, and the one moveit_controllers.yaml names: the role the joint
trajectory controller plays inside Gazebo. It feeds the
trajectories to the firmware's playback ring (its package says how).

THE WALL CLOCK
All three run with use_sim_time false. A real arm has no /clock: with simulated
time and nobody publishing it, robot_state_publisher's transforms and
move_group's current state would wait on a clock that never starts.

THE PLAIN URDF
robot_state_publisher publishes barc_description's flat arm_no_tool.urdf or,
with a base correction, barc_description's xacro expanded with it
(barc_utils.base_correction): the model the simulator's own description
builds on, without the Gazebo and ros2_control layer, which belongs to the
simulated arm. Its joints and limits are the same, so the nodes that read
/robot_description see one arm on every port. move_group takes its description from barc_moveit_config, as it does on
the simulator, so planning does not change with the port.

THE MARK
robot_state_publisher and move_group carry `barc_stack:=real` on their
command line (a parameter neither of them uses). They are foreign processes
with the same command line as the simulator's; the mark is how arm_stack.sh
tells ITS pieces apart, to report them, to refuse to start beside the
simulator's, and to take down only its own (PATTERN_REAL_RSP and
PATTERN_REAL_MOVEIT in nodes_common.sh). arm_control needs none: it is a node
of this repo, found by its own install path (PATTERN_ARM_CONTROL), and it only
ever runs in this stack.

WHAT IT DOES NOT DO
Talk to the arm. The micro-ROS agent is the bridge to the firmware, and
arm_stack.sh starts it on its own.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from barc_utils.base_correction import (arm_description, planner_mappings,
                                        read_correction)
from barc_utils.fitted import MODEL_PARAM, planner_model

# On the command line of robot_state_publisher and move_group: see THE MARK
# above. arm_stack.sh matches this exact text.
MARK = ["-p", "barc_stack:=real"]


def generate_launch_description():
    """The three nodes of the real arm's stack, each behind its switch, on the
    wall clock and with the stack's mark.
    """
    # The arm's base as this installation measured it (barc_utils.base_correction).
    base = read_correction()[0]
    description = arm_description(base)

    urdf_map, srdf_map, tool_model = planner_model()
    urdf_map.update(planner_mappings(base))
    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="barc_moveit_config")
        # The tool on the arm, its TCP and its model: the planner plans
        # for it and keeps it clear of everything (barc_utils.fitted).
        .robot_description(mappings=urdf_map)
        .robot_description_semantic(mappings=srdf_map)
        .to_moveit_configs()
    )
    wall_clock = {"use_sim_time": False}

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        output="screen", condition=IfCondition(LaunchConfiguration("rsp")),
        parameters=[{"robot_description": description}, wall_clock],
        ros_arguments=MARK,
    )
    move_group = Node(
        package="moveit_ros_move_group", executable="move_group",
        output="screen", condition=IfCondition(LaunchConfiguration("move_group")),
        parameters=[moveit_config.to_dict(), wall_clock, {MODEL_PARAM: tool_model}],
        ros_arguments=MARK,
    )
    arm_control = Node(
        package="barc_arm_control", executable="arm_control",
        output="screen", condition=IfCondition(LaunchConfiguration("arm_control")),
        parameters=[wall_clock],
    )

    return LaunchDescription([
        DeclareLaunchArgument("rsp", default_value="true",
                              description="Start robot_state_publisher"),
        DeclareLaunchArgument("move_group", default_value="true",
                              description="Start move_group"),
        DeclareLaunchArgument("arm_control", default_value="true",
                              description="Start arm_control"),
        rsp, move_group, arm_control,
    ])
