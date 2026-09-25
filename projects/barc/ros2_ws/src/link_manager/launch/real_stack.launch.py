"""The real arm's stack on this side of the agent: robot_state_publisher and move_group.

What scripts/barc/arm_stack.sh raises beside the micro-ROS agent for the USB
and WiFi ports, the counterpart of the simulator's sim_moveit.launch.py
without Gazebo:

  ros2 launch link_manager real_stack.launch.py                    # both
  ros2 launch link_manager real_stack.launch.py rsp:=false         # move_group alone
  ros2 launch link_manager real_stack.launch.py move_group:=false  # rsp alone

The two switches exist so a piece that died can be relaunched on its own,
without a second copy of the one left standing.

THE WALL CLOCK
Both run with use_sim_time false. A real arm has no /clock: with simulated
time and nobody publishing it, robot_state_publisher's transforms and
move_group's current state would wait on a clock that never starts.

THE PLAIN URDF
robot_state_publisher publishes arm_description's arm_no_tool.urdf as it is:
the model the simulator's own description builds on, without the Gazebo and
ros2_control layer, which belongs to the simulated arm. Its joints and limits
are the same, so the nodes that read /robot_description see one arm on every
port. move_group takes its description from arm_moveit_config, as it does on
the simulator, so planning does not change with the port.

THE MARK
Both nodes carry `barc_stack:=real` on their command line (a parameter
neither of them uses). robot_state_publisher and move_group are foreign
processes with the same command line as the simulator's; the mark is how
arm_stack.sh tells ITS pieces apart, to report them, to refuse to start
beside the simulator's, and to take down only its own
(PATTERN_REAL_RSP and PATTERN_REAL_MOVEIT in nodes_common.sh).

WHAT IT DOES NOT DO
Serve /arm_controller/follow_joint_trajectory. That action belongs to whoever
drives the real joints, beside the firmware; move_group plans here and
executes through it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# On the command line of both nodes: see THE MARK above. arm_stack.sh matches
# this exact text.
MARK = ["-p", "barc_stack:=real"]


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory("arm_description"),
                        "urdf", "arm_no_tool.urdf")
    with open(urdf, encoding="utf-8") as f:
        description = f.read()

    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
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
        parameters=[moveit_config.to_dict(), wall_clock],
        ros_arguments=MARK,
    )

    return LaunchDescription([
        DeclareLaunchArgument("rsp", default_value="true",
                              description="Start robot_state_publisher"),
        DeclareLaunchArgument("move_group", default_value="true",
                              description="Start move_group"),
        rsp, move_group,
    ])
