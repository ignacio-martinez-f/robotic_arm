"""move_group alone, as the simulator's stack runs it.

The move_group piece of barc_gazebo/sim_moveit.launch.py and nothing else: no
Gazebo, no robot_state_publisher, no /clock bridge. link_manager uses it to
relaunch move_group when only move_group died (the reconnection ladder works
by layers): Gazebo, the clock and the nodes on it are left alone.

Not barc_moveit_config's move_group.launch.py, although it would be shorter:
that one leaves use_sim_time out, and a move_group on the wall clock beside a
simulator answers every plan with "no current state" -- the joint states it
receives are stamped in simulated time.

Keep it in step with sim_moveit.launch.py: same config, same use_sim_time.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from barc_utils.fitted import moveit_mappings


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="barc_moveit_config")
        # The TCP of the tool on the arm: the planner plans for it.
        .robot_description(mappings=moveit_mappings())
        .to_moveit_configs()
    )
    return LaunchDescription([
        Node(
            package="moveit_ros_move_group", executable="move_group",
            output="screen",
            parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
        ),
    ])
