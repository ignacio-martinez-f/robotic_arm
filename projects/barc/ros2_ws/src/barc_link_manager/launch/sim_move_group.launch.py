# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

from barc_utils.base_correction import planner_mappings, read_correction
from barc_utils.fitted import MODEL_PARAM, planner_model


def generate_launch_description():
    """move_group on simulated time, with the fitted tool's model."""
    urdf_map, srdf_map, tool_model = planner_model()
    # The arm's base as this installation measured it (barc_utils.base_correction).
    base = read_correction()[0]
    urdf_map.update(planner_mappings(base))
    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="barc_moveit_config")
        # The tool on the arm, its TCP and its model: the planner plans
        # for it and keeps it clear of everything (barc_utils.fitted).
        .robot_description(mappings=urdf_map)
        .robot_description_semantic(mappings=srdf_map)
        .to_moveit_configs()
    )
    return LaunchDescription([
        Node(
            package="moveit_ros_move_group", executable="move_group",
            output="screen",
            parameters=[moveit_config.to_dict(),
                        {"use_sim_time": True, MODEL_PARAM: tool_model}],
        ),
    ])
