# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Full simulator bring-up: Gazebo (physics + controllers) + MoveIt2 move_group
+ RViz with the MotionPlanning plugin.

Plan and execute from RViz: the planned trajectory is sent to the Gazebo
arm_controller (FollowJointTrajectory) and the arm moves in physics.

  ros2 launch barc_gazebo sim_moveit.launch.py                       # GUI + RViz
  ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
        gz_args:="-s -r -v1"                                        # headless
  ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
        gz_args:="-s -r -v1" world:=my_world.sdf                    # another world

`world` is handed down to gazebo.launch.py, which appends it to gz_args and
looks bare names up in barc_gazebo/worlds and ~/.local/share/barc/worlds.
`initial_sim_time` (default 0) goes down the same way: the second the
simulated clock starts at, which sim_stack.sh sets to the wall time so that
each new Gazebo stamps later than the last.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

from barc_utils.base_correction import planner_mappings, read_correction
from barc_utils.fitted import MODEL_PARAM, planner_model


def generate_launch_description():
    use_sim_time = {"use_sim_time": True}
    start_rviz = LaunchConfiguration("rviz")
    gz_args = LaunchConfiguration("gz_args")
    world = LaunchConfiguration("world")
    initial_sim_time = LaunchConfiguration("initial_sim_time")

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

    # 1) Gazebo + ros2_control + robot_state_publisher
    #
    # Gazebo brings up no RViz of its own: its argument is gz_rviz (default
    # false) precisely so this file's rviz:="true" cannot leak into it through
    # launch-configuration inheritance and open a second window.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("barc_gazebo"), "launch", "gazebo.launch.py"])),
        launch_arguments={"gz_args": gz_args, "world": world,
                          "initial_sim_time": initial_sim_time}.items(),
    )

    # 2) move_group (planning); talks FollowJointTrajectory to the Gazebo arm_controller
    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=[moveit_config.to_dict(), use_sim_time, {MODEL_PARAM: tool_model}],
    )

    # 3) RViz with the MotionPlanning plugin (optional)
    rviz = Node(
        package="rviz2", executable="rviz2", output="screen",
        condition=IfCondition(start_rviz),
        arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("barc_moveit_config"), "config", "moveit.rviz"])],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            use_sim_time,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz MotionPlanning"),
        # The --gui-config must be spelled out here, not only in gazebo.launch.py:
        # this file declares its own gz_args and passes it into the include, so
        # its default is the one that wins. The same goes for world.
        DeclareLaunchArgument("world", default_value="arm_world.sdf",
                              description="World file: a bare name from barc_gazebo/worlds or "
                                          "~/.local/share/barc/worlds, or a path"),
        DeclareLaunchArgument("gz_args", default_value=[
                                  "-r -v4 --gui-config ",
                                  PathJoinSubstitution([FindPackageShare("barc_gazebo"),
                                                        "config", "gui.config"])],
                              description="Gazebo args without the world; '-s -r -v1' for "
                                          "headless"),
        DeclareLaunchArgument("initial_sim_time", default_value="0",
                              description="Simulated time the clock starts at, s; "
                                          "sim_stack.sh passes the wall time, so each Gazebo "
                                          "stamps later than the last and no buffer that "
                                          "outlives the port sees time go backwards"),
        gazebo, move_group, rviz,
    ])
