"""Full simulator bring-up: Gazebo (physics + controllers) + MoveIt2 move_group
+ RViz with the MotionPlanning plugin.

Plan and execute from RViz: the planned trajectory is sent to the Gazebo
arm_controller (FollowJointTrajectory) and the arm moves in physics.

The arm is spawned WITHOUT the tool marker (include_tool:=false) so its kinematic
model matches the one MoveIt was configured with (arm_no_tool).

  ros2 launch sim_gazebo sim_moveit.launch.py                       # GUI + RViz
  ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false \
        gz_args:="-s -r -v1 empty.sdf"                              # headless
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    use_sim_time = {"use_sim_time": True}
    start_rviz = LaunchConfiguration("rviz")
    gz_args = LaunchConfiguration("gz_args")

    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="sim_moveit_config")
        .to_moveit_configs()
    )

    # 1) Gazebo + ros2_control + robot_state_publisher (no tool, to match MoveIt)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("sim_gazebo"), "launch", "gazebo.launch.py"])),
        launch_arguments={"include_tool": "false", "gz_args": gz_args}.items(),
    )

    # 2) move_group (planning); talks FollowJointTrajectory to the Gazebo arm_controller
    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=[moveit_config.to_dict(), use_sim_time],
    )

    # 3) RViz with the MotionPlanning plugin (optional)
    rviz = Node(
        package="rviz2", executable="rviz2", output="screen",
        condition=IfCondition(start_rviz),
        arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("sim_moveit_config"), "config", "moveit.rviz"])],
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
        DeclareLaunchArgument("gz_args", default_value="-r -v4 empty.sdf",
                              description="Gazebo args; '-s -r -v1 empty.sdf' for headless"),
        gazebo, move_group, rviz,
    ])
