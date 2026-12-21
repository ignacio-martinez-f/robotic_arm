# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The stand-in for a maker's gripper driver: ros2_control on mock hardware.

What a real gripper's ROS 2 driver would be (Robotiq, Franka's hand, a gripper
on parallel_gripper_controller): a controller manager and its controllers,
serving control_msgs/action/ParallelGripperCommand on
/<namespace>/gripper_controller/gripper_cmd. It knows nothing of BARC; the
adapter (gripper_adapter_py / _cpp) is what does.

Everything under a namespace (default example_gripper), so that its
/joint_states, robot_description and tf never mix with the arm's.

    ros2 launch barc_tool_examples gripper_driver.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start the stand-in driver: robot_state_publisher, the controller manager
    and the spawners of the joint state broadcaster and the gripper controller."""
    # Its files are beside it: found from here, it also runs by path
    # (ros2 launch <share>/gripper_driver/gripper_driver.launch.py).
    share = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(share, "gripper.urdf"), encoding="utf-8") as fh:
        urdf = fh.read()
    ns = LaunchConfiguration("namespace")
    # tf stays inside the namespace: the arm's tree is BARC's.
    tf_inside = [("/tf", "tf"), ("/tf_static", "tf_static")]
    cm = ["--controller-manager", "controller_manager"]
    return LaunchDescription([
        # The namespace of every node here, and so of the topics the adapter reads.
        DeclareLaunchArgument("namespace", default_value="example_gripper"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=ns, parameters=[{"robot_description": urdf}],
             remappings=tf_inside, output="log"),
        Node(package="controller_manager", executable="ros2_control_node",
             namespace=ns, parameters=[os.path.join(share, "controllers.yaml")],
             output="log"),
        Node(package="controller_manager", executable="spawner", namespace=ns,
             arguments=["joint_state_broadcaster"] + cm, output="log"),
        Node(package="controller_manager", executable="spawner", namespace=ns,
             arguments=["gripper_controller"] + cm, output="log"),
    ])
