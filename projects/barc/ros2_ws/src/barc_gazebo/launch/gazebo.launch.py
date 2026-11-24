"""Spawn the arm in Gazebo Harmonic with gz_ros2_control.

Brings up Gazebo (the world named by the `world` argument, arm_world.sdf by
default), robot_state_publisher (sim time), the arm entity, a /clock bridge,
and the joint_state_broadcaster + arm_controller (their spawners with long
timeouts; the reason is beside them).
The robot_description is the simulation assembly (arm.gazebo.xacro), which
pulls the shared model from barc_description and adds the Gazebo layer.

The world is its own argument, not the tail of gz_args, so that whoever opens
the simulator port can pick one without having to rewrite the rest of the
Gazebo command line. Bare names are looked up in this package's worlds/ and in
~/.local/share/barc/worlds/, the operator's own worlds, outside git.

The simulated clock starts at `initial_sim_time` seconds (default 0, Gazebo's
own). sim_stack.sh passes the wall time of the moment it opens the port: every
Gazebo then stamps later than the one before it, so the tf buffers of the nodes
that outlive the port take the new session's transforms instead of discarding
them as older than what they already hold.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

import xacro

from barc_utils.fitted import sim_model
from barc_utils.paths import data_path


def generate_launch_description():
    sim_pkg = FindPackageShare("barc_gazebo")
    desc_pkg = FindPackageShare("barc_description")
    ros_gz_sim = FindPackageShare("ros_gz_sim")
    model = PathJoinSubstitution([sim_pkg, "urdf", "arm.gazebo.xacro"])

    start_rviz = LaunchConfiguration("gz_rviz")
    gz_args = LaunchConfiguration("gz_args")
    world = LaunchConfiguration("world")
    initial_sim_time = LaunchConfiguration("initial_sim_time")

    # The operator's own worlds live out of git, in the data folder, like the
    # routines and the tool library. Created here when missing, so the first
    # launch on a fresh clone leaves behind the folder where a world goes
    # instead of a path that points at nothing.
    data_worlds = data_path("worlds")
    os.makedirs(data_worlds, exist_ok=True)

    # Gazebo resolves package:// (model://) mesh URIs via GZ_SIM_RESOURCE_PATH.
    # The meshes live in barc_description, so point it at that package's share parent.
    # The two worlds/ folders ride on the same variable, so `world` can be a
    # bare file name. This package's goes first: the stock arm_world.sdf is
    # the one that answers to that name even if a copy sits in the data
    # folder.
    set_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.pathsep.join([
            os.path.dirname(get_package_share_directory("barc_description")),
            os.path.join(get_package_share_directory("barc_gazebo"), "worlds"),
            data_worlds,
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]))

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model]),
            value_type=str),
        "use_sim_time": True,
    }

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim, "launch", "gz_sim.launch.py"])),
        # The world goes last: gz sim takes its LAST positional argument as
        # the world, so a caller that also ends gz_args in a world name gets
        # this one instead, and with the default it is the same file.
        # --initial-sim-time is added here and not left to gz_args for the
        # same reason as the world: whoever opens the port sets the start of
        # the clock without rewriting, and so without copying, the rest of
        # the Gazebo command line.
        launch_arguments={"gz_args": [gz_args, " --initial-sim-time ",
                                      initial_sim_time, " ", world]}.items(),
    )
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[robot_description])

    # GAZEBO'S COPY CARRIES THE TOOL, robot_state_publisher's does not. The
    # fitted tool (barc_utils.fitted.sim_model) goes into the arm Gazebo
    # spawns and controls, with its joints free; the rest of the system keeps
    # the bare arm on /robot_description, and the tool is drawn and moved in
    # RViz by tool_manager, as with the real arm. The copy is held by a node
    # of its own, sim_description: a robot_state_publisher whose outputs go
    # nowhere anyone listens, there only to serve the model as a parameter
    # (gz_ros2_control reads it from there: arm.ros2_control.xacro) and as a
    # topic (the spawn).
    tool_map, tool_joints = sim_model()
    sim_xml = xacro.process_file(
        os.path.join(get_package_share_directory("barc_gazebo"), "urdf", "arm.gazebo.xacro"),
        mappings=tool_map).toxml()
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
    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    # The spawners get time. Jazzy's spawner waits --service-call-timeout
    # (10 s by default) for each answer of the controller manager and then
    # CALLS AGAIN. While Gazebo, move_group and the rest start at once,
    # load_controller can take longer than that: the second call then finds
    # the controller already loaded ("A controller named ... was already
    # loaded"), the spawner exits 1 and the controller stays loaded and
    # inactive -- for the broadcaster, move_action up and no /joint_states
    # for good. A call timeout well past any load leaves one call per
    # service. --controller-manager-timeout bounds the wait for the
    # manager's services to appear (0, the default, waits for ever): long,
    # because they appear with the arm's entity, and bounded, so that a
    # Gazebo that never loads its plugin ends the spawner instead of leaving
    # it hanging. What still goes wrong -- a spawner that dies anyway --
    # link_manager sees as a stack with move_action and no /joint_states,
    # and relaunches it.
    spawner_args = ["--controller-manager-timeout", "120",
                    "--service-call-timeout", "60"]
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster"] + spawner_args,
               output="screen")
    arm_ctrl = Node(package="controller_manager", executable="spawner",
                    arguments=["arm_controller"] + spawner_args,
                    output="screen")
    # The tool's, when it has joints that move: tool_manager drives them
    # (/tool_controller/commands) and reads them back
    # (/tool_state_broadcaster/joint_states).
    tool_ctrl = [Node(package="controller_manager", executable="spawner",
                      arguments=["tool_state_broadcaster", "tool_controller"] + spawner_args,
                      output="screen")] if tool_joints else []
    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                condition=IfCondition(start_rviz),
                arguments=["-d", PathJoinSubstitution([desc_pkg, "rviz", "arm.rviz"])],
                parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        set_resource_path,
        # Named gz_rviz, not rviz: an included launch file inherits the parent's
        # launch configurations, and sim_moveit.launch.py has its own "rviz".
        DeclareLaunchArgument("gz_rviz", default_value="false", description="Also open RViz"),
        # Our own world (barc_gazebo/worlds/arm_world.sdf), not the stock
        # empty.sdf: its lighting is controlled, so model colours keep their
        # saturation and the look does not depend on the installed Gazebo.
        # GZ_SIM_RESOURCE_PATH above already covers this package's share dir
        # and the data folder's worlds.
        DeclareLaunchArgument("world", default_value="arm_world.sdf",
                              description="World file: a bare name from barc_gazebo/worlds or "
                                          "~/.local/share/barc/worlds, or a path"),
        DeclareLaunchArgument("gz_args", default_value=[
                                  "-r -v4 --gui-config ",
                                  PathJoinSubstitution([sim_pkg, "config", "gui.config"])],
                              description="Gazebo args without the world; use '-s -r -v1' "
                                          "for headless"),
        DeclareLaunchArgument("initial_sim_time", default_value="0",
                              description="Simulated time the clock starts at, s; "
                                          "sim_stack.sh passes the wall time, so each Gazebo "
                                          "stamps later than the last and no buffer that "
                                          "outlives the port sees time go backwards"),
        gazebo, rsp, sim_description, clock_bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm_ctrl] + tool_ctrl)),
        rviz,
    ])
