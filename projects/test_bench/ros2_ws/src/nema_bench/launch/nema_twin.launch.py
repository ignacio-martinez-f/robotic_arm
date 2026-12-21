# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Launch file of the NEMA digital twin: every node of the bench, in a Xephyr window.

It starts a nested Xephyr display (:10), `joy_node`, `robot_state_publisher`, the
panel (`nema_gui`), RViz2, the four nodes of this package (`system_config`,
`motion_controller`, `input_router`, `system_watchdog`) and `xephyr_resize`. The
micro-ROS agent is not started here: `scripts/launch_nema_bench.sh` starts it
before this file.

Arguments, all set by `scripts/launch_nema_bench.sh`:
  transport     'usb' (default) or 'wifi'. Passed to `system_watchdog`, which hands
                it to the reset script.
  reset_script  path of `reset_p4.sh`, from RESET_SCRIPT of `config/paths.env`.
                Empty (default) disables the automatic reset.
  config_dir    folder of the `config.yaml` of `system_config`, from
                NEMA_RUNTIME_DIR of `config/paths.env`. Empty (default) uses
                `~/.nema_bench`.
A bare `ros2 launch` runs with the defaults.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Geometry of the Xephyr display [px]. The panel takes GUI_W columns on the left
# and RViz2 the rest (xephyr_resize keeps that ratio).
XEPHYR_DISPLAY = ':10'
XEPHYR_W = 1920
XEPHYR_H = 1080
GUI_W = 420


def generate_launch_description():
    """Build the launch description: the arguments, the nodes and their start order."""
    package_name = 'nema_bench'

    # ---- Argument: active micro-ROS transport (set by the launcher) ----
    # Forwarded to the system_watchdog as a parameter, so it knows which mode to
    # pass to reset_p4.sh when it resets the firmware after the link stays down.
    transport_arg = DeclareLaunchArgument(
        'transport',
        default_value='usb',
        choices=['usb', 'wifi'],
        description='Active micro-ROS transport. Determines how the watchdog '
                    'resets the firmware (USB DTR/RTS or WiFi UDP magic).')
    transport = LaunchConfiguration('transport')

    # ---- Argument: firmware-reset script path (set by the launcher) ----
    # Forwarded to the system_watchdog, so the automatic reset calls the bench's
    # own reset_p4.sh. The launcher sets it from RESET_SCRIPT of
    # projects/test_bench/config/paths.env. Empty (a bare 'ros2 launch') disables
    # the automatic reset.
    reset_script_arg = DeclareLaunchArgument(
        'reset_script',
        default_value='',
        description='Path to reset_p4.sh for watchdog auto-recovery. '
                    'Empty disables the auto-recovery reset.')
    reset_script = LaunchConfiguration('reset_script')

    # ---- Argument: runtime config folder (set by the launcher) ----
    # Forwarded to system_config as the location of its config.yaml. The launcher
    # sets it from NEMA_RUNTIME_DIR of projects/test_bench/config/paths.env. Empty
    # (a bare 'ros2 launch') lets system_config use its default (~/.nema_bench).
    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        default_value='',
        description="Directory holding system_config's config.yaml. "
                    'Empty uses the node default (~/.nema_bench).')
    config_dir = LaunchConfiguration('config_dir')

    urdf_file = os.path.join(
        get_package_share_directory(package_name), 'urdf', 'nema.urdf'
    )
    rviz_file = os.path.join(
        get_package_share_directory(package_name), 'rviz', 'nema.rviz'
    )
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    gui_ratio = GUI_W / XEPHYR_W

    # QT_QPA_PLATFORM=xcb forces the X11 backend even when the host desktop uses
    # Wayland (Ubuntu 24.04 and later). Without it Qt ignores DISPLAY=:10 and does
    # not appear in Xephyr.
    xephyr_env = {
        'DISPLAY': XEPHYR_DISPLAY,
        'QT_QPA_PLATFORM': 'xcb',
    }

    # ---- 1. Nested Xephyr display ----
    xephyr = ExecuteProcess(
        cmd=['Xephyr', XEPHYR_DISPLAY,
             '-screen', f'{XEPHYR_W}x{XEPHYR_H}',
             '-no-host-grab', '-resizeable',
             '-title', 'Nema Digital Twin'],
        output='log'
    )

    # ---- 2. Gamepad ----
    # autorepeat_rate=20 [Hz]: publishes every 50 ms even if the stick does not
    # move. The freshness check of input_router (joy_stale_s) needs it to tell a
    # stick held still from a frozen Bluetooth link.
    joy_node = Node(
        package='joy', executable='joy_node',
        name='joy_node', output='log',
        parameters=[{'autorepeat_rate': 20.0}]
    )

    # ---- 3. Robot State Publisher ----
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='log'
    )

    # ---- 4. Control panel (nema_gui) ----
    nema_gui = Node(
        package=package_name, executable='nema_gui',
        name='nema_gui', output='screen',
        additional_env={
            **xephyr_env,
            'NEMA_GUI_X': '0',
            'NEMA_GUI_Y': '0',
            'NEMA_GUI_W': str(GUI_W),
            'NEMA_GUI_H': str(XEPHYR_H),
        },
        on_exit=Shutdown()
    )

    # ---- 4a. System config (single source of truth) ----
    # Serves the configuration (joints, tools, system_tuning, feature_flags, ...)
    # from <config_dir>/config.yaml: the services /system_config/get, set, list
    # and save, and the latched topic /system_config/changes for hot reload. It is
    # listed first among the nodes because the motion_controller reads it at start.
    system_config = Node(
        package=package_name, executable='system_config',
        name='system_config', output='log',
        parameters=[{'config_dir': config_dir}],
    )

    # ---- 4b. Motion controller (brain) ----
    # Holds the state machine (ESTOP latch, PLAY pause, velocity/position mutex),
    # serves /ui/intent/safety and /ui/intent/pos_incr, runs the action
    # /ui/intent/move_to_position and publishes the state on /controller_state.
    # Without it the panel and the gamepad cannot move the motor. It reads the
    # tunables and limits from system_config at start (waits up to 5 s, and keeps
    # its defaults if system_config is silent).
    motion_controller = Node(
        package=package_name, executable='motion_controller',
        name='motion_controller', output='log',
    )

    # ---- 4c. Input router (gamepad -> intents) ----
    # Reads /joy and sends the controller the same intents the panel sends (the
    # same topics, services and action). Without it the gamepad does not control
    # the motor, and the motor is operated only with the on-screen controls.
    input_router = Node(
        package=package_name, executable='input_router',
        name='input_router', output='log',
    )

    # ---- 4d. System watchdog (supervision and recovery) ----
    # Connection timing, link ping, the STATUS line, and the automatic reset with
    # reset_p4.sh after a sustained link down. 'transport' is the mode it passes to
    # the script; 'reset_script' is the script, empty disables the reset.
    system_watchdog = Node(
        package=package_name, executable='system_watchdog',
        name='system_watchdog', output='log',
        parameters=[{'transport': transport, 'reset_script': reset_script}],
    )

    # ---- 5. 3D visualizer (RViz2) ----
    # The initial position comes from the nema.rviz config (X: 380, Width: 1540).
    # There is no on_exit=Shutdown: if rviz2 fails to load the xcb plugin over
    # Xephyr (it can, intermittently), the rest of the system stays operational
    # with the 2D panel only.
    rviz2 = Node(
        package='rviz2', executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        additional_env=xephyr_env,
        output='log',
    )

    # ---- 6. Layout manager (xephyr_resize) ----
    # Keeps the panel and RViz2 tiled at the same ratio when Xephyr is resized, and
    # puts the windows back if anyone moves them. It starts 1.5 s after the launch
    # (delayed_resize), 1 s after the panel and RViz2 (delayed_ui, 0.5 s), so both
    # have time to open and register their titles in X11.
    xephyr_resize = Node(
        package=package_name, executable='xephyr_resize',
        name='xephyr_resize',
        additional_env={
            **xephyr_env,
            'NEMA_GUI_RATIO': f'{gui_ratio:.4f}',
        },
        output='screen'
    )

    # Start delays [s] after the launch begins; see the notes of 5 and 6.
    delayed_ui = TimerAction(period=0.5, actions=[nema_gui, rviz2])
    delayed_resize = TimerAction(period=1.5, actions=[xephyr_resize])

    return LaunchDescription([
        transport_arg,  # argument, set by the launcher
        reset_script_arg,  # argument, set by the launcher
        config_dir_arg,  # argument, set by the launcher
        xephyr,
        joy_node,
        robot_state_publisher,
        system_config,  # first: the config backend
        motion_controller,  # then its clients
        input_router,
        system_watchdog,
        delayed_ui,
        delayed_resize,
    ])
