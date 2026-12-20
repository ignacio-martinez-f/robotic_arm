# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction, Shutdown, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


# ── Xephyr display geometry ───────────────────────────────────────────────────
XEPHYR_DISPLAY = ':10'
XEPHYR_W       = 1920
XEPHYR_H       = 1080
GUI_W          = 420


def generate_launch_description():
    package_name = 'nema_bench'

    # ── Argument: active micro-ROS transport (set by the launcher) ───────────
    # Forwarded to the system_watchdog as a parameter so it knows which mode to
    # pass to reset_p4.sh when it triggers a reset (initial boot and
    # auto-recovery on link DOWN).
    transport_arg = DeclareLaunchArgument(
        'transport',
        default_value='usb',
        choices=['usb', 'wifi'],
        description='Active micro-ROS transport. Determines how the watchdog '
                    'resets the firmware (USB DTR/RTS or WiFi UDP magic).')
    transport = LaunchConfiguration('transport')

    # ── Argument: firmware-reset script path (set by the repo launcher) ──────
    # Forwarded to the system_watchdog so auto-recovery calls the repo's own
    # reset_p4.sh. The launcher sets it from projects/test_bench/config/paths.env. Empty (a bare
    # 'ros2 launch') leaves auto-recovery reset disabled.
    reset_script_arg = DeclareLaunchArgument(
        'reset_script',
        default_value='',
        description='Path to reset_p4.sh for watchdog auto-recovery. '
                    'Empty disables the auto-recovery reset.')
    reset_script = LaunchConfiguration('reset_script')

    # ── Argument: runtime config directory (set by the repo launcher) ────────
    # Forwarded to system_config as the location of its config.yaml. The launcher
    # sets it from projects/test_bench/config/paths.env (NEMA_RUNTIME_DIR). Empty (a bare
    # 'ros2 launch') lets system_config fall back to its default (~/.nema_bench).
    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        default_value='',
        description='Directory holding system_config\'s config.yaml. '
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
    # Wayland (Ubuntu 24.04+). Without it Qt ignores DISPLAY=:10 and does not
    # appear in Xephyr.
    xephyr_env = {
        'DISPLAY':         XEPHYR_DISPLAY,
        'QT_QPA_PLATFORM': 'xcb',
    }

    # ── 1. Nested Xephyr display ──────────────────────────────────────────────
    xephyr = ExecuteProcess(
        cmd=['Xephyr', XEPHYR_DISPLAY,
             '-screen', f'{XEPHYR_W}x{XEPHYR_H}',
             '-no-host-grab', '-resizeable',
             '-title', 'Nema Digital Twin'],
        output='log'
    )

    # ── 2. Gamepad ────────────────────────────────────────────────────────────
    # autorepeat_rate=20: publishes every 50 ms even if the stick does not move.
    # Needed so the freshness check (joy_stale_s) in input_router can tell a
    # "held still stick" apart from a "frozen Bluetooth" link.
    joy_node = Node(
        package='joy', executable='joy_node',
        name='joy_node', output='log',
        parameters=[{'autorepeat_rate': 20.0}]
    )

    # ── 3. Robot State Publisher ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='log'
    )

    # ── 4. Control panel (nema_gui) ───────────────────────────────────────────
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


    # ── 4a. System config (single source of truth) ───────────────────────────
    # Backend that serves the system configuration (joints, tools,
    # system_tuning, feature_flags) from <config_dir>/config.yaml. Services
    # /system_config/get, set, list, save and the latched topic
    # /system_config/changes for hot-reload. Starts FIRST because the
    # motion_controller queries it at boot.
    system_config = Node(
        package=package_name, executable='system_config',
        name='system_config', output='log',
        parameters=[{'config_dir': config_dir}],
    )

    # ── 4b. Motion controller (brain) ─────────────────────────────────────────
    # Node that centralizes the state machine (ESTOP latch, PLAY pause, vel/pos
    # mutex), serves the services (/ui/intent/safety, pos_abs, pos_incr) and
    # publishes the consolidated state on /controller_state. Without it the GUI
    # cannot operate. Client of the config server: reads tunables and limits at
    # boot (2 s timeout, falls back to defaults if the config server is silent).
    motion_controller = Node(
        package=package_name, executable='motion_controller',
        name='motion_controller', output='log',
    )


    # ── 4c. Input router (joystick -> intents) ───────────────────────────────
    # Hardware/semantics adapter. Subscribes to /joy and emits intents to the
    # controller (the same topics/services/action the GUI uses for the slider
    # and buttons). Without this node the gamepad does not control the motor;
    # with the GUI alone the motor is operated only via the on-screen controls.
    input_router = Node(
        package=package_name, executable='input_router',
        name='input_router', output='log',
    )

    # ── 4d. System watchdog (supervision + recovery) ─────────────────────────
    # Initial sync, convergence timing, link ping, STATUS pipeline, and
    # auto-recovery on sustained link DOWN via reset_p4.sh.
    # The 'transport' parameter tells it which mode of the script to invoke.
    system_watchdog = Node(
        package=package_name, executable='system_watchdog',
        name='system_watchdog', output='log',
        parameters=[{'transport': transport, 'reset_script': reset_script}],
    )

    # ── 5. 3D visualizer (RViz2) ──────────────────────────────────────────────
    # The initial position comes from the nema.rviz config (X: 380, Width: 1540).
    # on_exit=Shutdown is intentionally disabled: if rviz2 fails loading the xcb
    # plugin over Xephyr (observed intermittently), the rest of the system stays
    # operational with the 2D GUI only.
    rviz2 = Node(
        package='rviz2', executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        additional_env=xephyr_env,
        output='log',
    )

    # ── 6. Layout manager (xephyr_resize) ─────────────────────────────────────
    # Keeps the GUI/RViz ratio when Xephyr is resized and snaps the windows back
    # if anyone tries to move them. Launched 5 s after the UI so GUI and RViz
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

    delayed_ui     = TimerAction(period=0.5, actions=[nema_gui, rviz2])
    delayed_resize = TimerAction(period=1.5, actions=[xephyr_resize])

    return LaunchDescription([
        transport_arg,        # Configurable argument, set by the launcher
        reset_script_arg,     # Configurable argument, set by the launcher
        config_dir_arg,       # Configurable argument, set by the launcher
        xephyr,
        joy_node,
        robot_state_publisher,
        system_config,        # First: config backend
        motion_controller,    # Then clients
        input_router,
        system_watchdog,
        delayed_ui,
        delayed_resize,
    ])
