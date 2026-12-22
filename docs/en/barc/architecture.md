> Spanish version: [../../es/barc/architecture.md](../../es/barc/architecture.md)
> Both files have the same structure; change them together.

# BARC architecture

Every package page explains its own node. This page explains how they add up:
which processes exist, what each channel between them carries, and which of the
decisions below are load-bearing rather than habit. Details of one node are
linked, not repeated. The table of contents of the whole manual is
[../index.md](../index.md).

## The three layers

```
+---------------------------------------------------------------------------+
| APPLICATION   mode_manager   motion_controller   input_router              |
|               routine_manager  tool_manager        system_watchdog           |
|               link_manager   (opens and closes the port below)             |
|               peripherals:   barc_gui   gamepad_driver   barc_translator    |
+----------------------------------|----------------------------------------+
    /move_action   /sequence_move_group   /compute_ik   /compute_fk
+----------------------------------v----------------------------------------+
| PLANNING      move_group, plan only                                        |
|               Pilz plans LIN and CIRC and blends routine sequences         |
|               Model: barc_moveit_config                                    |
+----------------------------------|----------------------------------------+
    /arm_controller/follow_joint_trajectory
    (motion_controller executes here everything that moves the arm: the
     trajectories move_group planned for it, every jog step -- no plan, no
     collision check, no planning latency -- and the hold order)
+----------------------------------v----------------------------------------+
| SIMULATION    Gazebo Harmonic + gz_ros2_control                            |
|               arm_controller (JointTrajectoryController), 200 Hz           |
|               joint_state_broadcaster    robot_state_publisher             |
|               ros_gz_bridge -> /clock                                      |
+----------------------------------|----------------------------------------+
    /joint_states   /tf   /tf_static   /robot_description   /clock
                    (back up to both layers above)
```

The two lower layers are the **SIM port's stack**. The launcher does not start
them: `link_manager` raises them with `sim_stack.sh` when the simulator port is
opened and lowers them when it is closed. The application layer comes up first,
on the wall clock, with no port.

With **USB or WiFi** the application layer is the same, and what stands below
it is the real arm's stack, raised by `arm_stack.sh`:

```
+---------------------------------------------------------------------------+
| APPLICATION   the same nodes, the same door, the same /link_state          |
+----------------------------------|----------------------------------------+
    /move_action   /sequence_move_group   /compute_ik   /compute_fk
+----------------------------------v----------------------------------------+
| PLANNING      move_group, plan only    robot_state_publisher (plain URDF)  |
+---------------------------------------------------------------------------+
    /arm_controller/follow_joint_trajectory, from motion_controller
+---------------------------------------------------------------------------+
| CONTROLLER    arm_control: resamples each trajectory and feeds it to the   |
|               firmware's ring in chunks, and carries the host's emergency  |
|               stop down to it (this box and the ones above: the wall       |
|               clock, from link_manager's real_stack.launch.py)             |
+----------------------------------|----------------------------------------+
    arm_interfaces: the firmware's topics, down and up
+----------------------------------v----------------------------------------+
| AGENT         micro_ros_agent: serial on the USB device, or udp4           |
+----------------------------------|----------------------------------------+
    XRCE-DDS over the serial line, or over the arm's own WiFi network
+----------------------------------v----------------------------------------+
| FIRMWARE      the arm's controller (an ESP32-P4): plays the ring with its  |
|               own clock; publishes /joint_states and /estop_button;         |
|               stops at once and cuts the drives on its button or on Estop  |
+---------------------------------------------------------------------------+
```

There is no `/clock` below the application layer here: the real arm runs on the
wall clock, and so does everything that talks to it. `arm_control` stands where
Gazebo's controller stands on the simulator port: it serves the same action
under the same name, and the firmware plays what it is fed with its own clock.
What is shared between the two stacks is the **contract** above the executor:
the `FollowJointTrajectory` action and `/joint_states`. Whoever serves that
action owns the arm, and nothing above it knows which arm it is driving or over
which wire.

The model is layered the same way. `barc_gazebo/urdf/arm.gazebo.xacro` includes
`barc_description/urdf/arm.urdf.xacro` and adds the simulator-only parts, among
them the `ros2_control` system (`arm.ros2_control.xacro`, with the
`gz_ros2_control/GazeboSimSystem` plugin). On the real arm `ros2_control` does
not execute at all. The real stack publishes the plain URDF
(`arm_no_tool.urdf`) from `barc_description`, which has the same joints and
limits. See [barc_description](../packages/barc_description.md) and
[barc_gazebo](../packages/barc_gazebo.md).

## Who authorises, who moves, who is the door, who owns the port

| | |
|---|---|
| **`mode_manager` authorises, and never commands** | It publishes `/system_state`: what is allowed right now. It holds no client of any kind, so it cannot cause motion. |
| **`motion_controller` is the only node that moves the arm** | It is the only holder of a `FollowJointTrajectory`, `MoveGroup` or `MoveGroupSequence` client in the workspace. |
| **`input_router` is the only door an operator command comes through** | The only client a peripheral holds that can change anything is `TriggerAction` on `input_router/ui_action`. Its other clients only read. Neither the GUI nor the pad knows `mode_manager` or `motion_controller` exists. |
| **`link_manager` is the only node that opens and closes a port** | It publishes `/link_state` and runs the port's stack script. It watches the stack's processes and never talks to `move_group`. |

The first three rows are one grep each, run from `projects/barc/ros2_ws/src`:

```sh
# row 1: no output. mode_manager holds no client of any kind.
grep -n 'create_client\|ActionClient' barc_mode_manager/barc_mode_manager/*.py

# row 2: three hits, all in motion_controller. Nothing else in the workspace
# can reach the planner or the trajectory controller.
grep -rn 'ActionClient(' --include='*.py' --include='*.cpp' . \
  | grep -v __pycache__ | grep 'MoveGroup\|FollowJointTrajectory'

# row 3: five hits. Two are TriggerAction (the GUI's and the pad's). The other
# three are the GUI's and only read: Translate, to barc_translator; LoadRoutine,
# to routine_manager, which hands back a routine's steps for the Routines tab;
# and GetPositionFK, to move_group.
grep -rn 'create_client\|ActionClient' --include='*.py' --include='*.cpp' \
     barc_gui/ barc_gamepad_driver/ | grep -v __pycache__
```

The peripherals are peripherals. `launch_barc.sh` brings the system up with
neither of them, and that is not a debugging convenience: an installation with
no screen that takes its orders over ssh wants no GUI and no pad, and the door
is what makes that the same system rather than a second one. With no option
the launcher starts the interface alone; the pad is switched on and off while
the rest runs (from the interface, or with `gamepad.sh`), and `barc_headless.sh`
starts the system with neither. See [scripts.md](scripts.md).

The door is a service that takes two strings, so a shell is a peripheral like
any other:

```sh
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"
```

`barc_cmd.sh` makes this call from a terminal. The whole vocabulary, and what
to read to learn whether the arm actually got there, is in
[terminal.md](terminal.md).

```
   barc_gui ----.                          Neither peripheral can reach
                |  TriggerAction           mode_manager or motion_controller.
   gamepad_ ----+--> input_router/ui_action
   driver  |
           `--- JogStep on /gamepad_driver/jog
                     |
                     v
             +----------------+
             |  input_router  |   THE ONLY DOOR
             +----------------+
               |      |      |
   service     |      |      |  /jog_step  (validated against the URDF limits
   clients <---+      |      |              it read from /robot_description)
   (mode_manager,     |      +--------------------------.
    link_manager...)  |                                 |
      MoveToPosition  |                                 |
      ExecuteRoutine    v                                 v
              +----------------------------------------------+
              |             motion_controller                |  THE ONLY MOVER
              +----------------------------------------------+
                |   |              |                  |
   /execution_  |   | MoveGroup /  | LoadRoutine        | ToolCommand
   state        |   | MoveGroup-   v                  v
                |   | Sequence  +-----------------+  +--------------+
                v   |           | routine_manager |  | tool_manager |
      +--------------+          +-----------------+  +--------------+
      | mode_manager |  <-- /link_state --  link_manager       |
      |  AUTHORISES  |                      (the port)         v
      +--------------+                              /tf_static  (the tcp frame)
             |
             |  /system_state, latched
             v
      read by motion_controller, input_router, gamepad_driver,
      system_watchdog, link_manager, tool_manager and the GUI.
      Nobody is COMMANDED by it.
```

## The nodes

Twenty-one packages live in `projects/barc/ros2_ws/src/`. Eleven of them run a
node of their own; the table lists those. A package is named `barc_<node>` (the
node's short name), except `arm_interfaces`, whose name is compiled into the
firmware.

| Node | Package | Role | Started |
|---|---|---|---|
| `mode_manager` | [barc_mode_manager](../packages/barc_mode_manager.md) | Publishes `/system_state`. Owns the estop latch, the alarm state, the drives, the reference frame and the work origins; derives `NO_PORT` and `DISCONNECTED` from `/link_state`. | launcher, first (core) |
| `system_watchdog` | [barc_system_watchdog](../packages/barc_system_watchdog.md) | Judges symptoms into alarms. The only node that orders the arm's emergency stop and drivers (through `arm_control`), and the only publisher of `/link_ok`. | launcher, second |
| `link_manager` | [barc_link_manager](../packages/barc_link_manager.md) | Owns the port: publishes `/link_state`, opens and closes the port's stack (`sim_stack.sh` for SIM, `arm_stack.sh` for USB and WiFi), restarts the clock nodes on the port's clock, walks the reconnection ladder. | launcher (core) |
| `tool_manager` | [barc_tool_manager](../packages/barc_tool_manager.md) | The tool library, the tool actions, and the `tcp` frame on `/tf_static`. | launcher (`--no-tool` skips it) |
| `routine_manager` | [barc_routine_manager](../packages/barc_routine_manager.md) | Stores and serves taught routines and runs the teaching session. Never moves anything. | launcher (`--no-routines` skips it) |
| `input_router` | [barc_input_router](../packages/barc_input_router.md) | The door. Validates, arbitrates between peripherals, and calls everything else. | launcher (core) |
| `motion_controller` | [barc_motion_controller](../packages/barc_motion_controller.md) | Turns an authorised request into motion. Serves `move_to_position` and `execute_routine`; runs routines with logic. | launcher (core) |
| `gamepad_driver` | [barc_gamepad_driver](../packages/barc_gamepad_driver.md) | The pad, with its `joy_node`. | on request (`--pad`, `--both`, `gamepad.sh`) |
| `barc_translator` | [barc_translator](../packages/barc_translator.md) | Translates other nodes' strings for whoever displays them. | with the interface |
| `barc_gui` | [barc_gui](../packages/barc_gui.md) | Qt/C++ interface with RViz embedded. A second node, `barc_gui_view`, serves the 3D view. | launcher by default (`--gui`, `--both`) |
| `arm_control` | [barc_arm_control](../packages/barc_arm_control.md) | The trajectory server of the real arm and the only node that talks to the firmware. | `arm_stack.sh`, with USB and WiFi |

The other ten packages run nothing on their own:

| Package | What it is |
|---|---|
| [barc_utils](../packages/barc_utils.md) | What every node must do identically: the heartbeat, the event-log line, the latched QoS, the repo and data paths, the rotation convention. |
| [barc_interfaces](../packages/barc_interfaces.md) | The messages, services and actions the application speaks. |
| [arm_interfaces](../packages/arm_interfaces.md) | The contract with the firmware: fourteen messages, contract version 3. Kept apart so the firmware is not rebuilt with every change of the application. |
| [barc_routine_logic](../packages/barc_routine_logic.md) | The language of a routine with logic; `routine_manager` loads with it and `motion_controller` runs with it. |
| [barc_description](../packages/barc_description.md) | The model, shared by the simulated and the real arm. |
| [barc_gazebo](../packages/barc_gazebo.md) | The SIM port's stack: worlds, controllers, launch files. |
| [barc_moveit_config](../packages/barc_moveit_config.md) | The planning model. |
| [barc_tool_sdk](../packages/barc_tool_sdk.md) | BARC's side of a tool that has a node of its own (Python and C++). |
| [barc_tool_examples](../packages/barc_tool_examples.md) | Tools written with the SDK; they run only when a fitted tool's sheet starts them. |
| [barc_signal_examples](../packages/barc_signal_examples.md) | Not BARC: producers of a routine's signals, started by hand. BARC knows them only as topics. |

The ports' stacks are not in the node table, because the launcher starts none
of them. SIM: Gazebo, `robot_state_publisher`, the `/clock` bridge and
`move_group`. USB and WiFi: the micro-ROS agent, `robot_state_publisher`,
`move_group` and `arm_control`. `link_manager` starts, stops and watches them;
`system_watchdog` judges the nodes of the layer, not the pieces of a port's
stack.

`system_watchdog` treats `routine_manager`, `tool_manager` and `gamepad_driver`
as optional (and the launcher adds `barc_gui` and `barc_translator` when it
starts them). Absent, they raise nothing. **Optional buys silence about never
appearing, not about dying**: one that was running and went quiet is still
reported (a NOTICE, which blocks nothing).

## How they talk

### Topics

LATCHED throughout this system means exactly `KeepLast(1) + RELIABLE +
TRANSIENT_LOCAL` (`barc_utils.qos.LATCHED`). Every other topic is on the default
volatile profile with a queue. "Published by" and "Read by" are the nodes of the
code; names were checked in it.

| Topic | Type | Published by | Read by | Latched | Carries |
|---|---|---|---|---|---|
| `/system_state` | `barc_interfaces/SystemState` | `mode_manager` | `motion_controller`, `input_router`, `gamepad_driver`, `system_watchdog`, `link_manager`, `tool_manager`, `barc_gui`, tools built on the SDK | yes | What is allowed right now. Republished at `publish_rate` as well as on change, so a reader can tell a dead publisher from an unchanged state. |
| `/link_state` | `barc_interfaces/LinkState` | `link_manager` | `mode_manager`, `system_watchdog`, `input_router`, `tool_manager`, `barc_gui` | yes | The port, its phase and session, and what each port offers. On change only. |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | `system_watchdog` | `barc_gui`, `mode_manager` | yes | What is wrong now. `mode_manager` reads it only to withdraw a `NOTICE` whose cause is gone. |
| `/estop_button` | `std_msgs/Bool` | `system_watchdog` with SIM or no port; the firmware with USB and WiFi | `mode_manager` | yes | The physical button, published on change only. |
| `/link_ok` | `std_msgs/Bool` | `system_watchdog` | `mode_manager`, `link_manager` | no, on purpose | The arm is reachable (`/joint_states` is arriving), on every port. Published on every check, so there is nothing to retain. |
| `/execution_state` | `barc_interfaces/ExecutionState` | `motion_controller` | `mode_manager`, `link_manager` | no | What the arm is executing. It is what makes `mode_manager` report JOG, MOVE or AUTO: it is told, it does not grant. Its `model` says whether the planner's TCP matches the fitted tool's; a stale model makes `link_manager` relaunch `move_group`. |
| `/jog_step` | `barc_interfaces/JogStep` | `input_router` | `motion_controller` | no | One increment, already checked against the joint limits. |
| `/gamepad_driver/jog` | `barc_interfaces/JogStep` | `gamepad_driver` | `input_router` | no | The pad's raw increment, before validation. |
| `/input_router/ui_jog` | `barc_interfaces/JogStep` | nobody | `input_router` | no | The first entry of `jog_sources`: a slot for a screen that jogs by topic. The GUI jogs through the door service, so nothing publishes here. |
| `/arm_position` | `barc_interfaces/ArmPosition` | `mode_manager` | `barc_gui` | no | Where the arm is in the three systems: BPos (TCP from `base_link`), MPos (flange from the machine zero), WPos (TCP from the active zero). Computed once, for every interface. |
| `/tf_static` (`machine_zero`, `work_0` .. `work_N`) | `tf2_msgs/TFMessage` | `mode_manager` | `motion_controller` | yes (tf2's profile) | The work spaces as frames: goals, jogs and routine points written in a space are resolved through TF. |
| `/tf_static` (`tcp`) | `tf2_msgs/TFMessage` | `tool_manager` | `motion_controller`, `mode_manager`, `barc_gui` | yes (tf2's profile) | The fitted tool's working point on the flange. |
| `/tf` | `tf2_msgs/TFMessage` | `robot_state_publisher` | `motion_controller`, `mode_manager`, `barc_gui` | no | The live TCP pose. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (Gazebo) with SIM; the firmware, through the agent, with USB and WiFi | `motion_controller`, `input_router`, `routine_manager`, `system_watchdog`, `barc_gui`; `arm_control` and `link_manager` with USB and WiFi | no | Where the joints are; also what "the arm is reachable" is judged by. |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` of the port's stack | `motion_controller`, `input_router`, the GUI's RViz | yes | The model. Joint limits and axes are read from here, not copied into parameters, so they cannot go stale behind the planner. |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge`, SIM only | every node on `use_sim_time`; `link_manager` while a clock restart waits for it | no | Simulated time. See [The two clocks](#the-two-clocks). |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | the ten Python nodes, through `barc_utils.heartbeat` | `system_watchdog`, `link_manager`, `barc_gui` | no | The only way to tell an idle node from a wedged one. `barc_gui` publishes none. |
| `/ui/event_log` | `barc_interfaces/EventLog` | the ten Python nodes, through `barc_utils.eventlog` | `barc_gui` | no | One line for the operator's log pane, in English; the GUI asks `barc_translator` for the Spanish. |
| `/arm_fault` | `arm_interfaces/ArmFault` | `system_watchdog` while it simulates faults (SIM or no port); the firmware with USB and WiFi | `system_watchdog`, `barc_gui` | no | What the machine says about itself: the fault and the joint, no text. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | `arm_control` | `mode_manager`, `barc_gui` | yes | Whether the real arm may be armed and why not: who the firmware is, its contract version against this BARC's, the failing checks of the arming checklist, the drivers on. Nobody publishes it with SIM. |
| `/arm_encoders` | `arm_interfaces/EncoderState` | `arm_control` | `barc_gui` | no (reliable) | Each encoder's angle, whether it reads, the configured control modes and the result of the last zero or mode change. |
| `/arm_tool_config`, `/arm_tool_outputs` | `arm_interfaces/ToolConfig`, `ToolOutputs` | `tool_manager` | `arm_control`, which relays them to the firmware | config yes; outputs reliable | How the tool's ports are used and what each does on a stop and a CAN loss; each `set` of an action. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus` | `arm_control`, relaying the firmware | `tool_manager` | no (reliable) | The tool's ports as the node has them. |
| `/arm_console_in`, `/arm_console_out` | `std_msgs/String` | in: whoever types a console command; out: `arm_control` | `arm_control`; whoever reads the answers | no (reliable) | The firmware's console inside the session. |
| `/tool_state` | `barc_interfaces/ToolState` | `tool_manager` | `link_manager`, `mode_manager`, `routine_manager`, `barc_gui` | yes | What tool is fitted and whether it is busy. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | `tool_manager` | `routine_manager`, `barc_gui` | yes | The tools available and their actions. |
| `/tool_description` | `std_msgs/String` | `tool_manager` | the GUI's RViz | yes | The fitted tool's URDF, for the 3D view. |
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | `routine_manager` | `barc_gui` | yes | The routine list and the library folder. |
| `/teach_state` | `barc_interfaces/TeachState` | `routine_manager` | `input_router`, `barc_gui` | yes | The teaching session's cursor and draft. |
| `/playback_state` | `barc_interfaces/PlaybackState` | `motion_controller` | `barc_gui` | yes | Where the running routine is, for observers that did not start it. |
| `/routine_values` | `barc_interfaces/RoutineValues` | `motion_controller` | `barc_gui`, `barc_cmd.sh status` | yes | The signals and variables of the running routine with logic, for watching only. |
| `/routine_capture` | `barc_interfaces/RoutineCapture` | `motion_controller` | nobody in BARC | no | Where a guarded move ended (`capture:`). |
| a routine's signals | what its `signals:` header says | other nodes (`sub`); `motion_controller` (`pub`) | `motion_controller` (`sub`) | as declared | Subscribed and published only while that routine runs. BARC's own topics and types are refused as signals. |
| `/controller_bindings` | `barc_interfaces/ControllerBindings` | `gamepad_driver` | `barc_gui` | yes | What each control on the pad does in the current profile. |
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `gamepad_driver` | no | The raw pad. `joy`, never `joy_linux`: `joy_linux` does not reconnect over Bluetooth. |
| `/gamepad_driver/joy`, `/gamepad_driver/ui_request` | `sensor_msgs/Joy`, `std_msgs/String` | `gamepad_driver` | `barc_gui` | no | The pad in the canonical order, and what the pad asks of the screen. |

The firmware's own topics sit under its node's name (`<firmware>`, the
`firmware_node` parameter of `arm_control`) and exist with USB and WiFi only.
`arm_control` is the only node that talks to them:

| Topic | Type | Way | Carries |
|---|---|---|---|
| `<firmware>/trajectory_chunk` | `TrajectoryChunk` | host to arm | The samples of a trajectory. |
| `<firmware>/exec_command` | `ExecCommand` | host to arm | STOP of the trajectory held. |
| `<firmware>/estop` | `Estop` | host to arm | The host's emergency stop and its release, repeated every 0.5 s while it holds. |
| `<firmware>/drives` | `Drives` | host to arm | Which drivers are on, a mask, repeated every 0.5 s while any is on. |
| `<firmware>/zero_joint`, `<firmware>/control_mode` | `ZeroJoint`, `ControlMode` | host to arm | One encoder's zero; each joint open or closed loop. |
| `<firmware>/tool_config`, `<firmware>/tool_outputs`, `<firmware>/console_in` | `ToolConfig`, `ToolOutputs`, `ConsoleLine` | host to arm | The tool's ports; the console. |
| `<firmware>/exec_status` | `ExecStatus` | arm to host | What the ring holds and plays, who holds the arm stopped, which drivers are energised, which arming checks fail. 20 Hz and on change. |
| `<firmware>/firmware_info` | `FirmwareInfo` | arm to host, latched | Who the firmware is and the contract version it was built with, when each session opens. |
| `<firmware>/encoders`, `<firmware>/tool_status`, `<firmware>/console_out` | `EncoderState`, `ToolStatus`, `ConsoleLine` | arm to host | The encoders; the tool's ports; the console. |

All types are in `arm_interfaces`; the fields are on the
[arm_interfaces page](../packages/arm_interfaces.md).

### Services

Every `~/` service resolves under its node's name: `~/set_mode` of
`mode_manager` is `/mode_manager/set_mode`. Types are `barc_interfaces` unless
qualified; `Trigger` and `SetBool` are `std_srvs`.

| Service | Type | Server | Called by | For |
|---|---|---|---|---|
| `/input_router/ui_action` | `TriggerAction` | `input_router` | `barc_gui`, `gamepad_driver` | THE DOOR: one string action plus one string argument. Dispatch is by method name (`_act_<action>`), so an unknown action fails by name. `success` means dispatched, not done. |
| `/mode_manager/set_mode` | `SetMode` | `mode_manager` | `input_router` | Ask for a mode (TEACH is the one state you ask for). |
| `/mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager` | `input_router` | Pick the jog and goal frame. |
| `/mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager` | `input_router` | Choose absolute or one of the relative work spaces. |
| `/mode_manager/set_zero`, `clear_zero` | `SetZero`, `Trigger` | `mode_manager` | `input_router`; `motion_controller` (`set_zero`, for a routine's `work_zeros:`) | Mark or unmark a work zero. |
| `/mode_manager/estop` | `Trigger` | `mode_manager` | `input_router` | Request a stop. Not a toggle: a retried call must not release the stop. |
| `/mode_manager/rearm` | `Trigger` | `mode_manager` | `input_router` | Release a requested stop. |
| `/mode_manager/enable`, `disable`, `homed` | `Trigger` | `mode_manager` | `input_router` | The power-on protocol. See [below](#the-power-on-protocol). |
| `/mode_manager/set_driver` | `SetDriver` | `mode_manager` | `input_router` | One driver, or all, on or off by hand. |
| `/mode_manager/clear_alarm` | `Trigger` | `mode_manager` | `input_router` | Clear a detected fault. Whatever detected it raises it again on the next check. |
| `/mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager` | `system_watchdog`; `motion_controller` (a routine that failed) | The one `mode_manager` service the door does not call. Nodes report symptoms, the watchdog judges, `mode_manager` is told. |
| `/link_manager/set_port`, `rescan` | `SetPort` | `link_manager` | `input_router` (`connect`, `rescan`) | Open a port with an option (for SIM, the world), or look again at what each port offers. |
| `/link_manager/disconnect`, `reset_world` | `Trigger` | `link_manager` | `input_router` | Close the port; put the simulator's loose objects back. |
| `/motion_controller/set_playback` | `SetPlayback` | `motion_controller` | `input_router` | Play, pause or stop the running routine. STOP here is an operating decision, not an emergency stop. |
| `/routine_manager/save_waypoint`, `list_routines`, `edit_routine`, `set_library_path`, `teach` | `SaveWaypoint`, `ListRoutines`, `EditRoutine`, `SetLibraryPath`, `TeachCommand` | `routine_manager` | `input_router` | Teach a position, list, edit, relocate the library, drive the teaching session. |
| `/routine_manager/load_routine` | `LoadRoutine` | `routine_manager` | `motion_controller`, `barc_gui` | A routine's points: `motion_controller` when it runs it, the GUI to show its steps. |
| `/tool_manager/command` | `ToolCommand` | `tool_manager` | `input_router`, `motion_controller` | Act on the fitted tool. `motion_controller` calls it between routine segments, with the arm still. |
| `/tool_manager/set_tool`, `edit_tool` | `SetTool`, `EditTool` | `tool_manager` | `input_router` | Fit or remove a tool (changes the `tcp` frame); edit a sheet. |
| `/barc_translator/translate` | `Translate` | `barc_translator` | `barc_gui` | Translate a string for display. Without it the GUI shows the original text and nothing else breaks. |
| `/system_watchdog/expect_restart` | `Trigger` | `system_watchdog` | `restart_app.sh`, `restart_clock_nodes.sh`, `link_manager` | "I am about to kill nodes on purpose." Called before the kill, so the cure for an alarm does not raise one. |
| `/system_watchdog/expect_stop/<node>` | `Trigger` | `system_watchdog`, one per on-demand node (`gamepad_driver`) | `gamepad.sh stop` | The same, for switching the pad off. |
| `/system_watchdog/simulate_estop_button` | `SetBool` | `system_watchdog` | `input_router` | Press or release the button the simulator does not have. Refused with USB or WiFi open: the button is the firmware's. |
| `/system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog` | by hand | Make the arm report a fault, to exercise the whole path. Refused with USB or WiFi open. |
| `/arm_control/estop` | `SetBool` | `arm_control` | `system_watchdog` | Engage (`true`) or release (`false`) the host's emergency stop. USB and WiFi only. |
| `/arm_control/set_drives` | `SetDrives` | `arm_control` | `system_watchdog` | The drivers' mask, from `SystemState.drives`. USB and WiFi only. |
| `/arm_control/zero_joint`, `set_control_mode` | `ZeroJoint`, `SetControlMode` | `arm_control` | `input_router` | One encoder's zero; each joint open or closed loop. They answer with the firmware's result. USB and WiFi only. |
| `/compute_ik`, `/compute_fk` | `moveit_msgs/GetPositionIK`, `GetPositionFK` | `move_group` | `motion_controller` (both); `barc_gui` (`/compute_fk`) | Poses to joint values, for goals and for every cartesian jog step; joint values to a TCP position. |

### Actions

| Action | Type | Server | Client | For |
|---|---|---|---|---|
| `move_to_position` | `barc_interfaces/MoveToPosition` | `motion_controller` | `input_router` | One destination: joints, a pose, or a stored waypoint. |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | `motion_controller` | `input_router` | Play back a stored routine. |
| `/move_action` | `moveit_msgs/MoveGroup` | `move_group` | `motion_controller` | Free planning for a single destination; plan only. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | `move_group` (Pilz capability) | `motion_controller` | A run of routine moves as one blended sequence, so the arm does not halt at every taught point; plan only. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | the JTC inside Gazebo with SIM; `arm_control` with USB and WiFi | `motion_controller` | Everything that moves the arm: planned trajectories, jog steps, the hold. The one call that is identical in simulation and on the real arm. |
| `<tool node>/execute` | `barc_interfaces/ToolAction` | a tool's own node, built on `barc_tool_sdk` | `tool_manager` | One action of an external tool. See [tools.md](tools.md). |

`move_to_position` and `execute_routine` are written **without a leading slash
on both sides**, server and client. In the default namespace they are
`/move_to_position` and `/execute_routine`, but relative names mean the two
sides travel together if the application layer is launched inside a namespace.
Absolute, the servers would move under the namespace and the clients would stay
at the root: nothing raises, and the symptom is actions that never answer. The
service clients of the layer are relative too. What stays absolute is MoveIt's
(`/move_action`, `/sequence_move_group`, `/compute_ik`, `/compute_fk`) and the
controller's action: they are part of the port's stack, not of the layer.

Two paths reach the arm on purpose. A destination is planned by `move_group`:
free planning, collision aware, seconds of work. A jog step is not: half a
millimetre needs no obstacle avoidance, and paying planning latency per stick
tick would make jogging feel like wading. Steps resolve through `/compute_ik`.
Both end on the same action, `/arm_controller/follow_joint_trajectory`, sent by
`motion_controller`. `move_group` plans and hands the plan back, because a
routine paused partway has to be resumed from the plan, and a controller's
reason for giving up has to reach the operator. See
[barc_motion_controller](../packages/barc_motion_controller.md).

`barc_gui` never appears in a "Published by" column, and that is not an
omission: `grep -rn create_publisher barc_gui/` returns nothing. It subscribes,
and everything it does it does through a service call. It publishes no
heartbeat either. That is quiet rather than noisy because an optional node with
no beat on record is skipped (`nodes_alarm` in the watchdog's `alarm_rules.py`),
and `launch_barc.sh` lists `barc_gui` among the optional nodes when it starts
it. A GUI that was never opened and a GUI that was closed look the same from the
watchdog's seat, which is the right answer for a screen and would be the wrong
one for anything that moves.

## Routines with logic

A routine may read and write topics (its `signals:`), keep variables, wait,
branch, loop, call subroutines, compute its points, react during a motion
(`watch:`) and stop a move on a signal (guarded moves). To write one, read
[routines_guide.md](routines_guide.md); the file format is in
[barc_routine_manager](../packages/barc_routine_manager.md), "Signals and
logic".

```
routine file --routine_manager--> compiled list (barc_routine_logic: blocks -> jumps)
             --load_routine-----> motion_controller: an interpreter over the list,
                                  moves still flown as Pilz sequences between
                                  logic steps; a signal manager subscribes and
                                  publishes the header's topics while it runs
```

- **It runs inside AUTO, below the stop.** Stop, Pause and the emergency stop
  act on a routine with logic exactly as on one without. No signal can arm the
  arm, release a stop or bypass a mode, and a `pub` on BARC's own topics or
  types is refused at load.
- **It is not a safety function.** A signal is a topic: late, lost or wrong. A
  dead-man read through a signal pauses a routine; it does not guard a person.
  A value older than its `stale` is unknown, and an unknown value makes false
  the comparison it is in.
- **A logic failure is a halt, with the reason**: `ALARM_ROUTINE_FAILED`,
  `SEVERITY_HALT` (the arm stops, power kept), `routine '<name>', step
  '<step>': <why>`.
- **It is written in the file.** The screen shows a routine with logic (its
  blocks indented, what it waits for, its signals and variables live) but does
  not edit it: teaching and edits by index are refused for it. What the program
  leaves out is in [not_done.md](not_done.md).

## The latched-QoS rule

The topics marked latched above are latched because each is a state, and a
state that only speaks when it changes leaves whoever arrives later with
nothing. `barc_utils.qos.LATCHED` is the one profile, on both ends.

**A subscriber with the default QoS on one of those does not get the retained
sample.** DDS lets the connection form (a TRANSIENT_LOCAL writer satisfies a
VOLATILE reader), so there is no error, no warning and no clue. The subscriber
waits for the next change, and on a topic that only speaks on change that may be
hours away or never come.

`/estop_button` is where that costs most. It is published on change and only on
change. A `mode_manager` subscribing to it VOLATILE and restarted with the
button down would come back believing the button is up, report IDLE, and
publish `allow_jog`, `allow_goal` and `allow_routine` true: authorising motion
with the emergency stop engaged. `restart_app.sh` with the button down is the
short path to that symptom. The subscription carries the same latched profile
as the publisher (in `ModeManager.__init__`), and
`barc_mode_manager/test/test_estop_qos.py` guards it.

**The mistake also runs the other way, and that one is louder.** A
TRANSIENT_LOCAL reader against a VOLATILE writer is an incompatible pair: the
link never forms at all. `/link_ok` is exactly that case: the watchdog
republishes it every cycle from a VOLATILE publisher, so `mode_manager` and
`link_manager` subscribe with the default QoS on purpose. Asking for
TRANSIENT_LOCAL there would silently disconnect the one topic that gates all
motion.

The rule that comes out of it: **match the publisher.** A panel that reads
`/tool_state` or `/routine_catalogue` has to subscribe latched, or it opens blank
and stays blank until somebody changes the tool or the library. `barc_gui` does
this in `bridge.cpp`. `ros2 topic echo` is not proof that a hand-written
subscriber will work: it inspects the publishers first and switches itself to
TRANSIENT_LOCAL when they all are. A hand-written subscriber does no such thing.

## The two clocks

`/clock` is not free: every node on `use_sim_time` subscribes to it and spends
CPU timestamping, and `/joint_states` adds more. Two files set the two rates:
`barc_gazebo/worlds/arm_world.sdf` (`max_step_size` 4 ms, so `/clock` ticks at
250 Hz) and `barc_gazebo/config/controllers.yaml` (`update_rate: 200`, the
`controller_manager` loop and with it `/joint_states`). The application layer
has no need of millisecond control, so it does not pay for a faster clock. The
cube world (`cube_stacking.sdf`) steps at 2 ms, because a gripper holding a part
needs it, and `/clock` ticks at 500 Hz there. The measurements are on the
[barc_gazebo page](../packages/barc_gazebo.md), "Performance".

**The rule: a node that does not interact with the simulator directly does not
need its clock.** The launcher starts every node on the wall clock. The two that
need the port's clock are restarted on it by `link_manager` when a port opens,
and on the wall clock again when it closes (`restart_clock_nodes.sh sim` and
`restart_clock_nodes.sh real`).

**The clock comes with the executor.** Each port's stack brings the clock the
arm behind it lives on: Gazebo publishes `/clock` and its stack runs on it; the
real arm has no `/clock`, and its stack (the agent, `robot_state_publisher`,
`move_group`, `arm_control`) runs on the wall clock. So opening a port is always
the same act: raise the stack, restart the two clock nodes on the port's clock
(`sim` or `real`), and only then `CONNECTED`. With USB or WiFi that restart lands
on the clock they were already on, and it is done all the same: one path for
three ports, and a clock that is never switched under a running node.

| Node | `use_sim_time` with SIM open | Why |
|---|---|---|
| `motion_controller` | true | It stamps the trajectories the controller executes and reads TF against simulated time. It also holds both clocks at once: the jog-release deadline is `time.monotonic()` on purpose, because it measures how long a hand has been off a stick, and a paused Gazebo would freeze a simulated deadline. |
| `tool_manager` | true | Its simulated driver sleeps an action's duration on its clock, and it stamps `/tool_state` and `/ui/event_log`. |
| Gazebo, `robot_state_publisher`, `move_group` | true | Set in `sim_moveit.launch.py` and `sim_move_group.launch.py`: part of the port's stack. |
| `robot_state_publisher`, `move_group`, `arm_control` with USB or WiFi | false | Set in `real_stack.launch.py`: the real arm has no `/clock` to wait on. |
| `routine_manager` | false | It only stamps `EventLog` and `RoutineCatalogue`; the points it stores carry no time. |
| `mode_manager` | false | Its only timing is how long a state has been on screen, which is wall time (`time.monotonic`). Its TF lookups ask for the latest transform (`Time()`), so they need no shared clock. |
| `input_router` | false | Validates and forwards. |
| `system_watchdog` | false | Ages heartbeats. A watchdog on a clock that Gazebo can pause stops watching when Gazebo pauses. |
| `link_manager` | false | Watches processes and ages `/link_ok`; it opens the port, it does not live on it. |

**A node that publishes a dynamic transform inherits the port's clock for it**,
because a TF lookup composes the chain and TF cares that the stamps line up. A
mismatch reads like this:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

453 s is simulated time; 1788225129 s is the wall clock. `tool_manager`'s `tcp`
sidesteps that by being a static transform, which holds for all time.

## One connection is one session

The nodes that are not restarted with the port (`barc_gui`, `mode_manager`,
`system_watchdog`) keep state derived from time: tf buffers, RViz's clock, the
last joints, the last arm fault. `link_manager` adds 1 to `session` in
`/link_state` every time it reaches `CONNECTED`, after the clock nodes were
restarted on the port's clock, and each of those nodes empties what depends on
time when it sees `session` change. What is a decision (the stop latch, the base
mode, the work zeros, the tool, the routine library) lives in nodes that are not
restarted, precisely so that it survives. `sim_stack.sh` starts each Gazebo at
the wall time (`initial_sim_time`), so a new session never stamps earlier than
the last one did.

Alarms follow their source: a Close that the operator asked for drops the arm's
alarms and the port stack's and keeps the system's; the stop stays until it is
released. The table is in [barc_mode_manager](../packages/barc_mode_manager.md).

## The power-on protocol

Every connection starts **DISABLED** (`MODE_DISABLED`, `drives_enabled` false):
the firmware boots with its drives off, and the simulator is told the same.
Nothing moves until the operator arms the arm, from the strip at the bottom of
the link panel in the Status tab or with the door's `enable`. The strip shows
*Desarmado*, *Armado* (amber until the first HOME, then green), *En paro* (the
stop latched, the button down), *Liberar paro* (the stop can be released) or
*Rearmar* (disarmed after a stop of an armed arm, or after a driver set by hand:
the arming, under that name); with no port it is grey and cannot be pressed.

1. **Enable.** `input_router` asks `mode_manager/enable`. The state turns IDLE
   with `drives_enabled` true and `drives` 63 (every driver), and
   `system_watchdog`, watching `drives` as it watches `estop_sw`, forwards the
   mask to the arm (`arm_control/set_drives`, which publishes
   `arm_interfaces/Drives`; in the simulator it logs "[sim] would be sent").
   `enable` is refused with no arm, with the stop latched ("rearm first"), with
   a blocking alarm, during a tool change, and on USB and WiFi while
   `/arm_readiness` is not ready ("the arm cannot be armed: <reason>"). That is
   a firmware that has not said who it is, one of another contract version, or
   a failing check of the firmware's arming checklist (CAN, the node, the
   encoders, the drivers, the tilt, the configuration, a latched stop). The
   firmware refuses the order for the same reasons; the check on this side is so
   that the operator reads why.
2. **The first HOME**, at once, sent by `input_router` as soon as the state says
   the drives are on: `home_position` in joints, **unplanned**
   (`MoveToPosition.unplanned`). `motion_controller` hands the controller one
   point, at half the jog's pace (`HOMING_SLOWER` in `goals.py`), without MoveIt
   and without the soft limits. An arm whose drives were off rests where it
   fell, often past a soft limit, and MoveIt refuses to plan from there; joint
   angles need no IK either. Until that HOME ends `homed` is false: only a goal
   is authorised, and `system_watchdog` raises no "joint outside its travel".
   Its end calls `mode_manager/homed`, and from then the soft limits hold.
3. **The tool's `initial` action** (`initial: open` for the grippers), run by
   `tool_manager` on the same edge of `drives_enabled`.

**Disable** (only from IDLE, confirmed in the interface): `input_router` takes
the arm to `rest_position` (a parameter of `input_router`: J1 at 0, J2 and J3
at their limits so that the arm leans back on its shoulder, J5 so that the tool
hangs plumb), and then calls `mode_manager/disable`. Before the first HOME has
ended the way there is unplanned, in joints; after it, planned like any goal.
`mode_manager` refuses `disable` while the arm moves. The next enable starts
from there.

**A stop is in between.** The virtual stop (the host's `Estop`) and the
physical one (the button) do the same to the arm; only their path differs. The
button acts on the hardware in the firmware without asking BARC and reports the
change; BARC latches the stop for the rest of the system. Every joint brakes at
its maximum deceleration, then every driver is cut but J2, J3 and J5; the stop
is latched and every motion blocked. The tool's outputs do what its sheet's
`on_estop` says (the AR4 gripper holds: it does not open on a stop) and an
action running ends. The stop stops the tool but does not lock it: while BARC is
connected the operator may still work it by hand (`tool`, `tool_set`, the Tool
tab). Changing the tool stays refused. **Releasing the stop** (*Liberar paro*,
or the door's `estop` again; for the button, releasing it) **leaves the arm
DISABLED**, with J2, J3 and J5 still holding it: it does not re-arm by itself.
If it was armed when the stop came, `SystemState.rearm_due` is set and the next
arming is called *Rearmar*. **The rearm is exactly the first arming**: the
door's `enable`, the same check of `/arm_readiness`, every driver on, and the
first HOME at once, unplanned and without the soft limits, which hold again when
it ends. `rearm` is refused with a blocking alarm (the encoder-mismatch alarm
is cleared by the release itself), with no link to the arm, and while the
physical button is down (then only the virtual source is cleared).

**What a stop leaves on.** J2 and J3 carry the arm's weight and J5 the wrist's
(the firmware's `DRIVES_HOLD_MASK`; `ExecStatus.drives` reads them). While a
stop holds no order cuts them or turns anything on. Released, they keep holding
until a **new** `Drives` order: the rearm's (`DRIVES_ALL`, after the arming
check), a mask set by hand, or `DRIVES_NONE` with the arm at rest. The same
`seq` repeated only confirms the old order. The stop's sources are the button,
the host's `Estop`, the host silent for 3 s (`STOP_HOST_SILENT`), the CAN bus
silent for 3 s (`STOP_CAN_SILENT`) and a joint that does not follow its order
(`STOP_FOLLOWING`). `mode_manager` latches the stop when one of these three
silent or following sources appears on a real arm (`/arm_readiness`). The rules
of `Drives` are written in `arm_interfaces/msg/Drives.msg`.

**One driver by hand.** The Status tab's Advanced section turns one driver (or
all, joint 0) on or off, after a warning (the door's `set_driver jN:on|off`, or
`all:on|off`; `mode_manager/set_driver`). Only on the real arm over USB or WiFi,
with no stop latched and the arm still, armed or disarmed. It starts from the
drivers as they are (every one when armed, the mask set by hand, or what the
firmware reports) and leaves the arm DISABLED with that mask:
`SystemState.drivers_by_hand` is true, `SystemState.drives` carries the mask, and
every motion is refused until the next enable (shown as *Rearmar*), which turns
every driver on again and wants the first HOME again. All six on by hand is
energised, not armed.

**Zeros at rest.** An encoder's zero (the door's `zero_joint jN`, or one of the
node's buttons held 2 s) is accepted whenever the arm is at rest, armed or
disarmed, also with J2, J3 and J5 holding after a stop or drivers on by hand.
While the arm moves, or with the CAN bus down, it is refused.

**The drives go off.** A power-cut alarm (`SEVERITY_DEENERGISE`) turns the arm
DISABLED, and the next HOME is the first again. A new session or a lost port
turns it DISABLED too; on the real arm J2, J3 and J5 keep holding in that case,
because a firmware that lost its host makes a silent stop and cuts nothing
(`_drives_off_holding` in `mode_manager`). A tool may be changed with the arm
DISABLED.

## Bring-up order, and why

`launch_barc.sh` **never kills anything** and never launches on top of what is
already running; to restart something you take it down first, with `stop.sh`.
Every node starts on the wall clock, and the launcher connects to nothing on its
own. The scripts, their options and logs are in [scripts.md](scripts.md); the
first run is in [getting_started.md](getting_started.md).

1. **`mode_manager`**: who publishes the state first, who consults it after.
   Everything downstream refuses to act without a `SystemState`, because no
   authority has to mean no motion rather than free motion.
2. **`system_watchdog`**, second, in the background with its output on the
   launcher's terminal. It is the only publisher of `/link_ok` and the one that
   answers `expect_restart`, and `link_manager` needs both before the clock
   restart. Its `startup_grace` (20 s) keeps it from judging a half-started
   system: during it, it keeps `/link_ok` current and judges nobody. Its list of
   optional nodes is what this launch asks for plus whatever was already up; the
   pad is on-demand instead, and a stop announced through `expect_stop` raises
   nothing.
3. **`link_manager`**: with `--port` it opens the port at once (`initial_port`),
   so Gazebo and MoveIt load in parallel with the rest of the layer; the clock
   restart waits by itself for `motion_controller` and `tool_manager` to exist.
4. **`tool_manager`**, then **`routine_manager`**: the two optional stores, up
   before anything can ask them for a tool or a routine. `tool_manager` fits the
   tool written in `fitted_tool.yaml` in BARC's data folder, the one that was on
   when BARC last ran, because a tool stays bolted on across restarts; only when
   that file does not exist does the launcher pass `fitted_tool:=ar4_gripper`. A
   bare flange is what you have to ask for: `--no-tool` skips the node, an empty
   `set_tool` removes the tool from a node that is up. The launch files that
   start `move_group` read the same file, so the planner plans for that tool's
   TCP from the start.
5. **`input_router`**: the door, open once there is something behind it.
6. **`motion_controller`**.
7. **The peripherals** that were asked for. With no option, the interface alone:
   `barc_translator` and `barc_gui`. With `--pad` or `--both`, `gamepad_driver`
   first.

Opening the SIM port, from the selector, the door or `--port`: `link_manager`
runs `sim_stack.sh up <world>` (Gazebo headless, the controllers, `move_group`),
waits for `move_action`, `/link_ok` and a `/clock` message, restarts
`motion_controller` and `tool_manager` with `use_sim_time:=true`
(`restart_clock_nodes.sh sim`), and reaches `CONNECTED` once both beat again.
Closing mirrors it: `sim_stack.sh down` and `restart_clock_nodes.sh real`.

Opening USB or WiFi is the same path with the other stack: `link_manager` runs
`arm_stack.sh up usb <device>` or `up wifi` (the micro-ROS agent, then
`robot_state_publisher`, `move_group` and `arm_control` on the wall clock),
waits for `move_action` and for `/joint_states` samples from the arm, which
arrive once its firmware has opened a session with the agent, then for
`/link_ok`, restarts the clock nodes with `restart_clock_nodes.sh real`, and
reaches `CONNECTED` once both beat again. Closing is `arm_stack.sh down` and
`restart_clock_nodes.sh real`, which leaves the serial device free.

`restart_app.sh` restarts the application layer's own nodes (`mode_manager`,
`tool_manager`, `routine_manager`, `input_router`, `motion_controller`, and the
pad if it was on), the ones that were up, in that order and nothing else, on the
clock of the open port. It calls `system_watchdog/expect_restart` first so the
remedy does not raise its own alarm, and it puts back only what was already up.

## Taking it to the real arm

The real arm is reached through two ports, and they differ only below the agent.
Above it (`robot_state_publisher`, `move_group`, `arm_control`, the whole
application layer) USB and WiFi are the same stack, raised by the same script,
watched by the same module (`barc_link_manager/barc_link_manager/stack_arm.py`), and the firmware
speaks the same contract over both. The firmware is described in
[../firmware/overview.md](../firmware/overview.md); the frames between its two
boards are in [../firmware/can_protocol.md](../firmware/can_protocol.md); what
has to be installed on the PC is in [dependencies.md](dependencies.md).

| | USB | WiFi |
|---|---|---|
| The line | the controller board's USB-serial bridge, named by its `/dev/serial/by-id` link | the arm's own network: its controller is the access point |
| The agent | `micro_ros_agent serial`, at the baud rate and `stty` flags that `projects/barc/config/link.env` gives the chip, looked up by its USB ids | `micro_ros_agent udp4`, on `AGENT_UDP_PORT` from the same file |
| What must be true beforehand | a device of a known chip is plugged in | this machine is on `ARM_NETWORK` and holds `AGENT_ADDRESS`, the address the firmware sends its session to; joining is done in the operating system's network settings, and nothing in BARC searches for the arm |
| The second row of the selector | the serial devices, each with its chip | one entry: the network this machine is on, in grey with the reason when it is not the arm's |
| Rung 1 of the reconnection ladder (`link_grace_<port>`) | 3 s: a serial line does not blink | 10 s: a WiFi link blinks, and relaunching for a blink is worse than the blink |

In both, the session is the firmware's to open: it pings the agent until it
answers, and after a relaunched agent or a restarted board it opens a new one by
itself. So `link_manager` waits for the arm rather than looks for it, and a lost
link is repaired on this side only: the agent is relaunched if it died, and the
firmware is never reset, because a firmware that restarts lets go of the drivers
and J2, J3 and J5 hold the arm against gravity.

**What reaches each end of each channel**, per port:

| Channel | Client | Server with SIM | Server with USB or WiFi | With no port |
|---|---|---|---|---|
| `/move_action`, `/sequence_move_group`, `/compute_ik`, `/compute_fk` | `motion_controller` | `move_group` of the SIM stack, simulated clock | `move_group` of the real stack, wall clock | none; `mode_manager` authorises nothing, so nobody asks |
| `/arm_controller/follow_joint_trajectory` | `motion_controller`: goals, routines, jog, the hold | the JTC inside `gz_ros2_control` | `arm_control` | none |
| the firmware's topics (`arm_interfaces`) | `arm_control` | does not exist | the firmware, through the agent | none |
| `/arm_control/estop` | `system_watchdog` | does not exist: the watchdog logs the stop as "[sim] would be sent" | `arm_control` | none |
| `/joint_states` | the readers in the topics table | `joint_state_broadcaster` | the firmware, through the agent | none, so `/link_ok` is false |
| `/robot_description` (latched) | `input_router`, `motion_controller`, the GUI's RViz | `robot_state_publisher`, Gazebo's URDF | `robot_state_publisher`, the plain URDF | none; the nodes start without it and read it when it arrives |
| `/clock` | the nodes on `use_sim_time` | `ros_gz_bridge` | does not exist | does not exist, which is why the layer starts on the wall clock |
| `/estop_button`, `/arm_fault` | `mode_manager`, `system_watchdog` | `system_watchdog`, simulating them | the firmware, through the agent | `system_watchdog`, simulating them |

**The executor is `arm_control`, and the firmware plays.** Neither the cable nor
WiFi can carry a control loop at motor rate, so the arm is not sent set-points.
`arm_control` serves `/arm_controller/follow_joint_trajectory` (the name
`moveit_controllers.yaml` gives), resamples each trajectory to a fixed period
(`period_ms`, 10 by default) with a position and a velocity per joint, and feeds
it in chunks of `SAMPLES_PER_CHUNK` (32) samples into a ring on the controller
board as the ring empties. The firmware plays the ring with its own clock and
computes nothing about the trajectory. The contract between the two is the
package `arm_interfaces` and is all a firmware has to honour on this side; the
fields and the rules of each message are on its
[page](../packages/arm_interfaces.md), and the host side with its parameters is
on the [barc_arm_control page](../packages/barc_arm_control.md).

The firmware says which contract version it was built with when its session
opens (`FirmwareInfo.CONTRACT_VERSION`, **3**), and `arm_control` publishes on
`/arm_readiness` whether it matches, because the micro-ROS agent matches topics
by type name only and a firmware of another version would connect and read the
layout wrong. BARC refuses to arm a firmware of another version.

**Who carries each stop, and which way.** The arm stops three ways, and they
differ in who decides, which way the order travels and what it takes to move
again. The two emergency stops do the same to the arm; they come from opposite
ends:

| | Decided by | Travels | In the firmware | Reported | Released by |
|---|---|---|---|---|---|
| The physical button | the operator, at the arm | nowhere: the button is wired to the firmware, which acts on it without ROS | at once: every joint braked at its maximum deceleration, the ring emptied, the drives cut but J2, J3 and J5, every chunk dropped; `stop` `STOP_BUTTON` | up: `/estop_button` (latched) to `mode_manager`, which latches the stop; `ExecStatus` to `arm_control`, which ends the goal | the button released: that releases the stop (the virtual one follows the button), and the arm stays DISABLED with J2, J3 and J5 holding until it is armed again |
| The host's stop: the door's `estop`, or a `DEENERGISE` alarm | `mode_manager` (`estop_sw`); `system_watchdog` for the alarm | down: `system_watchdog` sees `estop_sw` on `/system_state` and calls `arm_control`'s `~/estop`; `arm_control` publishes `Estop` on `<firmware>/estop` and repeats it every 0.5 s while it holds | the same, within one control period however many chunks are queued; `stop` `STOP_HOST` (`STOP_BOTH` with the button) | `ExecStatus.stop` and `drives` to `arm_control`, which ends the goal, refuses new ones and reports degraded until the release | the release in `mode_manager` (its `rearm`; clearing the alarm, for the alarm): the watchdog calls `~/estop` with `false`, and `arm_control` sends one `Estop` with `engage` false. It clears `STOP_HOST` only; the arm stays DISABLED until it is armed again |
| A trajectory's STOP: stop, pause, a goal over a running one, the hold | `motion_controller`; `arm_control` for a goal that preempts another | down: `ExecCommand` STOP on `<firmware>/exec_command` | the firmware brakes along the path with its ramp and holds; the drives stay powered | `ExecStatus`: `HOLDING` with `ERROR_STOPPED` | nothing: the next trajectory plays |

`motion_controller` holds the arm on the estop edge whichever stop it is, and
`mode_manager` refuses every motion until the stop is released and the arm
armed again. If `arm_control` does not answer, the watchdog says so (a WARN in
the event log), sends the stop again as soon as `arm_control` is back, and the
motion stays held meanwhile. With the simulator there is no firmware to send it
to, and the watchdog logs the order as "[sim] would be sent".

Two seams are worth naming because they are safety, not plumbing. The physical
stop is resolved **in hardware** and never travels the ROS path: the button
reaches the firmware directly, and `/estop_button` only reports it. The virtual
stop goes the other way (`system_watchdog` watching `estop_sw`, `arm_control`
carrying it as `Estop`) and the firmware obeys it the same way, ahead of
anything queued for the trajectory. And **which joints de-energise is firmware
policy**: J2, J3 and J5 hold the arm against gravity, and a stale ROS
configuration that dropped them would turn a safety stop into a fall. `Estop`
says stop, never which joints.

The firmware has two variants of the central board, `hw` (the arm: drivers, CAN,
the stop button) and `mock` (no drivers and no CAN: it plays the ring and
reports the samples as its joint states, so both ports can be tried without the
arm); one build serves USB and WiFi, the port chosen at boot. How BARC is tried
with the `mock` variant is in [barc_link_manager](../packages/barc_link_manager.md),
"Trying USB and WiFi without the arm". The first flash and calibration of the
real boards are in [../firmware/first_flash.md](../firmware/first_flash.md).

| Replaced on USB and WiFi | Kept |
|---|---|
| Gazebo, `gz_ros2_control` and the JTC, by `arm_control` on this side of the agent and the firmware's ring and playback on the other | The **contract**: the `FollowJointTrajectory` action and `/joint_states` |
| `joint_state_broadcaster`, by the firmware publishing `/joint_states` itself | The model, the joints and their limits: the plain URDF is the one the simulated model builds on |
| `/clock` from `ros_gz_bridge`, by no clock at all: everything on the wall clock | `use_sim_time`: nothing to change; `link_manager` restarts the clock nodes on wall time for any port whose clock is real |
| `system_watchdog` simulating `/estop_button` and `/arm_fault`, by the firmware publishing them, and the watchdog's services refuse | The topics themselves, their types and QoS: `/estop_button` latched, `/arm_fault` on change |
| | The whole application layer; `barc_gui` names itself from the port on `/link_state` |
