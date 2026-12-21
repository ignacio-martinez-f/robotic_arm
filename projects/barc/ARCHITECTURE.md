# BARC architecture

Every package README explains its own node. This is the page that explains how
they add up: which processes exist, what each channel between them carries, and
which of the decisions below are load-bearing rather than habit.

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
|               OMPL is the default pipeline; Pilz plans LIN and CIRC and    |
|               blends routine sequences.  Model: barc_moveit_config            |
+----------------------------------|----------------------------------------+
    /arm_controller/follow_joint_trajectory
    (motion_controller executes here everything that moves the arm: the
     trajectories move_group planned for it, every jog step -- no plan, no
     collision check, no planning latency -- and the hold order)
+----------------------------------v----------------------------------------+
| SIMULATION    Gazebo Harmonic + gz_ros2_control                            |
|               arm_controller (JointTrajectoryController) @ 200 Hz          |
|               joint_state_broadcaster    robot_state_publisher             |
|               ros_gz_bridge -> /clock                                      |
+----------------------------------|----------------------------------------+
    /joint_states   /tf   /tf_static   /robot_description   /clock
                    (back up to both layers above)
```

The two lower layers are the **SIM port's stack**. They are not started by the
launcher: `link_manager` raises them with `projects/barc/scripts/sim_stack.sh` when the
simulator port is opened, and lowers them when it is closed. The application
layer comes up first, on the wall clock, with no port.

With **USB or WiFi** the application layer is the same, byte for byte, and
what stands below it is the real arm's stack, raised by
`projects/barc/scripts/arm_stack.sh`:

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
| CONTROLLER    arm_control: resamples each trajectory to 10 ms and feeds    |
|               it to the firmware's ring in chunks of 32 samples            |
|               and carries the host's emergency stop down to it             |
|               (this box and the one above: the wall clock, from            |
|               link_manager's real_stack.launch.py)                         |
+----------------------------------|----------------------------------------+
    arm_interfaces: ~/trajectory_chunk, ~/exec_command and ~/estop down,
                    ~/exec_status up
+----------------------------------v----------------------------------------+
| AGENT         micro_ros_agent: serial on the USB device, or udp4           |
+----------------------------------|----------------------------------------+
    XRCE-DDS over the serial line, or over the arm's own WiFi network
+----------------------------------v----------------------------------------+
| FIRMWARE      the arm's controller (an ESP32-P4): plays the ring with its  |
|               own clock; publishes /joint_states and /estop_button         |
|               stops at once and cuts the drives on its button or ~/estop   |
+---------------------------------------------------------------------------+
```

There is no `/clock` below the application layer here: the real arm runs on
the wall clock, and so does everything that talks to it. `arm_control`
stands where Gazebo's controller stands on the simulator port: it serves the
same action under the same name, and the firmware plays what it is fed with its own clock. The contract
between the two, and what is left for the real arm, are in *Taking it to the
real arm* at the end.

The bottom layer is the one that is not real, and the whole design exists to
keep it that way. From `barc_gazebo/urdf/arm.ros2_control.xacro`:

> This is where the simulated arm and the real one part company. Here the
> hardware is GazeboSimSystem. On the real arm ros2_control does not execute
> at all, over USB and over WiFi alike: arm_control, on the host, resamples
> each planned trajectory at a fixed period and ships it in chunks into a ring
> on the ESP32-P4, which plays it back with its own clock and reports the
> joint state. [...] So what survives the swap is not this plugin, it is the
> CONTRACT above it: the FollowJointTrajectory action and /joint_states.

The model is layered the same way. `barc_gazebo/urdf/arm.gazebo.xacro` includes
`barc_description/urdf/arm.urdf.xacro` and adds only the Gazebo-only parts: the
`world` anchor, the `ros2_control` system, the plugin, and a simulator-only
paint job. And `ros2_ws/src/barc_description` holds the same model the real arm
and the MATLAB sizing study use, not a copy of it.

## Who authorises, who moves, who is the door, who owns the port

| | |
|---|---|
| **`mode_manager` authorises, and never commands** | It publishes `/system_state`: what is allowed right now. It has no publisher and no client that can cause motion. |
| **`motion_controller` is the only node that moves the arm** | It is the only holder of a `FollowJointTrajectory`, `MoveGroup` or `MoveGroupSequence` client anywhere in the workspace. |
| **`input_router` is the only door an operator command comes through** | The only client a peripheral holds that can change anything is `TriggerAction` on `input_router/ui_action`; its other clients read (a translation, a routine's steps). Neither the GUI nor the pad knows `mode_manager` or `motion_controller` exists. |
| **`link_manager` is the only node that opens and closes a port** | It publishes `/link_state` and runs the port's stack script. It watches the stack's processes and never talks to `move_group`. |

The first three rows are one grep each, run from `projects/barc/ros2_ws/src`:

```sh
# row 1: no output. mode_manager holds no client of any kind.
grep -n 'create_client\|ActionClient' barc_mode_manager/barc_mode_manager/*.py

# row 2: three hits, all in motion_controller. Nothing else in the workspace
# can reach the planner or the trajectory controller.
grep -rn 'ActionClient(' --include='*.py' --include='*.cpp' . \
  | grep -v __pycache__ | grep 'MoveGroup\|FollowJointTrajectory'

# row 3: four hits. Two are TriggerAction. The other two are the GUI's and
# only read: Translate, to barc_translator, which turns a string into another
# string for display, and LoadRoutine, to routine_manager, which hands back a
# routine's steps for the Routines tab to show.
grep -rn 'create_client\|ActionClient' --include='*.py' --include='*.cpp' \
     barc_gui/ gamepad_driver/ | grep -v __pycache__
```

The peripherals are peripherals. `launch_barc.sh` will bring the system up
with neither of them, and that is not a debugging convenience: an installation
with no screen that takes its orders over ssh wants no GUI and no pad, and the
door is what makes that the same system rather than a second one. With no
option the launcher starts the interface alone; the pad is switched on and off
while the rest runs (the interface's Utilities menu, `gamepad.sh`), and
`barc_headless.sh` starts the system with neither.

The door is a service that takes two strings, so a shell is a peripheral like
any other:

```sh
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"
```

The whole vocabulary, and what to read to learn whether the arm actually got
there, is in the BARC README under *Commanding it with no screen*;
`projects/barc/scripts/barc_cmd.sh` makes this call from a terminal, and
`projects/barc/scripts/TERMINAL.md` is its guide.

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
   19 service  |      |      |  /jog_step  (validated against the URDF limits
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
                |   | Sequence  +---------------+  +--------------+
                v   |           | routine_manager |  | tool_manager |
      +--------------+          +---------------+  +--------------+
      | mode_manager |  <-- /link_state --  link_manager       |
      |  AUTHORISES  |                      (the port)         v
      +--------------+                              /tf_static  (the tcp frame)
             |
             |  /system_state, latched
             v
      read by motion_controller, input_router, gamepad_driver,
      system_watchdog, link_manager and the GUI.  Nobody is COMMANDED by it.
```

## The nodes

| Node | Package | Role | Brought up by default |
|---|---|---|---|
| `mode_manager` | `mode_manager` | Publishes `/system_state`. Owns the estop latch, the alarm state, the reference frame and the work origins; derives `NO_PORT` and `DISCONNECTED` from `/link_state`. | yes (core) |
| `system_watchdog` | `system_watchdog` | Judges symptoms into alarms. The only node that orders the arm's emergency stop (over USB and WiFi through `arm_control`, which carries it to the firmware), and the only publisher of `/link_ok`. | yes, second |
| `link_manager` | `link_manager` | Owns the port: publishes `/link_state` (latched), opens and closes the port's stack (`sim_stack.sh` for SIM, `arm_stack.sh` for USB and WiFi), restarts the clock nodes on the port's clock, and walks the reconnection ladder. | yes (core) |
| `tool_manager` | `tool_manager` | The tool library, the tool actions, and the `tcp` frame on `/tf_static`. | yes (`--no-tool` to skip) |
| `routine_manager` | `routine_manager` | Stores and serves taught routines. Never moves anything. | yes (`--no-routines` to skip) |
| `input_router` | `input_router` | The door. Validates, arbitrates between peripherals, and calls everything else. | yes (core) |
| `motion_controller` | `motion_controller` | Turns an authorised request into motion. Serves `move_to_position` and `execute_routine`. | yes (core) |
| `gamepad_driver` | `gamepad_driver` | The pad, plus its `joy_node`. | on request |
| `barc_translator` | `barc_translator` | Translates other nodes' strings for whoever displays them. | with a GUI |
| `barc_gui` | `barc_gui` | Qt/C++ interface with RViz embedded. Second node `barc_gui_view` for the 3D view. | on request |

Ten rows above; twenty-one packages in `ros2_ws/src`. Seven of the other eleven
build nothing that runs on its own, which is why they are not in the table —
and why counting packages and expecting processes is the first way to get
lost here. Four of them are shared code and vocabulary — `barc`, which holds
what every node has to do identically (the heartbeat, the event log line, the
latched QoS, where the repo and the out-of-git data folder are, the
rotation convention), `barc_interfaces`, the message vocabulary the rest is
written in, and `arm_interfaces`, the thirteen messages the arm's firmware
speaks (contract version 2), kept apart so that the firmware does not have
to be rebuilt with every change of the application, and `barc_routine_logic`,
the language of a routine with logic (expressions, a signal's message field,
the compiler that flattens blocks into jumps), which `routine_manager` loads
with and `motion_controller` runs with. Three are resources with no Python or C++
at all: `barc_description` (the model), `barc_gazebo` (`urdf/`, `worlds/`,
`config/`, `launch/`) and `barc_moveit_config` (the planning model). The last
two are what the SIM port's stack is made of. The seventh, `arm_control`, is
a node, but of the real arm's stack rather than of the layer. The last two
are for tools with a node of their own: `barc_tool_sdk`, BARC's side of such
a node written once (Python and C++), and `barc_tool_examples`, tools written
with it; their nodes run only when a fitted tool's sheet starts them. And
`barc_signal_examples` is not BARC at all: examples of the nodes that feed a
routine's signals (a serial bridge for an Arduino Uno or an ESP32-S3, a
simulated board), started by hand; BARC knows them only as topics.

The ports' stacks are not in the table either, because the launcher starts
none of them: Gazebo, `robot_state_publisher`, the `/clock` bridge and
`move_group` for SIM; the micro-ROS agent, `robot_state_publisher`,
`move_group` and `arm_control` for USB and WiFi. `link_manager` starts and
stops them, and watches them: `system_watchdog` judges the nodes of the
layer, not the pieces of a port's stack.

`system_watchdog` treats `routine_manager`, `tool_manager` and `gamepad_driver` as
optional: absent, they raise nothing. **Optional buys silence about never
appearing, not about dying** — one that was running and went quiet is still a
crash, and is still reported.

## Topics

QoS is the ROS default (VOLATILE, `depth` as shown) unless the row says
LATCHED, which throughout this system means exactly
`KeepLast(1) + RELIABLE + TRANSIENT_LOCAL` (`barc_utils.qos.LATCHED`).

| Topic | Type | Published by | Read by | QoS | For |
|---|---|---|---|---|---|
| `/arm_position` | `barc_interfaces/ArmPosition` | `mode_manager` | `barc_gui` | 10 Hz | Where the arm is in the three systems: BPos (TCP from `base_link`), MPos (flange from the machine zero), WPos (TCP from the active zero, along its axes). Computed once, for every interface. |
| `/tf_static` (`machine_zero`, `work_N`) | `tf2_msgs/TFMessage` | `mode_manager` | `motion_controller` | **LATCHED** | The work spaces as frames: goals, jogs and routine points written in a space are resolved through TF. |
| `/system_state` | `barc_interfaces/SystemState` | `mode_manager` | `motion_controller`, `input_router`, `gamepad_driver`, `system_watchdog`, `link_manager`, `barc_gui` | **LATCHED** | What is allowed right now. Republished on a 5 Hz timer as well as on change, so a watchdog can tell a dead publisher from an unchanged state. |
| `/link_state` | `barc_interfaces/LinkState` | `link_manager` | `mode_manager`, `system_watchdog`, `barc_gui` | **LATCHED** | The port, its phase and session, and what each port offers; on change only. |
| `/execution_state` | `barc_interfaces/ExecutionState` | `motion_controller` | `mode_manager`, `link_manager` (only `model`) | 10 | What the arm is executing. This is what makes `mode_manager` report JOG/MOVE/AUTO — it is told, it does not grant. Its `model` says whether the planner's TCP matches the fitted tool's; STALE makes `link_manager` relaunch `move_group`. |
| `/jog_step` | `barc_interfaces/JogStep` | `input_router` | `motion_controller` | 10 | One increment, already checked against the joint limits. |
| `/gamepad_driver/jog` | `barc_interfaces/JogStep` | `gamepad_driver` | `input_router` | 10 | The pad's raw increment, before validation. |
| `/input_router/ui_jog` | `barc_interfaces/JogStep` | nobody | `input_router` | 10 | The first entry in `jog_sources`: the slot for a screen that jogs by topic. The GUI jogs through the door service instead, so nothing publishes here; it is reserved. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (Gazebo) with SIM; the arm's firmware, through the micro-ROS agent, with USB and WiFi | `motion_controller`, `input_router`, `routine_manager`, `system_watchdog`, `barc_gui`; `link_manager` and `arm_control` while USB or WiFi is in use | 10 | Where the joints are. Also what "the arm is reachable" is judged by, on every port. |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` of the port's stack (Gazebo's URDF with SIM, the plain one with USB and WiFi: the same joints and limits) | `motion_controller`, `input_router`, `barc_gui`'s RViz view | **LATCHED** | The model. Joint limits and joint AXES are read from here rather than copied into parameters, so they cannot go stale behind the planner. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | `robot_state_publisher`; `tool_manager` for `tcp`, on `/tf_static` | `motion_controller`, `mode_manager`, `barc_gui` | tf2's own | The live TCP pose, and the frames a jog can be expressed in. |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge`, with SIM only | every node with `use_sim_time`; `link_manager` only while the clock restart waits for it | 10 | Simulated time. See "The two clocks". |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | every **Python** node — the nine of the layer, and `arm_control` with USB or WiFi — via `barc_utils.heartbeat`; not `barc_gui` | `system_watchdog`, `link_manager`, `barc_gui` | 10 pub / 20 sub | The only way to tell an idle node from a wedged one. |
| `/ui/event_log` | `barc_interfaces/EventLog` | `mode_manager`, `motion_controller`, `input_router`, `routine_manager`, `tool_manager`, `system_watchdog`, `gamepad_driver`, `link_manager`, `barc_translator` (its start-up line); `arm_control` with USB or WiFi | `barc_gui` | 20 pub / 50 sub | One line for the operator's log pane, in English; the GUI asks `barc_translator` for the Spanish. |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | `system_watchdog` | `barc_gui`, `mode_manager` | **LATCHED** | What is wrong now. Latched so an interface opened later learns what was already broken; `mode_manager` reads it only to withdraw a `NOTICE` whose cause is gone. |
| `/estop_button` | `std_msgs/Bool` | `system_watchdog` with SIM or no port; the arm's firmware, through the agent, with USB and WiFi (the watchdog destroys its own publisher then) | `mode_manager` | **LATCHED**, and published ON CHANGE ONLY | The physical mushroom. See the trap below. |
| `/link_ok` | `std_msgs/Bool` | `system_watchdog` | `mode_manager`, `link_manager` | 10, VOLATILE **on purpose** | The arm is reachable: `/joint_states` is arriving, on any port. Published on every check whether or not it changed, so there is nothing to retain. |
| `/arm_fault` | `arm_interfaces/ArmFault` | `system_watchdog`, only with SIM or no port and a fault injected; the arm's firmware with USB and WiFi | `system_watchdog`, `barc_gui` | 10 | What the machine says about itself: the fault and the joint (1..6, 0 for none), no text; the words are the watchdog's. In the simulator nothing speaks here unless a fault is injected. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | `arm_control`, with USB and WiFi | `mode_manager`, `barc_gui` | **LATCHED** | Whether the real arm may be armed, and why not: who the firmware is, its contract version against this BARC's, the arming checklist's failing checks, the drivers on. `mode_manager` refuses `enable` while it is not `ready`. Nobody publishes it with SIM, and nothing waits for it. |
| `/arm_encoders` | `arm_interfaces/EncoderState` | `arm_control`, relaying `<firmware>/encoders` | `barc_gui` (Status tab) | RELIABLE, 10 | Each encoder's own angle and whether it reads, 5 Hz, and the result of the last zero. With USB and WiFi only. |
| `/arm_tool_config`, `/arm_tool_outputs` | `arm_interfaces/ToolConfig`, `ToolOutputs` | `tool_manager` (its firmware driver) | `arm_control`, which relays them to `<firmware>/tool_config` and `tool_outputs` | the config **LATCHED** (and sent again by `arm_control` to every new session of the firmware); the outputs RELIABLE | How the tool's ten ports are used and what each does on a stop, a CAN loss and in the safe mode; each `set` of an action as one message. Raw values. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus` | `arm_control`, relaying `<firmware>/tool_status` | `tool_manager` | RELIABLE | The ports as the node has them, 10 Hz. |
| `/arm_console_in`, `/arm_console_out` | `std_msgs/String` | `/arm_console_in`: whoever types a console command; `/arm_console_out`: `arm_control` | `arm_control`; whoever reads the answers | RELIABLE | The firmware's console inside the session (in USB mode micro-ROS owns the only USB): `arm_control` turns each line into a `ConsoleLine` on `<firmware>/console_in` and each answer back into a string. |
| `/tool_state` | `barc_interfaces/ToolState` | `tool_manager` | `link_manager` (the tool the clock restart puts back), `mode_manager` (its TCP, to enter TOOL_CHANGE when the planner's differs) | **LATCHED** | What tool is fitted and whether it is busy. |
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | `routine_manager` | `barc_gui` | **LATCHED** | The routine list, and the library folder it was read from. |
| `/playback_state` | `barc_interfaces/PlaybackState` | `motion_controller` | `barc_gui` | **LATCHED** | Where the running routine is, for observers that did not start it. |
| `/routine_values` | `barc_interfaces/RoutineValues` | `motion_controller` | `barc_gui` (Routines tab), `barc_cmd.sh status` | **LATCHED** | The signals and variables of the running routine with logic, as text, 5 Hz while it runs; empty when it ends. For watching only. |
| `/routine_capture` | `barc_interfaces/RoutineCapture` | `motion_controller` | nobody in BARC | 10 | Where a guarded move ended (`capture:`), for whoever wants it outside the routine. |
| a routine's signals | what its `signals:` header says | other nodes (`sub`); `motion_controller` (`pub`) | `motion_controller` (`sub`) | as declared: reliable, best effort or latched | Subscribed and published only while that routine runs. BARC's own topics and types are refused as signals. See *Routines with logic*. |
| `/controller_bindings` | `barc_interfaces/ControllerBindings` | `gamepad_driver` | `barc_gui` (pad map) | **LATCHED** | What each control on the pad does in the current profile, and which pad and layout. |
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `gamepad_driver` | 10 | The raw pad, in its own indices. `joy`, never `joy_linux`: `joy_linux` does not reconnect over Bluetooth. |
| `/gamepad_driver/joy` | `sensor_msgs/Joy` | `gamepad_driver` | `barc_gui` (pad map, best effort) | 10 | The pad in the canonical order, read through its layout (`barc_gamepad_driver/layouts.py`). |
| `<firmware>/trajectory_chunk`, `<firmware>/exec_command` | `arm_interfaces/TrajectoryChunk`, `ExecCommand` | `arm_control` | the arm's firmware | RELIABLE | The samples of a trajectory, and STOP. With USB and WiFi only; see *Taking it to the real arm*. |
| `<firmware>/estop` | `arm_interfaces/Estop` | `arm_control` | the arm's firmware | RELIABLE | The host's emergency stop and its release, repeated twice a second while it holds. With USB and WiFi only. |
| `<firmware>/exec_status` | `arm_interfaces/ExecStatus` | the arm's firmware | `arm_control` | RELIABLE | What the ring holds and plays, who holds the arm stopped, which drivers are energised (a mask) and which checks of the arming checklist fail; 20 Hz and on change. |
| `<firmware>/drives`, `<firmware>/zero_joint` | `arm_interfaces/Drives`, `ZeroJoint` | `arm_control` | the arm's firmware | RELIABLE | Which drivers are on, a mask, repeated twice a second while any is on; one encoder's zero. With USB and WiFi only. |
| `<firmware>/control_mode` | `arm_interfaces/ControlMode` | `arm_control` | the arm's firmware | RELIABLE | Each joint open or closed loop, a mask (contract version 3), one per `~/set_control_mode` not refused; the board saves it in its flash. With USB and WiFi only. |
| `<firmware>/firmware_info` | `arm_interfaces/FirmwareInfo` | the arm's firmware | `arm_control` | RELIABLE, TRANSIENT_LOCAL depth 1 | Who the firmware is and the contract version it was built with, when each session opens. |

`barc_gui` never appears in a "Published by" column above, and that is not an
omission: `grep -rn create_publisher barc_gui/` returns nothing. It subscribes,
and everything it does it does through a service call. The heartbeat goes with
the rest: the watchdog never hears from the interface. That is quiet rather than
noisy because an optional node with no beat on record is skipped
(`nodes_alarm` in the watchdog's `alarm_rules.py`), and `launch_barc.sh` does list
`barc_gui` in `optional_nodes` when it is asked for — it is one of the names in
`OPTIONAL_NODES`. A GUI that was never opened and a GUI that was closed
therefore look the same from the watchdog's seat, which is the right answer for
a screen and would be the wrong one for anything that moves.

## Services

Every `~/` service below resolves under its node's name, so `~/set_mode` in
`mode_manager` is `/mode_manager/set_mode`. Types are `barc_interfaces` unless
qualified; `Trigger` and `SetBool` are `std_srvs`.

| Service | Type | Server | Client | For |
|---|---|---|---|---|
| `/input_router/ui_action` | `TriggerAction` | `input_router` | `barc_gui`, `gamepad_driver` | THE DOOR. One string action plus one string argument; dispatch is by method name (`_act_<action>`), so an unknown action fails by name instead of doing nothing. `success` means DISPATCHED, not done. |
| `/mode_manager/set_mode` | `SetMode` | `mode_manager` | `input_router` | Ask for a mode. |
| `/mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager` | `input_router` | Pick the jog/goal frame. Refused while motion is in progress. |
| `/mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager` | `input_router` | Choose absolute or one of the three relative work spaces. |
| `/mode_manager/set_zero` | `SetZero` | `mode_manager` | `input_router`, `motion_controller` | Mark a work zero where the TCP IS, read from TF, per axis, with base_link's or the TCP's axes; or from a BPos pose (`set_zero at:`, a routine's `work_zeros:`). |
| `/mode_manager/clear_zero` | `Trigger` | `mode_manager` | `input_router` | Unmark it. |
| `/mode_manager/estop` | `Trigger` | `mode_manager` | `input_router` | Request a stop. Not a toggle — a retried call must not release the stop. |
| `/mode_manager/rearm` | `Trigger` | `mode_manager` | `input_router` | Release a requested stop. Refused while the physical button is down, and with no link to the arm. Released, the arm stays DISABLED (the owner, 2026-11-30), with J2, J3 and J5 still holding it on the real arm: nothing is energised here. If it was armed at the stop `rearm_due` is set, and its next arming (`enable`, shown as *Rearmar*) is the rearm. |
| `/mode_manager/enable` | `Trigger` | `mode_manager` | `input_router` | Drives on: DISABLED -> IDLE, the first HOME still to do. The first arming and the rearm alike (after a stop, or after drivers set by hand): the same check, every driver on, HOME first; it clears `rearm_due` and `drivers_by_hand`. Refused with no arm, the stop latched ("rearm first": release it), a blocking alarm, a tool change, and on USB and WiFi while `/arm_readiness` is not ready ("the arm cannot be armed: <reason>"). See "Enabling the arm". |
| `/mode_manager/set_driver` | `SetDriver` | `mode_manager` | `input_router` (the door's `set_driver jN:on\|off`, or `all:on\|off` for all six, joint 0 -- all on by hand is not armed, 2026-12-01; the Status tab → Advanced sends it, after a warning) | One driver on or off by hand. Only on the real arm over USB or WiFi, armed or disarmed (the owner, 2026-11-30), with no stop latched and the arm still. It leaves the arm DISABLED with that mask (`drivers_by_hand`; starting from every driver when armed, the mask set by hand, or what the firmware reports, J2, J3 and J5 after a stop) and every motion refused until the next `enable`. |
| `/mode_manager/disable` | `Trigger` | `mode_manager` | `input_router` | Drives off: -> DISABLED. Refused while the arm moves; the door goes to the rest posture first. |
| `/mode_manager/homed` | `Trigger` | `mode_manager` | `input_router` | The first HOME since enabling ended: the soft limits hold. |
| `/arm_control/set_drives` | `SetDrives` | `arm_control` | `system_watchdog` | The drivers to the firmware (`arm_interfaces/Drives`), a mask, from `SystemState.drives`: 63 armed, 0 disarmed, another after one changed by hand. Answers at once; what the arm did comes back in `/arm_readiness`. USB and WiFi only. |
| `/arm_control/zero_joint` | `ZeroJoint` | `arm_control` | `barc_gui` (Status tab, after "are you sure?") | Set one encoder's zero (`arm_interfaces/ZeroJoint`); answers with the firmware's result (`EncoderState.zero_result`), or after 3 s. The firmware obeys only disarmed. USB and WiFi only. |
| `/arm_control/set_control_mode` | `SetControlMode` | `arm_control` | `input_router` (the door's `control_mode closed:jN,...`; the Status tab → Advanced → *Modo de control* sends it, after a question) | Each joint open or closed loop, a mask (`arm_interfaces/ControlMode`, contract version 3). Refused while the arm is armed or moving, or before the firmware said who it is and reported its encoders; answers with the firmware's result (`EncoderState.mode_result`), or after 3 s. USB and WiFi only. |
| `/mode_manager/clear_alarm` | `Trigger` | `mode_manager` | `input_router` | Clear a detected fault. Whatever detected it raises it again on the next check. |
| `/mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager` | `system_watchdog` | The one `mode_manager` service the door does not call — its other twelve all come from `input_router`, the GUI's drivers by hand included — and deliberately: nodes report symptoms, the watchdog judges, `mode_manager` is told. |
| `/link_manager/set_port` | `SetPort` | `link_manager` | `input_router` (`connect`) | Open a port with an option (for SIM, the world). Only from `NO_PORT`. |
| `/link_manager/disconnect` | `Trigger` | `link_manager` | `input_router` (`disconnect`) | Close the port. Refused while the arm is moving, except in `LINK_LOST` and `FAILED`. |
| `/link_manager/rescan` | `SetPort` | `link_manager` | `input_router` (`rescan`) | Look again at what a port offers: the worlds folder, the serial devices, the network this machine is on. |
| `/motion_controller/set_playback` | `SetPlayback` | `motion_controller` | `input_router` | Play / pause / stop the running routine. STOP here is an operating decision, not an estop. |
| `/routine_manager/save_waypoint` | `SaveWaypoint` | `routine_manager` | `input_router` | Teach the current position. |
| `/routine_manager/load_routine` | `LoadRoutine` | `routine_manager` | `motion_controller`, `barc_gui` | Fetch a routine's points: `motion_controller` at the moment of running it, the GUI to show its steps and which of them cannot run. |
| `/routine_manager/list_routines` | `ListRoutines` | `routine_manager` | `input_router` | Catalogue, summaries only. |
| `/routine_manager/edit_routine` | `EditRoutine` | `routine_manager` | `input_router` | Rename, delete, reorder points. |
| `/routine_manager/set_library_path` | `SetLibraryPath` | `routine_manager` | `input_router` | Point the library somewhere else at runtime. |
| `/tool_manager/command` | `ToolCommand` | `tool_manager` | `input_router`, `motion_controller` | Act on the fitted tool. `motion_controller` calls it between routine segments, with the arm already still. |
| `/tool_manager/set_tool` | `SetTool` | `tool_manager` | `input_router` | Fit or remove a tool. Changes the `tcp` frame. |
| `/barc_translator/translate` | `Translate` | `barc_translator` | `barc_gui` | Translate a string for display. Without it a GUI shows the original text and nothing else breaks, which is why it is launched without being waited for. |
| `/system_watchdog/expect_restart` | `Trigger` | `system_watchdog` | `restart_app.sh`, `restart_clock_nodes.sh`, `link_manager` | "I am about to kill nodes on purpose." Called BEFORE the kill, so the cure for an alarm does not raise one. |
| `/system_watchdog/expect_stop/<node>` | `Trigger` | `system_watchdog`, one per on-demand node (`gamepad_driver`) | `gamepad.sh stop` | "I am about to stop this one on purpose." Called BEFORE the kill, so switching the pad off raises nothing. |
| `/system_watchdog/simulate_estop_button` | `SetBool` | `system_watchdog` | `input_router` | Press or release the mushroom that the simulator does not have. Exists while `simulated_estop_button` is true (the default); with USB or WiFi open it refuses, saying why: the button is the firmware's. |
| `/system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog` | by hand (`ros2 service call`) | Make the arm report a fault, to exercise the whole path. Refused with USB or WiFi open, like the button. |
| `/arm_control/estop` | `SetBool` | `arm_control` | `system_watchdog` | Engage (`true`) or release (`false`) the host's emergency stop on the arm. Exists with USB and WiFi only, with the rest of the real arm's stack. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | `move_group` | `motion_controller` | Poses become joint values — for goals, and for every cartesian jog step. |
| `/compute_fk` | `moveit_msgs/GetPositionFK` | `move_group` | `motion_controller` | Joint values become a TCP position, for a routine paused partway through a run. |

## Actions

| Action | Type | Server | Client | For |
|---|---|---|---|---|
| `move_to_position` | `barc_interfaces/MoveToPosition` | `motion_controller` | `input_router` | One destination: joints, a pose, or a stored waypoint. |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | `motion_controller` | `input_router` | Play back a stored routine. |
| `/move_action` | `moveit_msgs/MoveGroup` | `move_group` | `motion_controller` | Free planning for a single destination; plan only. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | `move_group` (Pilz capability) | `motion_controller` | A run of routine moves as ONE blended sequence, so the arm does not halt at every taught point; plan only. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | `ros2_control` JTC, inside Gazebo, with SIM; `arm_control` with USB and WiFi | `motion_controller` | Everything that moves the arm: the planned trajectories, the jog steps, the hold. The one call that is identical in simulation and on the real arm, whoever serves it. |

`move_to_position` and `execute_routine` are written **without a leading slash on
both sides** — server and client. In the default namespace they are
`/move_to_position` and `/execute_routine`, but relative names mean the two sides
travel together the day the application layer is launched inside a namespace.
Absolute, the servers would move under the namespace and the clients would stay
at the root: nothing raises, and the symptom is actions that never answer.

The service clients in `input_router` are relative too, so the whole layer
moves together under a namespace. So are the other clients of the layer's own
services (`motion_controller`'s `routine_manager/load_routine` and
`tool_manager/command`, `system_watchdog`'s `mode_manager/raise_alarm`,
`link_manager`'s `system_watchdog/expect_restart`, the peripherals' door).
What stays absolute is MoveIt's (`/move_action`, `/sequence_move_group`,
`/compute_ik`, `/compute_fk`) and the controller's action: they are part of
the port's stack, not of the layer.

Two paths reach the arm on purpose. A destination is planned by
`move_group`: free planning, collision aware, seconds of work. A jog step is
not — half a millimetre needs no obstacle avoidance, and paying planning
latency per stick tick would make jogging feel like wading. Steps resolve
through `/compute_ik`. Both end on the same action,
`/arm_controller/follow_joint_trajectory`, sent by `motion_controller`:
`move_group` plans and hands the plan back, because a routine paused partway
has to be resumed from the plan, and a controller's reason for giving up
has to reach the operator (`motion_controller`'s README, *MoveIt plans, this
node executes*).

## Routines with logic

A routine may read and write topics (its `signals:`), keep variables, wait,
branch, loop, call subroutines, compute its points, react during a motion
(`watch:`) and stop a move on a signal (guarded moves). The format is
`docs/en/packages/barc_routine_manager.md`, "Signals and logic", and a guide to
learn it is `ROUTINES_GUIDE.md`; the plan it was
built by, with the owner's decisions, is `ROUTINE_LOGIC_PLAN.md`.

```
routine file --routine_manager--> compiled list (barc_routine_logic: blocks -> jumps)
             --load_routine-----> motion_controller: an interpreter over the list,
                                  moves still flown as Pilz sequences between
                                  logic steps; a signal manager subscribes and
                                  publishes the header's topics while it runs
```

- **It runs inside AUTO, below the stop.** Stop, Pause and the E-stop act on
  a routine with logic exactly as on one without. No signal can arm the arm,
  release a stop or bypass a mode, and a `pub` on BARC's own topics or
  types is refused at load.
- **It is not a safety function.** A signal is a topic: late, lost or
  wrong. A dead-man read through a signal pauses a routine; it does not
  guard a person. A value older than its `stale` is unknown, and an unknown
  value makes false the comparison it is in.
- **A logic failure is a halt, with the reason**: `ALARM_ROUTINE_FAILED`,
  `SEVERITY_HALT` (the arm stops, power kept), `routine '<name>', step
  '<step>': <why>`.
- **Written in the file.** The screen shows a routine with logic (its
  blocks indented, what it waits for, its signals and variables live) but
  does not edit it: teaching and edits by index are refused for it (the
  owner, 2026-12-04; ROADMAP, "After 1.0: planned").

## The latched-QoS trap

Ten topics are latched: `/system_state`, `/link_state`, `/active_alarms`,
`/estop_button`, `/routine_catalogue`, `/playback_state`, `/routine_values`, `/tool_state`,
`/controller_bindings` and `/robot_description`. They are latched because each
is a STATE, and a state that only speaks when it changes leaves whoever arrives
later with nothing. `barc_utils.qos.LATCHED` is the one profile, on both ends.

**A subscriber with the default QoS on one of those does not get the retained
sample.** DDS lets the connection form — a TRANSIENT_LOCAL writer satisfies a
VOLATILE reader — so there is no error, no warning, and no clue. The subscriber
simply waits for the next change, and on a topic that only speaks on change,
that next change may be hours away or may never come.

`/estop_button` is where that costs most. It is published on change and only on
change. A `mode_manager` subscribing to it VOLATILE and restarted with the
mushroom down would come back believing `estop_hw` false, report IDLE, and
publish `allow_jog`, `allow_goal` and `allow_routine` true — authorising motion
with the emergency stop engaged. `restart_app.sh` with the button down is the
short path to that symptom. The subscription carries the same latched profile
as the publisher (in `ModeManager.__init__`), and
`mode_manager/test/test_estop_qos.py` fails if anyone changes it.

**The mistake also runs the other way, and that one is louder.** A
TRANSIENT_LOCAL *reader* against a VOLATILE *writer* is an incompatible pair:
the link never forms at all. `/link_ok` is exactly that case — the watchdog
republishes it every cycle from a VOLATILE publisher, so `mode_manager` and
`link_manager` subscribe to it with the default QoS deliberately. Asking for
TRANSIENT_LOCAL there would silently disconnect the one topic that gates all
motion.

The rule that comes out of it: **match the publisher.** The Routines tab
subscribes to `/routine_catalogue`, `/playback_state` and `/routine_values` latched (`bridge.cpp`),
which is why it opens with the library and a run already in progress on
screen. A Tool panel reading `/tool_state` has to do the same, or it will open
blank and stay blank until somebody happens to change a tool — and it will
look like the panel's bug.

## Published, and barely read

`/controller_bindings` has **zero subscribers** in the whole workspace,
`/tool_state` has two, `link_manager`, which reads only the tool's name, and
`mode_manager`, which reads its TCP to know when the planner has to catch up,
and
`/routine_catalogue` and `/playback_state` have one each, the interface's Routines
tab:

```sh
grep -rn '"/routine_catalogue"\|"/playback_state"\|"/tool_state"\|"/controller_bindings"' \
     --include='*.py' --include='*.cpp' . | grep -v __pycache__
```

returns one `create_publisher` per topic, `link_manager`'s and `mode_manager`'s
subscriptions to `/tool_state`, and `barc_gui`'s in `bridge.cpp`.

The Tool tab of `barc_gui` (`tool_tab.cpp`) paints `/tool_state` and
`/tool_library`, both latched, and asks through the door for every change.
The sheets themselves are written in their folder, which the tab opens;
`tool_manager` reads it again by itself. Its place in the bar was reserved before it existed:
a tab that arrives late shifts every other one out from under an operator who
had already learnt where they were. Reading both from the command line works:

```sh
ros2 topic echo /tool_state --once
ros2 topic echo /tool_library --once
ros2 topic echo /routine_catalogue --once
```

Those return immediately only because the topics are latched — `--once` on a
volatile topic that speaks on change hangs. Note that `ros2 topic echo` is not
proof your own subscriber will work: it inspects the publishers first and
switches itself to TRANSIENT_LOCAL when they all are (the QoS negotiation in
`ros2topic`'s `echo` verb). A hand-written subscriber does no such thing.

## The two clocks

`/clock` is not free. Every node with `use_sim_time` subscribes to it, and that
alone costs about **40 points of a core per rclpy node** — spent entirely on
timestamping. Subscribing to `/joint_states` adds about 20 more.

Two files set those two rates: `barc_gazebo/worlds/arm_world.sdf`
(`max_step_size` 4 ms, so `/clock` ticks at 250 Hz) and
`barc_gazebo/config/controllers.yaml` (`update_rate: 200`, the
`controller_manager` loop and with it `/joint_states`).

These are the figures at those two rates, measured with `top` on an 8-core
machine at rest: `launch_barc.sh --none --port sim`, CONNECTED, arm parked, no
GUI and no pad:

| Process | Core % | `/clock` | `/joint_states` |
|---|---|---|---|
| `motion_controller` | 54.8 | yes | yes |
| `tool_manager` | 43.3 | yes | no |
| `gz sim` | 33.7 | (source) | (source) |
| `system_watchdog` | 23.7 | no | yes |
| `input_router` | 23.7 | no | yes |
| `routine_manager` | 19.2 | no | yes |
| `move_group` | 13.4 | yes | yes |
| `parameter_bridge` (`/clock`) | 4.9 | | |
| `robot_state_publisher` | 4.1 | yes | yes |
| `mode_manager` | 4.1 | no | no |
| `link_manager` | 2.1 | no | no |

About 2.3 cores, for a system doing nothing. Read the table as groups.
`tool_manager` at 43.3 does not even subscribe to `/joint_states`, so nearly
all of it is `/clock`. `motion_controller` pays for both. Below them, the nodes
on wall time: `system_watchdog`, `input_router` and `routine_manager`, around 20
each, pay for `/joint_states` and not for `/clock`, and `mode_manager` and
`link_manager` subscribe to neither — `mode_manager` reads poses off the TF
chain, never off `/joint_states` (`_srv_set_zero`). That bottom row is the
whole argument in one number: same language, same framework, same machine, one
tenth of the bill.

At 1 kHz for both rates, a node on simulated time burns a full core on
timestamping alone, and the application layer has no need of millisecond
control — the arm tops out near 2 rad/s and 2.25 rad/s².

The cube world (`cube_stacking.sdf`) is the exception that proves the rule:
its step is 2 ms, because a gripper holding a part needs it (at 4 ms a cube
slipped out on the way, measured on 2026-11-26), so `/clock` ticks at 500 Hz
there, and at rest `motion_controller` and `tool_manager` take about 95 % and
89 % of a core, `gz sim` 80 %. The measurements, and what was tried to bring
it down: `docs/en/packages/barc_gazebo.md`, "Performance".

**The rule: a node that does not interact with the simulator directly does not
need its clock.** The launcher starts every node on the wall clock; the two
that need the port's clock are restarted on it by `link_manager` when a port
opens, and on the wall clock again when it closes
(`projects/barc/scripts/restart_clock_nodes.sh`).

**The clock comes with the executor.** Each port's stack brings the clock the
arm behind it lives on: Gazebo publishes `/clock` and its stack runs on it;
the real arm has no `/clock`, and its stack — the agent,
`robot_state_publisher`, `move_group`, `arm_control` — runs on the wall
clock. So opening a
port is always the same act, whichever it is: raise the stack, then restart
the two clock nodes on the port's clock (`sim` or `real`), and only then
`CONNECTED`. With USB or WiFi that restart lands on the clock they were
already on, and it is done all the same: one path for three ports, and a
clock that is never switched under a running node.

| Node | `use_sim_time` with SIM open | Why |
|---|---|---|
| `motion_controller` | **true** | It stamps the trajectories the controller executes and reads TF against simulated time. It is also the node that has to hold BOTH clocks at once: the jog-release deadline is `time.monotonic()` on purpose, because it measures how long a hand has been off a stick — under `use_sim_time` a paused Gazebo would freeze that deadline and leave the system reporting JOG for the length of the pause. |
| `tool_manager` | **true** | Its simulated driver sleeps an action's `duration` on its clock, and it stamps `/tool_state` and `/ui/event_log`. |
| Gazebo, `robot_state_publisher`, `move_group`, RViz | **true** | Set in `gazebo.launch.py` and `sim_moveit.launch.py`: part of the port's stack. |
| `robot_state_publisher`, `move_group`, `arm_control` with USB or WiFi | false | Set in `real_stack.launch.py`: the real arm's stack, and it has no `/clock` to wait on. |
| `routine_manager` | false | Stamps `EventLog` and `RoutineCatalogue`; the points it stores carry no time at all. Its launch file says so in a comment, next to the half core it would cost on simulated time. |
| `mode_manager` | false | Its only timing is how long a sign has been on screen, which is wall time by definition (`_now()` uses `time.monotonic`). Its TF lookups ask for `Time()` — latest available — so they do not need a shared clock. |
| `input_router` | false | Validates and forwards. |
| `system_watchdog` | false | Ages heartbeats. A watchdog on a clock that Gazebo can pause is a watchdog that stops watching. |
| `link_manager` | false | Watches processes and ages `/link_ok`; it opens the port, it does not live on it. |

**A node that publishes a dynamic transform inherits the port's clock for it**,
because a TF lookup composes the chain and TF cares that the stamps line up:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

453 s is simulated time; 1788225129 s is the wall clock. `tool_manager`'s `tcp`
sidesteps that by being a **static** transform, which holds for all time: a
dynamic one would also sit on two timelines in every buffer that outlives a
change of port.

## One connection is one session

The nodes that are not restarted with the port — `barc_gui`, `mode_manager`,
`system_watchdog` — keep state derived from time: tf buffers, RViz's clock,
the last joints, the last arm fault. `link_manager` adds 1 to `session` in
`/link_state` every time it reaches `CONNECTED`, after the clock nodes were
restarted on the port's clock, and each of those nodes empties what depends on
time when it sees `session` change. What is a decision — the stop latch, the
base mode, the work zeros, the tool, the routine library — lives in nodes that
are not restarted precisely so that it survives. `sim_stack.sh` starts each
Gazebo at the wall time (`initial_sim_time`), so a new session never stamps
earlier than the last one did.

Alarms follow their source: a Close the operator asked for drops the arm's
alarms and the port stack's, and keeps the system's; the stop stays until
released. `mode_manager`'s README has the table.

## Enabling the arm: the power-on protocol

Every connection starts **DISABLED** (`MODE_DISABLED`, `drives_enabled`
false): the firmware boots with its drives off, and the simulator is told the
same. Nothing moves until the operator arms it -- the strip at the bottom of
the link panel in the Status tab, or the door's `enable`. The strip says only
*Desarmado* (red), *Armado* (amber until the first HOME, then green), *En paro*
(the stop latched, the button down), *Liberar paro* (the stop can be
released) or *Rearmar* (disarmed after a stop of an armed arm, or after a
driver set by hand: the arming, under that name); with no port it is grey and
cannot be pressed:

1. **Enable.** `input_router` asks `mode_manager/enable`; the state turns IDLE
   with `drives_enabled` true and `drives` 63 (every driver), and
   `system_watchdog`, watching `drives` as it watches `estop_sw`, forwards
   the mask to the arm (`arm_control/set_drives` -> `arm_interfaces/Drives`;
   in the simulator it logs "[sim] would be sent"). On the real arm the
   enable is **refused until `/arm_readiness` is ready**: "the arm cannot be
   armed: <reason>" -- a firmware that has not said who it is, one of
   another contract version, or a failing check of the firmware's arming
   checklist (CAN, the node, the encoders, the drivers, the tilt, the
   configuration, a latched stop). The firmware refuses the order on its own
   for the same reasons; the check here is so that the operator reads why.
2. **The first HOME**, at once, sent by `input_router` as soon as the state
   says the drives are on: `home_position` in joints, **unplanned**
   (`MoveToPosition.unplanned`): `motion_controller` hands the controller one
   point, at half the jog's pace, without MoveIt and without the soft limits.
   The real arm whose drives were off rests where it fell, often past a soft
   limit (J2 resting on its shoulder), and MoveIt refuses to plan from there;
   joint angles need no IK either. Until that HOME ends `homed` is false: only
   a goal is authorised, `motion_controller` takes an unplanned one only then,
   and `system_watchdog` raises no "joint outside its travel". Its end calls
   `mode_manager/homed`, and from then the soft limits hold.
3. **The tool's `initial`** action (`initial: open` for the grippers),
   `tool_manager`'s, on the same edge of `drives_enabled`.

**Disable** (from IDLE, confirmed in the interface): `input_router` takes the
arm to `rest_position` -- J1 0, J2 and J3 at their lower limits (the arm
leaning back on its shoulder, the elbow down), J5 at -95 degrees, the tool
looking down, so that it falls little -- planned like any goal, and then calls
`mode_manager/disable`. The next enable starts from there.

**A stop is in between.** The virtual stop (the host's `Estop`) and the
physical one (the button) do the same task (the owner, 2026-11-30); only
their propagation differs: the button acts on the hardware in the firmware
without asking BARC and reports the change, and BARC latches the stop for
the rest of the system. Every joint brakes at its maximum deceleration, then
every driver is cut but J2, J3 and J5; the stop is latched and every motion
blocked; the tool's outputs do what its sheet's `on_estop` says (the AR4
gripper holds: it does not open on a stop) and an action running ends. The
stop stops the tool but does not lock it (the owner, 2026-12-01): while BARC
is connected the operator may still work it by hand (`tool`, `tool_set`, the
Tool tab), e.g. open the gripper; without BARC or the CAN bus only E1+E6 (the
node's safe mode) opens it. Changing the tool stays refused. The arm may move meanwhile, so
where it starts from is anybody's guess. **Releasing the stop** (*Liberar
paro*, or the door's `estop` again; for the button, releasing it and then
that same release) **leaves the arm DISARMED** (`MODE_DISABLED`), with J2
and J3 still holding it: it no longer re-arms by itself. If it was armed
when the stop came, `SystemState.rearm_due` is set and its next arming is
called *Rearmar*. **The rearm is exactly the first arming**: the door's
`enable`, the same check of `/arm_readiness`, every driver on, and the first
HOME at once: unplanned, without the soft limits, which hold again when it
arrives.

**What a stop leaves on.** The firmware brakes every joint at its maximum
deceleration and then cuts every driver **but J2, J3 and J5**, which hold the arm
against gravity (`ExecStatus.drives` reads J2, J3 and J5 only). While the stop
holds no order cuts those two, nor turns anything on. Released, they keep
holding until a **new** `Drives` order: the rearm's (`DRIVES_ALL`, after the
arming check), a mask set by hand, or `DRIVES_NONE` with the arm at rest;
the same `seq` repeated only confirms the old order. The drivers panel shows
what the firmware reports, J2, J3 and J5 holding included. The stop's sources are the button, the host's `Estop`, and
since contract version 2 the host silent for 3 s (`STOP_HOST_SILENT`) and the
CAN bus silent for 3 s (`STOP_CAN_SILENT`). The rules are written in
`arm_interfaces/msg/Drives.msg`.

**One driver by hand.** The Status tab's Advanced section turns ONE driver on
or off (the door's `set_driver jN:on|off`, `mode_manager/set_driver`), after
a warning: only on the real arm over USB or WiFi, with no stop latched and
the arm still, armed or disarmed (the owner, 2026-11-30). It starts from the
drivers as they are (every one when armed, the mask set by hand, or what the
firmware reports: J2, J3 and J5 after a stop) and leaves the arm DISARMED with
that mask: `SystemState.drivers_by_hand` is true, `SystemState.drives`
carries the mask, and every motion is refused until the next enable (shown
as *Rearmar*), which turns every driver on again and wants the first HOME
again. A disarm or a stop clears it.

**Zeros while disarmed.** An encoder's zero (the door's `zero_joint jN`, or
one of the node's buttons held 2 s) is accepted whenever the arm is
disarmed -- not every driver ordered on -- also with J2, J3 and J5 holding after
a stop or drivers on by hand (the owner, 2026-11-30); with the CAN bus down
it is refused. Everything else allowed while disarmed stays allowed.

**The drives go off and stay off** with a power-cut alarm
(`SEVERITY_DEENERGISE`), a new session and a lost or closed port: DISABLED,
and the next HOME is the first again. A tool may be changed with the arm
DISABLED.

The firmware's side of `Drives` is written in the central's firmware
(`firmware/central/main/drives.c`, host-tested): its `mock` variant, the
test firmware, applies every rule above to masks it only reports; the `hw`
variant, which switches the drivers, comes in its Stage 5. The firmware is
planned in [`firmware/PLAN.md`](firmware/PLAN.md), outside the road to 1.0.

## Bring-up, and why in that order

`projects/barc/scripts/launch_barc.sh`. It **never kills anything** and never
launches on top of what is already running; to restart something you take it
down first, with `stop.sh`. What a second instance of a node does to this graph
is in [`../../projects/barc/scripts/README.md`](../../projects/barc/scripts/README.md). Every
node starts on the wall clock, and the launcher connects to nothing on its own.

1. **`mode_manager`** — *who publishes the state first, who consults it after.*
   Everything downstream refuses to act without a `SystemState`, because no
   authority has to mean no motion rather than free motion.
2. **`system_watchdog`**, second, in the background with its output on the
   launcher's terminal. It is the only publisher of `/link_ok` and the one that
   answers `expect_restart`, and `link_manager` needs both before the clock
   restart. Its `startup_grace` (20 s) keeps it from judging a half-started
   system: during it, it publishes `/link_ok` and judges nobody. Its list of
   optional nodes is what this launch asks for plus whatever was already up;
   the pad is on-demand instead, switched on and off while the rest runs, and
   a stop announced through `expect_stop` raises nothing.
3. **`link_manager`** — with `--port`, it opens the port at once
   (`initial_port`), so Gazebo and MoveIt load in parallel with the rest of the
   layer; the clock restart waits by itself for `motion_controller` to exist.
4. **`tool_manager`**, then **`routine_manager`** — the two optional stores, up
   before anything can ask them for a tool or a routine. `tool_manager` fits the
   tool written in `~/.local/share/barc/fitted_tool.yaml`, the one that was on
   when BARC last ran, because a tool stays bolted on across restarts; only when
   that file does not exist is it started with `fitted_tool:=ar4_gripper`. A bare
   flange is what you have to ask for: `--no-tool`
   skips the node, an empty `set_tool` removes the tool from a node that is up.
   The launch files that start `move_group` read the same file, so the planner
   plans for that tool's TCP from the start.
5. **`input_router`** — the door, open once there is something behind it.
6. **`motion_controller`**.
7. **The peripherals** that were asked for — with no option, the interface
   alone: `gamepad_driver`, then `barc_translator` and the interface,
   `barc_gui`.

Opening the SIM port, from the selector, the door or `--port`: `link_manager`
runs `sim_stack.sh up <world>` (Gazebo headless, the controllers, `move_group`),
waits for `move_action`, `/link_ok` and a `/clock` message, restarts
`motion_controller` and `tool_manager` with `use_sim_time:=true`
(`restart_clock_nodes.sh sim`), and reaches `CONNECTED` once both beat again —
about 25 s from the launcher's start. Closing mirrors it:
`sim_stack.sh down` and `restart_clock_nodes.sh real`.

Opening USB or WiFi is the same path with the other stack: `link_manager`
runs `arm_stack.sh up usb <device>` or `up wifi` (the micro-ROS agent, then
`robot_state_publisher`, `move_group` and `arm_control` on the wall clock),
waits for `move_action` and for `/joint_states` samples from the arm, which
arrive once its firmware has opened a session with the agent, then for
`/link_ok`, restarts the clock nodes with `restart_clock_nodes.sh real`, and
reaches `CONNECTED` once both beat again — 12 to 15 s from Open with the arm
on.
WiFi is offered only when this machine is already on the arm's network and
holds the address the firmware sends its session to: joining that network is
the operating system's business, and nothing in BARC searches for the arm.
Closing is `arm_stack.sh down` and `restart_clock_nodes.sh real`, which
leaves the serial device free.

`restart_app.sh` restarts the application layer's own nodes — `mode_manager`,
`tool_manager`, `routine_manager`, `input_router`, `motion_controller`, the ones
that were up — in that order and nothing else, on the clock of the open port.
It calls `system_watchdog/expect_restart` first so the remedy does not raise
its own alarm, and it puts back only what was already up — a "restart" that
also adds nodes changes the installation by the back door.

## Taking it to the real arm

The real arm is reached through two ports, and they differ only below the
agent. Above it — `robot_state_publisher`, `move_group`, `arm_control`, the
whole application layer — USB and WiFi are the same stack, raised by the
same script, watched by the same module (`barc_link_manager/stack_arm.py`), and
the firmware speaks the same contract over both: only the latency changes.

| | USB | WiFi |
|---|---|---|
| The line | the controller board's USB-serial bridge, named by its `/dev/serial/by-id` link | the arm's own network: its controller is the access point |
| The agent | `micro_ros_agent serial`, at the baud rate and `stty` flags `projects/barc/config/link.env` gives the chip, looked up by its USB ids | `micro_ros_agent udp4`, on `AGENT_UDP_PORT` from the same file |
| What must be true beforehand | a device of a known chip is plugged in | this machine is on `ARM_NETWORK` and holds `AGENT_ADDRESS`, the address the firmware sends its session to; joining is done in the operating system's network settings |
| The second row of the selector | the serial devices, each with its chip | one entry: the network this machine is on, with its signal in dBm, in grey with the reason when it is not the arm's |
| Rung 1 of the reconnection ladder | 3 s: a serial line does not blink | 10 s: a WiFi link blinks, and relaunching for a blink is worse than the blink |

In both, the session is the firmware's to open: it pings the agent until it
answers, and after a relaunched agent or a restarted board it opens a new one
by itself. So `link_manager` waits for the arm rather than looks for it, and
a lost link is repaired on this side only — the agent relaunched if it died,
never the firmware reset: a firmware that restarts lets go of the drivers,
and on the arm J2, J3 and J5 hold it against gravity.

**What reaches each end of each channel**, per port:

| Channel | Client | Server with SIM | Server with USB or WiFi | With no port |
|---|---|---|---|---|
| `/move_action`, `/sequence_move_group`, `/compute_ik`, `/compute_fk` | `motion_controller` | `move_group` of the SIM stack, simulated clock | `move_group` of the real stack, wall clock | none; `mode_manager` authorises nothing, so nobody asks |
| `/arm_controller/follow_joint_trajectory` | `motion_controller`: goals, routines, jog, the hold | the JTC inside `gz_ros2_control` | `arm_control` | none |
| `<firmware>/trajectory_chunk`, `exec_command`, `estop`, `exec_status`, `drives` and the rest of `arm_interfaces` | `arm_control` | does not exist | the firmware, through the agent | none |
| `/arm_control/estop` | `system_watchdog` | does not exist: the watchdog logs the stop as "[sim] would be sent" | `arm_control` | none |
| `/joint_states` | `motion_controller`, `input_router`, `routine_manager`, `system_watchdog`, `barc_gui`; `link_manager` and `arm_control` with USB or WiFi | `joint_state_broadcaster` | the firmware, through the agent | none, so `/link_ok` is false |
| `/robot_description` (latched) | `input_router`, `motion_controller`, the GUI's RViz | `robot_state_publisher`, Gazebo's URDF | `robot_state_publisher`, the plain URDF | none; the nodes start without it and read it when it arrives |
| `/clock` | the nodes on `use_sim_time` | `ros_gz_bridge` | does not exist | does not exist, which is why the layer starts on the wall clock |
| `/estop_button`, `/arm_fault` | `mode_manager`, `system_watchdog` | `system_watchdog`, simulating them | the firmware, through the agent | `system_watchdog`, simulating them |

**The executor is `arm_control`, and the firmware plays.** Neither the cable
nor WiFi can carry a control loop at motor rate, so the arm is not sent
set-points. `arm_control` serves `/arm_controller/follow_joint_trajectory`,
the name `moveit_controllers.yaml` gives, resamples each trajectory to 10 ms
with a position and a velocity per joint, and feeds it in chunks of 32
samples into a ring on the controller board as the ring empties; the
firmware plays the ring with its own clock, interpolating between two
neighbouring samples, and computes nothing about the trajectory. The
contract between the two is the package `arm_interfaces`, and it is all a
firmware has to honour on this side:

| Topic | Type | Way | What the firmware does |
|---|---|---|---|
| `~/trajectory_chunk` | `arm_interfaces/TrajectoryChunk`: id, first index, period, `last`, count, 32 samples × 6 joints of position and velocity | host → arm, RELIABLE | appends it to the ring when it is the next one expected, drops it without a word otherwise; a new id starts only while it is idle or holding, and only at sample 0 |
| `~/exec_status` | `arm_interfaces/ExecStatus`: id, executed and loaded index, free slots, capacity, state, error, period, `stop`, `drives`, `checks_failed` | arm → host, RELIABLE, 20 Hz and on every change | says what it holds and plays, who holds the arm stopped (bits: `STOP_BUTTON`, `STOP_HOST`, `STOP_HOST_SILENT`, `STOP_CAN_SILENT`), which drivers are energised (a mask) and which checks of the arming checklist fail (`CHECK_*` bits, 0 = it may be armed); the host sends a chunk only when a whole one fits, and a status quiet for 1 s ends the goal |
| `~/exec_command` | `arm_interfaces/ExecCommand`: `STOP` or `CLEAR`, for the id it holds | host → arm, RELIABLE | STOP brakes the trajectory along its path (below); CLEAR on a still arm goes back to `IDLE` |
| `~/estop` | `arm_interfaces/Estop`: `engage`, `seq` | host → arm, RELIABLE, again every 0.5 s while it holds | the emergency stop: on the next tick, before the next sample, it brakes every joint at its maximum deceleration (not along the path), empties the ring, cuts the drives but J2, J3 and J5 and drops every chunk until it is released; an order whose `seq` is lower than the last one obeyed is ignored |
| `~/drives` | `arm_interfaces/Drives`: `mask`, `seq` | host → arm, RELIABLE, again every 0.5 s while any driver is on | which drivers are on (`DRIVES_ALL` 63 to arm, `DRIVES_NONE` 0 to disarm, another mask for one driver by hand). Obeyed only at rest, and on only with the checklist passing and no stop; while a stop holds no order cuts J2, J3 and J5 nor turns anything on; the same `seq` again only confirms. Its rules are in `Drives.msg` |
| `~/firmware_info` | `arm_interfaces/FirmwareInfo` | arm → host, RELIABLE, latched, when each session opens | who it is (board, `hw` or `mock`, version, transport) and the `contract_version` it was built with; BARC refuses to arm another version |
| `~/encoders`, `~/zero_joint` | `arm_interfaces/EncoderState`, `ZeroJoint` | arm → host 5 Hz; host → arm | each encoder's angle and whether it reads; one encoder's zero, obeyed only disarmed, its result in `EncoderState` |
| `~/control_mode` | `arm_interfaces/ControlMode`: `closed_mask`, `seq` | host → arm, RELIABLE | each joint open or closed loop (contract version 3), saved in its flash and obeyed only disarmed and at rest; `EncoderState` reports the configured modes (`closed_loop`), the ones running closed now (`closed_active`: configured closed, encoder reading, zero saved) and the result (`mode_seq`, `mode_result`) |
| `~/tool_config`, `~/tool_outputs`, `~/tool_status` | `arm_interfaces/ToolConfig`, `ToolOutputs`, `ToolStatus` | host → arm; host → arm; arm → host 10 Hz | the tool's ten ports in raw values: their modes and limits, what each does on a stop, a CAN loss and in the safe mode; outputs set together; what the ports have |
| `~/console_in`, `~/console_out` | `arm_interfaces/ConsoleLine` | both ways | the firmware's console, one line per message |
| `/joint_states` | `sensor_msgs/JointState`, `joint_1`..`joint_6` | arm → host | where the joints are: on the real arm the encoders, stamped on the host's time |
| `/estop_button` | `std_msgs/Bool` | arm → host, latched, on change | the physical stop, resolved in the firmware |
| `/arm_fault` | `arm_interfaces/ArmFault` | arm → host | what the machine says about itself: a fault and a joint number, no text |

This is **contract version 3** (`FirmwareInfo.CONTRACT_VERSION`): the
firmware says which version it was built with when its session opens, and
`arm_control` publishes on `/arm_readiness` whether it matches, because the
micro-ROS agent matches topics by type name only and a firmware of another
version would connect and read the layout wrong. What each version changed
is in [the arm_interfaces page](../../docs/en/packages/arm_interfaces.md).

`~` is the firmware's node, which `arm_control` knows by its `firmware_node`
parameter. Playback starts with 50 samples loaded (0.5 s), or at the `last`
mark if the trajectory is shorter, and the ring holds at least 2 s. A
trajectory is cut short one way, whatever asks for it — STOP, a ring run
dry before the `last` mark (a lost session ends that way), a refused
chunk: the playback clock ramps from 1 to 0 over the samples already
loaded, so the arm brakes along its path, then the ring is emptied and the
position held. The emergency stop is the other way, and it is about the
arm, not the trajectory (below). The ring and the playback outlive the
micro-ROS session. `arm_interfaces`' README has the fields, and
`arm_control`'s the host side and its measurements.

**Who carries each stop, and which way.** The arm stops three ways, and
they differ in who decides, which way the order travels and what it takes
to move again. The two emergency stops do the same to the arm; they come
from opposite ends:

| | Decided by | Travels | In the firmware | Reported | Released by |
|---|---|---|---|---|---|
| The physical button | the operator, at the arm | nowhere: the button is wired to the firmware, which acts on it without ROS | at once: every joint braked at its maximum deceleration, the ring emptied, the drives cut but J2, J3 and J5, every chunk dropped; `stop` `STOP_BUTTON` | up: `/estop_button` (latched) to `mode_manager`, which latches the stop; `ExecStatus` to `arm_control`, which ends the goal | the button released: that releases the stop (the virtual one follows the button), and the arm stays DISABLED with J2, J3 and J5 holding until it is armed again (the rearm) |
| The host's stop: the door's `estop`, or a `DEENERGISE` alarm | `mode_manager` (`estop_sw`); `system_watchdog` for the alarm | down: `system_watchdog` sees `estop_sw` on `/system_state` and calls `arm_control`'s `~/estop`; `arm_control` publishes `Estop` on `<firmware>/estop` and repeats it every 0.5 s while it holds | the same, within one period (10 ms) however many chunks are queued; `stop` `STOP_HOST`, `STOP_BOTH` with the button | `ExecStatus.stop` and `drives` to `arm_control`, which ends the goal, refuses new ones and reports degraded until the release; "STOP sent to the arm over USB" from the watchdog | the release in `mode_manager` (its `rearm`; clearing the alarm, for the alarm): the watchdog calls `~/estop` with `false`, and `arm_control` sends one `Estop` with `engage` false. It clears `STOP_HOST` only; the arm stays DISABLED with J2, J3 and J5 holding until it is armed again |
| A trajectory's STOP: stop, pause, a goal over a running one, the hold | `motion_controller`; `arm_control` for a goal that preempts another | down: `ExecCommand` STOP on `<firmware>/exec_command` | the ramp along the path, each joint at 90 % of its acceleration limit (tenths of a second to about 2.3 s); the drives stay powered | `ExecStatus`: `HOLDING` with `ERROR_STOPPED` | nothing: the next trajectory plays |

`motion_controller` still holds the arm on the estop edge, whichever stop
it is, and `mode_manager` refuses every motion until the stop is released
and the arm armed again (the rearm). If
`arm_control` does not answer, the watchdog says so (a WARN in the event
log), sends the stop again as soon as `arm_control` is back, and the motion
stays held meanwhile. With the simulator there is no firmware to send it
to, and the watchdog logs the order as "[sim] would be sent".

**What is left for the real arm is the firmware with motors.** Everything on
this side is in place and measured end to end against a test firmware on the
controller board that plays each trajectory as its joint states
(`barc_link_mock`, with contract version 1; version 2's additions are not
measured on the board yet): goals, jog,
routines, a pause in the middle of a move and its resume, stop, a ring run dry,
the status going quiet, the emergency stop from the door with its release,
and the button on top of it. A firmware that drives the motors from its
ring and reports its encoders, honouring the contract above, is the arm;
nothing above it changes, `moveit_controllers.yaml` included. On either
emergency stop, the button or `Estop`, it has to brake every joint at its
maximum deceleration and then cut the drivers itself, the ones its own
policy names (all but J2, J3 and J5), take no trajectory until every source that
stopped it is released, and leave the drivers as the stop left them until a
new `Drives` order: the test firmware (the central's `mock` variant) applies
these rules to masks it only reports, a firmware with motors switches the
drivers and reports what they are ([`firmware/PLAN.md`](firmware/PLAN.md)). It builds `arm_interfaces`
into its micro-ROS library, copied in on every build
([`dependencies.md`](dependencies.md), section 7), and its node name goes in
`arm_control`'s `firmware_node`.

| Replaced on USB and WiFi | Kept |
|---|---|
| Gazebo, `gz_ros2_control` and the JTC → `arm_control` on this side of the agent, the firmware's ring and playback on the other | The **contract**: the `FollowJointTrajectory` action and `/joint_states`. Whoever serves that action owns the arm |
| `joint_state_broadcaster` → the firmware publishes `/joint_states` itself | The model, the joints and their limits: the plain URDF is the one the simulated model builds on |
| `/clock` from `ros_gz_bridge` → no clock at all: everything on the wall clock | `use_sim_time`: nothing to change; `link_manager` restarts the clock nodes on wall time for any port whose clock is real |
| `system_watchdog` simulating `/estop_button` and `/arm_fault` → the firmware publishes them, and the watchdog's services refuse | The topics themselves, their types and QoS: `/estop_button` latched, `/arm_fault` on change |
| | The whole application layer, byte for byte; `barc_gui` names itself from the port on `/link_state` |

Nothing above the executor knows which arm it is driving, or over which wire.
`motion_controller` sends `FollowJointTrajectory` either way; stopping issues
the order only, and the deceleration ramp belongs to the driver — which on the
real arm is the firmware and its playback clock.

Two seams are worth naming because they are safety, not plumbing. The physical
estop is resolved **in hardware** and never travels the ROS path: the button
reaches the firmware directly, and `/estop_button` only reports it. The
virtual stop goes the other way — `system_watchdog` watching `estop_sw`,
`arm_control` carrying it as `Estop` — and the firmware obeys it the same
way, ahead of anything queued for the trajectory. And **which joints
de-energise is firmware policy** — J2, J3 and J5 hold the arm against gravity,
and a stale ROS config that dropped them would turn a safety stop into a
fall: `Estop` says stop, never which joints.

A test firmware for the controller board, with no motors, that honours the
contract and reports the samples it plays as its joint states, for trying
both ports without the arm, is the `mock` variant of the central's firmware:
one build for USB and WiFi, the port chosen at boot, speaking contract
version 2 ([`firmware/central/README.md`](firmware/central/README.md)).
How BARC is tried with it is in `link_manager`'s README (*Trying USB and
WiFi without the arm*).
