# Simulator architecture

Every package README explains its own node. This is the page that explains how
they add up: which processes exist, what each channel between them carries, and
which of the decisions below are load-bearing rather than habit.

## The three layers

```
+---------------------------------------------------------------------------+
| APPLICATION   mode_manager   motion_controller   input_router              |
|               route_manager  tool_manager        system_watchdog           |
|               peripherals:   barc_gui   gamepad_driver   sim_translator    |
+----------------------------------|----------------------------------------+
    /move_action   /sequence_move_group   /compute_ik
+----------------------------------v----------------------------------------+
| PLANNING      move_group                                                   |
|               OMPL is the default pipeline; Pilz plans LIN and CIRC and    |
|               blends route sequences.  Model: sim_moveit_config            |
+----------------------------------|----------------------------------------+
    /arm_controller/follow_joint_trajectory
    (move_group executes here -- and so does motion_controller, directly,
     for every jog step: no plan, no collision check, no planning latency)
+----------------------------------v----------------------------------------+
| SIMULATION    Gazebo Harmonic + gz_ros2_control                            |
|               arm_controller (JointTrajectoryController) @ 200 Hz          |
|               joint_state_broadcaster    robot_state_publisher             |
|               ros_gz_bridge -> /clock                                      |
+----------------------------------|----------------------------------------+
    /joint_states   /tf   /tf_static   /robot_description   /clock
                    (back up to both layers above)
```

The bottom layer is the one that is not real, and the whole design exists to
keep it that way. From `sim_gazebo/urdf/arm.ros2_control.xacro`:

> This is where the simulated arm and the real one part company. Here the
> hardware is GazeboSimSystem. On the real arm the PRIMARY path is buffered
> over WiFi -- the trajectory travels whole to the ESP32-P4, which executes it
> locally -- with a per-cycle `hardware_interface` over USB DEFERRED behind it.
> What survives the swap is not this plugin, it is the contract above it: the
> `FollowJointTrajectory` action and `/joint_states`.

The model is layered the same way. `sim_gazebo/urdf/arm.gazebo.xacro` includes
`arm_description/urdf/arm.urdf.xacro` and adds only the Gazebo-only parts: the
`world` anchor, the `ros2_control` system, the plugin, and a simulator-only
paint job. And `ros2_ws/src/arm_description` is a **symlink** to
`common/arm_description` — the same model the real arm and the MATLAB sizing
study use, not a copy of it.

## Who authorises, who moves, who is the door

| | |
|---|---|
| **`mode_manager` authorises, and never commands** | It publishes `/system_state`: what is allowed right now. It has no publisher and no client that can cause motion. |
| **`motion_controller` is the only node that moves the arm** | It is the only holder of a `FollowJointTrajectory`, `MoveGroup` or `MoveGroupSequence` client anywhere in the workspace. |
| **`input_router` is the only door an operator command comes through** | The only client a peripheral holds that can reach the system is `TriggerAction` on `/input_router/ui_action`. Neither GUI nor the pad knows `mode_manager` or `motion_controller` exists. |

Each row is one grep, run from `projects/simulator/ros2_ws/src`:

```sh
# row 1: no output. mode_manager holds no client of any kind.
grep -n 'create_client\|ActionClient' mode_manager/mode_manager/mode_manager_node.py

# row 2: three hits, all in motion_controller. Nothing else in the workspace
# can reach the planner or the trajectory controller.
grep -rn 'ActionClient(' --include='*.py' --include='*.cpp' . \
  | grep -v __pycache__ | grep 'MoveGroup\|FollowJointTrajectory'

# row 3: five hits. Three are TriggerAction; the other two are Translate,
# to sim_translator, which turns a string into another string for display.
grep -rn 'create_client\|ActionClient' --include='*.py' --include='*.cpp' \
     barc_gui/ gamepad_driver/ sim_gui/ | grep -v __pycache__
```

The peripherals are peripherals. `launch_simulator.sh` will bring the system up
with neither of them, and that is not a debugging convenience: an installation
with no screen that takes its orders over ssh wants no GUI and no pad, and the
door is what makes that the same system rather than a second one.

The door is a service that takes two strings, so a shell is a peripheral like
any other:

```sh
ros2 service call /input_router/ui_action sim_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"
```

The whole vocabulary, and what to read to learn whether the arm actually got
there, is in the simulator README under *Commanding it with no screen*.

```
   barc_gui ----.                          Neither peripheral can reach
                |  TriggerAction           mode_manager or motion_controller.
   gamepad_ ----+--> /input_router/ui_action
   driver  |
           `--- JogStep on /gamepad_driver/jog
                     |
                     v
             +----------------+
             |  input_router  |   THE ONLY DOOR
             +----------------+
               |      |      |
   16 service  |      |      |  /jog_step  (validated against the URDF limits
   clients <---+      |      |              it read from /robot_description)
                      |      +--------------------------.
      MoveToPosition  |                                 |
      ExecuteRoute    v                                 v
              +----------------------------------------------+
              |             motion_controller                |  THE ONLY MOVER
              +----------------------------------------------+
                |   |              |                  |
   /execution_  |   | MoveGroup /  | LoadRoute        | ToolCommand
   state        |   | MoveGroup-   v                  v
                |   | Sequence  +---------------+  +--------------+
                v   |           | route_manager |  | tool_manager |
      +--------------+          +---------------+  +--------------+
      | mode_manager |                                    |
      |  AUTHORISES  |                                    v
      +--------------+                              /tf   (the tcp frame)
             |
             |  /system_state, latched
             v
      read by motion_controller, input_router, gamepad_driver,
      system_watchdog and both GUIs.  Nobody is COMMANDED by it.
```

## The nodes

| Node | Package | Role | Brought up by default |
|---|---|---|---|
| `mode_manager` | `mode_manager` | Publishes `/system_state`. Owns the estop latch, the alarm state, the reference frame and the work origins. | yes (core) |
| `motion_controller` | `motion_controller` | Turns an authorised request into motion. Serves `move_to_position` and `execute_route`. | yes (core) |
| `input_router` | `input_router` | The door. Validates, arbitrates between peripherals, and calls everything else. | yes (core) |
| `route_manager` | `route_manager` | Stores and serves taught routes. Never moves anything. | yes (`--sin-rutas` to skip) |
| `tool_manager` | `tool_manager` | The tool library, the tool actions, and the `tcp` frame on `/tf`. | yes (`--sin-herramienta` to skip) |
| `system_watchdog` | `system_watchdog` | Judges symptoms into alarms. The only node that talks to the arm about safety. | yes, and last |
| `barc_gui` | `barc_gui` | Qt/C++ interface with RViz embedded. Second node `barc_gui_vista` for the 3D view. | on request |
| `gamepad_driver` | `gamepad_driver` | The pad, plus its `joy_node`. | on request |
| `sim_gui` | `sim_gui` | The earlier Python interface. Still in the tree; `--gui-vieja`. | no |
| `sim_translator` | `sim_translator` | Translates other nodes' strings for whoever displays them. | with a GUI |

Ten rows above; fifteen packages in `ros2_ws/src`. The other five build nothing
that runs, which is why they are not in the table — and why counting packages
and expecting processes is the first way to get lost here. Two of them are
shared code — `sim_common`, which holds the two answers every node has to reach
identically (the heartbeat, and where the out-of-git external tree is:
`sim_common/sim_common/rutas.py`, imported as `sim_common.rutas`), and
`sim_interfaces`, the message vocabulary the rest is written in. Three are
resources with no Python or C++ at all: `arm_description` (the model, and a
symlink out of this workspace), `sim_gazebo` (`urdf/`, `worlds/`, `config/`,
`launch/`) and `sim_moveit_config` (the planning model).

`system_watchdog` treats `route_manager`, `tool_manager` and `gamepad_driver` as
optional: absent, they raise nothing. **Optional buys silence about never
appearing, not about dying** — one that was running and went quiet is still a
crash, and is still reported.

## Topics

QoS is the ROS default (VOLATILE, `depth` as shown) unless the row says
LATCHED, which throughout this system means exactly
`KeepLast(1) + RELIABLE + TRANSIENT_LOCAL`.

| Topic | Type | Published by | Read by | QoS | For |
|---|---|---|---|---|---|
| `/system_state` | `sim_interfaces/SystemState` | `mode_manager` | `motion_controller`, `input_router`, `gamepad_driver`, `system_watchdog`, `barc_gui`, `sim_gui` | **LATCHED** | What is allowed right now. Republished on a 5 Hz timer as well as on change, so a watchdog can tell a dead publisher from an unchanged state. |
| `/execution_state` | `sim_interfaces/ExecutionState` | `motion_controller` | `mode_manager`, `sim_gui` | 10 | What the arm is executing. This is what makes `mode_manager` report JOG/MOVE/AUTO — it is told, it does not grant. |
| `/jog_step` | `sim_interfaces/JogStep` | `input_router` | `motion_controller` | 10 | One increment, already checked against the joint limits. |
| `/gamepad_driver/jog` | `sim_interfaces/JogStep` | `gamepad_driver` | `input_router` | 10 | The pad's raw increment, before validation. |
| `/input_router/ui_jog` | `sim_interfaces/JogStep` | nobody today | `input_router` | 10 | The first entry in `jog_sources`: the slot for a screen that jogs by topic. Both GUIs jog through the door service instead, so nothing publishes here. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (Gazebo) | `motion_controller`, `input_router`, `route_manager`, `system_watchdog`, `barc_gui`, `sim_gui` | 10 | Where the joints are. Also the simulator's stand-in for "the arm is reachable". |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` | `motion_controller`, `input_router`, `barc_gui`'s RViz view | **LATCHED** | The model. Joint limits and joint AXES are read from here rather than copied into parameters, so they cannot go stale behind the planner. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | `robot_state_publisher`, and `tool_manager` for `tcp` | `motion_controller`, `mode_manager`, `barc_gui`, `sim_gui` | tf2's own | The live TCP pose, and the frames a jog can be expressed in. |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge` | every node with `use_sim_time` | 10 | Simulated time. See "The two clocks". |
| `/node_heartbeat` | `sim_interfaces/Heartbeat` | every **Python** node — all nine — via `sim_common.heartbeat`; not `barc_gui` | `system_watchdog`, `barc_gui`, `sim_gui` | 10 pub / 20 sub | The only way to tell an idle node from a wedged one. |
| `/ui/event_log` | `sim_interfaces/EventLog` | `mode_manager`, `motion_controller`, `input_router`, `route_manager`, `tool_manager`, `system_watchdog`, `gamepad_driver` | `barc_gui`, `sim_gui` | 20 pub / 50 sub | One line for the operator's log pane, already localised by whoever emitted it. |
| `/active_alarms` | `sim_interfaces/ActiveAlarms` | `system_watchdog` | `barc_gui`, `sim_gui` | **LATCHED** | What is wrong now. Latched so an interface opened later learns what was already broken. |
| `/estop_button` | `std_msgs/Bool` | `system_watchdog` here; the firmware bridge on the real arm | `mode_manager` | **LATCHED**, and published ON CHANGE ONLY | The physical mushroom. See the trap below — this is the one that bit. |
| `/link_ok` | `std_msgs/Bool` | `system_watchdog` | `mode_manager` | 10, VOLATILE **on purpose** | The arm is reachable — here, that `/joint_states` is arriving. Published on every check whether or not it changed, so there is nothing to retain. |
| `/arm_fault` | `sim_interfaces/ArmFault` | `system_watchdog`, only while `simulated_arm_faults` is true; the firmware on the real arm | `system_watchdog`, `barc_gui`, `sim_gui` | 10 | What the machine says about itself. In the simulator nothing speaks here unless a fault is injected. |
| `/route_catalogue` | `sim_interfaces/RouteCatalogue` | `route_manager` | **nobody today** | **LATCHED** | The route list. |
| `/playback_state` | `sim_interfaces/PlaybackState` | `motion_controller` | **nobody today** | **LATCHED** | Where the running route is, for observers that did not start it. |
| `/tool_state` | `sim_interfaces/ToolState` | `tool_manager` | **nobody today** | **LATCHED** | What tool is fitted and whether it is busy. |
| `/controller_bindings` | `sim_interfaces/ControllerBindings` | `gamepad_driver` | **nobody today** | **LATCHED** | What each control on the pad does in the current profile. |
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `gamepad_driver` | 10 | The raw pad. `joy`, never `joy_linux`: `joy_linux` does not reconnect over Bluetooth. |

`barc_gui` never appears in a "Published by" column above, and that is not an
omission: `grep -rn create_publisher barc_gui/` returns nothing. It subscribes,
and everything it does it does through a service call. The heartbeat goes with
the rest: the watchdog never hears from the interface. That is quiet rather than
noisy because a node with no beat on record and not in `core_nodes` is skipped
(`system_watchdog_node.py:490-491`), and `launch_simulator.sh` does list
`barc_gui` in `optional_nodes` when it is up — it is one of the names in
`NODOS_OPC`. A GUI that was never opened and a GUI that was closed therefore
look the same from the watchdog's seat, which is the right answer for a screen
and would be the wrong one for anything that moves.

## Services

Every `~/` service below resolves under its node's name, so `~/set_mode` in
`mode_manager` is `/mode_manager/set_mode`. Types are `sim_interfaces` unless
qualified; `Trigger` and `SetBool` are `std_srvs`.

| Service | Type | Server | Client | For |
|---|---|---|---|---|
| `/input_router/ui_action` | `TriggerAction` | `input_router` | `barc_gui`, `sim_gui`, `gamepad_driver` | THE DOOR. One string action plus one string argument; dispatch is by method name (`_act_<action>`), so an unknown action fails by name instead of doing nothing. `success` means DISPATCHED, not done. |
| `/mode_manager/set_mode` | `SetMode` | `mode_manager` | `input_router` | Ask for a mode. |
| `/mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager` | `input_router` | Pick the jog/goal frame. Refused while motion is in progress. |
| `/mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager` | `input_router` | Choose absolute or one of the three relative work spaces. |
| `/mode_manager/set_zero` | `SetZero` | `mode_manager` | `input_router` | Mark the active work origin where the tip IS, read from TF. Per-axis. |
| `/mode_manager/clear_zero` | `Trigger` | `mode_manager` | `input_router` | Unmark it. |
| `/mode_manager/estop` | `Trigger` | `mode_manager` | `input_router` | Request a stop. Not a toggle — a retried call must not release the stop. |
| `/mode_manager/rearm` | `Trigger` | `mode_manager` | `input_router` | Clear a requested stop. Refused while the physical button is down. |
| `/mode_manager/clear_alarm` | `Trigger` | `mode_manager` | `input_router` | Clear a detected fault. Whatever detected it raises it again on the next check. |
| `/mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager` | `system_watchdog` | The one `mode_manager` service the door does not call — its other eight all come from `input_router` — and deliberately: nodes report symptoms, the watchdog judges, `mode_manager` is told. |
| `/motion_controller/set_playback` | `SetPlayback` | `motion_controller` | `input_router` | Play / pause / stop the running route. STOP here is an operating decision, not an estop. |
| `/route_manager/save_waypoint` | `SaveWaypoint` | `route_manager` | `input_router` | Teach the current position. |
| `/route_manager/load_route` | `LoadRoute` | `route_manager` | `motion_controller` | Fetch a route's points, at the moment of running it. |
| `/route_manager/list_routes` | `ListRoutes` | `route_manager` | `input_router` | Catalogue, summaries only. |
| `/route_manager/edit_route` | `EditRoute` | `route_manager` | `input_router` | Rename, delete, reorder points. |
| `/route_manager/set_library_path` | `SetLibraryPath` | `route_manager` | `input_router` | Point the library somewhere else at runtime. |
| `/tool_manager/command` | `ToolCommand` | `tool_manager` | `input_router`, `motion_controller` | Act on the fitted tool. `motion_controller` calls it between route segments, with the arm already still. |
| `/tool_manager/set_tool` | `SetTool` | `tool_manager` | `input_router` | Fit or remove a tool. Changes the `tcp` frame. |
| `/sim_translator/translate` | `Translate` | `sim_translator` | `barc_gui`, `sim_gui` | Translate a string for display. Without it a GUI shows the original text and nothing else breaks, which is why it is launched without being waited for. |
| `/system_watchdog/expect_restart` | `Trigger` | `system_watchdog` | `restart_app.sh` | "I am about to kill nodes on purpose." Called BEFORE the kill, so the cure for an alarm does not raise one. |
| `/system_watchdog/simulate_estop_button` | `SetBool` | `system_watchdog` | `input_router` | Press or release the mushroom that the simulator does not have. Exists only while `simulated_estop_button` is true, which is false on real hardware. |
| `/system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog` | by hand (`ros2 service call`) | Make the arm report a fault, to exercise the whole path. Simulator only. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | `move_group` | `motion_controller` | Poses become joint values — for goals, and for every cartesian jog step. |

## Actions

| Action | Type | Server | Client | For |
|---|---|---|---|---|
| `move_to_position` | `sim_interfaces/MoveToPosition` | `motion_controller` | `input_router` | One destination: joints, a pose, or a stored waypoint. |
| `execute_route` | `sim_interfaces/ExecuteRoute` | `motion_controller` | `input_router` | Play back a stored route. |
| `/move_action` | `moveit_msgs/MoveGroup` | `move_group` | `motion_controller` | Free planning for a single destination. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | `move_group` (Pilz capability) | `motion_controller` | A run of route moves as ONE blended sequence, so the arm does not halt at every taught point. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | `ros2_control` JTC, inside Gazebo | `motion_controller`, `move_group` | The one call that is identical in simulation and on the real arm. |

`move_to_position` and `execute_route` are written **without a leading slash on
both sides** — server and client. In the default namespace they are still
`/move_to_position` and `/execute_route`, but relative names mean the two sides
travel together the day the simulator is launched inside a namespace. Absolute,
the servers would move under the namespace and the clients would stay at the
root: nothing raises, and the symptom is actions that never answer.

The sixteen SERVICE clients in `input_router` are still absolute. That is known
and marked in the code as undecided, not overlooked.

Two paths reach the arm on purpose. A destination goes through `move_group`:
free planning, collision aware, seconds of work. A jog step does not — half a
millimetre needs no obstacle avoidance, and paying planning latency per stick
tick would make jogging feel like wading. Steps resolve through `/compute_ik`
and go **straight to `/arm_controller/follow_joint_trajectory`**.

## The latched-QoS trap

Eight topics are latched: `/system_state`, `/active_alarms`, `/estop_button`,
`/route_catalogue`, `/playback_state`, `/tool_state`, `/controller_bindings` and
`/robot_description`. They are latched because each is a STATE, and a state that
only speaks when it changes leaves whoever arrives later with nothing.

**A subscriber with the default QoS on one of those does not get the retained
sample.** DDS lets the connection form — a TRANSIENT_LOCAL writer satisfies a
VOLATILE reader — so there is no error, no warning, and no clue. The subscriber
simply waits for the next change, and on a topic that only speaks on change,
that next change may be hours away or may never come.

This is not hypothetical. `/estop_button` is published on change and only on
change. A `mode_manager` subscribing to it VOLATILE and restarted with the
mushroom down came back believing `estop_hw` was false, reported IDLE, and
published `allow_jog`, `allow_goal` and `allow_route` true — it authorised
moving the arm with the emergency stop engaged. `restart_app.sh` with the button
down is the short path to that symptom. The subscription now carries the same
latched profile as the publisher (`mode_manager_node.py:320`), and
`mode_manager/test/test_estop_qos.py` fails if anyone changes it back.

**The mistake also runs the other way, and that one is louder.** A
TRANSIENT_LOCAL *reader* against a VOLATILE *writer* is an incompatible pair:
the link never forms at all. `/link_ok` is exactly that case — the watchdog
republishes it every cycle from a VOLATILE publisher, so `mode_manager`
subscribes to it with the default QoS deliberately. Asking for TRANSIENT_LOCAL
there would silently disconnect the one topic that gates all motion.

The rule that comes out of it: **match the publisher.** When a panel for Routes
or for the Tool is written, its subscriptions to `/route_catalogue`,
`/playback_state` and `/tool_state` must be latched, or the panel will open
blank and stay blank until somebody happens to run a route or change a tool —
and it will look like the panel's bug.

## Published, and nobody reads it yet

`/route_catalogue`, `/playback_state`, `/tool_state` and `/controller_bindings`
have **zero subscribers** in the whole workspace today:

```sh
grep -rn '"/route_catalogue"\|"/playback_state"\|"/tool_state"\|"/controller_bindings"' \
     --include='*.py' --include='*.cpp' . | grep -v __pycache__
```

returns four lines, one per topic, and every one of them is that topic's own
`create_publisher` call. No subscription anywhere.

This is a phase, not a fault. The Routes and Tool tabs of `barc_gui` are
placeholders — `ventana.cpp:418-419` adds two `PestanaVacia` widgets, each
showing its own title (Rutas / Herramienta) over one grey line saying the space
is reserved so nothing else moves when the panel arrives (`textos.cpp:318-322`).
Empty tabs are cheaper than moving tabs: one that arrives late shifts every
other one out from under an operator who had already learnt where they were.
The producing side was built first and deliberately: `route_manager` and
`tool_manager` are complete and serve their services today, so the panels are a
display job and not a system job. Reading them from the command line works now:

```sh
ros2 topic echo /tool_state --once
ros2 topic echo /route_catalogue --once
```

Those return immediately only because the topics are latched — `--once` on a
volatile topic that speaks on change hangs. Note that `ros2 topic echo` is not
proof your own subscriber will work: it inspects the publishers first and
switches itself to TRANSIENT_LOCAL when they all are
(`ros2topic/verb/echo.py:157-159`). A hand-written subscriber does no such
thing.

## The two clocks

`/clock` is not free. Every node with `use_sim_time` subscribes to it, and that
alone costs about **40 points of a core per rclpy node** — spent entirely on
timestamping. Subscribing to `/joint_states` adds about 20 more.

Two files set those two rates, and both were lowered from the 1 kHz they started
at: `sim_gazebo/worlds/arm_world.sdf` (`max_step_size` 4 ms, so `/clock` ticks at
250 Hz) and `sim_gazebo/config/controllers.yaml` (`update_rate: 200`, the
`controller_manager` loop and with it `/joint_states`).

These are the figures at those two rates, measured on this machine at rest: arm
parked, no GUI and no pad, and with `route_manager` still on simulated time —
the one node in the table that has moved to wall time since, and nothing has been
re-measured since it did. The comment above `update_rate` in
`sim_gazebo/config/controllers.yaml` keeps the same numbers beside the parameter
that produced them, which is where to look if this page and the code ever
disagree:

| Process | Core % |
|---|---|
| `motion_controller` | 55 |
| `route_manager` | 49.6 |
| `tool_manager` | 43.2 |
| `gz sim` | 34.9 |
| `input_router` | 23.5 |
| `system_watchdog` | 22.5 |
| `move_group` | 13.5 |
| `mode_manager` | 5.6 |

About 2.5 cores, for a system doing nothing. Read the table as two groups.
`tool_manager` at 43.2 does not even subscribe to `/joint_states`, so all of it
is `/clock`; `route_manager` at 49.6 was carrying `/clock` and `/joint_states`
both, which is what put it top of the list of nodes with no business being
there. Below them, the nodes already on wall time: `input_router` at 23.5 and
`system_watchdog` at 22.5 pay for `/joint_states` and not for `/clock`, and
`mode_manager` at 5.6 subscribes to neither — it reads poses off the TF chain,
never off `/joint_states` (`mode_manager_node.py:246`). That bottom row is the
whole argument in one number: same language, same framework, same machine, one
twentieth of the bill.

`route_manager`'s launch file records the 49.6 % as the reason it came off the
simulated clock (`route_manager.launch.py:27-32`). So the table is the bill with
the rule half applied, not the bill for having applied it: one row of it is the
symptom, and the rest is what the system costs anyway.

At the original 1 kHz, `route_manager` and `tool_manager` each burned a **full**
core, while `mode_manager` — then the only node off simulated time — sat at
zero. Four saturated cores is most of this laptop, and the application layer has
no need of millisecond control — the arm tops out near 2 rad/s and 2.25 rad/s².

**The rule: a node that does not interact with the simulator directly does not
need its clock.**

| Node | `use_sim_time` | Why |
|---|---|---|
| `motion_controller` | **true** | It stamps the trajectories the controller executes and reads TF against simulated time. It is also the node that has to hold BOTH clocks at once: the jog-release deadline is `time.monotonic()` on purpose, because it measures how long a hand has been off a stick — under `use_sim_time` a paused Gazebo would freeze that deadline and leave the system reporting JOG for the length of the pause. |
| `tool_manager` | **true** | It PUBLISHES TF. |
| Gazebo, `robot_state_publisher`, `move_group`, RViz | **true** | Set in `gazebo.launch.py` and `sim_moveit.launch.py`. |
| `route_manager` | false | Stamps `EventLog` and `RouteCatalogue`; the points it stores carry no time at all. Its launch file says so in a comment, next to the 49.6 % of a core it was costing when it did carry the clock. |
| `mode_manager` | false | Its only timing is how long a sign has been on screen, which is wall time by definition (`_reloj()` uses `time.monotonic`). Its TF lookups ask for `Time()` — latest available — so they do not need a shared clock. |
| `input_router` | false | Validates and forwards. |
| `system_watchdog` | false | Ages heartbeats. A watchdog on a clock that Gazebo can pause is a watchdog that stops watching. |

`tool_manager` is the one that looks like it belongs in the second group and
does not. It was tried on wall clock, and the transform it publishes stopped
resolving:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

453 s is simulated time; 1788225129 s is the wall clock. A node that publishes
TF has to stamp in the same clock as everyone who reads the chain, or the chain
breaks at its joint — and `tcp` is the last link before the tool. Publishing TF
is the test, not "does it touch Gazebo".

## Bring-up, and why in that order

`scripts/simulator/launch_simulator.sh`. It **never kills anything** and never
launches on top of what is already running; to restart something you take it
down first, with `stop.sh`. What a second instance of a node does to this graph
is in [`../../scripts/simulator/README.md`](../../scripts/simulator/README.md).

1. **Gazebo + MoveIt** — `ros2 launch sim_gazebo sim_moveit.launch.py
   rviz:=false`. The script then blocks until `ros2 action list` shows
   `move_action`, up to two minutes. Headless by default
   (`gz_args:="-s -r -v1 arm_world.sdf"`): the 3D view lives inside the
   interface, and the server alone costs far less machine.
2. **`mode_manager`** — *who publishes the state first, who consults it after.*
   Everything downstream refuses to act without a `SystemState`, because no
   authority has to mean no motion rather than free motion.
3. **`tool_manager`**, then **`route_manager`** — the two optional stores, up
   before anything can ask them for a tool or a route. `tool_manager` is started
   with `fitted_tool:=ar4_gripper`, so the arm is wearing the gripper from the
   start and a bare flange is what you have to ask for: `--sin-herramienta`
   skips the node, an empty `set_tool` removes the tool from a node that is up.
4. **`input_router`** — the door, open once there is something behind it.
5. **`motion_controller`**, with `-p use_sim_time:=true`.
6. **The peripherals** that were asked for: `gamepad_driver`, then
   `sim_translator` and the interface (`barc_gui`, or `sim_gui` with
   `--gui-vieja`).
7. **`system_watchdog`, last, and in the foreground.** Judging a system that is
   half up is judging it wrong. Its list of optional nodes is built by LOOKING
   at what actually came up, not at what was requested: a node that was asked
   for and failed to start must not be listed as expected, or the watchdog
   alarms about an absence nobody knows the origin of.

`restart_app.sh` restarts steps 2-5 in exactly that order and nothing else. It
calls `/system_watchdog/expect_restart` first so the remedy does not raise its
own alarm, and it puts back only what was already up — a "restart" that also
adds nodes changes the installation by the back door.

## Taking it to the real arm

There are two ways down, and they are not equal in rank.

The **primary** one is **buffered, over WiFi**. `ros2_control` does not execute
at all: the planned trajectory travels whole to the ESP32-P4, and the P4
interpolates it, tracks it and reports back. The network carries a plan rather
than live commands, so only the one-time transfer has to arrive and a link that
drops mid-motion costs nothing. That is what keeps the wireless decision from
needing a tether.

The **deferred** one is **per-cycle, over USB**: a custom `hardware_interface`
in place of `GazeboSimSystem`, streaming one setpoint per control cycle with the
stock JTC untouched above it. Sound over USB, where there is no loss and no
latency worth the name. It is not built, and not for being hard — supporting
both means a connection module in the interface and the whole cascade of
integration behind it. Time, not difficulty.

| Replaced | Kept |
|---|---|
| The executor: `GazeboSimSystem` **and** the host-side JTC → a host bridge that hands the whole trajectory to the P4, which runs it locally. (On the deferred USB path only `GazeboSimSystem` goes, and the JTC stays.) | The **contract**: the `FollowJointTrajectory` action and `/joint_states`. Whoever serves that action owns the arm |
| `joint_state_broadcaster` on the host → the P4 reports the joint state itself | The model, the joints, and the command and state interfaces they declare |
| Gazebo physics | `controllers.yaml` as the record of what the JTC was configured to do |
| `/clock` from `ros_gz_bridge`, and `use_sim_time` everywhere it is set | Wall time on the nodes that already use it (see above) — those need no change at all |
| `system_watchdog`'s `simulated_estop_button: true` → **false**, and `simulated_arm_faults` with it | `/estop_button` and `/arm_fault` themselves: the firmware drives them instead of a service |
| `barc_gui`'s `deployment:=sim` | The whole application layer, byte for byte |

Nothing above the executor knows which arm it is driving, or over which wire.
`motion_controller` sends `FollowJointTrajectory` either way; stopping issues
the order only, and the deceleration ramp belongs to the driver — which on the
real arm is the firmware and its playback clock.

Two seams are worth naming because they are safety, not plumbing. The physical
estop is resolved **in hardware** and never travels the ROS path: the button
reaches the firmware directly, and `/estop_button` only reports it. And **which
joints de-energise is firmware policy** — J2 and J3 hold the arm against
gravity, and a stale ROS config that dropped them would turn a safety stop into
a fall.
