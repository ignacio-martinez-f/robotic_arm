> Spanish version: [../../es/packages/barc_tool_manager.md](../../es/packages/barc_tool_manager.md)
> Both files have the same structure; change them together.

# barc_tool_manager

**The tool library, the tool fitted on the arm, and what that tool is doing.**

A tool is **not an accessory**. It sets the working point every routine was
taught against, and its mass counts against what the arm can carry. Changing
tools changes both.

How to describe a tool (the blocks of a sheet, every field, the ports, the
examples) is written for whoever writes one, in
[`projects/barc/config/tools/README.md`](../../../projects/barc/config/tools/README.md).
This page is how the node behind it works.

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_tool_manager/`, and the
Python module is `barc_tool_manager/` inside it. The node class is gathered
from partial classes (mixins), one per responsibility. They share the state of
one object, and each lists in its module docstring the node attributes it reads
and writes. Every function is described in the file it lives in.

| File | Responsibility |
|------|----------------|
| `tool_manager_node.py` | The map of the node: header, imports, the class that gathers the partial classes, its wiring (`__init__`: every parameter, publisher, subscription, service and timer) and `main`. |
| `motion.py` | Pure, no ROS. An output on its way: where it is, worked out from its start, its target and the time (`_Motion`). |
| `library.py` (`LibraryMixin`) | The folder of sheets and the arm's ports: making a starter library, reading the folder again when it changes, checking each sheet and its model; the 2 s timer. |
| `editing.py` (`EditingMixin`) | The `~/edit_tool` service: check, save, rename, delete a sheet; save the outputs as an action. |
| `fitting.py` (`FittingMixin`) | Which tool is fitted: `~/set_tool`, fit, refit from an edited sheet, remove; bringing an external tool's node up and down. |
| `tcp.py` (`TcpMixin`) | Where the tool's working point and model sit on the flange: `/tf_static` `end_efector -> tcp` and the file `move_group` starts with. |
| `model_view.py` (`ModelViewMixin`) | The fitted tool's model: `/tool_description`, its joints on `/tf_static`, and in Gazebo driving its joints and reading them back. |
| `channels.py` (`ChannelsMixin`) | The outputs and inputs of the fitted sheet and where each output is: clamping, travel time, setting outputs (the driver's common entry). |
| `firmware_driver.py` (`FirmwareDriverMixin`) | The firmware driver's ROS side: `/arm_tool_config`, `/arm_tool_outputs`, reading `/arm_tool_status`, inputs going stale. |
| `actions.py` (`ActionsMixin`) | The `~/command` service: running an action (on pins, or forwarded to an external tool's node) and setting a channel by hand. |
| `own_action.py` (`OwnActionMixin`) | Which action one press of "the tool" means: the toggle pair, and whether an action would change nothing. |
| `link.py` (`LinkMixin`) | Following `/link_state`: which driver (simulated or firmware), whether inputs may be forced, the external node's `simulated`. |
| `stop.py` (`StopMixin`) | Following `/system_state`: the stop latching (each output's `on_estop`, a running action ends) and the arm being enabled. |
| `initial.py` (`InitialMixin`) | The sheet's `initial` action: when it is due and when it can run. |
| `messages.py` (`MessagesMixin`) | The two latched messages built from the node's state: `/tool_state` and `/tool_library`. |
| `tool_schema.py` | Pure, no ROS and no files. The definition of the sheet format: the checks, the calibration, the actions, dumping and adding an action to a sheet's text. One file because every section serves that one interface. |
| `firmware.py` | Pure, no ROS node. A sheet as raw values and the firmware messages. |
| `external.py` | An external tool as this node drives it: its `start` entries, its node, its actions. |
| `launch/tool_manager.launch.py` | Launch file. |
| `test/` | Tests of the node, of the pure modules and the flake8 check. |

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/tool_state` | `barc_interfaces/ToolState` | **Latched**, on every change and every 2 s, and every 50 ms while an output moves: the fitted tool, its mount, the payload left, each channel's value in its unit, the actions and what the tool key would do now. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | **Latched**, on every change of the library: each sheet with its text and its errors, and the arm's ports. |
| `/ui/event_log` | `barc_interfaces/EventLog` | The outcome of each action, each refusal of `~/command`, `~/set_tool` and `~/edit_tool` (a check is not logged), and the changes of tool and of library. |
| `/tf_static` `end_efector -> tcp` | `tf2_msgs/TFMessage` | **Latched.** Sent at startup and on every change of tool. See below. |
| `/tool_description` | `std_msgs/String` | **Latched.** The fitted tool's URDF hung from `end_efector`, for the 3D view; with no model, `end_efector` alone. |
| `/tf_static` the model's joints | `tf2_msgs/TFMessage` | `end_efector -> <root>` and each joint of the model, the moving ones from the outputs' `joint`; sent again with every `/tool_state`. Static for the same reason as the TCP. |
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | **Latched** (RELIABLE, TRANSIENT_LOCAL, depth 1). The ports for the fitted tool, raw, with a growing `seq`; see *The firmware driver*. |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | RELIABLE, depth 10. One per `set`, on the firmware driver only. |
| `/tool_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | The tool's joints in Gazebo; see *The tool in Gazebo*. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | The node's heartbeat for the watchdog. |

### Subscribes
| Topic | Why |
|-------|-----|
| `/system_state` | When the stop latches, each output does what its sheet's `on_estop` says; `drives_enabled` rising sends `/arm_tool_config` again and makes the sheet's `initial` action due. The mode and the stop decide whether a tool may be changed. |
| `/link_state` | The port: forcing inputs only on SIM; the firmware driver on USB and WIFI. Whether the port is connected and the simulator is reloading decide when the `initial` action runs. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus`, RELIABLE, depth 10 (10 Hz): the inputs on the firmware driver, and what the board did on its own. |
| `/tool_state_broadcaster/joint_states` | `sensor_msgs/JointState`: where Gazebo has the tool's joints. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/command` | `barc_interfaces/ToolCommand` | Run an action of the fitted tool, or set one channel by hand. |
| `~/set_tool` | `barc_interfaces/SetTool` | Fit a tool, or remove the one fitted. |
| `~/edit_tool` | `barc_interfaces/EditTool` | Check a sheet (`OP_VALIDATE`), save or delete one, or add the outputs as they are as an action of the fitted tool. |

### Who may ask, and what is refused

Everything that changes something comes through the door (`input_router`): `tool`
and `tool_set` call `~/command`, `set_tool` calls `~/set_tool`, and `tool_save`,
`tool_delete` and `tool_save_action` call `~/edit_tool`. The door's refusals,
from `input_router`'s `_tool_refused`:

- **Working the tool** (`tool`, `tool_set`) is refused during TOOL_CHANGE and
  while a routine runs (AUTO). It is **not** refused with the stop latched
  (see *The stop*).
- **Fitting or removing a tool** (`set_tool`) is refused with the stop latched
  ("release it first"), during TOOL_CHANGE, in AUTO, in JOG or MOVE, and in any
  other mode but IDLE and DISABLED. It does not look at which drivers are on by
  hand. It is also refused while a teaching session holds points taught with
  the tool, or an unfinished teaching draft was left with it.
- The three editing operations (`tool_save`, `tool_delete`,
  `tool_save_action`) have no refusal at the door; the node checks them.

The node refuses `~/set_tool` too, whoever calls it (`_srv_set_tool` in
`fitting.py`): with the stop latched, with the mode (once `/system_state` is
heard) anywhere but IDLE or DISABLED, and with an action running. The mode is
not checked before `/system_state` is heard, so the node alone, in a test or a
script, can fit a tool. `~/command` refuses a second action while one runs.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_dir` | `""`; the launch file passes `data_path("tools")` | The folder of sheets, `~/.local/share/barc/tools`. Empty: `$BARC_TOOL_LIBRARY`, then the data folder. |
| `ports_file` | `""` | The arm's ports. Empty: `projects/barc/config/tool_ports.yaml` of the repo it was built from. |
| `examples_dir` | `""` | What a new library starts with. Empty: `projects/barc/config/tools/`. |
| `fitted_tool` | `""` | Fitted at startup; empty for the one in `fitted_tool.yaml` (a bare flange if there is none). |
| `flange_frame` | `end_efector` | Where the tool bolts on. |
| `tcp_frame` | `tcp` | The frame this node publishes. |
| `use_sim_time` | `false` in the launch file | The port's clock, set by `restart_clock_nodes.sh` on each connection. See *The clock and the TCP*. |

**On every fit and every removal this node writes the tool down** in
`~/.local/share/barc/fitted_tool.yaml` (`barc_utils/fitted.py`: `name`,
`tcp_m`, `tcp_rpy_rad`), and with `fitted_tool` empty it fits the tool written
there: a tool stays bolted on across restarts, so the program should not forget
it. `launch_barc.sh` passes `fitted_tool:=ar4_gripper` only when that file does
not exist, on a machine that never ran BARC, and leaves the node down with
`--no-tool`; so on a normal start a bare flange is something you ask for rather
than what you get. `restart_app.sh` and the clock restarts read the tool on
`/tool_state` first and put back exactly that; if they cannot read it, they
leave `fitted_tool` empty and the file decides. The launch files that start
`move_group` read the same file (`barc_utils.fitted.planner_model()`), so
the planner's model starts with this tool's TCP.

## The library is a folder of sheets

One YAML file per tool, `<name>.yaml`, in the data folder beside the routines:
configuration of a particular arm, not code. A file per tool keeps each
operator's comments and layout as they wrote them, and makes a tool something
that can be copied and shared on its own.

- **Checked, all of it.** Every sheet is read through `tool_schema` against the
  arm's ports, and one with errors is in the library, marked, with its errors;
  it cannot be fitted until it is fixed. A field a block does not know is an
  error, not something ignored: sheets are written by copying blocks.
- **Read again when it changes.** Every 2 s the folder's files and times are
  compared; a sheet edited by hand is in the library a moment later. If it is
  the fitted tool's and it still reads right, the tool is fitted again from it,
  keeping what its channels hold. If it has errors, the tool stays fitted as it
  was read, and a warning is logged.
- **Made the first time.** With no folder, the examples of
  `projects/barc/config/tools/` are copied, with their README and the model
  folders beside the sheets. If a single `tools.yaml` sits beside the folder
  (in the data folder), it is turned into one sheet per tool and kept as
  `tools.yaml.migrated` instead: such a tool keeps each action as a wait of its
  duration, and its outputs are for the operator to add. With no examples to
  copy either, the library gets one tool, `ar4_gripper`, with two timed actions
  (`FALLBACK_LEGACY` in `library.py`).
- **Written whole or not at all**: a temporary file, then a rename.

Saving an action from the outputs (`OP_SAVE_ACTION`) adds one line at the end of
the sheet's `actions` block, before its `toggle` and `initial`, so the sheet
keeps its comments; a sheet whose `actions` block is not the last is written
again whole, and the answer says the comments were lost.

## The ports

`projects/barc/config/tool_ports.yaml` says what the wrist offers: the supplies
a tool can take, the payload the arm can carry, and the ports by name:
`output1`...`output5` (pairs of one PWM slice share a frequency) and
`input1`...`input5` (`input3` and `input5` also measure). A sheet names only
these; the pins behind them (GP6 to GP15 of the RP2040 node) are the firmware's.

## Running an action

An action runs its parts in order:

1. **`set`**, then its **`then`** if it has one: the outputs to physical
   values, **all at once**, each step. A step takes the time of its slowest
   servo's distance at its `speed`, and never less than 0.1 s. A servo of the
   `squeeze_us` block is pushed on from where the last step left it, as one
   more step. In Gazebo the step also waits for the tool's joints to be at
   rest (see below).
2. **`until`**: the inputs are looked at every 50 ms until they all say so; if
   `timeout` (2 s when the action does not say) passes first, the action
   **fails**, and says what it waited for.
3. **`wait`**: then that long.

With `wait_for_completion` the call answers when the action is over; without
it, at once, and the action goes on in the background with the tool busy. A
tool runs one action at a time.

With no action named, the tool's own: one of its `toggle`, its only action if
it has one, and a refusal otherwise (`_own_action` in `own_action.py`). Of the
`toggle` pair, a tool on pins does the second when the first would change
nothing (its outputs already where the first sets them, an output never set or
with no pulse counting at the low end of its range) and the first otherwise
(`_already_there`): it goes by where the outputs are, not by what it did last,
so a gripper that starts closed opens on the first press. An external tool goes
by the last action it did, the first from rest: its outputs are its node's.
That is what the pad's tool key and an unnamed tool step ask for.

**The initial action** (the sheet's `actions.initial`, `initial.py`): done by
this node itself, through the same `_command` as any other and logged, so that
BARC and the tool start in the same state: a servo cannot be read, only sent.
It is due when `/system_state`'s `drives_enabled` rises (the arm enabled: the
power-on protocol's last step, after the drives and the first HOME), when a
tool is fitted (also the one remembered at start-up), and when the simulator
gives the arm back (`/link_state`'s `reloading` goes back to false, its joints
at 0). It is done as soon as the port is CONNECTED and not reloading, the arm
is enabled, the stop is not latched and the tool is not busy; an external tool
also waits for its node to be ready (the 2 s timer tries again). Once per
occasion. A tool fitted to a DISABLED arm waits for the arm to be enabled.

**By hand** (`channel` set in the request): an output is sent to that value,
clamped to its range, and refused while an action runs; an input is FORCED to
it, only while the simulator's port is open (`/link_state`), and that is how an
`until` is tried without the sensor. On any other port forcing is refused, and
what was forced is forgotten when the port changes.

**Where an output is.** A servo is sent a position and gets there by itself:
the pulse IS the target, and nothing reads where it is on the way. So where it
is, is worked out (`_Motion`): from where it was, toward where it was sent, at
the sheet's `speed`. `ToolChannel` carries both `value` (now) and `target`,
and `moving`; while anything moves `/tool_state` goes out every 50 ms, so the
menu shows it travel. The servo is trusted to go where it is sent, as fast as
its sheet says, on either driver.

## An external tool

A sheet with `driver: external` has no pins: its logic runs in its own node
(`config/tools/README.md`, "External tools"; `barc_tool_sdk` is the node's
side). `external.py` is this node's side, with `barc_tool_sdk`'s `sheet.py` (the
sheet's driver block and actions, checked as `tool_schema` checks the rest) and
`processes.py` (the `start` entries, the same code `check` uses):

- **Fitted**: once the port is known, the `start` entries go up in order,
  each in a process group of its own, with `simulated` true on the SIM port
  and `tool` the sheet's name. Then it waits, within `ready_timeout`, for
  `<node>/state` to say ready and for the node to serve the sheet's actions.
  All in a thread: `~/set_tool` answers at once ("starting its node"), and
  `/tool_state` says how it goes (`external`, `node_ready`, `node_status`).
  What does not come up leaves the tool fitted and not ready, with why.
- **An action**: its value checked against the sheet here, then a goal on
  `<node>/execute` with the sheet's `timeout`, cancelled past it (with a
  grace of 2 s). Its progress (`progress`, `progress_status`) and its results
  (`last_values`; `values` in ToolCommand's answer) go out; the node's live
  readings are `values` in `/tool_state`.
- **The stop** cancels the running goal; the node stops by itself too.
- **Silence**: no `<node>/state` for more than 1 s: not ready, said once.
- **Removed**, or the sheet edited, or the port changed between SIM and a
  real one: the goal cancelled, the entries down in reverse (SIGINT to each
  group, then SIGTERM, then SIGKILL).
- **Killed**: the groups are written down while they run
  (`$TMPDIR/barc_tool_groups_<uid>`). `stop.sh` brings them down after its
  passes, and a tool_manager starting reaps what one before it left.

`test/test_external_tool.py` runs the real tool_manager with the example
screwdriver's sheet. Its five tests check that: fitted, it starts its node once
the port is known (not ready before, with "port" in its status; ready after,
with the sheet's two actions and its two result values); an action goes to the
node and comes back with its results, a value out of range is refused here,
and an action that takes no value refuses one; the stop ends an action
halfway, and changing the tool is refused while the stop is latched; removed,
its node goes down and its process group is struck off; killed with SIGKILL,
the next tool_manager reaps its group.

## The stop

When `/system_state` says the stop has latched, each output of the fitted tool
does what its sheet says: `hold` stays, `off` drops (no pulse, 0 %, inactive), a
value goes there. A stop that drops what the tool holds can be worse than the
movement it stopped, which is why it is per channel. On the firmware driver
the board does it on its own, without waiting for this node (ToolConfig's
`on_estop`): this node only writes down where the outputs went, and sends
nothing.

**The stop stops the tool, it does not lock it.** The `on_estop` is done once,
when the stop latches, and an action running then ends there (for the action
`close` on `ar4_gripper`: `'close' stopped on 'ar4_gripper': the stop latched,
each output did its on_estop`): a screwdriver or a moving tool must not go on
working. An external tool's running goal is cancelled. Afterwards `~/command`
is obeyed as usual, stop or no stop: the operator may open the gripper from
BARC (the door's `tool` and `tool_set`; the GUI's Tool tab), and on the
firmware driver it goes as ToolOutputs, which the board obeys during the stop
(`ToolOutputs.msg`: it refuses them only with the CAN bus down). Only without
BARC or the CAN bus is the node's safe mode (E1+E6) the one way left. Changing
the tool stays refused with the stop latched.

## The driver is separate from the sheet

This node knows what a tool IS and runs what it is asked in **physical** values.
Turning them into pulses on pins is a driver's job:

- **simulated**: the outputs are what they were set to, the inputs read what is
  forced by hand, and `ToolState.simulated` says so (the Tool tab shows it);
- **the firmware's**: the same calls, `_set_outputs` sending the RAW values of
  all the outputs of a `set` in one command (BARC, micro-ROS, ESP32-P4, CAN,
  RP2040), and the inputs read from the board's periodic status. Before that,
  each port's mode, frequency, raw limits and what it does on the stop, on a
  CAN loss and in the safe mode go down; the RP2040 clamps to them and applies
  them on its own. Below, *The firmware driver*.

Which one is chosen by `/link_state`'s port: **SIM and no port, simulated;
USB and WIFI, the firmware's**. A change of port starts the new one afresh
(inputs forced or read are forgotten).

The library, the menu and the routines do not change between the two.

## The firmware driver

`firmware.py` is its pure side (a sheet as raw values, the messages);
`firmware_driver.py` is its ROS side (`_send_config`, `_send_outputs`,
`_on_tool_status`). This node never talks to the firmware: `arm_control` is the
only one that does, and relays three fixed host topics to the firmware node's
own:

| Host topic | Type | Way | QoS | What |
|------------|------|-----|-----|------|
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | to firmware | RELIABLE, TRANSIENT_LOCAL, depth 1 | How the ten ports are used. arm_control keeps the last and sends it again to every new firmware session (a board that rebooted knows nothing). |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | to firmware | RELIABLE, depth 10 | One `set`. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus` | from firmware | RELIABLE, depth 10 | The ports as the board has them, 10 Hz. |

**The ports.** T1..T10 of the contract are GP6..GP15 of the RP2040 node; which
of BARC's ports is which comes from `tool_ports.yaml`'s `gp` (port index =
`gp` - 6). In the repository's `tool_ports.yaml`, `output1`..`output5` are
T1..T5 (pairs A = T1/T2 and B = T3/T4 share a PWM frequency; T5 is pair C
alone) and `input1`..`input5` are T6..T10. A `tool_ports.yaml` whose `gp` is
missing, outside GP6..GP15 or repeated leaves the firmware driver without
configuration (logged at start); the simulated driver does not care.

**Raw values** (the sheet's calibration, both ways, `firmware.py`):

| Signal | Mode | Raw | From the sheet |
|--------|------|-----|----------------|
| output `servo` | `MODE_SERVO`, 50 Hz | pulse [us] | the calibration's raw; limits: `range` through the calibration, never past `pulse_us` |
| output `pwm` | `MODE_PWM`, `freq_hz` | duty [per mille] | the calibration's raw is %, times 10; limits: `range` through the calibration |
| output `digital` | `MODE_DIGITAL_OUT` | 0 / 1 | true/active = 1; limits 0..1 |
| input `digital` | `MODE_DIGITAL_IN` | level 0 / 1 | `active: high` (default) reads 1 as active, `active: low` reads 0 as active |
| input `pwm_in` | `MODE_PWM_IN` | duty [per mille] | divided by 10 into the calibration's % |
| input `frequency` | `MODE_FREQUENCY_IN` | Hz | into the calibration (uint16: at most 65535 Hz) |
| a port the sheet does not use | `MODE_OFF` | none | no pulse, high impedance |

Values are rounded to whole raw units and clamped to the port's limits before
they are sent; the board clamps again.

**ToolConfig.** It is sent, always on `/arm_tool_config` and whatever the port
(so the latched message is always the fitted tool's):

- when a tool is fitted, the fitted one is fitted again (its sheet edited), or
  it is removed. With **no tool, or an external tool** (its node drives its own
  hardware), every port is `MODE_OFF`;
- when the port becomes USB or WIFI;
- when `SystemState.drives_enabled` rises (the arm armed);

each with a `seq` one more than the last. `seq` starts at 1 with every start
of this node: **compare it for change, not for growth** (as `LinkState.session`).
Per port it carries the mode, `frequency_hz` (SERVO and PWM; 0 otherwise),
`raw_min`/`raw_max` (outputs; 0 for inputs and unused ports), and three
behaviours of each output, each an action (`ACTION_HOLD`, `ACTION_OFF`,
`ACTION_VALUE`) and a raw value:

| ToolConfig | When the board applies it | From the sheet | Unsaid |
|------------|---------------------------|----------------|--------|
| `on_estop`, `estop_value` | the arm's emergency stop engages | the output's `on_estop` | `hold` |
| `on_can_loss`, `can_loss_value` | the node no longer hears the central (CAN silent) | the output's `on_can_loss` | `hold`: a gripper's servo holds its place, it does not drop the part (see [`can_protocol.md`](../firmware/can_protocol.md), "The tool") |
| `safe_mode`, `safe_value` | the node's E1+E6 held 1 s with the bus down | the tool's `safe_mode` block, the output's entry | `hold` on every port = the tool has no safe mode |

Inputs and unused ports: `ACTION_HOLD`, value 0, in all three.

**The sheet's keys for these behaviours** (optional; a field a block does not
know is still an error):

| Key | Where | Values | Default | Notes |
|-----|-------|--------|---------|-------|
| `on_estop` | each output | `hold`, `off`, or a value | `hold` | What the output does when the stop latches. |
| `on_can_loss` | each output (`servo`, `pwm`, `digital`) | `hold`, `off`, or a value in the channel's range (in its unit; `true`/`false` for a digital output) | `hold` | What the node does with that output on its own when the bus goes silent. |
| `safe_mode` | a block of its own, between `inputs` and `streams` | `{output: hold \| off \| value, ...}` naming outputs of the tool | no block: no safe mode | Run by the node's E1+E6 with the bus down, to release a part before rearming: for a gripper, its open value. An output it does not name holds. An empty block, a name that is not an output, a value out of range: errors. Not allowed in an external tool's sheet. |

The three (`on_estop`, `on_can_loss`, an entry of `safe_mode`) take the same
values with the same meaning: `hold` stays as it is; `off` is no pulse (servo:
limp), 0 % duty (pwm), inactive (digital); a value goes there, through the
calibration. YAML reads a bare `off` as false and `on` as true: for a servo or
pwm false means `off`, true is an error; for a digital output true and false
are its values, and false is the same as `off`. A gripper that opens in its
safe mode and holds on a CAN loss:

```yaml
outputs:
  jaw:
    port: output1
    signal: servo
    # ... pulse_us, calibration, range, speed ...
    on_estop: hold
    on_can_loss: hold         # the default, written for whoever reads it

safe_mode:
  jaw: 27.7                   # open: let the part go before rearming
```

The AR4 gripper of `projects/barc/config/tools/` is on pins and has this
block: `safe_mode: {jaw: 27.7}`, its open value, and `on_can_loss: hold` on its
jaw. The example sheets of `barc_tool_examples` are not on pins (its gripper
and its screwdriver are external), so they carry no `safe_mode`.

**ToolOutputs.** `_set_outputs` with the firmware driver sends **one
ToolOutputs per `set`** (an action's `set`, its `then`, its squeeze, a channel
by hand): the raw value of every output of the set at its port, `mask` with
bit p for port T(p+1) of each of them and only them, and a `seq` one more
than the last (from 1 at every start; compare for change). Nothing is sent
for an external tool, with no tool, or on the simulated driver. The board
obeys it with or without the arm armed, also while the stop holds (it
refuses it only with its link down).

**Where an output is** stays as on the simulated driver: a servo is trusted
to go where it is sent, at its sheet's `speed` (`_Motion`); the board's
status is not used for it, since a servo's position cannot be read and the
status reports the pulse sent. The one exception: when the status says the
node moved the outputs **on its own** (`SITUATION_CAN_LOSS`,
`SITUATION_SAFE_MODE`), where it put them (the status' raw values through the
calibration) becomes where they are, so the menu and the toggle go by where
the board has them.

**Inputs** are the status' raw values through the calibration. Until the
first status of a session, and when none comes for 1 s (`STATUS_STALE`,
logged once), they are **unknown** (`ToolChannel.known` false), and an
`until` waits on them as on a false condition. Forcing an input by hand stays
the simulator's alone.

**The board's situation** (`ToolStatus.situation`: normal, stop, CAN loss,
safe mode) is logged once at every change.

What the node does not do with the board's answer:

- `ToolStatus.config_seq` and `outputs_seq` are not compared with what was
  sent; an action counts as done when its time has passed, as on the
  simulated driver.
- A digital input's `pull` (`up`, `down`, `none`) has no field in ToolConfig
  (contract version 2): it is checked in the sheet and not sent.
- The safe mode is a position of the outputs; ToolConfig carries no protocol
  for it.

## The tool in Gazebo

On the SIM port the tool is in the physics. Its joints are driven from here
like a servo is: the outputs' values, at the sheet's speed, turned into joint
positions through each output's `joint` (`q = value * per_unit + offset`) and
sent to `tool_controller` on `/tool_controller/joint_trajectory` (one point a
little ahead, 0.1 s: the motion is already paced here), mimic joints too. What
the joints actually reach comes back on `/tool_state_broadcaster/joint_states`,
and that is what the 3D view draws, so a jaw stopped by a part shows stopped. A
reading older than 0.5 s is not used and the view falls back to the outputs. A
`set` ends when the tool's joints are at rest (under 0.002 m/s or rad/s for
0.1 s), at most 1.5 s past the estimated time: the jaws follow through a PID and
lag a little behind, and a routine that moved on would lift before they grip.
The sheet's `model` is read and checked with the sheet: a model that cannot be
used is an error of the sheet. It goes to the planner frozen open, in the files
`move_group` is started with (`barc_utils.fitted`), and to the view as it is.

## The TCP is a static transform, sent again when the tool changes

`end_efector -> tcp` goes out on `/tf_static` **once at startup and once per
change of tool** (every fit, every removal, and a refit from an edited sheet),
and at no other time. Static transforms hold for all time, so the stamp does
not matter, and `/tf_static` is latched, so anyone who starts listening later
gets the current TCP without waiting for anything.

Static, not a dynamic transform, because this node changes clock on
every connection (`link_manager` restarts it with the port's clock): a dynamic
`tcp` would sit on two timelines in every buffer that outlives the change
(`move_group`, RViz, the GUI) and come out as `TF_OLD_DATA` and a misplaced
`tcp`.

A static TCP does move when the tool changes, with one care. tf2 replaces a
static transform with the next one for the same child, but rclpy's
`StaticTransformBroadcaster` only appends a `child_frame_id` it has not seen
before and otherwise republishes the **first** message it got for that child,
so sending a new `TransformStamped` for `tcp` changes nothing. The node
therefore keeps one message for its whole life and rewrites it in place before
each send (`_publish_tcp` in `tcp.py`); the broadcaster holds that same object,
so what it republishes is always the tool fitted at that moment. The model's
joints are kept the same way, one message per child frame. Build a fresh
message per send and the TCP never moves.

This transform is **the declared truth** about the TCP: the GUI, `mode_manager`
and `motion_controller` read it, and jogging in the tool frame and
tool-relative goals resolve through it, so a different tool changes where they
point with no code change. The planner has its own copy, the `tcp` link of the
MoveIt model, built from `fitted_tool.yaml` when `move_group` starts; after a
change `motion_controller` sees the two disagree, `link_manager` relaunches
`move_group`, and `mode_manager` holds the system in TOOL_CHANGE until they
agree again. **With no tool the TCP sits on the flange**, so the frame always
exists and nothing downstream has to special-case a bare arm.

## The clock and the TCP

This node runs on the port's clock: it is one of the two nodes `link_manager`
restarts after connecting (`restart_clock_nodes.sh`), simulated time for SIM
and wall time otherwise. What reads that clock here is the simulated driver
(the time a `set` takes and an action's `wait` are slept on it) and the stamps
of `/tool_state` and `/ui/event_log`.

**The TCP does not.** A dynamic transform would have to share a timeline with
`robot_state_publisher`, because a lookup of `base_link -> tcp` composes those
links with this one and TF cares that the stamps line up. On the wrong clock
the chain stops resolving ("Lookup would require extrapolation into the past"),
and on a clock that changes under a running buffer it goes stale instead. A
static transform holds for all time, so neither can happen to `tcp`. The rule:
**a node here that publishes a dynamic transform inherits the port's clock for
it**; a static one does not.

**The whole system works to `tcp`.** `mode_manager` and `barc_gui` default
their `tcp_frame` to it, `motion_controller`'s `tip_frame` is `tcp`, and
`mode_manager`'s `available_frames` (the list the operator's reference frame
toggles through) is `base_link` and `tcp`. The check is one command against a
running simulator:

```
ros2 run tf2_ros tf2_echo base_link tcp
```

## What it does not do

**It never moves the arm and never decides when to act.** `motion_controller`
calls it between motion segments, because the arm has to be still to close a
gripper on something.

**It does not process streams.** A camera or any sensor with a ROS driver of its
own is named in the sheet (`streams`) so the menu can show it belongs to the
tool; what it publishes goes to whoever subscribes, not through here.

**It does not validate actions stored in routines.** A routine can hold `close` for
a tool that is not fitted yet; the refusal happens when the action runs, which
is when the answer is actually true.

## If you are extending this

**To add a tool**: write its sheet in the library's folder (the Tool tab's
**Folder…** opens it), or copy one there and change it. No code.

**To add an action**: a line in the sheet's `actions`, or move the controls and
*Save as action…*.

**To add a kind of signal**: its fields and checks in `tool_schema.py`
(`FIELDS`, `_check_channels`, the README of the sheets), what it means for the
simulated driver here, and the firmware's side.

**To add a key to what an output does when things go wrong**: its field in
`FIELDS`, `fallback_ok` for its check, its array in `firmware.config_arrays`
(and ToolConfig in `arm_interfaces`, a contract change), and its row in the
tables above.

**To use the TCP from another node**: look up `flange_frame -> tcp_frame` in TF.
Do not read `tcp_offset` from `/tool_state` and apply it yourself; TF already
composes it with the arm's pose.
