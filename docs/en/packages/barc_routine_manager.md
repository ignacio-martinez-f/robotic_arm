> Spanish version: [../../es/packages/barc_routine_manager.md](../../es/packages/barc_routine_manager.md)

# barc_routine_manager

**The routine library: it stores, serves and edits routines, and it never moves
the arm.** It does not know whether a routine is running. `motion_controller`
loads a routine into memory (`load_routine`) before playing it, so editing a
routine during playback changes the next run and cannot corrupt the one in
progress, and "who moved the arm" keeps a single answer. The node has no
service client and no action client.

To learn to write routines, from a first file to logic, read the
[routine guide](../../../projects/barc/ROUTINES_GUIDE.md). This page holds the
exact rules. The language of the logic (expressions, compilation) lives in
[`barc_routine_logic`](barc_routine_logic.md) and the playback of a routine in
[`barc_motion_controller`](barc_motion_controller.md#routines-with-signals-and-logic).

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_routine_manager/` and the
Python module `barc_routine_manager/` inside it. The node class
`RoutineManager` is gathered from partial classes (mixins), one per
responsibility. They share the state of one object (`self._routines`,
`self._path`, `self._draft`...), and each lists in its module docstring the node
attributes it reads and writes.

| File | Responsibility |
|------|----------------|
| `routine_manager_node.py` | The map of the node: header, imports, the class that gathers the mixins, its wiring (`__init__`: every parameter, publisher, subscription, service and timer) and `main`. |
| `routine.py` | A routine in memory and on disk, with no ROS node in it: the name rule (`SAFE_NAME`), the draft name, the file read (`_read_routine`), the `work_zeros:` block (`_read_work_zeros`) and the `Routine` class. |
| `library.py` (`LibraryMixin`) | The library folder: where it is, the scan, broken files, the catalogue, the reload of a file that changed, the atomic write, `~/list_routines` and `~/set_library_path`. |
| `joints.py` (`JointsMixin`) | `/joint_states` and the fresh reading a point is taught from. |
| `validation.py` (`ValidationMixin`) | Whether a step of a routine will work: joint limits, coordinates, tool steps (`_check_step`, `_value_problem`). |
| `loading.py` (`LoadingMixin`) | `~/load_routine`: the routine as it runs, the compiled logic included. |
| `editing.py` (`EditingMixin`) | Changes to stored routines: `~/save_waypoint` and `~/edit_routine`. |
| `teaching.py` (`TeachingMixin`) | The teaching session, its draft and cursor, `~/teach` and `/teach_state`. |
| `conversions.py` (`ConversionsMixin`) | A YAML entry to a `RoutineStep`, `WorkZero` and `RoutineSummary`. |
| `routine_tool.py` (`RoutineToolMixin`) | The tool a routine is for: `/tool_library`, `/tool_state`, the refusals, `OP_DECLARE_TOOL`. |
| `tool_ref.py` | Which tool a routine says it is for, and the move of its programmed poses from the flange to that tool's TCP. Pure. |
| `launch/routine_manager.launch.py` | Brings the node up with `library_path`. |

The tests are in `test/`; they are listed in the
[package README](../../../projects/barc/ros2_ws/src/barc_routine_manager/README.md).

## Interfaces

### Services

All of them are on one callback group (see
[One callback at a time on the library](#one-callback-at-a-time-on-the-library)).

| Service | Type | Purpose |
|---------|------|---------|
| `~/save_waypoint` | `barc_interfaces/srv/SaveWaypoint` | Teach: store where the arm is now as a named point of a routine, which is created if it does not exist. |
| `~/load_routine` | `barc_interfaces/srv/LoadRoutine` | Fetch a routine's steps, validated. A routine with logic comes compiled. `_draft` is the teaching draft. |
| `~/list_routines` | `barc_interfaces/srv/ListRoutines` | The catalogue, summaries only; `name_filter` is a case-insensitive substring of the name. |
| `~/edit_routine` | `barc_interfaces/srv/EditRoutine` | Delete, move, rename or update a point; insert a tool step; delete, rename or clear a routine; declare the tool of a routine. |
| `~/set_library_path` | `barc_interfaces/srv/SetLibraryPath` | Point at a different library folder. |
| `~/teach` | `barc_interfaces/srv/TeachCommand` | One operation on the teaching session: start, resume, save a point, re-teach, tool step, delete, move, cursor, finish, discard, update, blend. See [Teaching](#teaching-a-session-works-on-a-draft). |

### Subscribes

| Topic | Type | Notes |
|-------|------|-------|
| `/joint_states` | `sensor_msgs/JointState` | Read to teach. Own callback group, so a point taught right after a move reads where the arm is now. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | Latched. The tools a routine can be for, and their actions. |
| `/tool_state` | `barc_interfaces/ToolState` | Latched. The tool fitted, which a routine has to be for. |

### Publishes

| Topic | Type | Notes |
|-------|------|-------|
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | **Latched**, and only when the list changes: a routine appears or vanishes, or its point count, `problem` or tool fields change. Summaries plus the library path in use. Also once at start. |
| `/teach_state` | `barc_interfaces/TeachState` | **Latched**. After every `~/teach` call, refused or not, and once at start. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Through `barc_utils.eventlog`. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_path` | `""` | Empty falls through to `$BARC_ROUTINES_DIR` and then to the data folder. The launch file fills it (below). |
| `joint_names` | `joint_1` .. `joint_6` | The joints a taught point stores. It is the order of `joint_positions` on disk. |
| `joint_state_timeout` | `2.0` | [s] A `/joint_states` reading older than this refuses teaching. |
| `joint_limits_lower` | `[-3.054326, -1.658063, -0.785398, -3.141593, -1.745329, -3.141593]` | [rad] What `load_routine` checks joint values against. A copy of the URDF limits kept in the node, which has no model of its own: change them with the URDF. The launch file does not set them. |
| `joint_limits_upper` | `[3.054326, 0.383972, 0.785398, 3.141593, 1.745329, 3.141593]` | [rad] |
| `home_position` | `[0, 0, -0.13962634, 0, 0.13962634, 0]` | [rad] Where a routine's `home` step goes. The same values as `input_router`'s `home_position`, which the HOME button sends: change both together. |
| `draft_file` | `""` | The teaching draft. Empty is `teach_draft.yaml` in the folder that holds the library's default folder. |

## Where the library lives

Routines are **runtime data, not code**, so the library lives in the project's
out-of-git data folder and not beside the source. The launch file declares the
argument `library_path` with the default `data_path("routines")`, and
`barc_utils.paths` is the one place that decides what that means: the data
folder is `$BARC_DATA_DIR` if it is set, otherwise `$XDG_DATA_HOME/barc`, or
`~/.local/share/barc` when `XDG_DATA_HOME` is not set. The
`projects/barc/scripts/bootstrap.sh` script creates that tree.

Run bare (`ros2 run`, no parameter), the node resolves the path with
`barc_utils.paths.resolve()`: the parameter, then `$BARC_ROUTINES_DIR`, then
`data_path("routines")`. The first two are expanded (`~`) and made absolute. A
wrong answer costs more than an empty list: the first routine taught creates the
folder, so the routines would be saved into a tree nobody reads.

When the default folder is named `routines`, does not exist and a folder
`routes` sits beside it, the node copies `routes` to `routines` at start and
leaves the old one as it was.

**A missing or empty folder is not an error.** The library is scanned at start
and the count goes to the log:

```
routine_manager ready; library /home/…/.local/share/barc/routines: 6 routine(s)
```

Read that line before believing routines are lost: `0 routine(s)` against a
path that is not the one you expected is the whole diagnosis. Only files that
end in `.yaml`, directly in the folder, count.

## It runs on the wall clock

**This node does not set `use_sim_time`**, and the launch file says so. A node
that does not deal with the simulator directly has no reason to share its
clock. What this node stamps with its clock is the header of an `EventLog`, of a
`RoutineCatalogue` and of a `TeachState`. The dates it writes to disk
(`recorded_at`, `taught_at`) are calendar dates from `datetime.now()`;
`dwell_time` is a duration. A date that jumped back to zero every time the
simulator restarted would date nothing. Following `/clock` also costs CPU for
nothing this node needs; the reasoning and the measurement are in
[`ARCHITECTURE.md`](../../../projects/barc/ARCHITECTURE.md#the-two-clocks).

## Storage

**One YAML file per routine**, `<name>.yaml`. A routine is a unit an operator
copies, renames and throws away, so one file each makes those ordinary file
operations, keeps a corrupted write from taking the library with it, and leaves
every routine readable and repairable in a text editor. The routine's name is
the file's `name:` key, or the file name without `.yaml` when the key is
missing.

**Writes go through a temporary file and a rename.** The routine is written to a
`.tmp` file in the same folder, flushed and synced to disk, and then renamed
over the target, so the file on disk is always a whole routine. Teaching a
routine costs real time and the arm runs on switched power.

**The file is the truth; the cache is a copy.** Routines are meant to be written
by hand as well as taught. `load_routine` re-reads a file whose modification
time is newer than the cached copy, and `list_routines`, like the sweep that
runs every 2 s, rescans the folder when files appear or vanish. A file edited
into something that does not read is listed as broken (see
[Validation](#validation)).

**A rewrite keeps only what the node knows.** A routine is written back (a
teaching session finished, an edit, a rename, a tool declaration) with the keys
of [The format](#the-format) below and its points as they are. Comments of a
hand-written file and any other top-level key are lost. Declaring a tool keeps
the old file as a `.bak` for that reason.

## The format

```yaml
name: pick                     # the file is <name>.yaml
description: picking the part
tool: gripper                  # the sheet of the tool it is for; none = no tool
velocity_scaling: 0.2          # for the points that set none; see
acceleration_scaling: 0.2      # "What sets the speed"
recorded_at: '2026-01-15T09:30:00'
points:
  - name: approach             # a MOVE step, programmed
    motion: PTP                # PTP | LIN | CIRC
    coordinates: CARTESIAN     # the only one that flies; see below
    position: {x: 0.37, y: 0.11, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 54, yaw: 17}
    blend_radius: 0.02         # [m] 0 stops on the point
    dwell_time: 0.0            # [s] pause on arrival
  - name: descent
    motion: PTP
    position: {x: 0.35, y: 0.11, z: 0.14}
    # no orientation: INHERITED from the previous point
  - name: P1                   # a MOVE step, taught
    joint_positions: [-0.004, 0.297, 0.202, 0.003, -0.400, -0.0001]
    taught_at: '2026-01-15T09:31:44'
  - action: close              # a TOOL step
    value: 0.0
    wait: true
```

The keys of the file, in the order they are written: `name`, `description`,
`tool` (see [The tool a routine is for](#the-tool-a-routine-is-for)),
`velocity_scaling`, `acceleration_scaling`, `recorded_at`, `work_zeros`, the
logic header (`signals`, `variables`, `watch`, `subroutines`) and `points`. A
missing scaling is 0.

**Names.** A routine name becomes a file name, so it is refused unless it
matches `^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$`: a letter or digit first, then up
to 63 letters, digits, spaces, `_`, `.` or `-`. A point named by teaching or by
an edit follows the same rule. The name `_draft` cannot be a routine's: it is
the name `load_routine` serves the teaching draft under.

**`coordinates` is `CARTESIAN` and nothing else: the curvilinear systems are
frozen.** `CYLINDRICAL` (`rho`, `phi`, `z`) and `SPHERICAL` (`r`, `theta`, `phi`)
keep their numbers in `Waypoint.msg` and this node converts them, but
`motion_controller` converts neither. `load_routine` marks a programmed point
written that way as a step that will not work (`'approach': CYLINDRICAL
coordinates are not supported`), and `motion_controller` refuses a routine that
has any such step before it moves. Write programmed points in cartesian.

**Angles are degrees on disk and radians on the wire.** That is
`orientation_rpy`, and also `phi` under `CYLINDRICAL` and `theta` and `phi`
under `SPHERICAL`: nobody reasons in radians while typing a routine, and
everything in ROS works in radians, so the conversion happens when the file is
read. **`joint_positions` is the one thing that is radians on disk**: teaching
writes them and the joint limits are checked against them; they are never
typed.

**Orientation is roll-pitch-yaw, not a quaternion**: nobody writes or reviews a
quaternion by hand.

**A step with `joint_positions` is a taught point**; one with `position` or
`orientation_rpy` is programmed. Both are the same format: teaching and
programming differ only in which fields end up filled.

**Either half of a pose may be omitted** and is taken from the previous point
when the routine is resolved to joints by `motion_controller`, so the same file
flies the same way twice. A point that says neither where to go nor how to turn
is marked as a step that will not work.

**Keys the example leaves out.** On a move step: `description` is free text;
`work_frame` names the TF frame the pose is read against, and empty means
`base_link`; `aux_position: {x, y, z}` is the point a `CIRC` arc passes through,
and an arc has nowhere to pass through without it; `blend_percent` is a blend as
a percentage (see [Teaching](#teaching-a-session-works-on-a-draft)), taken
instead of `blend_radius` when both are given; `velocity_scaling` and
`acceleration_scaling` set the speed of that point alone, and what they beat is
in [What sets the speed](#what-sets-the-speed). On a tool step, `value` is
optional and `wait` is `true` when it is missing. Other missing keys fall back to
defaults, so a hand-written routine can be as short as a name, a motion and a
position. A motion that is not `PTP`, `LIN` or `CIRC` is read as `PTP`.

**`work_zeros:`** declares the work zeros the routine sets when it runs:

```yaml
work_zeros:
  1: {x: 0.35, y: 0.0, z: 0.10}                  # m, in base_link
  2: {x: 0.30, y: -0.15, z: 0.05, yaw: 90}       # angles in degrees
```

The space is a number from 1 to `SystemState.WORK_SPACES` (3). `x`, `y` and `z`
are required; `roll`, `pitch` and `yaw` are optional and default to the axes of
`base_link`; any other key is refused. The block is read whole when the file is
read, so a mistake in it makes the file unreadable (listed as broken) instead
of half a zero being set while the routine runs. `load_routine` returns the
zeros in `work_zeros`.

`taught_at` is written by teaching: it is there for whoever opens the file
wondering how old that particular point is, which the routine's own
`recorded_at` does not answer once a point has been re-taught.

**`recorded_at` is when the routine was first saved, on the wall clock**, and it
is the one date that travels: it is on every `RoutineSummary`, which is what
`/routine_catalogue` and `list_routines` are made of, so a list of routines can
be dated without opening a file. A file that carries no date, one written in a
shape that is not an ISO date, or one outside the range the wire carries comes
back as zero rather than as today: zero is the only honest way to say nobody
wrote it down.

### Signals and logic

A routine may read and write **ROS 2 topics declared in its own header** and
decide with **reserved words**. There is no global library of signals: each
routine names where it listens and where it writes, and BARC does not know or
care which node is on the other end.

`routine_manager` reads and checks the logic and **compiles** the blocks into a
flat list of steps with jumps (`if` becomes a conditional jump, `while` a jump
back, `call` a jump with a return address and the subroutine's names on a
stack). That list is what `LoadRoutine` returns and what `/playback_state`
indexes; `motion_controller` runs it with a program counter and holds the
signals.

A routine has logic when its header has any of `signals:`, `variables:`,
`watch:` or `subroutines:`, or when one of its steps is a bare word, a logic
step, a guarded move (`stop_when`, `capture`) or a computed point. Such a
routine is served compiled: the flat list that runs, each logic step with its
own words in `label` and its block depth in `depth`, the signals in
`signal_decls`, the variables in `variable_decls`, the `watch:` reactions in
`watch_decls`, what is wrong in the header in `header_problems`, and
`one_to_one`, which says whether `steps[i]` is the file's `points[i]`.

**A routine with logic is edited in its file.** Teaching into it (`save_waypoint`
or a `~/teach` session that starts from it), every `~/edit_routine` operation
except deleting and renaming it (steps by index, clearing, inserting a tool step,
declaring its tool) are refused with `'<name>' has logic steps: edit it in its
file (the screen does not edit logic)`, since once a block is flattened into
jumps a step's index is not its place in the file. Renaming and deleting it
work, and renaming keeps its header.

```yaml
name: probe_tower
description: touch the tower's plate from several postures
velocity_scaling: 0.1

signals:                       # where this routine listens and writes
  probe:   {sub: /probe/contact, type: std_msgs/msg/Bool}           # field: data
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  front:   {sub: /lidar/front, type: sensor_msgs/msg/LaserScan, field: "ranges[0]"}
  status:  {pub: /cell/status, type: std_msgs/msg/String}
  lamp:    {pub: /cell/lamp, type: std_msgs/msg/Bool}
  fan:     {pub: /cell/fan, type: std_msgs/msg/Float32}             # a duty, 0..1

variables: {count: 0, touched: false}

watch:                         # reactions DURING moves
  - when: not deadman
    do: [pause]
    resume_when: deadman

points:                        # the steps: moves, tool steps, logic steps
  - wait_until: deadman
    timeout: 10
    on_timeout:
      - publish: {status: "nobody holds the dead-man"}
      - end
  - while: deadman and count < 5
    do:
      - name: above_tower
        position: {x: 0.30, y: 0.00, z: 0.20}
      - name: touch
        motion: LIN
        position: {x: 0.30, y: 0.00, z: 0.10}
        velocity_scaling: 0.02
        stop_when: probe       # a guarded move
        capture: hit           # the pose when it fired
      - if: probe
        then:
          - set: {touched: true}
          - publish: {status: "touched", lamp: true}
        else:
          - publish: {status: "no contact"}
      - set: {count: count + 1}
  - publish: {lamp: false}
```

> **A software dead-man is not a safety function.** It is a ROS topic: it can
> arrive late or not at all, and the node that publishes it can hang. The
> safety of the cell is the STOP button and the E-stop, which act on a routine
> with logic exactly as on one without. The dead-man in these examples is a
> convenience the operator programs; written as above (`stale`,
> `when: not deadman`), a lost signal reads as "not held" and pauses the
> routine, which is the best a topic can do and still not a guarantee.

#### What logic can and cannot do

- **Logic runs inside AUTO, below the stop.** A routine with signals is played
  like any other, and Stop, Pause and the E-stop act on it exactly as on a
  routine without them.
- **No signal arms the arm, releases a stop or changes a mode.** A routine
  talks only through the topics of its header, besides moving the arm and
  running its tool's actions through `motion_controller`; it has no step that
  calls a service. A `pub` signal is refused, in two places:
  - **At load** (`header_problems`), when its type starts with
    `barc_interfaces/` or `arm_interfaces/`, when its topic is one of
    `/estop_button`, `/jog_step`, `/joint_states`, `/robot_description`,
    `/clock`, `/tf`, `/tf_static`, or when it starts with `/arm_`, `/ui/` or
    `/barc/` (`FORBIDDEN_PUB_*` in `barc_routine_logic/header.py`).
  - **When the routine starts**, against the ROS graph (`signals.py` in
    `motion_controller`), before anything moves: a topic that one of BARC's own
    nodes subscribes to (the list `BARC_NODES`), and a topic already published
    with another type.
- **`home` is a move, not a mode change**: planned to the `home_position` joints
  like a taught point, stoppable by the usual means.
- **A computed point is worked out when its segment starts, not at load.** A
  point whose position comes from an expression, or a `move_by`, is only known
  when the routine gets there. A computed number with an unknown signal, a
  computed point with no inverse-kinematics solution, or a run that cannot be
  planned fails the routine before that segment moves, naming the step. The
  points that are only numbers are resolved before the first move.
- **What a routine published stays published.** When it ends, fails or is
  stopped, its subscriptions and publishers are removed, but a lamp it turned on
  stays on: the last message is the last message. A routine that must leave an
  output off writes it before `end`.

#### `signals:`

One entry per signal; its key is the name the expressions use. A name is
lowercase letters, digits and `_`, starting with a letter or `_`, and it is not a
reserved word. Any other key is refused.

| Key | Required | Meaning |
|---|---|---|
| `sub: <topic>` | one of the two | the routine **reads** that topic |
| `pub: <topic>` | one of the two | the routine **writes** that topic |
| `type` | yes | the full ROS 2 type, `pkg/msg/Name` (`std_msgs/msg/Bool`, `sensor_msgs/msg/Range`...): any message type installed on the machine that runs `routine_manager` |
| `field` | for non-`std_msgs` types | the path to the value inside the message: names joined by `.`, array items by `[n]` (`range`, `ranges[0]`, `pose.position.z`). Default `data` for the `std_msgs` types. Left out on `geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` and `sensor_msgs/msg/JointState`, the signal is a whole pose (below) |
| `stale` | no | seconds, not negative. With no message for this long the signal is **unknown**. Without it the last value holds for ever. `sub` only: on a `pub` it is refused |
| `qos` | no | `reliable` (default) and `best_effort`: depth 10. `latched`: reliable and transient-local, depth 1, so a late subscriber still gets the last message |

The topic is an absolute name made of letters, digits, `_` and `/` (`/a/b`).

**What the field must be.** It has to end on a scalar: a `bool` reads as a
boolean; any integer or floating type as a number; `string` as a string. A list,
a nested message or a raw `byte` is refused at load. Integers and floats are one
type, *number*, in the expressions. An item past the end of a list reads as
unknown.

**Whole poses.** A signal of type `Pose` or `PoseStamped` with no `field` is
read, or written, as a pose variable: `x`, `y`, `z` and `roll`, `pitch`, `yaw`
[degrees]. One of type `JointState` carries the six joints, by the model's joint
names, in `j1` .. `j6`. A pose variable is published whole to such a `pub` signal
(frame `base_link`, the stamp set on a `PoseStamped`), or field by field to
number signals (`publish: {height: here.z}`).

**Refused at load, before the arm moves**, each with a reason naming the signal
(`header_problems`): a type that is not installed; a field that does not exist,
or that is not a scalar; a `pub` topic that is BARC's own (above); a name that is
a reserved word, a function, or is also a variable; a malformed topic, `stale`
or `qos`; a `sub` or `pub` that is missing or given twice.

**Listening to other nodes.** A `sub` may be any topic in the system, including
messages one node sends to another (a vision node telling a sorter what it
saw): a topic takes any number of subscribers, so the routine listens alongside
the node it was meant for and takes nothing from it. When the routine starts,
`motion_controller` refuses it if the topic is already published with another
type, and says in the log, without refusing, when a publisher is `best_effort`
and the signal is not: that stream will not be heard, and the log names the
signal. Match the publisher's QoS.

**Writing into other nodes' topics.** A `pub` on a topic that other nodes
already publish **injects into it**: allowed, with the same type enforced, and
said in the log when the routine starts, since those nodes will receive the
routine's messages too.

**What is published.** A `std_msgs` scalar carries the value in `data`. For any
other type the message is built with its defaults and only `field` is set (a
`header`, when there is one, gets the stamp). A value written into an integer
field is rounded.

**When a signal is unknown.** Before its first message, and after `stale`
seconds without one. `known(x)` asks for it explicitly. How an unknown value
counts in a condition is under *Unknown values* below.

#### `variables:`

`{name: initial value, ...}`. The initial value, a number, `true`/`false` or
text, fixes the type and `set` cannot change it. Variables start with those
values when the routine starts, and **a cyclic routine resets them at the start
of every lap**: a lap does not depend on what the one before left behind. What
must outlive a lap goes out through a `pub` signal.

Signals, variables and subroutines share **one namespace**: a signal that is
also a variable, a subroutine that is also either, and a `capture` or
`read_pose` name that is already a signal or a variable of another type are
refused.

#### When a routine fails

A routine **fails** on `fail: "<why>"`, a `wait_until` that times out with no
`on_timeout`, an expression that cannot give a value (a division by zero, a
function outside its domain, an unknown signal where a value is needed), a pose
that cannot be read, a computed point or a `move_by` that cannot be reached or
planned, and a subroutine that ends with no value when its caller keeps one. A
failure is **a stop in the form of an alarm**: `motion_controller` asks
`mode_manager` for `ALARM_ROUTINE_FAILED` with `SEVERITY_HALT` (the arm halts,
power kept) and the detail names the routine, the step and the reason
(`routine 'probe_tower', step 'touch': fail: no contact`). A failure is not a
quiet end: whoever is at the cell sees it.

`end` is not a failure: the routine finishes as a success, with no alarm, and
a cyclic routine does not start another lap.

#### The steps

A step is a **move** (a point, as above), a **tool step** (`action:`, as above)
or a **logic step**. A step with `action` is always a tool step. A logic step is
recognised by its reserved key and must have exactly one, with no pose keys
beside it; besides its own keys it may carry `description`. A step with two
reserved keys is refused (`one step does one thing`), and so is one with a key
the step does not take.

**Bare words.** `end`, `home`, `break`, `continue`, `return` and `pause` are
written as plain list items: `- end`. These six are all that is accepted as a
bare word; any other text where a step goes is refused (`is not a step`).

| Step | Keys | Does |
|---|---|---|
| a point | as above, plus `stop_when: <expr>`, `capture: <name>` | a move; a guarded move with `stop_when`. Any number in it may be an expression (*Computed points*) |
| `move_by: {x, y, z, roll, pitch, yaw}` | `frame: base` (default) / `tool`, `motion` (`LIN` default, or `PTP`), `velocity_scaling`, `acceleration_scaling`, `stop_when`, `capture` | an **incremental** move from where the TCP is now: the keys given, the rest 0 (*Incremental moves*) |
| `read_pose: <name>` | | stores where the arm is now (TCP and joints) in the pose variable `<name>` |
| `action:` | `value`, `wait` | a tool step |
| `wait: <s>` | | holds still that long; a number or an expression, not negative |
| `wait_until: <expr>` | `timeout` [s], `on_timeout: [steps]` | holds still until true. `timeout` is above 0, a number or an expression; `on_timeout` needs a `timeout`. With `timeout` and no `on_timeout`, the routine **fails** at the timeout (*When a routine fails*) |
| `set: {var: <expr>, ...}` | | assigns variables, in the order written; a signal it reads, or `tcp`, is not assignable |
| `publish: {sig: <expr>, ...}` | | one message on each `pub` signal named |
| `end` | | ends the routine, as a success |
| `fail: "<why>"` | | ends it as a failure; the reason is not empty and goes into the alarm |
| `home` | | moves to the `home_position` joints: a move like a taught point; no mode change |
| `if: <expr>` | `then: [steps]` (required), `else: [steps]` | a branch. `elif` is an `if` inside `else` |
| `while: <expr>` | `do: [steps]` (required), `max_passes: <n>` | a loop; the condition is checked before each pass. `max_passes` is a whole number from 1, or an expression. At `max_passes` passes the loop ends as a `break` would and the routine goes on with the step after it, saying so in the log; it is not a failure |
| `break` / `continue` | | leave the innermost `while` / go to its next check. Refused outside a `while` (and outside the `while` of the same subroutine) |
| `pause` | | pauses as the Pause button does; Play resumes |
| `call: <subroutine>` | `args: {param: <expr>, ...}`, `result: <var>` | runs a subroutine of the routine (*Subroutines*) |
| `return` / `return: <expr>` | | leaves the subroutine, with a value if it declares one. Refused outside a subroutine |

**`wait` is not the tool step's `wait`.** A tool step keeps `wait: true/false`
(wait for the action to finish); a step with `wait:` and **no** `action` is the
logic step and its value is seconds.

**Values in `set`, `publish`, `call`'s `args` and `return` follow the type of
what they write.** For a boolean or number target, a YAML string is an
**expression** (`count + 1`, `not touched`); a YAML number or `true`/`false` is
that value, and one of the wrong type is refused. For a **string** target, a
YAML string is **literal text** (`status: "touched"` writes the word *touched*),
because YAML has already eaten the quotes an expression would need; to compute
text write `{expr: <expression>}` (`status: {expr: seen}`). `fail:` takes
literal text.

**When conditions are evaluated.** `if`, `while` and `wait_until` are checked
**between motions**, with the arm still: a logic step cuts the Pilz sequence
exactly as a tool step does (see
[Routines are cut by their tool actions](barc_motion_controller.md#routines-are-cut-by-their-tool-actions)),
so a run of points blended together cannot have a logic step in the middle.
Reacting **during** a motion is what `stop_when` and `watch` are for. A pass of
a `while` that neither moves nor waits takes at least **10 ms**, so a loop that
only computes cannot spin the node. It is a floor, not a timing: a pass that
moves lasts what its motion lasts and a pass that waits what its wait lasts.
To wait for something with the arm still, use `wait_until`; to wait for
something while moving, `stop_when` or `watch`.

#### Computed points

**Any number of a point may be an expression** instead of a literal: `position`
`x y z`, `orientation_rpy` `roll pitch yaw`, `aux_position` `x y z`,
`velocity_scaling`, `acceleration_scaling`, `blend_radius`, `blend_percent`,
`dwell_time`; and so may `wait`, `timeout` and `max_passes`. So the arm goes
where the routine works out, from its variables, its signals and what it
captured:

```yaml
variables: {row: 0, pitch_mm: 40, x0: 0.25}
points:
  - while: row < 3
    do:
      - name: above_slot
        position: {x: "x0 + row * pitch_mm / 1000", y: 0.10, z: 0.20}
      - set: {row: row + 1}
  - name: back_to_contact
    at: hit                    # a whole pose variable (read_pose / capture)
    motion: LIN
```

- A YAML number is a literal, a YAML string is an expression (both kinds may be
  mixed in one point). Every expression here must be a number.
- **`at: <pose>`** sends the point to a pose variable whole (position and
  orientation), instead of `position` and `orientation_rpy`; `at: hit` goes back
  to where a guarded move touched. It is refused beside `position`,
  `orientation_rpy`, `joint_positions`, `work_frame` or `coordinates`.
- A computed point is cartesian, and its joint values are never expressions.
- **Worked out when the segment starts**, with the values of that moment. A
  segment is the run of points between two logic or tool steps, so its
  variables cannot change while it is planned and flown.
- **Units as everywhere in the file**: metres and degrees. `x: "5 + 7"` is
  twelve **metres**; millimetres are written `/ 1000` or with a variable.
- **An unknown signal in a computed number fails the routine** before that
  segment moves, naming the signal: there is no false to fall back on for a
  coordinate. Guard it with `wait_until: known(tx)` first.

#### Incremental moves

`move_by` moves **from where the TCP is now** by the amounts given:

```yaml
watch:
  - when: probe
    do:
      - move_by: {z: 0.005}    # touched: go up 5 mm
      - read_pose: here
      - publish: {status: {expr: "'touched at z=' + str(here.z * 1000, 1) + ' mm'"},
                  last_touch: here}   # last_touch: a pub signal of type PoseStamped
```

| Key | Meaning |
|---|---|
| `x` `y` `z` | [m], expressions allowed; the ones left out are 0. At least one key is required |
| `roll` `pitch` `yaw` | [deg], a rotation of the TCP about its own point |
| `frame` | `base` (default): along `base_link`'s axes; `tool`: along the TCP's own (`z: 0.01` in `tool` advances along the tool) |
| `motion` | `LIN` (default: an increment is meant straight) or `PTP` |
| `velocity_scaling`, `acceleration_scaling` | above 0 up to 1, expressions allowed |
| `stop_when`, `capture` | as on a point |

"Now" is where the arm **is** when the step starts: a `move_by` is a segment of
its own, nothing blends into it.

#### Reading the pose: `tcp` and `read_pose`

- **`tcp`** is always there, read-only: where the arm is at the instant the
  expression is evaluated (`tcp.z`, `tcp.j3`): the TCP in `base_link` from TF,
  and the joint positions. In a `watch` or a `stop_when` that instant is during
  the motion.
- **`read_pose: <name>`** freezes that into a variable, for deciding later or
  publishing. The variable is unknown until the step runs.

A pose (from `tcp`, `read_pose` or `capture`) has these fields:

| Field | Value |
|---|---|
| `.x` `.y` `.z` | the TCP position [m], in `base_link` |
| `.roll` `.pitch` `.yaw` | the TCP orientation [deg] |
| `.j1` ... `.j6` | the joint positions [rad] |
| `.stamp` | when it was read [s] |
| `.hit` | captures only: whether the condition fired |

#### Subroutines

**Functions of the routine**: a block of steps with a name, parameters and, if it
wants, a value it returns. Declared in the header, used with `call`:

```yaml
subroutines:
  touch_at:                    # touch the plate above (x, y), give back z
    params: {x: 0.0, y: 0.0}   # the defaults fix the type
    returns: number            # optional: number | boolean | string | pose
    steps:
      - name: above
        position: {x: x, y: y, z: 0.20}
      - move_by: {z: -0.15}
        velocity_scaling: 0.02
        stop_when: probe
        capture: hit
      - if: not hit.hit
        then: [{fail: "no contact"}]
      - move_by: {z: 0.005}
      - return: hit.z

points:
  - call: touch_at
    args: {x: 0.30, y: 0.00}
    result: z1
  - call: touch_at
    args: {x: 0.30, y: 0.05}
    result: z2
  - publish: {tilt_mm: "(z2 - z1) * 1000"}
```

A subroutine takes the keys `params`, `locals`, `returns`, `steps` (required) and
`description`.

- **Names.** Inside a subroutine a name is first a parameter or a local
  (`locals: {name: initial}`; the initial value fixes the type), then a variable
  or signal of the routine. Parameters and locals start afresh on every call;
  `set` on a routine variable writes the routine's.
- **`args`** left out take the parameter's default; an argument that is not a
  parameter, or of another type, is refused at load. `result:` needs `returns`,
  and its variable must be a variable of the routine of that type.
- A subroutine may call others; **recursion is refused** at load (direct or
  through another), so a call can never nest without end.
- It may hold any step: moves, tool steps, logic, `wait_until`. `end` and `fail`
  end the whole routine, not just the subroutine.

#### `watch:` — reacting during a motion

A list of reactions armed for the whole run, checked on every message of the
routine's signals and every 20 ms (so a condition on `tcp`, `time()` or a
variable fires too), from the start of the routine. A watch's steps are not cut
by another watch's steps: one runs at a time, and a watch whose steps would
start while another's run is let pass (its edge is spent). A tool step is not
cut by a watch; a `wait` or a `wait_until` is.

| Key | Meaning |
|---|---|
| `when: <expr>` | the condition (required). It fires on its **rising edge**; at the start the previous value is taken as false, so a condition already true when the routine starts fires at once |
| `do: [pause]` | pauses the routine, as the Pause button does; Play resumes, or `resume_when` |
| `do: [stop]` | stops the routine, as the Stop button does |
| `do: [steps...]` | stops the motion and runs those steps. **The interrupted target is dropped**: the routine goes on with the step after the one interrupted |
| `then: resume` | with `do: [steps...]` only: after the steps, go back to the interrupted step before going on |
| `resume_when: <expr>` | with `pause` only: resumes by itself when it becomes true |
| `description` | free text |

The dead-man is the operator's own program: `when: not deadman`, `do: [pause]`,
`resume_when: deadman`; or `do: [stop]`; or anything else.

#### Guarded moves and `capture`

`stop_when: <expr>` on a point or a `move_by` watches the expression **during
that motion only**. When it becomes true the motion stops now (the hold the Stop
button sends) and the routine goes on with the next step. A point with
`stop_when` is a segment of its own: nothing blends into it or out of it.

`capture: <name>`, which needs a `stop_when` beside it, records into the pose
variable `<name>` where the arm was when the condition fired: the instant the
message that fired it **arrived** at `motion_controller`, with the joint
positions taken from a short history of `/joint_states` at that instant (a
message's own stamp may come from another clock), and the pose worked out from
them. The variable has the fields of any pose (*Reading the pose*) plus
`<name>.hit`: `true` if the condition fired, `false` if the point was reached
without it (and then the pose is where it arrived). The capture is also
published on `/routine_capture` (`barc_interfaces/RoutineCapture`) for tools
that log.

#### Interrupting a motion on a signal

A motion **in progress** can be cut by a signal, in three ways, all of them
stopping the motion:

```yaml
points:
  # 1. stop this move when the signal comes, then decide
  - name: to_conveyor
    position: {x: 0.40, y: -0.20, z: 0.15}
    stop_when: part_ahead
    capture: where
  - if: where.hit              # stopped early: go somewhere else instead
    then:
      - name: to_reject
        position: {x: 0.20, y: 0.30, z: 0.15}

watch:
  # 2. for the whole routine: on this signal leave the current move
  #    and run these steps, then go on after the interrupted step
  - when: new_target
    do:
      - name: to_new_target
        position: {x: tx, y: ty, z: 0.20}   # tx, ty: number signals
  # 3. stop or pause the routine
  - when: door_open
    do: [stop]
```

The routine never sends a new target to a motion while it flies: the motion is
stopped, and the next one is planned from where the arm stopped. That keeps a
change of target inside what the planner checks.

#### Expressions

A small expression language, parsed and type-checked **at load**. It is **not
Python** and nothing in it is passed to `eval`: an expression can read signals,
variables, poses and the time and compute a value, and nothing else.

```
expr        := or_expr
or_expr     := and_expr ( "or" and_expr )*
and_expr    := not_expr ( "and" not_expr )*
not_expr    := "not" not_expr | comparison
comparison  := sum ( ( "==" | "!=" | "<" | "<=" | ">" | ">=" ) sum )?
sum         := product ( ( "+" | "-" ) product )*
product     := unary ( ( "*" | "/" | "%" ) unary )*
unary       := "-" unary | primary
primary     := NUMBER | STRING | "true" | "false" | "pi"
             | NAME ( "." NAME )?            # a signal, a variable, a pose's field
             | FUNC "(" ( expr ( "," expr )* )? ")"
             | "(" expr ")"
NUMBER      := digits [ "." [ digits ] ] [ ( "e" | "E" ) [ "+" | "-" ] digits ]
             | "." digits [ ( "e" | "E" ) [ "+" | "-" ] digits ]
STRING      := '"' chars '"' | "'" chars "'"   # \" \' \\ escape
NAME        := [a-z_][a-z0-9_]*               # not a reserved word
FUNC        := known | abs | min | max | clamp | round | floor | ceil
             | sqrt | pow | sin | cos | tan | asin | acos | atan2
             | hypot | deg | rad | str | contains | startswith | time
```

`pi` is a constant (3.14159...).

Precedence, loosest first: `or`, `and`, `not`, comparisons, `+ -`, `* / %`,
unary `-`. Comparisons do **not** chain: `0 < x < 1` is refused, write
`0 < x and x < 1`. `and` and `or` short-circuit.

**Types.** Four: *boolean*, *number*, *string* and *pose* (from `tcp`,
`read_pose` or `capture`; read through its fields, never compared whole).
Every expression has one, known at load, and a mismatch is refused with the
step and the expression:

| Operator / function | Takes | Gives |
|---|---|---|
| `and` `or` `not` | booleans | boolean |
| `==` `!=` | two of the same type, not poses | boolean |
| `<` `<=` `>` `>=` | two numbers | boolean |
| `+` `-` `*` `/`, unary `-` | numbers | number |
| `%` | numbers | number: the remainder, with the sign of the divisor (`count % 3 == 0`: every third pass) |
| `+` | two strings | string: joined |
| `known(sig)` | the name of a `sub` signal | boolean |
| `abs(n)` `floor(n)` `ceil(n)` `sqrt(n)` | number | number |
| `round(n)` `round(n, d)` | number, decimals | number; halves round away from zero |
| `min(a, b, ...)` `max(a, b, ...)` | two or more numbers | number |
| `clamp(n, lo, hi)` | numbers | number, held between `lo` and `hi` |
| `pow(a, b)` `hypot(a, b)` | numbers | number: `a` to the `b`; the square root of `a² + b²` |
| `sin(a)` `cos(a)` `tan(a)` | an angle **in degrees** | number |
| `asin(n)` `acos(n)` `atan2(y, x)` | numbers | an angle **in degrees** |
| `deg(r)` `rad(d)` | number | radians to degrees / degrees to radians (joint values are radians) |
| `str(n)` `str(n, d)` `str(b)` | number (with `d` decimals) or boolean | string, for messages |
| `contains(s, "text")` `startswith(s, "text")` | two strings | boolean |
| `time()` | | number: seconds since the routine started (a timer: `set: {t0: time()}`, later `time() - t0 > 5`) |

**Angles are degrees**, as everywhere a person types them in this file
(`orientation_rpy`, `move_by`'s `roll`/`pitch`/`yaw`); only joint values
(`.j1` ... `.j6`) are radians, and `deg` and `rad` cross between them.

There is no truthiness: a number is not a condition (`fan > 0`, not `fan`), and
`+` does not mix types (`"z=" + str(z)`, not `"z=" + z`). Conditions (`if`,
`while`, `wait_until`, `when`, `resume_when`, `stop_when`) must be boolean.
Dividing by zero fails the routine, naming the step, and so does a function
outside its domain (`sqrt(-1)`, `asin(2)`). `==` on numbers is exact: compare a
measured value with a margin (`abs(z - 0.1) < 0.001`).

**Unknown values.** A signal that is unknown (no message yet, or stale) makes
**the comparison or boolean reference it appears in false**, right where it
appears:

| Expression, with `deadman` and `front` unknown | Value |
|---|---|
| `deadman` | false |
| `not deadman` | **true** |
| `front < 0.5` | false |
| `not (front < 0.5)` | true |
| `known(deadman)` | false |

So a lost dead-man reads as **released**, both in `if: deadman` and in
`when: not deadman`. Note the second line: it is the reason the rule acts where
the unknown value is and not on the whole expression, which would make
`not deadman` false too and never fire the watch. Whoever needs to tell "off"
from "lost" writes `known(x)`. An unknown number inside arithmetic stays
unknown until it reaches a comparison or a condition, and an unknown that reaches
a value the routine needs (to publish, to set, a coordinate) fails the routine.

**Writing expressions in YAML.** An expression is a YAML string. Plain is fine
in most cases (`while: deadman and count < 5`); quote it when it starts with a
quote, a `-` followed by a space, `[`, `{`, `!`, `*`, `&`, `?`, `|`, `>` or `%`,
or contains `: ` or ` #` (`if: 'seen == "banana amarilla"'` is safe, and so is
the unquoted form, which YAML reads the same). A YAML `true`, `false` or number
where an expression is expected is taken as that literal.

**Reserved words**, which no signal, variable, capture, pose or subroutine may
be called: `if then else elif while do max_passes break continue wait wait_until
timeout on_timeout set publish home end fail pause call args result return
subroutines params locals returns move_by frame read_pose at tcp watch when
resume_when stop_when capture and or not true false pi expr signals variables`,
and the function names.

## What sets the speed

Four places can name a scaling factor, tried in this order:

| Where | Who fills it | Wins when |
|-------|--------------|-----------|
| the point's own `velocity_scaling` / `acceleration_scaling` | the YAML by hand, or `OP_UPDATE_POINT` | it is not 0 |
| the `ExecuteRoutine` goal | `input_router`, from the fourth field (velocity) and fifth (acceleration) of the routine argument: name, loop, start index, velocity, acceleration | the point's is 0 |
| the routine's own `velocity_scaling` / `acceleration_scaling`, the keys at the top of the file | the YAML by hand | the two above are 0 |
| `motion_controller`'s `default_velocity_scaling` / `default_acceleration_scaling`, both 0.2 | the node's own parameters | the other three are 0 |

The routine's keys reach `motion_controller` on `LoadRoutine`'s `summary`, the
same `RoutineSummary` that `list_routines` and `/routine_catalogue` carry. The
choice is made in two places there: the three routine-wide sources are folded
into one speed when the routine starts (`_execute_routine`), and each point's
own beats it when its move is planned (`_plan_run`).

Teaching writes every point with `velocity_scaling: 0.0`, and a routine created
by teaching gets 0.0 at the top too, so a freshly taught routine runs at 0.2
until the file is edited or the velocity field is typed.

## Validation

**What `load_routine` checks, per step** (what arithmetic and the tool sheet can
settle), unless the request sets `skip_limit_check`:

- **Joint values** (`joint_positions`): their count is the model's, and each is
  inside the limits of its joint (`joint_limits_lower`, `joint_limits_upper`).
- **A programmed point**: it says where to go or how to turn, and a programmed
  position is not written in a frozen coordinate system (`CYLINDRICAL`,
  `SPHERICAL`), which `motion_controller` would refuse when the routine starts.
- **A tool step**, against the sheet of the routine's **own** tool, fitted or
  not: a routine for no tool has nothing to run an action on; the action must be
  one the sheet lists; and its `value` must be a number, must be absent or 0 for
  an action that takes none, must be given for an action with an argument and no
  default, and must be inside the argument's range. A routine whose tool is not
  declared, or whose tool is not in the library or has errors in its sheet, gets
  no tool-step check.

A routine is taught against the model of the day, and when the model changes
nothing on disk records it: a joint limit tightened by three degrees leaves a
routine that looks fine and stalls halfway through, months later, for no visible
reason. Checking on load turns that into a marked row.

The routine still loads so it can be repaired: `success` is true, the message is
`'<name>' loaded with N step(s) that will not work`, and the offending steps are
in `invalid_indices`, each with a reason naming the point in `invalid_reasons`
(the angle and its limits, or `'aprox': CYLINDRICAL coordinates are not
supported`). The Routines tab paints those rows red before anybody presses play.
Reasons name the **point, not a line number**: a name survives editing the file
and can be searched for, a line number goes stale on the first comment. For a
routine with logic the same list also holds the steps the compiler refused, and
`header_problems` holds what is wrong in the header.

`motion_controller` refuses to run a routine that has a `tool_problem`, a
`header_problems` entry or an invalid step, and says why.

**A file that does not read is listed, not dropped.** One colon too many in a
hand-written description is enough to break the YAML, and a routine that
vanishes from the list reads as a routine lost. So it stays in the catalogue with
an empty body and `problem` on its `RoutineSummary`, saying what is wrong and at
which line (`mapping values are not allowed here at line 10`); `load_routine`
refuses it with `'<name>' cannot be read: <the same words>`. The same holds for a
file that is YAML but holds no keys, or whose `work_zeros:` is wrong. Fix the file
and the next sweep reads it again.

**What never writes over a broken file.** `save_waypoint`, every `~/edit_routine`
operation (deleting included), a `~/teach` session started from it, and a rename
of another routine onto its name are refused, because the file on disk is the
only copy of whatever it held. One path is not guarded: finishing a teaching
session with `overwrite` set replaces any file of that name, a broken one
included.

**Two things it deliberately does not check.** Whether a *programmed* pose is
reachable needs the kinematics, which this node does not have;
`motion_controller` resolves those before starting and reports them the same way.
And whether the tool on the arm is the routine's tool is not judged against the
steps here: it is `tool_problem` of the summary (next section).

## The tool a routine is for

A routine is distances made for one tool, and with another on the arm the same
distances put that one somewhere nobody checked: a longer tool into the table.
So each routine names its tool, and **runs only with that tool fitted**. Its tool
steps are that tool's actions, checked against that sheet the way a program's
calls are checked against the library it imports.

On disk it is `tool: <sheet name>`, or `tool: none` for a routine made with no
tool on the arm. A file with no `tool` key does not say its tool: it is
*undeclared*. The summary carries `tool`, `tool_declared` and `tool_problem`.
Nothing checks that the tool on the arm is the one fitted in BARC: telling tools
apart by hardware is a project of its own, and BARC takes the operator's word,
given when the tool is fitted.

**`tool_problem`** is empty when the routine can run, and otherwise says why not,
in English:

- the tool is undeclared (`declare it in the Routines tab`);
- its tool is not in the tool library (only once `/tool_library` has been heard);
- the routine is for no tool and one is fitted, for a tool and none is fitted, or
  for one tool and another is fitted.

Until `tool_manager` has published `/tool_state`, nothing is judged against a
tool nobody has seen. `motion_controller` refuses a routine whose
`tool_problem` is not empty.

**Teaching takes the tool fitted when the session starts.** A new routine, and a
new `~/save_waypoint` routine, are for the tool fitted now (none when no tool has
been reported). A copy keeps its routine's tool. Teaching into an existing routine
is refused when it is undeclared (`does not say its tool: declare it in the
Routines tab first`) or is for another tool than the one fitted (`fit it to
teach this routine`).

**Declaring the tool of an undeclared routine** is `OP_DECLARE_TOOL` of
`~/edit_routine`: `new_name` is the tool, and empty or `none` means no tool. It
works once: a routine that already says its tool is refused (make a copy to use
it with another tool). The tool must be in the library with a sheet without
errors. Taught points need nothing, since joint values are the same posture
whatever is bolted on. Every programmed pose is moved from the flange to the
tool's TCP, so the arm makes exactly the movement it made before:
`p' = p + R t` and `R' = R Rt` (`tool_ref.py`). A step that leaves its
orientation out takes the one before it, which has to be a programmed pose; when
it is a taught point, or a point is written in spherical coordinates, the
declaration is refused and says which step to complete. The file as it was is
kept beside it with `.bak` added to its name, replacing an earlier `.bak`.

## Teaching: a session works on a draft

A teaching session does not write into a routine. `~/teach` opens a **draft**,
empty or a copy of a routine of the library, and what is taught goes into it. It
becomes a routine when the session is **finished**, which is when its name and
its folder are given (the library's by default, any other if one is named);
**discarded**, it is deleted, and the routine it was copied from is as it was. So
a session can always be thrown away whole, and teaching over a routine never
leaves it half rewritten.

- **The draft is a file**, `teach_draft.yaml` beside the library's default
  folder (`draft_file` moves it), written atomically on every change like any
  routine. It is not in the library, so it is in no catalogue and does not move
  when the library is pointed elsewhere. It carries, besides the routine, where
  it came from (`origin`) and where the cursor was (`cursor`).
- **A session cut short leaves it there.** With no session open and a draft on
  disk, `/teach_state` says `pending`: `OP_START` is refused (`an unfinished
  draft was left: resume it or discard it`) until it is resumed (`OP_RESUME`) or
  discarded (`OP_DISCARD`).
- **A session starts from a routine or from a file.** `OP_START` with a name
  copies that routine of the library; with a path to a `.yaml` file (a name with
  a path separator, or ending in `.yaml`) it copies that file, wherever it is,
  and finishing proposes its folder: the library is where routines go by
  default, not the only place one can be. The copy carries the description, the
  tool, the two scalings and the steps. It does **not** carry `work_zeros:`, so a
  routine finished from a copy is written without them; a routine with logic
  cannot be copied (see above).
- **The cursor is the session's.** A point or a tool step goes in **after** it
  and becomes the cursor; re-teaching, deleting and moving act on the step under
  it. A new session over a routine starts with the cursor on its last step.
  Deleting leaves the cursor on the step before, so the next point taught lands
  where the deleted one was. The cursor stops at the ends.
- **Teaching a point** (`OP_SAVE_POINT`) reads `/joint_states` and stores the
  point as `PTP` with joint values; the name is the one given or the next free
  `pN`. A name already in the draft is refused. **Re-teaching** (`OP_RETEACH`)
  replaces where the step under the cursor is, from the arm; its name, place and
  timing stay, and a programmed point becomes a taught one. A **tool step**
  (`OP_TOOL_STEP`) is an action with an optional value, with `wait: true`.
- **The points are numbered by place.** `p1` is the first point and `pN` the
  last, whatever was inserted, moved or deleted in between: the numbers are put
  in order every time the draft is saved. Only the names of the form `p` and a
  number are renumbered; a point somebody named otherwise keeps its name and
  counts for its place.
- **What a point is** (`OP_UPDATE`, on the step under the cursor): its name,
  description, PTP or LIN, blend radius, velocity scaling (held between 0 and 1)
  and dwell. Where it is does not come from there: that is re-taught, from the
  arm. CIRC is refused, since nothing here teaches the arc's passing point.
- **Blending is joining points** (`OP_BLEND`). A run of consecutive points,
  three or more, becomes one movement: the arm reaches the first and the last
  exactly and passes near the ones in between without stopping. It is written as
  a blend on the points in between and zero on the two ends, either
  `blend_radius` in metres or `blend_percent`, a percentage of the way to the
  nearer neighbouring point, which `motion_controller` turns into a radius when
  the routine runs; the percentage wins when both are given. **45 % is the safe
  maximum** (`RoutineStep.BLEND_MAX_PERCENT`): asked for more, 45 is set and the
  log says so. Refused: a tool step in the range (the arm stops for it), fewer
  than three points, a point that waits (a dwell) in the middle. A radius and a
  percentage of 0 split the range, each point reached exactly again. A joined
  point cannot be given a dwell with `OP_UPDATE`.
- **`load_routine` serves the draft** under the name `_draft`, so going to one
  of its points is going to a taught point.
- **Finishing** (`OP_FINISH`) refuses a name that is not a valid routine name,
  an empty draft (discard it) and a name that is already in the folder, unless
  `overwrite` is set or it is the routine the session started from, in the same
  folder. It stamps `recorded_at`, and returns the file written in `path`. When
  it is written into the library's folder, the library is rescanned and the
  catalogue refreshed.

`/teach_state` (`TeachState`, latched) is published after every call, refused or
not: whether a session is open, whether a draft was left, the origin, the
cursor, the draft's description and its steps. The pad and the screen act on the
same session because it lives here and not in either of them.

## Teaching a point

`~/save_waypoint` reads `/joint_states` itself and refuses with `cannot teach:`
and the reason when no reading has come yet, when the reading is older than
`joint_state_timeout`, or when a joint is missing. Teaching means "save exactly
where it is", so a stale reading is worse than none: it would store a position
the arm left seconds ago.

It adds the point at `insert_index`, at the end when that is past the end
(`0xFFFFFFFF` appends); a routine that does not exist is created, for the tool
fitted. Re-teaching a point that is already there **keeps its place in the
routine and its scalings and dwell**: the operator is correcting where it is, not
what it is for. The description is the request's and the blend goes back to 0.

`OP_UPDATE_POINT` of `~/edit_routine` changes the dwell, the two scalings, the
blend radius and the motion type but never joint values: positions are re-taught
from the arm rather than trusted from a caller that may hold stale numbers.

## Editing a routine

Every change is written to disk before the reply goes out, so a success means
the file already holds it; the reply carries the routine's summary after the
edit. Points are addressed by name, and only move steps have names, so a tool
step is addressed by its place. `new_index` is held to the ends of the routine.
Renaming a routine writes the new file and then removes the old one, and is
refused when the new name is invalid or is already a routine or a broken file.
Deleting a routine removes its file and logs a warning. Clearing keeps the
routine and drops its points. Inserting a tool step does not check the action
against any tool: the check happens when the routine is loaded.

## One callback at a time on the library

Every service, the 2 s sweep of the folder, `/tool_library` and `/tool_state` read
and rewrite the same dictionary of routines, and the sweep empties and refills it
whenever a file appears or vanishes. Side by side, a service could walk that
dictionary while the sweep cleared it, or answer "no routine named" for a routine
that was only being reloaded. So they share **one mutually exclusive callback
group**, together with the heartbeat, and `/joint_states` has one of its own, so
that a point taught right after a move reads where the arm is now. The node
spins on a multi-threaded executor.

**The heartbeat is in the library's group on purpose.** It beats only while the
library is being served: a call that never ended would silence it, and
`system_watchdog`, which watches `routine_manager` as a core node, would raise
`stopped responding: routine_manager` instead of the fault staying invisible.

## If you are extending this

**To add a field to a step**: extend `RoutineStep.msg` or `Waypoint.msg`, then
handle it in `_to_msg` (YAML to message, in `conversions.py`) and in what teaching
writes (`_srv_save` in `editing.py`, the `~/teach` operations in `teaching.py`).
Old files stay readable: missing keys fall back to defaults.

**To add an edit operation**: add the constant to `EditRoutine.srv` and a branch
in `_srv_edit` or `_edit_point` (`editing.py`). Routine-level operations write and
return; point-level ones return and let `_srv_edit` write once.

**To read routines from a new node**: call `~/load_routine` rather than reading
the YAML. The service applies the validation and the compilation of the
logic; parsing the file yourself would skip both.

**Do not** execute anything from here, and do not make this node aware of what is
running. Being unable to move the arm is what makes it safe to edit a routine at
any time.
