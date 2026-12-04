# barc_routine_manager

The routine library. It **stores, serves and edits**; it never moves the arm and
does not know whether one is running.

`motion_controller` loads a routine into memory before playing it, so editing one
mid-playback changes the **next** run instead of corrupting the one in progress.

## Interfaces

### Services
`~/teach` (`TeachCommand`) — one operation on the teaching session: start,
resume, save a point, re-teach, tool step, delete, move, cursor, finish,
discard. See "Teaching: a session works on a draft".

| Service | Type | Purpose |
|---------|------|---------|
| `~/save_waypoint` | `barc_interfaces/SaveWaypoint` | Teach: store where the arm is now. |
| `~/load_routine` | `barc_interfaces/LoadRoutine` | Fetch a routine's steps, with validation. |
| `~/list_routines` | `barc_interfaces/ListRoutines` | Catalogue, summaries only. |
| `~/edit_routine` | `barc_interfaces/EditRoutine` | Delete, reorder, rename, retime, insert an action. |
| `~/set_library_path` | `barc_interfaces/SetLibraryPath` | Point at a different library. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/joint_states` | `sensor_msgs/JointState` | Read directly when teaching. |

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | **Latched**, and only when the list actually changes. Summaries plus the library path in use. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_path` | set by the launch file | See below. |
| `joint_names` | `joint_1..6` | |
| `joint_state_timeout` | 2.0 | Seconds. Older than this and teaching is refused. |
| `joint_limits_lower` | from the URDF | What `load_routine` validates against. |
| `joint_limits_upper` | from the URDF | |
| `home_position` | `[0, 0, -0.1396, 0, 0.1396, 0]` | [rad] Where a routine's `home` step goes. The same values as `input_router`'s `home_position`, which the HOME button sends: change both together. |

## Where the library lives

Routines are **runtime data, not code**, so the library lives in the project's
out-of-git data folder rather than beside the source — the tree
`projects/barc/scripts/bootstrap.sh` creates next to the repo.

`routine_manager.launch.py` fills `library_path` with
`data_path("routines")`, and `barc_utils.paths` is the one place
that decides what that means: `$BARC_DATA_DIR` if it is set, otherwise a
path derived from where this workspace is installed. Nothing here works it out
for itself: path arithmetic that is one directory off still returns a string, so
nothing raises and the operator is simply told there are no routines. The
derivation is explained in `barc`'s README.

Run bare, `ros2 run` with no parameter, the node falls back to
`$BARC_ROUTINES_DIR` and then to the data folder derived by `barc_utils.paths`, the
same derivation every node uses (`_resolve_default_path`, through
`barc_utils.paths.resolve()`).

**A missing or empty folder is not an error.** The library is scanned at
startup and the count goes to the log:

```
routine_manager ready; library /home/…/.local/share/barc/routines: 6 routine(s)
```

Read that line before believing routines are lost. `0 routine(s)` against a path
that is not the one you expected is the whole diagnosis.

## It runs on the wall clock

**This node does not set `use_sim_time`**, and the launch file says so out loud.
A node that does not deal with the simulator directly has no reason to share its
clock: all this one stamps is the header of an `EventLog` and of a
`RoutineCatalogue`, and nothing it writes to disk comes off the node's clock at
all. The times a routine does carry are of another kind — `dwell_time` is a
duration, and `recorded_at` and `taught_at` are calendar dates written with
`datetime.now()` (in `Routine.__init__` and `_srv_save`). Those are an argument
for leaving the simulator's clock alone, not against it: a date that jumps back
to zero every time the simulator restarts dates nothing.

Subscribing to `/clock` is not free: on simulated time this node would burn
about half a core on nothing else, and `routine_manager.launch.py` keeps that
reading beside the parameter it is an argument about. The rates, the
measurement and the rule they produced are in
[`ARCHITECTURE.md`](../../../ARCHITECTURE.md) under *The two clocks*, and
deliberately not repeated here: a figure written into every package README is
a figure that gets updated in one of them.

What that leaves behind: this node's `EventLog` stamps are wall clock while
`motion_controller`'s, which follows the port's clock, are simulation seconds
while the simulator port is open. Nothing compares them — the GUI's log panel keeps level, source and text
and never looks at the stamp — but anything that starts ordering the log by
stamp has to reckon with that first.

## Storage

**One YAML file per routine.** A routine is a unit an operator copies, renames and
throws away, so one file each makes those ordinary file operations, keeps a
corrupted write from taking the library with it, and leaves every routine readable
and repairable in a text editor — which matters when one misbehaves.

**Writes go through a temporary file and a rename.** Losing a taught routine to a
power flicker is not acceptable when teaching one costs real time, and the arm
runs on switched power.

**The file is the truth; the cache is a copy.** Routines are meant to be written by
hand as well as taught, so `load_routine` re-reads a file whose mtime moved and
`list_routines` rescans when files appear or vanish. Without that, an edited routine
would keep serving its startup version and you would be debugging a file the
system never read.

## The format

To **learn** to write routines, from a first file to logic, read
[`ROUTINES_GUIDE.md`](../../../ROUTINES_GUIDE.md): a guide in order, with every
step and function. This section is the exact rules.

```yaml
name: pick                     # the file is <name>.yaml
description: picking the part
velocity_scaling: 0.2          # for the points that set none; see
acceleration_scaling: 0.2      # "What sets the speed"
recorded_at: '2026-08-27T15:39:32'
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
    taught_at: '2026-08-27T15:39:44'
  - action: close              # a TOOL step
    value: 0.0
    wait: true
```

**`coordinates` is `CARTESIAN` and nothing else: the curvilinear systems are frozen.**
`CYLINDRICAL` and `SPHERICAL` keep their numbers in `Waypoint.msg` and this node
reads them, but `motion_controller` converts neither: a routine holding a point
written that way is refused whole, before it moves, with

```
routine cannot be flown: 'approach': unknown coordinate system
```

Refusing is the intent — better not to leave than to leave for somewhere else —
but note where the refusal lands. The file loads, the point validates, and the
failure arrives at playback. Write programmed points in cartesian.

**Angles are degrees on disk and radians on the wire.** That is
`orientation_rpy` — nobody reasons in roll-pitch-yaw in radians while typing a
routine, and everything in ROS works in radians, so the conversion happens when
the file is read. It is also `phi` under `CYLINDRICAL` and `theta`/`phi` under
`SPHERICAL` (`_to_msg`), which still get converted even
though nothing downstream will fly them. **`joint_positions` is the one thing
that is radians on disk**: those are written by teaching and read back against
the joint limits, never typed.

**Orientation is roll-pitch-yaw, not a quaternion**, for the same reason: nobody
writes or reviews a quaternion by hand. That is why industrial controllers use
Euler angles too.

**A step with `joint_positions` is a taught point**; one with `position` is
programmed. Both are the same format — teaching and programming differ only in
which fields end up filled.

**Either half of a pose may be omitted** and is inherited from the previous
point. A point with neither is rejected.

**Keys the example leaves out.** On a move step, `description` is free text;
`work_frame` names the TF frame the pose is read against, and empty means
`base_link`; `aux_position: {x, y, z}` is the point a `CIRC` arc passes through,
and an arc has nowhere to pass through without it; `velocity_scaling` and
`acceleration_scaling` set the speed of that point alone, and what they beat is
in the next section. Missing keys fall back to defaults, so a hand-written routine
can be as short as a name, a motion and a position.

`taught_at` is written by teaching and read by nobody: it is there for whoever
opens the file wondering how old that particular point is, which the routine's own
`recorded_at` does not answer once a point has been re-taught.

**`recorded_at` is when the routine was first saved, on the wall clock**, and it
is the one date that travels: it is on every `RoutineSummary`, which is what
`/routine_catalogue` and `list_routines` are made of, so a list of routines can be
dated without opening a single file. Stamped in simulation time instead, the
whole library would date from the last few minutes of whatever run happened to
read it. A file that carries no date, or one written in a shape nobody agreed
on, comes back as zero rather than as today: nobody wrote it down, and zero is
the only honest way to say so.

### Signals and logic

The format of `projects/barc/ROUTINE_LOGIC_PLAN.md`, built stage by stage on
branch `routine-logic`; each item says from which stage it works. **Stage 1
is built**: the `signals:` and `variables:` header, the expressions with all
their functions, `tcp`, and the steps `wait`, `wait_until` (with `timeout`
and `on_timeout`), `set`, `publish`, `end`, `fail`, `home` and `read_pose`.
**Stage 2 is built**: `if`/`else`, `while` (with `max_passes`), `break`,
`continue`, `subroutines:` with `call` and `return`, computed points
(expressions in any number, `at:`), `move_by`, and expressions in `wait`,
`timeout` and `max_passes`. **Stage 3 is built**: `watch:` (pause with
`resume_when`, stop, steps with `then: resume`), guarded moves (`stop_when`)
with `capture`, and the `pause` step. **Stage 4**: the producers, examples
outside BARC (`barc_signal_examples`, the gamepad's `signal_buttons`).
**Stage 5**: the screen shows a running routine's signals and variables
(`/routine_values`) and what it waits for. All of it is built.
What a later stage brings is recognised and refused at load with the stage
that brings it (`'if' comes in stage 2 of routine logic (not built yet)`), so
a routine written ahead of the code says so before it moves.

**A routine with signals or logic steps is edited in its file** (the owner,
2026-12-04: logic is a matter of writing the routine; editing it on screen is
future work, ROADMAP): teaching into it, editing its steps by index
and declaring its tool are refused (`'<name>' has logic steps: edit it in its
file (the screen does not edit logic)`), since once a block is flattened into jumps a step's index is not its
place in the file. Renaming and deleting it work, and keep its header.
`load_routine` serves it compiled (`barc_routine_logic`): the flat list that
runs, each logic step with its own words in `label` and its block depth in
`depth`, the signals and variables in `signal_decls` / `variable_decls`, and what is
wrong in the header in `header_problems`.

A routine can read and write **ROS 2 topics declared in its own header** and
decide with **reserved words**. There is no global library of signals: each
routine names where it listens and where it writes, and BARC does not know or
care which node is on the other end.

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
> safety of the cell is the STOP button and the E-stop, which stop the arm
> whatever the routine says. The dead-man in these examples is a convenience
> the operator programs; written as above (`stale`, `when: not deadman`), a
> lost signal reads as "not held" and pauses the routine, which is the best a
> topic can do and still not a guarantee.

#### What logic can and cannot do

- **Logic runs inside AUTO, below the stop.** A routine with signals is played
  like any other: it needs the arm armed and AUTO, and Stop, Pause and the
  E-stop act on it exactly as on a routine without them.
- **No signal arms the arm, releases a stop or changes a mode.** A routine
  talks only through the topics of its header; it calls no service and no
  action, so it cannot reach `input_router`'s door, `mode_manager` or
  `arm_control`. A `pub` signal is refused at load (stage 1) when its topic is
  one of BARC's own: a type from `barc_interfaces` or `arm_interfaces`, a
  topic in the fixed list `/estop_button`, `/jog_step`, `/joint_states`,
  `/robot_description`, `/arm_*`, any of `input_router`'s `jog_sources`, or a
  topic a BARC node is subscribed to when the routine loads.
- **`home` is a move, not a mode change**: planned to BARC's HOME pose like a
  point, stoppable, and it leaves the mode as it was.
- **A computed point is checked when it is planned, not at load.** A point
  whose position comes from an expression, or a `move_by`, is only known when
  the routine gets there: the joint limits, reachability and the collision
  model are checked when its segment is planned, and a point that fails them
  fails the routine **before** that segment moves, naming the step and the
  values it got. It reaches nowhere a typed point could not.
- **What a routine published stays published.** When it ends, fails or is
  stopped, its subscriptions and publishers are removed, but a lamp it turned
  on stays on: the last message is the last message. A routine that must leave
  an output off writes it before `end` (and, from stage 3, in a `watch` that
  stops).

#### `signals:` (stage 1)

One entry per signal; its key is the name the expressions use.

| Key | Required | Meaning |
|---|---|---|
| `sub: <topic>` | one of the two | the routine **reads** that topic |
| `pub: <topic>` | one of the two | the routine **writes** that topic |
| `type` | yes | the full ROS 2 type, `pkg/msg/Name` (`std_msgs/msg/Bool`, `std_msgs/msg/Float32`, `sensor_msgs/msg/Range`…): any message type installed on the machine |
| `field` | for non-`std_msgs` types | the path to the value inside the message: names joined by `.`, array items by `[n]` (`range`, `ranges[0]`, `pose.position.z`). Default `data`, which is right for every `std_msgs` scalar |
| `stale` | no | seconds. With no message for this long the signal is **unknown**. Without it the last value holds for ever. `sub` only |
| `qos` | no | `reliable` (default), `best_effort` (sensor streams), or `latched` (reliable and transient-local: a late subscriber still gets the last message). Depth 10 |

**What the field must be.** It has to end on a scalar: a `bool` reads as a
boolean; any integer or floating type as a number; `string` as a string. An
array, a nested message or a `byte` blob is refused at load. Integers and
floats are one type, *number*, in the expressions.

**Refused at load, before the arm moves**, each with a reason naming the
signal (stage 1): a type that is not installed; a field that does not exist,
or that is not a scalar; a `pub` topic that already has a publisher of
another type; a `pub` topic that is BARC's own (above); a name that is a
reserved word or a function, or is also a variable.

**Listening to other nodes.** A `sub` may be any topic in the system,
including messages one node sends to another (a vision node telling a sorter
what it saw): a topic takes any number of subscribers, so the routine listens
alongside the node it was meant for and takes nothing from it. **QoS must
match** the publisher's (a `best_effort` stream is not heard by a `reliable`
subscription): at load the manager reads the publishers' QoS from the graph
and warns when they will not match, naming the signal.

**Writing into other nodes' topics.** A `pub` on a topic that other nodes
already use **injects into it**: allowed, with the same type enforced, and said
in the log when the routine starts, since those nodes will receive the
routine's messages too.

**What is published.** A `std_msgs` scalar carries the value in `data`. For
any other type the message is built with its defaults and only `field` is set
(a header, when there is one, gets the stamp).

**When a signal is unknown.** Before its first message, and after `stale`
seconds without one. `known(x)` asks for it explicitly. How an unknown value
counts in a condition is under *Unknown values* below.

#### `variables:` (stage 1)

`{name: initial value, ...}`. The initial value fixes the type (number,
boolean or string) and `set` cannot change it. Variables start with those
values when the routine starts, and **a cyclic routine resets them at the
start of every lap** (the owner, 2026-12-03: more robust; a lap does not
depend on what the one before left behind). What must outlive a lap goes out
through a `pub` signal.

Signals, variables, captures and subroutines share **one namespace**: a name used twice is
refused.

#### When a routine fails

A routine **fails** on `fail: "<why>"`, a `wait_until` timeout with no
`on_timeout`, a division by zero or a function outside
its domain, an unknown signal in a computed number, or a computed point that
cannot be planned. A failure is **a stop in the form of an alarm** (the owner,
2026-12-03): the motion stops now along its path, power kept (`SEVERITY_HALT`,
the controlled stop BARC already raises for other faults), and an alarm goes
up with **the reason**: the routine, the step and why
(`routine 'probe_tower', step 'touch': fail: no contact`). It is cleared like
any alarm. A failure is not a quiet end: whoever is at the cell has to see it
and acknowledge it before anything moves again. (A new cause,
`ALARM_ROUTINE_FAILED`, in `SystemState`, stage 1.)

`end` is not a failure: the routine finishes as a success, with no alarm.

#### The steps

A step is a **move** (a point, as above), a **tool step** (`action:`, as
above) or a **logic step**. A logic step is recognised by its reserved key,
and must have exactly one, with no pose keys beside it; besides its own keys it
may carry `description`. The bare words (`home`, `end`, `pause`, `break`,
`continue`) are written as plain list items: `- end`.

| Step | Keys | Does | Stage |
|---|---|---|---|
| a point | as above, plus `stop_when: <expr>`, `capture: <name>` | a move; a guarded move with `stop_when`. Any number in it may be an expression (*Computed points*) | 1 (move), 2 (computed), 3 (guard) |
| `move_by: {x, y, z, roll, pitch, yaw}` | `frame: base` (default) / `tool`, `motion` (`LIN` default), `velocity_scaling`, `acceleration_scaling`, `stop_when`, `capture` | an **incremental** move from where the TCP is now: the keys given, the rest 0 (*Incremental moves*) | 2 |
| `read_pose: <name>` | | stores where the arm is now (TCP and joints) in the pose variable `<name>` | 1 |
| `action:` | as above | a tool step | today |
| `wait: <s>` | | holds still that long | 1 |
| `wait_until: <expr>` | `timeout` [s], `on_timeout: [steps]` | holds still until true. With `timeout` and no `on_timeout`, the routine **fails** at the timeout (*When a routine fails*) | 1 |
| `set: {var: <expr>, …}` | | assigns variables, in the order written | 1 |
| `publish: {sig: <expr>, …}` | | one message on each `pub` signal named | 1 |
| `end` | | ends the routine, as a success | 1 |
| `fail: "<why>"` | | ends it as a failure; the reason goes to the log and to the result | 1 |
| `home` | | moves to BARC's fixed HOME posture (`home_position`, in joints), whatever work space is selected: a move like a taught point; no mode change | 1 |
| `if: <expr>` | `then: [steps]` (required), `else: [steps]` | a branch. `elif` is an `if` inside `else` | 2 |
| `while: <expr>` | `do: [steps]` (required), `max_passes: <n>` | a loop; the condition is checked before each pass. At `max_passes` passes the loop ends as a `break` would and the routine goes on with the step after it, saying so in the log (the owner, 2026-12-04: what keeps a condition true may be the cell, not the routine) | 2 |
| `break` / `continue` | | leave the innermost `while` / go to its next check. Refused outside a `while` | 2 |
| `pause` | | pauses as the Pause button does; Play resumes | 3 |
| `call: <subroutine>` | `args: {param: <expr>, …}`, `result: <var>` | runs a subroutine of the routine (*Subroutines*) | 2 |
| `return` / `return: <expr>` | | leaves the subroutine, with a value if it declares one. Refused outside a subroutine | 2 |

**`wait` is not the tool step's `wait`.** A tool step keeps `wait: true/false`
(wait for the action to finish); a step with `wait:` and **no** `action` is the
logic step and its value is seconds. A number is the only thing the logic
`wait` takes.

**Values in `set` and `publish` follow the type of what they write.** For a
boolean or number target, a YAML string is an **expression** (`count + 1`,
`not touched`); a YAML number or `true`/`false` is that value. For a **string**
target, a YAML string is **literal text** (`status: "touched"` writes the word
*touched*), because YAML has already eaten the quotes an expression would need;
to compute text write `{expr: <expression>}` (`status: {expr: seen}`).
`fail:` takes literal text.

**When conditions are evaluated.** `if`, `while` and `wait_until` are checked
**between motions**, with the arm still: a logic step cuts the Pilz sequence
exactly as a tool step does (`motion_controller`'s README, "Routines are cut by
their tool actions"), so a run of points blended together cannot have a logic
step in the middle. Reacting **during** a motion is what `stop_when` and
`watch` are for. A pass of a `while` that neither moves nor waits takes at
least **10 ms** (the owner, 2026-12-03), so a loop that only computes cannot
spin the node. It is a safety net, not a timing: a pass that moves lasts what
its motion lasts and a pass that waits what its wait lasts, and neither is
touched by it. To wait for something with the arm still, `wait_until` is the
step meant for it (it costs nothing while it waits); to wait for something
while moving, `stop_when` or `watch`.

**Teaching is refused** in a routine with logic (above): it is written in
its file. Teaching into blocks, and re-teaching or retiming a point that is
already there, are future work (ROADMAP).

#### Computed points (stage 2)

**Any number of a point may be an expression** instead of a literal: `position`
`x y z`, `orientation_rpy` `roll pitch yaw`, `aux_position`, `velocity_scaling`,
`acceleration_scaling`, `blend_radius`, `dwell_time`; and so may `wait`,
`timeout` and `max_passes`. So the arm goes where the routine works out,
from its variables, its signals and what it captured:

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

- A YAML number is a literal, a YAML string is an expression (both kinds
  may be mixed in one point). Every expression here must be a number.
- **`at: <pose>`** sends the point to a pose variable whole (position and
  orientation), instead of `position`/`orientation_rpy`; `at: hit` goes back
  to where a guarded move touched.
- **Evaluated when the segment is planned**, with the values of that moment.
  A segment is the run of points between two logic or tool steps, so its
  variables cannot change while it is planned and flown.
- **Units as everywhere in the file**: metres and degrees. `x: "5 + 7"` is
  twelve **metres**; millimetres are written `/ 1000` or with a variable.
- Checked when planned (above): limits, reachability, collisions.
- **An unknown signal in a computed number fails the routine** before that
  segment moves, naming the signal: there is no false to fall back on for a
  coordinate. Guard it with `wait_until: known(tx)` first.

#### Incremental moves (stage 2)

`move_by` moves **from where the TCP is now** by the amounts given:

```yaml
watch:
  - when: probe
    do:
      - move_by: {z: 0.005}    # touched: go up 5 mm
      - read_pose: here
      - publish: {status: {expr: "'touched at z=' + str(here.z * 1000, 1) + ' mm'"},
                  last_touch: here}
```

| Key | Meaning |
|---|---|
| `x` `y` `z` | [m], expressions allowed; the ones left out are 0 |
| `roll` `pitch` `yaw` | [°], a rotation of the TCP about its own point |
| `frame` | `base` (default): along `base_link`'s axes; `tool`: along the TCP's own (`z: 0.01` in `tool` advances along the tool) |
| `motion` | `LIN` (default: an increment is meant straight) or `PTP` |
| speed, `stop_when`, `capture` | as on a point |

"Now" is where the arm **is** when the step starts (it is still: a `move_by`
is a segment of its own, nothing blends into it).

#### Reading the pose: `tcp` and `read_pose` (stage 1)

- **`tcp`** is always there, read-only: where the arm is at the instant the
  expression is evaluated (`tcp.z`, `tcp.j3`), from `/joint_states` and the
  model's kinematics. In a `watch` or a `stop_when` that instant is during the
  motion.
- **`read_pose: <name>`** freezes that into a variable, for deciding later
  or publishing.

A pose (from `tcp`, `read_pose` or `capture`) has these fields:

| Field | Value |
|---|---|
| `.x` `.y` `.z` | the TCP position [m], in `base_link` |
| `.roll` `.pitch` `.yaw` | the TCP orientation [°] |
| `.j1` … `.j6` | the joint positions [rad] |
| `.stamp` | when it was read [s] |
| `.hit` | captures only: whether the condition fired |

A pose variable can be **published whole** to a `pub` signal of type
`geometry_msgs/msg/Pose` or `geometry_msgs/msg/PoseStamped` (no `field`; frame
`base_link`) or `sensor_msgs/msg/JointState` (the six joints), or field by
field to number signals (`publish: {height: here.z}`).

#### Subroutines (stage 2)

**Functions of the routine**: a block of steps with a name, parameters and,
if it wants, a value it returns. Declared in the header, used with `call`:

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

- **Names.** Inside a subroutine a name is first a parameter or a local
  (`locals: {name: initial}`), then a variable or signal of the routine.
  Parameters and locals start afresh on every call; `set` on a routine
  variable writes the routine's.
- **`args`** left out take the parameter's default; an argument that is not
  a parameter, or of another type, is refused at load. `result:` needs
  `returns`, and its variable must be of that type.
- A subroutine may call others; **recursion is refused** at load (direct or
  through another), so a call can never nest without end.
- It may hold any step: moves, tool steps, logic, `wait_until`.
  `end` and `fail` end the whole routine, not just the subroutine.
- **Subroutines from another file** (a library of them shared by routines),
  and running another whole routine with `call: {routine: name}`: (to come)
  if a case appears.

#### Lists (to come)

Not in the language: no case needs them yet. If one appears (a table of
captures, the points of a grid), they come as their own stage.

#### `watch:` — reacting during a motion (stage 3)

A list of reactions armed for the whole run, checked on every message of the
routine's signals and every 20 ms (so a condition on `tcp`, `time()` or a
variable fires too), from the start of the routine. A watch's steps are not
cut by another watch's steps: one runs at a time, and a watch whose steps
would start while another's run is let pass (its edge is spent). A watch with
steps that fires during a tool step runs them when the tool step ends; during
a `wait` or a `wait_until` it cuts the wait (with `then: resume` the wait is
done again, whole).

| Key | Meaning |
|---|---|
| `when: <expr>` | the condition. It fires on its **rising edge**; at the start the previous value is taken as false, so a condition already true when the routine starts fires at once |
| `do: [pause]` | pauses the routine (the motion stops along its path); Play resumes, or `resume_when` |
| `do: [stop]` | stops the routine, as the Stop button does |
| `do: [steps…]` | stops the motion and runs those steps. **The interrupted target is dropped** (the owner, 2026-12-03): the routine goes on with the step after the one interrupted |
| `then: resume` | with `do: [steps…]`: after the steps, go back to the interrupted target (planned from where the arm is) before going on. The steps themselves may also go to any point, which is the other way to get there |
| `resume_when: <expr>` | with `pause` only: resumes by itself when it becomes true |

The dead-man is the operator's own program: `when: not deadman`, `do: [pause]`,
`resume_when: deadman`; or `do: [stop]`; or anything else.

#### Guarded moves and `capture` (stage 3)

`stop_when: <expr>` on a point watches the expression **during that motion
only**. When it becomes true the motion stops now (the same stop the Stop
button issues: along the path, at the joints' braking) and the routine goes on
with the next step. A point with `stop_when` ends its segment: nothing blends
into it or out of it.

A condition already true when the move starts stops it before it moves.

`capture: <name>` (only beside `stop_when`) records, at the instant the
condition fired (the instant the message that fired it **arrived**, with the
joint states interpolated to that instant, both on `motion_controller`'s
clock: a message's own stamp may come from another clock), into the pose
variable `<name>`, with the fields
of any pose (*Reading the pose*) plus `<name>.hit`: `true` if the condition
fired, `false` if the point was reached without it (and then the pose is
where it arrived). `stop_when` and `capture` work on `move_by` too. It also
publishes it on `/routine_capture` (`barc_interfaces/RoutineCapture`) for
tools that log. For an accurate touch, approach slowly, back off and touch
again slower (the double touch): the topic's latency then costs hundredths of
a millimetre.

#### Interrupting a motion on a signal (stage 3)

A motion **in progress** can be cut by a signal, in three ways, all stopping
along the path at the joints' braking:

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

The routine never sends a new target to a motion while it flies: the motion
is stopped, and the next one is planned from where the arm stopped. That is
what keeps a change of target inside what the planner checks.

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
primary     := NUMBER | STRING | "true" | "false"
             | NAME ( "." NAME )?            # a signal, a variable, a pose's field
             | FUNC "(" ( expr ( "," expr )* )? ")"
             | "(" expr ")"
NUMBER      := digits [ "." digits ] [ ( "e" | "E" ) [ "+" | "-" ] digits ]
STRING      := '"' chars '"' | "'" chars "'"   # \" \' \\ escape
NAME        := [a-z_][a-z0-9_]*               # not a reserved word
FUNC        := known | abs | min | max | clamp | round | floor | ceil
             | sqrt | pow | sin | cos | tan | asin | acos | atan2
             | hypot | deg | rad | str | contains | startswith | time
```

`pi` is a constant name (3.14159…).

Precedence, loosest first: `or`, `and`, `not`, comparisons, `+ -`, `* / %`,
unary `-`. Comparisons do **not** chain: `0 < x < 1` is refused, write
`0 < x and x < 1`. `and` and `or` short-circuit.

**Types.** Four: *boolean*, *number*, *string* and *pose* (from `tcp`,
`read_pose` or `capture`; read through its fields, compared with nothing).
Every expression has one, known at load, and a mismatch is refused with the
step and the expression:

| Operator / function | Takes | Gives |
|---|---|---|
| `and` `or` `not` | booleans | boolean |
| `==` `!=` | two of the same type | boolean |
| `<` `<=` `>` `>=` | two numbers | boolean |
| `+` `-` `*` `/`, unary `-` | numbers | number |
| `%` | numbers | number: the remainder, with the sign of the divisor (`count % 3 == 0`: every third pass) |
| `+` | two strings | string: joined |
| `known(sig)` | a `sub` signal's name | boolean |
| `abs(n)` `floor(n)` `ceil(n)` `sqrt(n)` | number | number |
| `round(n)` `round(n, d)` | number, decimals | number |
| `min(a, b, …)` `max(a, b, …)` | two or more numbers | number |
| `clamp(n, lo, hi)` | numbers | number, held between `lo` and `hi` |
| `pow(a, b)` `hypot(a, b)` | numbers | number: `a` to the `b`; `√(a² + b²)` |
| `sin(a)` `cos(a)` `tan(a)` | an angle **in degrees** | number |
| `asin(n)` `acos(n)` `atan2(y, x)` | numbers | an angle **in degrees** |
| `deg(r)` `rad(d)` | number | radians to degrees / degrees to radians (joint values are radians) |
| `str(n)` `str(n, d)` `str(b)` | number (with `d` decimals) or boolean | string, for messages |
| `contains(s, "text")` `startswith(s, "text")` | two strings | boolean |
| `time()` | | number: seconds since the routine started (a timer: `set: {t0: time()}`, later `time() - t0 > 5`) |

**Angles are degrees**, as everywhere a person types them in this file
(`orientation_rpy`, `move_by`'s `roll`/`pitch`/`yaw`); only joint values
(`.j1`…`.j6`) are radians, and `deg`/`rad` cross between them.

There is no truthiness: a number is not a condition (`fan > 0`, not `fan`), and
`+` does not mix types (`"z=" + str(z)`, not `"z=" + z`). Conditions (`if`, `while`, `wait_until`, `when`,
`resume_when`, `stop_when`) must be boolean. Dividing by zero fails the
routine, naming the step, and so does a function outside its domain
(`sqrt(-1)`, `asin(2)`). `==` on numbers is exact: compare a measured value
with a margin (`abs(z - 0.1) < 0.001`).

**Unknown values.** A signal that is unknown (no message yet, or stale) makes
**the comparison or boolean reference it appears in false**, right where it
appears, and the log says which signal it was:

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
from "lost" writes `known(x)`.

**Writing expressions in YAML.** An expression is a YAML string. Plain is fine
in most cases (`while: deadman and count < 5`); quote it when it starts with a
quote, a `-` followed by a space, `[`, `{`, `!`, `*`, `&`, `?`, `|`, `>` or
`%`, or contains `: ` or ` #` (`if: 'seen == "banana amarilla"'` is safe, and
so is the unquoted form, which YAML reads the same). A YAML `true`, `false` or
number where an expression is expected is taken as that literal.

**Reserved words**, which no signal, variable or capture may be called:
`if then else while do max_passes break continue wait wait_until timeout
on_timeout set publish home end fail pause call args result return
subroutines params locals returns move_by frame read_pose at tcp watch when
resume_when stop_when capture and or not true false pi expr`, and the
function names.

#### How it travels (stage 1–2)

`routine_manager` reads and checks all of the above and **compiles** the
blocks into a flat list of steps with jumps (`if` becomes a conditional jump,
`while` a jump back, `call` a jump with a return address and the
subroutine's names on a stack), which is what `LoadRoutine` returns and what
`/playback_state` indexes; `motion_controller` runs it with a program counter
and holds the signals. The details go in both READMEs as the stages land.

## What sets the speed

Four places can name a scaling factor, tried in this order:

| Where | Who fills it | Wins when |
|-------|--------------|-----------|
| the point's own `velocity_scaling` / `acceleration_scaling` | the YAML by hand, or `OP_UPDATE_POINT` | it is not 0 |
| the `ExecuteRoutine` goal | `input_router`, from the fourth field of `routine:cyclic:from:velocity` | the point's is 0 |
| the routine's own `velocity_scaling` / `acceleration_scaling`, the keys at the top of the file | the YAML by hand | the two above are 0 |
| `motion_controller`'s `default_velocity_scaling` / `default_acceleration_scaling`, both 0.2 | the node's own parameters | the other three are 0 |

The routine's keys reach `motion_controller` on `LoadRoutine`'s `summary`, the
same `RoutineSummary` that `list_routines` and `/routine_catalogue` carry. The
choice is made in two places there: the three routine-wide sources are folded
into one speed when the routine starts (`_execute_routine`), and each point's own
beats it when its move is planned (`_plan_run`).

Teaching writes every point with `velocity_scaling: 0.0` (`_srv_save`), and a
routine created by teaching gets 0.0 at the top too, so a freshly taught routine
runs at 0.2 until the file is edited or the fourth field is typed.

## Validation

`load_routine` checks **what arithmetic can settle**: joint values against the
current limits, and a programmed position written in a frozen coordinate
system (`CYLINDRICAL`, `SPHERICAL`), which `motion_controller` would refuse
when the routine starts. A routine is taught against the model of the day, and
when the model changes nothing on disk records it — a joint limit tightened by
three degrees leaves a routine that looks fine and stalls halfway through,
months later, for no visible reason.

The routine still loads so it can be repaired, with the offending steps in
`invalid_indices` and a reason naming the point: the angle and its limits, or
`'aprox': CYLINDRICAL coordinates are not supported`. The Routines tab paints
those rows red before anybody presses play, and `motion_controller` refuses a
routine that has any.

**A file that does not read is listed, not dropped.** One colon too many in a
hand-written description is enough to break the YAML, and a routine that
vanishes from the list reads as a routine lost. So it stays in the catalogue
with an empty body and `problem` on its `RoutineSummary`, saying what is wrong
and at which line (`mapping values are not allowed here at line 10`);
`load_routine` refuses it with the same words. Nothing writes over it —
teaching into it, editing it, or renaming another routine onto its name is
refused — because the file on disk is the only copy of whatever it held. Fix
the file and the next sweep reads it again.

**Two things it deliberately does not check.** Whether a *programmed* pose is
reachable needs the kinematics, which this node does not have;
`motion_controller` resolves those before starting and reports them the same
way. And whether the fitted tool supports an action is `tool_manager`'s
business, decided when the action runs, because the tool may well be swapped
between saving a routine and playing it.

Reasons name the **point, not a line number**: a name survives editing the file
and can be searched for, a line number goes stale on the first comment.

## Teaching: a session works on a draft

A teaching session does not write into a routine. `~/teach` (`TeachCommand`)
opens a **draft** — empty, or a copy of a routine of the library — and what is
taught goes into it. It becomes a routine when the session is **finished**,
which is when its name and its folder are given (the library's by default,
any other if one is named); **discarded**, it is deleted, and the routine it was
copied from is as it was. So a session can always be thrown away whole, and
teaching over a routine never leaves it half rewritten.

- **The draft is a file**, `teach_draft.yaml` beside the library's default
  folder (`draft_file` moves it), written atomically on every change like any
  routine. It is not in the library, so it is in no catalogue and does not move
  when the library is pointed elsewhere. It carries, besides the routine, where
  it came from and where the cursor was.
- **A session cut short leaves it there.** With no session open and a draft
  on disk, `/teach_state` says `pending`: `OP_START` is refused until it is
  resumed (`OP_RESUME`) or discarded.
- **The cursor is the session's.** A point or a tool step goes in **after**
  it and becomes the cursor; re-teaching, deleting and moving act on the step
  under it. Deleting leaves the cursor on the step before, so the next point
  taught lands where the deleted one was. It stops at the ends.
- **The points are numbered by place.** `p1` is the first point and `pN` the
  last, whatever was inserted, moved or deleted in between: the numbers are
  put in order every time the draft is saved. Only the names this node gives
  (`pN`) are renumbered; a point somebody named keeps its name and counts for
  its place. A routine copied into a draft is renumbered the same way.
- **A session starts from a file too.** `OP_START` with a path to a `.yaml`
  copies that file, wherever it is, and finishing proposes its folder: the
  library is where routines go by default, not the only place one can be.
- **What a point is** (`OP_UPDATE`): its name, description, PTP or LIN, blend,
  speed and dwell. Where it is does not come from there: that is re-taught,
  from the arm. CIRC is refused, since nothing teaches the arc's point yet.
- **Blending is joining points** (`OP_BLEND`). A run of consecutive points,
  three or more, becomes one movement: the arm reaches the first and the last
  exactly and passes near the ones in between without stopping. It is written
  as a blend on the points in between and zero on the two ends, either
  `blend_radius` in metres or `blend_percent`, a percentage of the way to
  the nearer neighbouring point, which motion_controller turns into a radius
  when the routine runs. **45 % is the safe maximum**
  (`RoutineStep.BLEND_MAX_PERCENT`): asked for more, 45 is set and the log says
  so. Refused: a tool step in the range (the arm stops for it), fewer than
  three points, a point that waits in the middle. A radius and a percentage
  of 0 split the range. A joined point cannot be given a dwell (`OP_UPDATE`).
- **`load_routine` serves the draft** under the name `_draft` — not a name a
  routine can have — so going to one of its points is going to a taught point.
- **Finishing** refuses an empty draft (discard it) and a name that is
  already in the folder, unless `overwrite` is set or it is the routine the
  session started from. Written into the library, the catalogue is refreshed.

`/teach_state` (`TeachState`, latched) is published after every call, refused
or not: whether a session is open, whether a draft was left, the origin, the
cursor and the draft's steps. The pad and the screen act on the same session
because it lives here and not in either of them.

## Teaching a point

`save_waypoint` reads `/joint_states` itself and refuses a reading older than
`joint_state_timeout`. Teaching means "save exactly where it is", so a stale
reading is worse than none: it would store a position the arm left seconds ago.

Re-teaching a point **keeps its place in the routine and its timing** — the
operator is correcting where it is, not what it is for.

`OP_UPDATE_POINT` changes timing and blending but never joint values: positions
are re-taught from the arm rather than trusted from a caller that may hold stale
numbers.

## One callback at a time on the library

Every service and the 2 s sweep of the folder read and rewrite the same
dictionary of routines, and the sweep empties and refills it whenever a file
appears or vanishes. Side by side, a service could walk that dictionary while
the sweep cleared it, or answer "no routine named" for a routine that was only
being reloaded. So the five services, the sweep and the heartbeat share **one
mutually exclusive callback group**, and `/joint_states` has one of its own,
so that a point taught right after a move reads where the arm is now.

**The heartbeat is in the library's group on purpose.** It beats only while
the library is being served: a call that never ended would silence it, and
`system_watchdog` would raise "stopped responding: routine_manager" instead of
the fault staying invisible. That matters because `input_router` fires and
forgets, and a caller like that reads a service that never answers as one
that succeeded.

Measured on a copy of the library, three callers alternating `list_routines`
and `load_routine` as fast as they could, with `/joint_states` at 100 Hz:

| | calls | over 0.5 s | unanswered in 5 s |
|---|---|---|---|
| 60 s | 41 457 | 0 | 0 |
| 90 s, a file appearing or vanishing every 0.3 s | 2 566 | 0 | 0 |

With files coming and going every call rereads the folder, which is why the
second row is slower; the calls queue instead of overlapping, and none waits.
Nor does a simulated clock jumping back to zero change anything: the node
does not follow it.

**It runs on the wall clock, and that is also about CPU.** Left alone it uses
nothing measurable; the same node subscribed to a 1 kHz `/clock` spends about
70 % of a core doing nothing else.

## If you are extending this

**To add a field to a step**: extend `RoutineStep.msg` or `Waypoint.msg`, then
handle it in `_to_msg` (YAML to message) and in `_srv_save` (what teaching
writes). Old files stay readable: missing keys fall back to defaults.

**To add an edit operation**: add the constant to `EditRoutine.srv` and a branch
in `_srv_edit` or `_edit_point`. Routine-level operations write and return; point
level ones return and let `_srv_edit` write once.

**To read routines from a new node**: call `~/load_routine` rather than reading the
YAML. The service applies the validation and the inheritance rules; parsing the
file yourself would skip both.

**Do not** execute anything from here, and do not make this node aware of what
is running. Being unable to move the arm is what makes it safe to edit a routine
at any time.
