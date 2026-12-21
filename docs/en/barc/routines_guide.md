> Spanish version: [../../es/barc/routines_guide.md](../../es/barc/routines_guide.md)
> Both files have the same structure; change them together.

# Writing routines: a guide

How to write a BARC routine by hand, from a first file with three points to
routines that read sensors, decide, loop, call subroutines and react while the
arm moves. It teaches in order: each section uses only what the ones before it
explained. Every function, step and key the language has is listed in the
reference at the end, so this page can also be read as a manual.

This page is a how-to. The exact rules of the format and of the language are in
the package pages: [barc_routine_manager](../packages/barc_routine_manager.md)
("The format" and "Signals and logic") and
[barc_routine_logic](../packages/barc_routine_logic.md) (the code of the
language). What the language does not do is in
[not_done.md](not_done.md). The way into every page of the manual is
[the index](../index.md).

Contents:

1. [What a routine is](#1-what-a-routine-is)
2. [A first routine](#2-a-first-routine)
3. [The file, key by key](#3-the-file-key-by-key)
4. [Moves](#4-moves)
5. [Tool steps](#5-tool-steps)
6. [Logic: the idea](#6-logic-the-idea)
7. [Signals: talking to other nodes](#7-signals-talking-to-other-nodes)
8. [Variables](#8-variables)
9. [Expressions](#9-expressions)
10. [The logic steps](#10-the-logic-steps)
11. [Blocks: `if` and `while`](#11-blocks-if-and-while)
12. [Computed points and `move_by`](#12-computed-points-and-move_by)
13. [Where the arm is: `tcp` and `read_pose`](#13-where-the-arm-is-tcp-and-read_pose)
14. [Subroutines](#14-subroutines)
15. [Reacting while the arm moves](#15-reacting-while-the-arm-moves)
16. [Ending, failing, and what the operator sees](#16-ending-failing-and-what-the-operator-sees)
17. [Three complete routines](#17-three-complete-routines)
18. [Mistakes the loader catches, and two it cannot](#18-mistakes-the-loader-catches-and-two-it-cannot)
19. [What a routine cannot do](#19-what-a-routine-cannot-do)
20. [Reference: every word](#20-reference-every-word)

---

## 1. What a routine is

A routine is a **YAML file**: a list of steps the arm plays in order. A step
is one of three things:

| Kind | What it does | Example |
|---|---|---|
| a **move** | takes the tool's tip (the TCP) to a point | `- name: above` with a `position` |
| a **tool step** | asks the fitted tool for one of its actions | `- action: open` |
| a **logic step** | waits, decides, repeats, computes, talks to other nodes | `- wait_until: part_ready` |

**Where the files live.** In the `routines/` folder of BARC's data folder
(outside git; `~/.local/share/barc/routines/` on a usual install). The
environment variable `BARC_DATA_DIR` moves the data folder, and
`BARC_ROUTINES_DIR` moves the library alone. One routine per file, and **the
file is called like the routine**: `name: pick` lives in `pick.yaml`. The
Routines tab's *Folder...* button opens the folder; the library is scanned
again by itself every 2 s.

**How to run one.** From the Routines tab (choose it, then Play), or from a
terminal (see [terminal.md](terminal.md)):

```sh
./barc_cmd.sh run_routine pick              # once
./barc_cmd.sh run_routine pick:loop         # again and again, until stopped
./barc_cmd.sh run_routine pick:once:0:0.3   # once, from step 0, at speed 0.3
./barc_cmd.sh status                        # where it is, what it waits for, its values
./barc_cmd.sh pause                         # also: play, stop
```

The arm must be armed and the routine's tool fitted (section 3). A routine
plays in AUTO, under the Stop button and the E-stop, whatever it says.

**Units, everywhere in the file:** metres for positions, **degrees** for every
angle a person types (orientations, `move_by` rotations, `sin`/`cos`), seconds
for times. The one exception is `joint_positions`, in radians, because
teaching writes them and nobody types them.

**A file is checked whole when it loads**, before the arm moves: a typo, an
unknown name, a type mismatch or a forbidden topic shows up in the Routines tab
(the routine marked with a warning and the reason) instead of halfway through a
run. A file that is not even valid YAML stays in the list with the reason and
the line.

**Snippets.** A snippet in this guide that uses a variable or a signal shows
its declaration with it, so it loads as written once it sits in a file with a
`name` and a `points` list.

---

## 2. A first routine

```yaml
name: first_steps
description: three points and back
tool: ar4_gripper
velocity_scaling: 0.2
points:
  - name: above
    position: {x: 0.30, y: 0.00, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 90, yaw: 0}
  - name: down
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.15}
  - action: close
  - name: up
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.25}
  - home
```

Read it top to bottom:

- `name` is the routine and its file name; `description` is free text shown in
  the Routines tab.
- `tool: ar4_gripper` says which tool's sheet the routine was made for. BARC
  plays it **only with that tool fitted** (a routine is distances to the
  tool's tip; with another tool they land somewhere nobody checked).
- `velocity_scaling: 0.2`: 20 % of the arm's top speed, for every point that
  does not say its own.
- `above` is a point: a `position` (x, y, z in metres, from the arm's base,
  `base_link`) and an `orientation_rpy` (roll, pitch, yaw in degrees).
- `down` leaves out the orientation: it **inherits** the one of the point
  before. `motion: LIN` goes in a straight line; without it the move is `PTP`
  (each joint the shortest way, the path is not a line).
- `- action: close` runs the gripper's `close` action and waits for it.
- `- home` goes to BARC's HOME posture.

That is a complete routine. Everything else in this guide is added to this
shape.

**Taught points.** A point taught on the arm (Routines, Teach) is written with
joint values instead of a position:

```yaml
  - name: P1
    joint_positions: [-0.004, 0.297, 0.202, 0.003, -0.400, -0.0001]
    taught_at: '2026-08-27T15:39:44'
```

Taught and typed points mix freely in one routine. A routine with logic
(section 6 on) is written in its file: the screen shows it, plays it and can
rename or delete it, but it does not teach into it or edit its steps.

---

## 3. The file, key by key

Every key a routine file may have at its top level:

| Key | Required | What it is |
|---|---|---|
| `name` | yes | the routine; the file is `<name>.yaml` |
| `description` | no | free text, shown in the Routines tab |
| `tool` | to run | the tool sheet it was made for, or `none` (made with no tool on the arm). A file without it does not run until its tool is declared once (Routines tab) |
| `velocity_scaling` | no | 0..1, the speed of the points that set none (section 4, "Speed") |
| `acceleration_scaling` | no | 0..1, the same for acceleration |
| `recorded_at` | no | when it was first saved; written by teaching, read by nobody but people |
| `work_zeros` | no | work-space zeros the routine sets when it starts (below) |
| `signals` | no | the topics it reads and writes (section 7) |
| `variables` | no | its variables and their starting values (section 8) |
| `subroutines` | no | its named blocks of steps (section 14) |
| `watch` | no | reactions armed during the whole run (section 15) |
| `points` | yes | the steps, in order |

**`work_zeros`** marks work spaces when the routine starts, from numbers in
`base_link` (metres; angles in degrees, optional). The space is a number from 1
to 3; `x`, `y` and `z` are required, `roll`, `pitch` and `yaw` are optional,
and any other key makes the file unreadable:

```yaml
work_zeros:
  1: {x: 0.35, y: 0.0, z: 0.10}
  2: {x: 0.30, y: -0.15, z: 0.05, yaw: 90}
```

A point can then be written in that space with `work_frame: work_1`
(section 4).

**The order of the header keys does not matter**; the order of `points` does:
it is the order the arm plays them.

**The tool.** A routine plays only with the tool it names fitted: `tool:
ar4_gripper` needs that tool, `tool: none` needs no tool on the arm. The
Routines tab says why a routine cannot run (undeclared tool, another tool
fitted). What a tool is and how its sheet is written: [tools.md](tools.md).

---

## 4. Moves

A move is a list item with a pose (`position`, `orientation_rpy`, or both),
joint values, or `at:` (section 12).

| Key | Default | Meaning |
|---|---|---|
| `name` | none | the point's name: shown on screen, used in messages. Give every point one |
| `description` | `""` | free text |
| `motion` | `PTP` | `PTP`: joint space, the path is not a line. `LIN`: a straight line. `CIRC`: an arc, through `aux_position`. Any other text is read as `PTP` |
| `position` | inherited | `{x, y, z}` [m] |
| `orientation_rpy` | inherited | `{roll, pitch, yaw}` [deg] |
| `coordinates` | `CARTESIAN` | the only system that flies; `CYLINDRICAL` and `SPHERICAL` are refused |
| `work_frame` | `base_link` | the frame the pose is written in: `base_link`, `work_1`, `work_2`, ... (a work space must be marked) |
| `aux_position` | none | `{x, y, z}`, the point a `CIRC` arc passes through (an arc has nowhere to pass without it) |
| `joint_positions` | none | six joint values [rad]: a taught point |
| `velocity_scaling` | 0 = take the next source | 0..1, this point only |
| `acceleration_scaling` | 0 = take the next source | 0..1, this point only |
| `blend_radius` | 0 | [m] how far from the point the arm may round the corner into the next move; 0 stops on the point |
| `blend_percent` | 0 | a blend as a percentage of the way to the nearer neighbouring point (at most 45); taken instead of `blend_radius` when both are given |
| `dwell_time` | 0 | [s] pause on arrival |
| `stop_when` | none | a condition that stops this move early (section 15) |
| `capture` | none | with `stop_when`: where it stopped (section 15) |
| `at` | none | a whole pose variable as the target (section 12) |

**Inheritance.** A point may leave out its position or its orientation (not
both): it takes the one of the programmed pose before it. The first move takes
what it leaves out from where the arm is when the routine starts. A taught
point (`joint_positions`) does not feed the inheritance: after one, write the
next pose whole.

**Speed.** The first of these that is not 0 wins: the point's own
`velocity_scaling`, the speed typed when starting the routine
(`run_routine pick:once:0:0.3`), the routine's `velocity_scaling`, and the
default of the motion controller, 0.2. Acceleration follows the same order.

**Moves are flown in runs.** Consecutive moves are planned together as one
trajectory, so blends work between them. A tool step or a logic step **cuts
the run**: the arm stops there, the step runs, and the next run starts. Keep
that in mind when blending: a `wait` between two points means the arm stops on
the first one whatever its `blend_radius` says. A point with `stop_when` is a
run of its own.

---

## 5. Tool steps

```yaml
  - action: open            # an action of the fitted tool's sheet
  - action: grip
    value: 20               # for an action that takes an argument (`arg` in the sheet)
  - action: open
    wait: false             # do not wait for it to finish (default: true)
```

The action must exist in the sheet named by `tool:`; the value must be inside
what the sheet's `arg` allows (for `grip` of the gripper sheet, 2 to 27.7 mm,
20 when left out). Both are checked when the routine loads. What an action does
(outputs, timings, sensors) is written in the tool's sheet, not in the routine:
see [tools.md](tools.md).

---

## 6. Logic: the idea

Everything so far plays the same way every time. Logic lets a routine **look at
the cell and decide**:

- **signals** connect it to the rest of the cell, as ROS 2 topics: a button, a
  sensor, a camera node, a lamp;
- **variables** let it count and remember;
- **expressions** compute with both (`count < 5 and part_ready`);
- **logic steps** wait, set, publish, end or fail;
- **blocks** (`if`, `while`, subroutines) choose and repeat groups of steps;
- **reactions** (`watch`, `stop_when`) act *during* a move, not only between
  moves.

A routine with logic is still a list of steps; a block is a step that holds
other steps, indented under it:

```yaml
variables: {count: 0}
points:
  - while: count < 3          # a block: holds the steps under `do`
    do:
      - name: left
        position: {x: 0.30, y: 0.10, z: 0.20}
      - name: right
        position: {x: 0.30, y: -0.10, z: 0.20}
      - set: {count: count + 1}
  - home                      # after the block
```

The indentation is the structure, as in Python: `do:` belongs to the `while`,
and the three steps under it are the loop's. A step at the outer indentation
comes after the block.

**What happens to blocks when the routine loads.** BARC compiles them into a
flat list of steps with jumps (`if` becomes "jump if false", `while` "jump
back"). That list is what the Routines tab shows, indented by depth, and what
its step numbers count. It is also why the screen cannot edit a routine with
logic: a step's number in that list is not its place in the file.

---

## 7. Signals: talking to other nodes

A signal is a **ROS 2 topic the routine reads (`sub`) or writes (`pub`)**,
declared in its header and given a short name the expressions use:

```yaml
signals:
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  part:    {sub: /cell/part_ready, type: std_msgs/msg/Bool}
  front:   {sub: /lidar/front, type: sensor_msgs/msg/LaserScan, field: "ranges[0]"}
  lamp:    {pub: /cell/lamp, type: std_msgs/msg/Bool}
  status:  {pub: /cell/status, type: std_msgs/msg/String}
  height:  {pub: /cell/height, type: std_msgs/msg/Float32}
```

| Key | Required | Meaning |
|---|---|---|
| `sub: <topic>` or `pub: <topic>` | one of them | read or write that topic. An absolute name of letters, digits, `_` and `/` |
| `type` | yes | the full message type, `pkg/msg/Name`: any type installed on the machine |
| `field` | for non-`std_msgs` types | the path to the value inside the message: `range`, `ranges[0]`, `pose.position.z`. Default `data`, right for every `std_msgs` scalar |
| `stale` | no | [s], not negative, `sub` only: with no message for this long the value is **unknown**. Without it the last value holds for ever |
| `qos` | no | `reliable` (default), `best_effort` (sensor streams), `latched` (transient-local, depth 1: a late subscriber still gets the last message) |

**A signal's type in the expressions** comes from its field: a `bool` is a
*boolean*, any integer or float a *number*, a `string` a *string*. A field that
is an array, a whole message or a raw byte is refused (pick one element with
`[n]`). The exception is a whole pose (section 13): a signal of type
`geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` or
`sensor_msgs/msg/JointState` with no `field`.

**Unknown.** A `sub` signal is unknown before its first message, and after
`stale` seconds without one. Section 9 says what an unknown value does in an
expression; it is the most important rule of the language.

**`stale` for anything that must be alive.** A dead-man, a probe, a safety
curtain read as a signal: give it a `stale` a little above the time between its
messages (a node publishing at 20 Hz: `stale: 0.2`). Without it, a node that
dies leaves its last value standing.

**Which topics a routine may write.** Any topic, except BARC's own. A `pub` is
refused at load when its type starts with `barc_interfaces/` or
`arm_interfaces/`, when its topic is `/estop_button`, `/jog_step`,
`/joint_states`, `/robot_description`, `/clock`, `/tf` or `/tf_static`, or when
it starts with `/arm_`, `/ui/` or `/barc/`. When the routine starts, it is
refused too if the topic is one a BARC node listens to, or is already published
with another type. A routine can light a lamp; it cannot press a BARC button.

**Who publishes the signals.** Any node: a sensor's driver, a vision node, the
gamepad (its `signal_buttons` option publishes chosen buttons as
`std_msgs/Bool`, see [barc_gamepad_driver](../packages/barc_gamepad_driver.md)),
or a small board through the serial bridge of
[barc_signal_examples](../packages/barc_signal_examples.md) (an Arduino Uno or
ESP32-S3's pins as topics, with a simulated board to try routines with no
wire).

**To watch them**: `./barc_cmd.sh status` prints the routine's signals and
variables while it runs, and the Routines tab shows them under the play bar (an
unknown value is a grey `?`).

---

## 8. Variables

```yaml
variables: {count: 0, done: false, note: "", x0: 0.25}
```

- **The starting value fixes the type**: `0` a number, `false` a boolean, `""`
  a string. `set` cannot change a variable's type.
- They start with those values every time the routine starts, and **a cyclic
  routine resets them at the start of every lap**. What must outlive a lap goes
  out through a `pub` signal.
- Numbers are one type: `0` and `0.25` are both *number* (there is no separate
  integer).
- Signals, variables and subroutines share **one set of names**: a name used
  twice is refused, and so is a `read_pose` or `capture` name that is already a
  signal or a variable of another type. Inside a subroutine a parameter or a
  local is looked up first (section 14). A name is lower case letters, digits
  and `_`, starting with a letter or `_`, and not a reserved word (section 20).

A **pose variable** (section 13) is not declared here: it is created by the
`read_pose` or `capture` that fills it.

---

## 9. Expressions

Wherever a step takes a condition or a value, it takes an **expression**: a
small language that reads signals, variables, poses and the time and computes a
value. It is not Python and nothing in it runs code; it is checked at load.

### Types

| Type | Written | From |
|---|---|---|
| boolean | `true`, `false` | `Bool` signals, comparisons, `and`/`or`/`not` |
| number | `3`, `0.25`, `1e-3` | number signals, arithmetic, functions |
| string | `"text"` or `'text'` (`\"`, `\'` and `\\` escape) | `String` signals, `str()`, `+` on strings |
| pose | (no literal) | `tcp`, `read_pose`, `capture`; read through its fields, never compared whole |

Every expression has one type, known at load. A mismatch is refused, naming the
step: there is no "truthiness" (`fan > 0`, not `fan`) and `+` does not mix types
(`"z=" + str(z)`, not `"z=" + z`). Conditions (`if`, `while`, `wait_until`,
`when`, `resume_when`, `stop_when`) must be boolean.

### Operators

Loosest first (`or` binds last):

| Operator | Takes | Gives |
|---|---|---|
| `or` | booleans | boolean; stops at the first true |
| `and` | booleans | boolean; stops at the first false |
| `not` | boolean | boolean |
| `==` `!=` | two of the same type, not poses | boolean (on numbers, exact) |
| `<` `<=` `>` `>=` | two numbers | boolean. They do not chain: `0 < x and x < 1`, not `0 < x < 1` |
| `+` `-` | numbers | number |
| `+` | two strings | string, joined |
| `*` `/` | numbers | number. Dividing by zero fails the routine |
| `%` | numbers | the remainder, with the divisor's sign (`count % 3 == 0`: every third). A zero divisor fails the routine |
| unary `-` | number | number |
| `( )` | | grouping |

### Functions

| Function | Takes | Gives |
|---|---|---|
| `known(sig)` | the name of a `sub` signal | boolean: whether it has a value now (not unknown) |
| `abs(n)` | number | absolute value |
| `floor(n)` `ceil(n)` | number | rounded down / up |
| `round(n)` `round(n, d)` | number, decimals | rounded (to `d` decimals); halves go away from zero |
| `sqrt(n)` | number >= 0 | square root (`sqrt(-1)` fails the routine) |
| `pow(a, b)` | numbers | `a` to the power `b` |
| `hypot(a, b)` | numbers | the square root of `a^2 + b^2` |
| `min(a, b, ...)` `max(a, b, ...)` | two or more numbers | the smallest / largest |
| `clamp(n, lo, hi)` | numbers | `n` held between `lo` and `hi` |
| `sin(a)` `cos(a)` `tan(a)` | an angle in **degrees** | number |
| `asin(n)` `acos(n)` | number in -1..1 (outside fails the routine) | an angle in **degrees** |
| `atan2(y, x)` | numbers | an angle in **degrees** |
| `deg(r)` `rad(d)` | number | radians to degrees / degrees to radians (joint values are radians) |
| `str(n)` `str(n, d)` `str(b)` | number (with `d` decimals) or boolean | string, for messages |
| `contains(s, "t")` | two strings | boolean: `t` is inside `s` |
| `startswith(s, "t")` | two strings | boolean |
| `time()` | nothing | seconds since the routine started |

`pi` is a constant (3.14159...).

```text
count + 1
x0 + row * 0.040
abs(z - 0.100) < 0.001                  # compare measurements with a margin
part and not (front < 0.30)
"surface at " + str(hit.z * 1000, 1) + " mm"
time() - t0 > 5                         # a timer: set t0 to time() first
contains(label, "red")
clamp(speed, 0.05, 0.5)
```

### Unknown values: the rule to remember

A signal that is unknown (no message yet, or stale) makes **false the
comparison or the boolean it appears in, right where it appears**:

| With `deadman` and `front` unknown | Value |
|---|---|
| `deadman` | false |
| `not deadman` | **true** |
| `front < 0.5` | false |
| `not (front < 0.5)` | **true** |
| `known(deadman)` | false |

So a lost dead-man reads as *released*, both in `if: deadman` and in
`when: not deadman`, which is what a dead-man should do. But notice the second
and fourth lines: **`not` of an unknown is true**. A condition written as "wait
until it is not touching" passes at once when the sensor is silent. When "off"
and "lost" must be told apart, say so with `known`:

```yaml
signals:
  probe: {sub: /probe/contact, type: std_msgs/msg/Bool, stale: 0.2}
points:
  - wait_until: known(probe) and not probe     # answering, and not touching
```

Arithmetic and functions with an unknown argument give unknown, which stays
unknown until it reaches a comparison or a condition (false there). An unknown
signal inside a **value the routine needs** (a coordinate, a time, a number to
`set` or `publish`) fails the routine: there is no false to fall back on for a
position. Guard it with `wait_until: known(tx)` first.

### Writing expressions in YAML

An expression is a YAML string, usually without quotes:

```yaml
signals:
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
variables: {count: 0}
points:
  - while: deadman and count < 5
    do:
      - set: {count: count + 1}
```

Quote it (with `'...'`) when it starts with a quote, `- `, `[`, `{`, `!`, `*`,
`&`, `?`, `|`, `>` or `%`, or contains `: ` or ` #`:

```yaml
signals:
  label: {sub: /cell/label, type: std_msgs/msg/String}
variables: {x: 1.0, neg: 0.0}
points:
  - if: 'label == "red"'
    then:
      - set: {neg: '-x'}      # unquoted `- x` would be a YAML list
```

A YAML `true`, `false` or number where an expression is expected is that
value.

**Text in `set` and `publish`.** For a string variable or signal, a YAML string
is **literal text**: `status: "touched"` writes the word *touched*. To compute
text, wrap the expression: `status: {expr: "'n=' + str(count)"}`. For boolean
and number targets a YAML string is always an expression, and a YAML number or
`true`/`false` of the wrong type is refused.

---

## 10. The logic steps

A logic step is a list item with one reserved key (and optionally
`description`). A step with two reserved keys is refused (`one step does one
thing`), and so is one with a key the step does not take. The bare ones are
written as a plain word: `- end`. Six words are accepted bare, `end`, `home`,
`break`, `continue`, `return` and `pause`; any other text where a step goes is
refused.

| Step | Example | Does |
|---|---|---|
| `wait: <s>` | `- wait: 1.5` | holds still that long, not negative (an expression allowed: `wait: "t * 2"`) |
| `wait_until: <cond>` | `- wait_until: part` | holds still until the condition is true |
| ... `timeout: <s>` | `timeout: 10` | above 0; gives up after that long: the routine **fails**, unless... |
| ... `on_timeout: [steps]` | `on_timeout: [{publish: {lamp: true}}, end]` | ...these steps run instead and the routine goes on after them. It needs a `timeout` |
| `set: {var: <expr>, ...}` | `- set: {count: count + 1, done: true}` | assigns variables of the routine, in the order written |
| `publish: {sig: <expr>, ...}` | `- publish: {lamp: true, status: "ready"}` | sends one message on each `pub` signal named |
| `read_pose: <name>` | `- read_pose: here` | stores where the arm is now (section 13) |
| `home` | `- home` | moves to BARC's HOME posture, like a point |
| `pause` | `- pause` | pauses, as the Pause button; Play resumes |
| `end` | `- end` | ends the routine now, as a success |
| `fail: "<why>"` | `- fail: "no part"` | ends it as a failure, with an alarm that says why. The reason is literal text and not empty |
| `if` / `while` | section 11 | blocks |
| `break` / `continue` | section 11 | leave / restart the innermost `while` |
| `call` / `return` | section 14 | subroutines |
| `move_by` | section 12 | an incremental move |

`set` writes only variables of the routine: not a signal it reads, not `tcp`.
`publish` writes only `pub` signals.

**`wait` is two different things.** In a tool step, `wait: true/false` says
whether to wait for the action. A step with `wait:` and **no** `action:` is the
logic step, and its value is seconds.

**`wait_until` is the step for "hold still until something happens"**: it
checks the condition every 20 ms and lets the watches act. Do not build that out
of a `while` that only checks.

---

## 11. Blocks: `if` and `while`

### `if`

```yaml
tool: ar4_gripper
signals:
  part:   {sub: /cell/part_ready, type: std_msgs/msg/Bool}
  status: {pub: /cell/status, type: std_msgs/msg/String}
variables: {done: false}
points:
  - if: part and not done
    then:
      - action: grip
        value: 20
      - set: {done: true}
    else:
      - publish: {status: "no part"}
```

`then:` is required, `else:` optional. There is no `elif`: put an `if` inside
the `else`:

```yaml
signals:
  size:   {sub: /cell/size, type: std_msgs/msg/Float32}
  status: {pub: /cell/status, type: std_msgs/msg/String}
points:
  - if: size > 30
    then:
      - publish: {status: "large"}
    else:
      - if: size > 15
        then:
          - publish: {status: "medium"}
        else:
          - publish: {status: "small"}
```

### `while`

```yaml
variables: {count: 0}
points:
  - while: count < 5
    max_passes: 100            # optional: a ceiling
    do:
      - name: left
        position: {x: 0.30, y: 0.10, z: 0.20}
      - name: right
        position: {x: 0.30, y: -0.10, z: 0.20}
      - set: {count: count + 1}
```

- The condition is checked **before each pass**, so a loop whose condition is
  false at the start runs zero times.
- **`max_passes`** is a whole number from 1 (or an expression). It ends the loop
  **as a `break` would** when reached, and the routine goes on with the step
  after the loop (the log says so). It is not a failure: what keeps a condition
  true may be the cell, not the routine. If running out of passes is an error
  for you, check after the loop: `- if: count < 5` then `then: [{fail: "..."}]`.
- **`break`** leaves the innermost loop; **`continue`** goes back to its check.
  Both are refused outside a `while` (and outside the `while` of the same
  subroutine).
- A pass that neither moves nor waits takes at least 10 ms: a loop that only
  computes cannot freeze the node. That is a floor, not a timer.

### When conditions are looked at

`if`, `while` and `wait_until` are evaluated **between moves**, with the arm
still (a logic step cuts the run of moves, section 4). To react *during* a move,
use `stop_when` or `watch` (section 15).

### Nesting

Blocks hold any steps, blocks included, at any depth:

```yaml
variables: {row: 0, col: 0}
points:
  - while: row < 3
    do:
      - set: {col: 0}
      - while: col < 4
        do:
          - if: col == 2 and row == 1
            then:
              - set: {col: col + 1}
              - continue          # skip that slot
          - name: slot
            position: {x: "0.25 + col * 0.04", y: "0.10 - row * 0.04", z: 0.15}
          - set: {col: col + 1}
      - set: {row: row + 1}
```

---

## 12. Computed points and `move_by`

### Any number of a point may be an expression

```yaml
variables: {x0: 0.25, col: 0, pitch: 0.04, z_top: 0.15, speed: 0.2}
points:
  - name: slot
    position: {x: "x0 + col * pitch", y: 0.10, z: "z_top + 0.02"}
    velocity_scaling: "clamp(speed, 0.05, 0.5)"
```

- A YAML number is a literal, a YAML string an expression; both may be mixed in
  one point. So may `orientation_rpy`, `aux_position`, the scalings,
  `blend_radius`, `blend_percent` and `dwell_time`; and `wait`, `timeout` and
  `max_passes`. Every expression there must give a number. A scaling that comes
  out outside above 0 up to 1 fails the routine.
- **Units as everywhere: metres.** `x: "5 + 7"` is twelve metres; millimetres
  are written `/ 1000`.
- A computed point is cartesian, and its joint values are never expressions.
- It is worked out **when its run of moves is planned**, with the values of
  that moment, and checked then (joint limits, reach, collisions). A point that
  fails stops the routine before that run moves, naming the point and the
  reason.

### `at:` a whole pose

```yaml
points:
  - read_pose: start          # a pose variable (read_pose or capture)
  # ... other moves ...
  - name: back_to_start
    at: start                 # back there, position and orientation
    motion: LIN
```

`at` is refused beside `position`, `orientation_rpy`, `joint_positions`,
`work_frame` or `coordinates`.

### `move_by`: from where the tip is now

```yaml
points:
  - move_by: {z: -0.05}                       # 5 cm down, in a straight line
  - move_by: {x: 0.01, yaw: 15}               # 1 cm along x and turn 15 deg
  - move_by: {z: 0.02}
    frame: tool                               # along the tool's own z
    velocity_scaling: 0.05
```

| Key | Meaning |
|---|---|
| `x` `y` `z` | [m], the ones left out are 0; expressions allowed. At least one key is required |
| `roll` `pitch` `yaw` | [deg], a turn of the tip about its own point |
| `frame` | `base` (default): along the base's axes. `tool`: along the TCP's own |
| `motion` | `LIN` (default) or `PTP` |
| `velocity_scaling`, `acceleration_scaling` | above 0 up to 1, expressions allowed |
| `stop_when`, `capture` | as on a point |

"Now" is where the arm is when the step starts: a `move_by` is a run of its
own, nothing blends into it.

**Very short moves may need a low speed.** A `LIN` of a few millimetres at an
ordinary speed can fail to plan: the routine fails with `cannot be planned` and
the planner's reason. Give such a move its own `velocity_scaling` and
`acceleration_scaling` rather than lowering the whole routine (the probe example
of section 17 uses 0.05 and 0.005 for its guarded moves).

---

## 13. Where the arm is: `tcp` and `read_pose`

**`tcp`** is always there, read-only, and always current: where the tip is at
the instant the expression is evaluated. **`read_pose: here`** freezes that into
a pose variable `here`, unknown until the step runs. A **`capture`** (section
15) is a pose variable too.

Fields of a pose:

| Field | Value |
|---|---|
| `.x` `.y` `.z` | the tip's position [m], in `base_link` |
| `.roll` `.pitch` `.yaw` | its orientation [deg] |
| `.j1` ... `.j6` | the joints [rad] |
| `.stamp` | when it was read [s] |
| `.hit` | captures only: whether the condition fired |

```yaml
signals:
  status: {pub: /cell/status, type: std_msgs/msg/String}
points:
  - read_pose: start
  - move_by: {z: -0.03}
  - if: tcp.z < start.z - 0.025
    then:
      - publish: {status: "went down"}
```

**Publishing a pose.** Whole, to a `pub` signal of type
`geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` or
`sensor_msgs/msg/JointState` (no `field`): `publish: {last_touch: here}`. Or
field by field to number signals: `publish: {height: here.z}`.

---

## 14. Subroutines

A subroutine is a named block of steps with parameters, its own local variables
and, if it wants, a value it gives back. Declared in the header, run with
`call`:

```yaml
signals:
  height: {pub: /cell/height, type: std_msgs/msg/Float32}

subroutines:
  visit:                       # go above (x, y), go down, come back up
    params: {x: 0.0, y: 0.0}   # the defaults fix the types
    locals: {tries: 0}         # optional
    returns: number            # optional: number | boolean | string | pose
    steps:
      - name: above
        position: {x: x, y: y, z: 0.20}
      - move_by: {z: -0.05}
      - read_pose: low
      - move_by: {z: 0.05}
      - return: low.z

variables: {z1: 0, z2: 0}      # where the results go

points:
  - call: visit
    args: {x: 0.30, y: 0.00}
    result: z1                 # a number variable
  - call: visit
    args: {x: 0.30, y: 0.05}
    result: z2
  - publish: {height: "(z2 - z1) * 1000"}
```

- A subroutine takes the keys `params`, `locals`, `returns`, `steps` (required)
  and `description`.
- **Names inside**: a parameter or a local first, then the routine's variables
  and signals. Parameters and locals start afresh on every call; `set` on a
  routine variable writes the routine's.
- **`args`** left out take the parameter's default; an argument that is not a
  parameter, or of another type, is refused. `result:` needs `returns`, and its
  variable must be a variable of the routine of that type.
- **`return`** leaves the subroutine (`return: <expr>` with a value, when it
  declares `returns`). It is refused outside a subroutine.
- A subroutine may call others, but **not itself**, directly or through another:
  recursion is refused at load.
- It may hold any step: moves, tool steps, logic, `wait_until`. `end` and `fail`
  inside a subroutine end the **whole routine**.

---

## 15. Reacting while the arm moves

Logic steps run between moves. Two things run *during* them.

### `stop_when` on a move: a guarded move

```yaml
signals:
  probe: {sub: /probe/contact, type: std_msgs/msg/Bool, stale: 0.2}
points:
  - name: approach
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.05}
    velocity_scaling: 0.02
    stop_when: probe            # stop this move as soon as it is true
    capture: hit                # and remember where
  - if: not hit.hit
    then:
      - fail: "nothing touched"
```

- The condition is watched **during that move only**. When it turns true the
  move stops along its path (the Stop button's stop) and the routine goes on
  with the next step.
- A condition already true when the move starts stops it before it moves.
- **`capture: <name>`** (only with `stop_when`) is a pose variable: where the
  arm was at the instant the message that fired it arrived, plus `.hit`: `true`
  if it fired, `false` if the move arrived without it (then the pose is where it
  arrived). It is also published on `/routine_capture`.
- Works on `move_by` too. A guarded move is a run of its own.
- For a precise touch, **touch twice**: fast to find it, back off, slowly to
  measure (section 17, the probe).

### `watch:` reactions for the whole run

```yaml
signals:
  deadman:   {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  door_open: {sub: /cell/door_open, type: std_msgs/msg/Bool}
  new_order: {sub: /cell/new_order, type: std_msgs/msg/Bool}
  tx:        {sub: /cell/target_x, type: std_msgs/msg/Float32}
  ty:        {sub: /cell/target_y, type: std_msgs/msg/Float32}
  status:    {pub: /cell/status, type: std_msgs/msg/String}
watch:
  - when: not deadman           # the dead-man let go (or lost)
    do: [pause]
    resume_when: deadman        # held again: go on by itself
  - when: door_open
    do: [stop]                  # stop the routine
  - when: new_order
    do:                         # leave the current move, run these steps
      - publish: {status: "re-planning"}
      - name: to_order
        position: {x: tx, y: ty, z: 0.20}
    then: resume                # optional: then go back to the interrupted target
points:
  - name: work
    position: {x: 0.30, y: 0.00, z: 0.20}
```

| Key | Meaning |
|---|---|
| `when: <cond>` | required. Fires when the condition **becomes** true (its rising edge). One already true at the start fires at once |
| `do: [pause]` | pauses (the move stops along its path); Play resumes, or... |
| `resume_when: <cond>` | ...with `pause` only: resumes by itself when this becomes true. While it waits, the screen and `status` say `waiting: <cond>` |
| `do: [stop]` | stops the routine, as the Stop button |
| `do: [steps...]` | stops the move and runs these steps. The interrupted target is **dropped**: the routine goes on with the step after the interrupted one |
| `then: resume` | with steps only: afterwards, go back to the interrupted target (planned from where the arm is) and go on |
| `description` | free text |

- Checked on every message of the routine's signals and every 20 ms, from the
  start of the routine to its end, between moves too.
- One watch's steps at a time: a watch that fires while another's steps run is
  let pass.
- A tool step is not cut by a watch; a `wait` or a `wait_until` is.
- A watch's steps may hold any step, `end` included. `return` is refused there.

The routine **never changes a moving target**: a move is stopped, and the next
one is planned from where the arm stopped, so every move stays one the planner
checked.

---

## 16. Ending, failing, and what the operator sees

| How it ends | What happens |
|---|---|
| the last step, or `- end` | a success; a cyclic routine does not start another lap |
| `- fail: "why"` | a **failure** |
| a `wait_until` with `timeout` and no `on_timeout` | a failure |
| dividing by zero, `sqrt(-1)`, `asin(2)` | a failure |
| an unknown signal in a value the routine needs | a failure |
| a computed point or `move_by` that cannot be reached or planned | a failure, before that run moves |
| a subroutine that ends with no value when its caller keeps one | a failure |
| Stop, the E-stop, a `watch` with `do: [stop]` | stopped, as any routine |

**A failure is a stop with an alarm**: the arm stops along its path, power kept,
and an alarm goes up with the routine, the step and the reason:

```text
routine 'probe_example', step 'fail: no surface within 5 cm': no surface within 5 cm
```

It is cleared like any alarm; somebody at the cell sees it first.

**What a routine published stays published.** A lamp it turned on stays on when
it ends, fails or is stopped. A routine that must leave an output off writes it
before `end`, and in the steps of a `watch` that publishes it and then ends.

---

## 17. Three complete routines

### A palletizing grid

Puts parts from one pick place into a 3 x 2 grid, counting with two variables
and computing each slot.

```yaml
name: grid_demo
description: one pick place to a 3 x 2 grid
tool: ar4_gripper
velocity_scaling: 0.3
variables: {row: 0, col: 0, x0: 0.25, y0: 0.08, pitch: 0.04}
points:
  - home
  - while: row < 2
    do:
      - set: {col: 0}
      - while: col < 3
        do:
          - name: above_pick
            position: {x: 0.30, y: -0.15, z: 0.20}
            orientation_rpy: {roll: 0, pitch: 90, yaw: 0}
          - name: pick
            motion: LIN
            position: {x: 0.30, y: -0.15, z: 0.12}
          - action: grip
            value: 20
          - name: lift
            motion: LIN
            position: {x: 0.30, y: -0.15, z: 0.20}
          - name: above_slot
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.20}
          - name: place
            motion: LIN
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.12}
          - action: open
          - name: leave
            motion: LIN
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.20}
          - set: {col: col + 1}
      - set: {row: row + 1}
  - home
```

### A dead-man

[`deadman_example.yaml`](../../../projects/barc/ros2_ws/src/barc_signal_examples/routines/deadman_example.yaml):
moves between two joint postures three times, only while a button is held. A
`watch` pauses when it is let go (or lost: `stale`) and resumes when it is held
again; a `while` counts the laps; a lamp signal is true while it runs. The
routine begins paused until the dead-man is held. Try it with no hardware: run
the serial bridge in its simulated mode with the example pin file (see
[barc_signal_examples](../packages/barc_signal_examples.md)), and hold the button
with

```sh
ros2 topic pub --once /serial_bridge/simulate std_msgs/msg/String "{data: 'deadman=0'}"
```

The value is the pin's level: the example's dead-man is a switch to ground
(`in_pullup` with `invert: true`), so `0` is held and `1` is let go.

### A touch probe, double touch

[`probe_example.yaml`](../../../projects/barc/ros2_ws/src/barc_signal_examples/routines/probe_example.yaml):
checks the probe answers (`known(probe_z) and not probe_z`), goes down fast with
`move_by` + `stop_when` + `capture`, fails if nothing was touched, backs off
3 mm, touches again slowly, and publishes the surface height as a number and as
text. It reads the touch probe of the probe tower
([probe_tower.md](../probe_tower.md)). Its `tool: none` means no tool on the
arm; the comments of the file say what to name in `tool:` to work from the
probe's tip.

---

## 18. Mistakes the loader catches, and two it cannot

Refused at load, with the step and the reason, before anything moves:

| Mistake | Fix |
|---|---|
| a name not declared (`count` used, never in `variables:`) | declare it |
| a type mismatch (`if: count`, `"n=" + count`) | `count > 0`; `"n=" + str(count)` |
| `0 < x < 1` (`comparisons do not chain`) | `0 < x and x < 1` |
| a name that is a reserved word or a function (`time`, `home`, `capture`) | another name |
| the same name twice (a variable and a signal) | one name each |
| `field` missing on a non-`std_msgs` type, or pointing at a list or a whole message | `field: "ranges[0]"` |
| a message type that is not installed | install its package, or fix the spelling |
| a `pub` on one of BARC's topics or types | another topic |
| `break` outside a `while`, `return` outside a subroutine | move it |
| a subroutine that calls itself (`recursion is not allowed`) | write it as a `while` |
| `result:` on a subroutine without `returns` | add `returns` |
| `capture` without `stop_when` | add the `stop_when`, or drop the `capture` |
| `on_timeout` without `timeout` | add the `timeout` |
| two logic keys in one step (`one step does one thing`) | one step each |
| a tool action not in the sheet, or a value outside its `arg` | check the tool's sheet |

Two it cannot catch, because the file is right and the meaning is not:

1. **`not` of an unknown is true** (section 9). `wait_until: not probe` passes at
   once when the probe is silent. Write `known(probe) and not probe`.
2. **A signal without `stale` never goes unknown.** If its node dies, the last
   value stands for ever. Give every signal that must be alive a `stale`.

---

## 19. What a routine cannot do

- **It cannot arm the arm, release a stop or change a mode.** It talks only
  through the topics of its header, and BARC's own topics are refused. It has no
  step that calls a service. It plays in AUTO, under the Stop button and the
  E-stop, which act on it as on any routine.
- **It is not a safety function.** A signal is a topic: late, lost or wrong. A
  dead-man read as a signal pauses a routine; it does not guard a person. The
  safety of the cell is the STOP button and the E-stop.
- **It cannot go anywhere a typed point could not**: computed points are checked
  against the limits, the reach and the collision model before they move.
- **It cannot change a target while the arm flies to it**: it stops the move and
  plans the next one.
- **The language has no lists, no `elif`, no subroutines held in another file
  and no step that runs another whole routine.** What is missing and may come is
  in [not_done.md](not_done.md).

---

## 20. Reference: every word

### Steps

| Word | Kind | Section |
|---|---|---|
| a point (`name`, `position`, ...) | move | 4 |
| `action` (`value`, `wait`) | tool | 5 |
| `move_by` (`frame`, `motion`) | move | 12 |
| `home` | move | 10 |
| `wait`, `wait_until` (`timeout`, `on_timeout`) | logic | 10 |
| `set`, `publish` | logic | 10 |
| `read_pose` | logic | 13 |
| `pause`, `end`, `fail` | logic | 10, 16 |
| `if` (`then`, `else`) | block | 11 |
| `while` (`do`, `max_passes`), `break`, `continue` | block | 11 |
| `call` (`args`, `result`), `return` | block | 14 |

### Keys on a move

`name`, `description`, `motion`, `position`, `orientation_rpy`, `coordinates`,
`work_frame`, `aux_position`, `joint_positions`, `velocity_scaling`,
`acceleration_scaling`, `blend_radius`, `blend_percent`, `dwell_time`, `at`,
`stop_when`, `capture`.

### Header

`name`, `description`, `tool`, `velocity_scaling`, `acceleration_scaling`,
`recorded_at`, `work_zeros`, `signals` (`sub`, `pub`, `type`, `field`, `stale`,
`qos`), `variables`, `subroutines` (`params`, `locals`, `returns`, `steps`,
`description`), `watch` (`when`, `do`, `resume_when`, `then`, `description`),
`points`.

### Functions

`known`, `abs`, `min`, `max`, `clamp`, `round`, `floor`, `ceil`, `sqrt`, `pow`,
`sin`, `cos`, `tan`, `asin`, `acos`, `atan2`, `hypot`, `deg`, `rad`, `str`,
`contains`, `startswith`, `time`; the constant `pi`.

### Reserved words

No signal, variable, capture, pose or subroutine may be called:

`if then else elif while do max_passes break continue wait wait_until timeout
on_timeout set publish home end fail pause call args result return subroutines
params locals returns move_by frame read_pose at tcp watch when resume_when
stop_when capture and or not true false pi expr signals variables`, nor any
function name.
