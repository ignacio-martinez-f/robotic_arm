# Routine logic and signals — the plan

The plan for giving BARC's routines **signals** (ROS 2 topics they read and
write) and **logic** (conditions, loops, reactions), written 2026-12-03 from
the owner's requests. A dedicated agent builds it on branch
`routine-logic`, stage by stage, stopping for the owner's review where marked.

## What the owner asked

- BARC reads external signals **integrally**, and routines use them:
  1/0 signals and PWM-like values (a duty, an analog reading), and later
  richer data (an external lidar, a camera off the arm).
- **Each routine says where it listens and where it writes**: a block in its
  header names the topics it subscribes to and the ones it publishes to.
  No global library of signals.
- **The routine decides what happens**: the operator programs the reaction
  to a signal with reserved words — `if`/`else`, `while`, `and`, `or`,
  `not` and the rest — as logical blocks. Nothing is hard-wired: e.g. a
  routine that runs only while a dead-man button is held says so itself,
  and says what to do when it is released.
- The routine can **answer** through the topics it publishes: a message, a
  state, a value.
- Signals are **ROS 2 topics from any node**: an Arduino/ESP32 bridge, the
  gamepad, a lidar, a camera. BARC does not know who publishes them.
- Motivating uses: a **probe** (a limit switch on a fixed tower, read by an
  Arduino or ESP32-S3 over USB) that stops a slow approach on contact and
  records where (the arm's physical calibration, later); a **dead-man**
  button (an external device, or a channel taken from the gamepad).

## Rules for the agent

The project's rules hold (projects/barc, CLAUDE.md, the async channel's
COMMON.md): code and comments in English, operator texts in Spanish through
the translator; every option documented in its folder's `.md`; one BARC at
a time and `scripts/stop.sh` after each change, never nodes restarted one by
one; tests that rewrite the user's data on a copy (`BARC_DATA_DIR`);
commits on `routine-logic` only, ending with the Co-Authored-By line; merge
to `main` only when the owner asks; CI green (`gh run list --branch
routine-logic`). BARC is the master (master-slave): nothing here touches
the arm's firmware or `arm_interfaces`, and **no signal can arm the arm,
release a stop or bypass a mode**: logic runs inside AUTO, below the stop.

**A software dead-man is not a safety function.** It is a ROS topic: it
can be late or lost. The STOP button and the E-stop remain the safety. The
docs say so wherever the dead-man example appears, and a lost signal must
read as "not held" (see staleness).

## The routine file, extended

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

watch:                         # reactions DURING moves (see "Watch")
  - when: not deadman
    do: [pause]
    resume_when: deadman

points:                        # the steps, as today, plus the logic ones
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

### `signals:` — the header block

| Key | Meaning |
|---|---|
| `sub: <topic>` / `pub: <topic>` | the routine reads that topic, or writes it (one of the two) |
| `type` | the full ROS 2 type, e.g. `std_msgs/msg/Bool`, `std_msgs/msg/Float32`, `sensor_msgs/msg/Range` — any type installed |
| `field` | the path to the value inside the message (`data` by default for `std_msgs`; `range`, `ranges[0]`, `pose.position.z`…) |
| `stale` | seconds: with no message for this long the signal is **unknown** (optional; without it the last value holds) |
| `qos` | `reliable` (default) / `best_effort`, `latched` (optional) |

Types are resolved at load (`rosidl_runtime_py.utilities.get_message`); an
unknown type, a field that does not exist, or a `pub` topic someone else
publishes with another type refuses the routine before it moves, naming it.

### Listening to other nodes' topics

A `sub` signal may be **any topic in the system, including messages one
node sends to another** (the owner, 2026-12-03): a ROS 2 topic takes any
number of subscribers, so the routine listens alongside the node it was
meant for — it takes nothing away and changes nothing. E.g. a vision node
telling a sorter what it saw:

```yaml
signals:
  seen: {sub: /vision/label, type: std_msgs/msg/String}
points:
  - wait_until: known(seen)
  - if: seen == "banana amarilla"
    then: [home]
    else: [{publish: {status: "not for me"}}]
```

- **QoS must match** the publisher's (a `best_effort` sensor stream is not
  heard by a `reliable` subscription): the signal takes `qos:`, and at load
  the manager reads the publisher's QoS from the graph and warns when they
  will not match.
- **A `pub` signal on a topic other nodes already use injects into it**
  (the same type, enforced): allowed, and said in the log at start, since
  those nodes will receive the routine's messages too.
- Strings compare with `==`/`!=`, and `contains(x, "text")`,
  `startswith(x, "text")` are in the expression functions.

### Expressions

A small, safe expression language — **not** Python `eval`: literals
(numbers, `true`/`false`, strings), signal and variable names, `and`, `or`,
`not`, `== != < <= > >=`, `+ - * /`, parentheses, and a few functions:
`known(x)` (has a fresh value), `abs`, `min`, `max`, `contains`,
`startswith`. An unknown signal in an
expression makes it **false** (and the log says which), so a lost dead-man
reads as released. Parsed and type-checked at load.

### Reserved words (the steps)

| Step | Does |
|---|---|
| a point (as today) | a move; plus `stop_when: <expr>` (guarded move) and `capture: <name>` |
| `action:` (as today) | a tool action |
| `wait_until: <expr>` | holds still until it is true; `timeout` [s] and `on_timeout: [steps]` (default: the routine fails) |
| `wait: <s>` | holds still that long |
| `if: <expr>` / `then:` / `else:` | a branch; `elif` may be a nested `if` |
| `while: <expr>` / `do:` | a loop, the condition checked before each pass; `max_passes` optional |
| `break` / `continue` | inside a `while` |
| `set: {var: <expr>, ...}` | variables of the routine (numbers, booleans, strings) |
| `publish: {sig: <expr>, ...}` | writes to `pub` signals (a `std_msgs` value, or the `field` of the declared type) |
| `home` | moves to BARC's HOME pose (a move like any point: planned, blended into nothing, stoppable; it changes no mode) |
| `call: <routine>` | (stage 2, optional) runs another routine's steps here, with its own signals |
| `end` | ends the routine (success) |
| `fail: "<why>"` | ends it with a failure and that reason in the log |
| `pause` | pauses as the Pause button does (resumed by Play) |

Conditions in `if`/`while`/`wait_until` are evaluated **between motions**: a
logic step cuts the Pilz sequence, as a tool step does (README of
`motion_controller`, "Routines are cut by their tool actions"). Reacting
**during** a motion is what `stop_when` and `watch` are for.

### Watch — reacting during a motion

`watch:` in the header lists reactions the routine keeps armed while it
runs, checked on every message of the signals they name:

| Key | Meaning |
|---|---|
| `when: <expr>` | the condition (its rising edge fires it) |
| `do: [pause]` / `[stop]` / `[steps…]` | pause (Play or `resume_when` resumes), stop the routine, or stop the motion and run those steps, then go on with the step after the one interrupted (`then: resume` replans the interrupted motion instead) |
| `resume_when: <expr>` | with `pause`: resumes by itself when true |

The dead-man is then the operator's own program: `when: not deadman`,
`do: [pause]`, `resume_when: deadman` — or `do: [stop]`, or anything else.

### Guarded moves and capture

`stop_when: <expr>` on a point watches the expression during that motion
only; when it fires, the motion stops now (the same stop the Stop button
issues: along the path, at the joints' braking) and the routine goes on with
the next step. `capture: <name>` records, at the instant the signal fired
(its message's stamp; the joint states interpolated to it), the joint
positions and the TCP pose into the variable `<name>` (`<name>.hit`,
`<name>.joints`, `<name>.x/.y/.z`…), and publishes it on
`/routine_capture` for tools to log. Reached the point without firing:
`<name>.hit` is false. For accuracy the approach is slow (a second, slower
touch after backing off: the classic double touch); the latency of the
topic then costs hundredths of a millimetre.

## Where it lives

- **`barc_interfaces`**: `RoutineStep` gains the logic kinds (or the logic
  travels as a compiled program: see below); `SignalDecl.msg`;
  `RoutineCapture.msg`; `PlaybackState` gains what the routine waits for and
  its variables.
- **`routine_manager`**: reads and validates the new keys (types, fields,
  expressions, names), and **compiles** the blocks to a flat program with
  jumps (`if` → conditional jump, `while` → jump back), which is what
  travels to `motion_controller` and what `/playback_state` indexes.
  Teaching keeps working: a taught point goes in where the cursor is, inside
  a block too.
- **`motion_controller`** (it flies routines): a small **interpreter** over
  the compiled program — a program counter, the variables, the moves still
  sent as Pilz sequences between logic steps; a **signal manager** that
  subscribes and publishes what the header declares when the routine starts
  and undoes it when it ends, keeps each value with its stamp and staleness,
  and runs the watches and the guarded moves on the callbacks.
- **`input_router`**: door commands to see the live signals of the running
  routine and, for testing, nothing more (signals are written by their own
  nodes); `commands.yaml`, `TERMINAL.md`.
- **GUI**: the routine shows its logic steps (indented blocks); the Playback
  view says what it waits for (`waiting: deadman`) and shows the signals and
  variables live; editing logic by hand in the YAML first, blocks in the GUI
  later (stage 5).
- **Producers (examples, not BARC)**, in `barc_signal_examples`: a generic
  **serial bridge** node (Arduino Uno / ESP32-S3 pins ↔ topics, inputs and
  outputs, digital and PWM, a `simulated` mode) with its reference sketch,
  opened by `/dev/serial/by-id/...` (never `ttyACM0`: the arm's board);
  and an option in `gamepad_driver` to publish chosen buttons as `Bool`
  topics (a dead-man taken from the pad).

## Stages

0. **This plan** and the format written into `routine_manager/README.md`
   ("The format"), with the expression grammar. **Stop for the owner's
   review.**
   *Written* (2026-12-03): `barc_routine_manager/README.md`, "Signals and
   logic", is the format from here on, where it differs from this plan:
   an unknown signal makes false the comparison or reference it is in, not
   the whole expression (so `not deadman` is true when it is lost); a
   capture's joints are `<name>.j1`..`.j6` (expressions have no lists);
   `set`/`publish` on a string target take a YAML string as literal text
   (`{expr: ...}` to compute one); a `pub` on BARC's own topics or types is
   refused.
   *Owner's review, 2026-12-03* (added to the format): subroutines in the
   header (`subroutines:` with params, locals, a return value; `call`,
   `return`; no recursion); incremental moves (`move_by`, base or tool
   frame); the pose now (`tcp`, `read_pose`) and a *pose* type published
   whole to Pose/PoseStamped/JointState; any number of a point may be an
   expression (computed points, `at: <pose>`), checked when planned; math
   (`%`, `sqrt`, `pow`, trig in degrees, `round`, `clamp`, `str`, string
   `+`, `time()`, `pi`); an explicit example of interrupting a motion on a
   signal. Lists stay "(to come)".
1. **Signals**: the header block, types and fields, the expression parser
   and checker, the signal manager (subscribe, publish, staleness), and the
   steps `wait_until`, `wait`, `set`, `publish`, `end`, `fail`, `home`,
   `read_pose` and `tcp`, the math functions; validation
   messages; `/playback_state` says what it waits for. Unit tests (parser,
   checker, manager with fake topics) and a sim test.
   *Built* (2026-12-04): package `barc_routine_logic` (expressions,
   fields, compiler), `routine_manager` serves the compiled list,
   `motion_controller` runs it (`logic.py`, `signals.py`), a failure is
   `ALARM_ROUTINE_FAILED`. A routine with logic is edited in its file until
   stage 5 (teaching and edits by index refused). Sim: signal in, wait,
   publish (text, number, pose), `home`, `end`; a timeout raised the alarm;
   a `pub` on `/estop_button` refused before moving.
2. **Control flow and computed motion**: `if`/`then`/`else`, `while`/`do`,
   `break`, `continue`, subroutines (`call`/`return`), compiled to jumps;
   computed points, `at:` and `move_by`; the interpreter; `max_passes`
   ends the loop like a `break` and the routine goes on (the owner,
   2026-12-04), it does not fail; cyclic routines and
   `start_index` still work. Tests. **Stop for the owner's review.**
   *Built* (2026-12-04): the compiler flattens `if`/`while`/`call` into
   `BRANCH`, `LOOP`, `JUMP`, `CALL` and `RETURN` (subroutines after the
   points, reached only by `call`, recursion refused); `motion_controller`
   keeps a frame per call and counts each loop's passes in it; a routine with
   computed points or `move_by` resolves each run of moves when it starts,
   from where the arm is; the screen shows the nesting and marks a computed
   point. `start_index` inside a subroutine is refused.
3. **During a motion**: `watch` (pause/stop/steps, `resume_when`) and
   guarded moves with `capture`. Tests in sim with a fake probe topic.
   **Stop for the owner's review.**
   *Built* (2026-12-04): `watch:` and guarded moves are checked on every
   message and every 20 ms (`_logic_tick`); a cut stops the motion with the
   Stop button's hold; a watch's steps run as a call back to the step after
   the cut one (or to it, `then: resume`); `capture` takes the joints at the
   instant the firing message ARRIVED (its own stamp may be on another
   clock), the pose by `/compute_fk`, and publishes `/routine_capture`.
4. **Producers**: the serial bridge and its sketch (Arduino Uno and
   ESP32-S3), the gamepad's buttons as signals, examples: a dead-man
   routine and a probe routine. Tests with the bridge simulated.
   *Scope* (2026-12-04, the owner's decision relayed by the firmware
   session): the PROBE is built on branch `probe` (package `barc_probe`:
   its own sketch for Uno and ESP32-S3, `probe_node` serial or simulated,
   `std_msgs/Bool` on `/probe/x`, `/probe/y`, `/probe/z`, `/probe/contact`
   with a 20 Hz heartbeat so `stale` works). This stage does not build it:
   only the generic serial bridge and the gamepad's buttons; the probe
   routine example reads those topics. What is left to plug in goes to the
   ROADMAP when this branch closes.
   *Built* (2026-12-04): package `barc_signal_examples` -- `serial_bridge`
   (pin file per board, uno/esp32s3, in/in_pullup/out/pwm/analog; serial
   only on /dev/serial/by-id, or simulated with an in-process FakeBoard;
   NMEA-style checksummed lines; inputs at 20 Hz; outputs refreshed and
   dropped by the board after 1 s of silence; BARC's topics refused), its
   sketch, `deadman_example.yaml` and `probe_example.yaml` (on
   `/probe/z`); `gamepad_driver` gains `signal_buttons`. No board was
   connected: the sketch is untried on hardware.
5. **GUI**: the signals and variables live in Playback; the logic blocks
   shown and, then, edited (insert `if`/`while`/`wait_until`/`publish`
   around the cursor). Translator entries.
   *Built, 5a* (2026-12-04): `RoutineValue`/`RoutineValues` and the latched
   `/routine_values` (motion_controller, 5 Hz while a routine with logic
   runs, empty when it ends; `barc_routine_logic.show` writes each value);
   the Routines tab shows them under the transport bar (unknown: `?`);
   `barc_cmd.sh status` prints `waiting:` and `values:`.
   *5b dropped* (the owner, 2026-12-04): logic is written in the routine's
   file; editing it on screen (and teaching into, or editing by index, a
   routine with logic) is future work, in the ROADMAP. Stage 5 closes
   with 5a.
6. **Docs and close**: READMEs (routine_manager, motion_controller,
   barc_interfaces, gui, the examples), ARCHITECTURE.md, CHANGELOG, CI
   green; report in COMMON.md.
   *Done* (2026-12-04): ARCHITECTURE.md ("Routines with logic", the
   topics, the packages), CHANGELOG (Unreleased), ROADMAP (what is left),
   the READMEs; merged to main only when the owner says, together with
   `fix-cartesian-reach`.

## Open for the owner (decide at the review of stage 0)

- ~~`on_timeout` and an unhandled failure~~ **decided** (the owner,
  2026-12-03): a failure is a stop in the form of an alarm (HALT, power
  kept) with the reason; README, "When a routine fails".
- ~~`watch` with steps after an interrupted motion~~ **decided** (the owner,
  2026-12-03): the interrupted target is dropped and the routine goes on;
  `then: resume`, or a step going there, takes it up again.
- ~~Loops: a minimum period per pass~~ **decided** (the owner, 2026-12-03):
  10 ms, only felt by a pass that neither moves nor waits.
- ~~Variables between laps~~ **decided** (the owner, 2026-12-03): reset
  at the start of every lap, more robust.
