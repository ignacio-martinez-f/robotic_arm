> Spanish version: [../../es/packages/barc_routine_logic.md](../../es/packages/barc_routine_logic.md)
> Both files have the same structure; change them together.

# barc_routine_logic

The logic of routines, shared by the node that loads them (`routine_manager`)
and the node that runs them (`motion_controller`): the expression language, the
place of a signal's value inside its message, and the compiler that turns a
routine file into the flat list of steps that runs. The package has no node and
no ROS 2 graph. It holds only what both sides must read the same way.

What a routine may write, seen from the operator, is in
[`barc_routine_manager.md`](barc_routine_manager.md). This page describes the
code.

## Who uses it

| Package | What it takes |
|---------|---------------|
| `barc_routine_manager` | `compile_routine`, `uses_logic`, `HEADER_KEYS` (from `program`), and `expr` |
| `barc_motion_controller` | `expr` (`E`, `EvalError`, `UNKNOWN`), `fields`, `show`, and `forbidden_pub` (from `program`) |
| `barc_signal_examples` (tests) | `compile_routine` |

`program.py` exports `compile_routine`, `uses_logic`, `forbidden_pub`,
`Compiled`, `HEADER_KEYS` and the three `FORBIDDEN_PUB_*` tuples. The other
modules are internal to the compilation.

## Modules

All paths are under `barc_routine_logic/barc_routine_logic/`.

| Module | Responsibility |
|--------|----------------|
| `program.py` | The entry. `compile_routine(doc, joint_names, home, resolve_type)` gives a `Compiled`; `uses_logic(doc)` says whether a file uses anything of the package. It sets the order of a compilation: header, then the points, then the subroutines and the steps of the watches. |
| `language.py` | The words of the routine file shared by the header and the steps: the logic keys and their extra keys (`LOGIC_KEYS`), the guard keys, the tables of what a later version may bring (empty), the numbers of a point that may be expressions, the rule of a name, and the shape of a compiled step. |
| `header.py` | Reading the header: `signals:`, `variables:` and `subroutines:`, the pose names `read_pose` and `capture` declare, the refusal of recursion, and `forbidden_pub`. |
| `steps.py` | The steps: one class, `_Ctx`, which emits the flat list with its jumps. One class because its emitters share the state of one compilation (the list, the names in scope, the open loops, the calls to patch). |
| `expr.py` | The expression language: tokenizer, parser, type checker and evaluator, one file because they share one tree type and other packages use it as one namespace. |
| `fields.py` | Where a signal's value is inside its message: finding the type of a field, reading it out of a message, writing it into a new one, and whole poses. |
| `show.py` | `show(value)`: a value as text for whoever watches the routine run. |

## The expression language

### Not Python

`expr.py` parses its own small grammar and walks the tree itself. Nothing
reaches `eval`. An expression reads signals, variables, poses and the time and
computes a value. It cannot call, import or write anything. The functions are a
fixed table, `FUNCTIONS`, with 23 entries: `known`, `abs`, `floor`, `ceil`,
`sqrt`, `round`, `min`, `max`, `clamp`, `pow`, `hypot`, `sin`, `cos`, `tan`,
`asin`, `acos`, `atan2`, `deg`, `rad`, `str`, `contains`, `startswith` and
`time`. The angle functions work in degrees (`sin`, `cos`, `tan`, `deg`, `rad`;
`asin`, `acos` and `atan2` return degrees). `round` takes halves away from
zero.

There are four types: `boolean`, `number`, `string` and `pose`. A pose has 14
fields (`POSE_FIELDS`): `x`, `y`, `z`, `roll`, `pitch`, `yaw`, `j1` to `j6`,
`stamp` and `hit`; `hit` is the only boolean. The words a name may not take
(signals, variables, poses, subroutines, parameters) are in `RESERVED`: the
keywords, the functions, and the keys of the routine format.

The work happens in three steps, at different times:

| Step | When | Result |
|------|------|--------|
| `parse(text)` | at load | a tree, or `ExprError` |
| `check(tree, env)` | at load | its type, or `ExprError`. `env` maps each name to a `Symbol(type, sub)`; `sub` marks a signal the routine reads, to which `known()` applies. `compile_expr(text, env, want, where)` does both and requires the type `want`. |
| `evaluate(tree, lookup, unknowns)` | while running | a value, `UNKNOWN`, or `EvalError` |

`condition(tree, lookup)` evaluates a decision, and `value(tree, lookup)`
evaluates a value the routine needs. `literal(v)` turns a YAML value into the
expression text that gives it back.

### Unknown values

The caller supplies `lookup`; it returns `UNKNOWN` for a signal that has no
message yet or whose last message is older than the signal's `stale`
(`motion_controller`'s `signals.py` does this). `UNKNOWN` is not a third truth
value. The comparison or boolean reference it appears in is false right where
it appears (`_truth`), so `not deadman` is true when the dead-man signal is
lost, and a watch on it fires. The rules, as `evaluate` applies them:

- A comparison with an `UNKNOWN` side is false. `and`, `or` and `not` take
  `UNKNOWN` as false.
- Arithmetic and function calls with an `UNKNOWN` argument give `UNKNOWN`.
  The exceptions are `contains` and `startswith`, which give false, and
  `known`, which tests it.
- `condition` turns an `UNKNOWN` at the top into false.
- Where a value is needed (to publish, to set), `value` raises `EvalError`
  naming the signals that were unknown.
- `UNKNOWN` has no truth value of its own: `bool(UNKNOWN)` raises `TypeError`,
  so it cannot be used as one by accident.

Division and remainder by zero, and arguments outside a function's domain
(`sqrt` of a negative number, `asin` or `acos` outside [-1, 1]), raise
`EvalError`.

## Fields and poses

`fields.py` reads the message classes' own description
(`get_fields_and_field_types`), so any installed message type works, not a
list of known ones. A signal gives a type (`pkg/msg/Name`) and a field path
(`ranges[0]`, `pose.position.z`).

| Function | What |
|----------|------|
| `load_type(name)` | the message class, or `FieldError` |
| `parse_path(path)`, `field_type(cls, path)` | the path read into segments and the routine type of its field |
| `extract(msg, path)`, `build(cls, path, value)` | read a received message, build a message to publish |
| `value_type(type, field)` | the routine type of a signal |
| `default_field(type, field)` | the field a signal reads or writes: the given one, `data` by default, and empty for a whole pose |
| `pose_of(...)`, `pose_msg(...)` | a whole pose out of, and into, a message |
| `quat_to_rpy_deg`, `rpy_deg_to_quat`, `empty_pose` | helpers of the pose functions |

Three types are read and written whole as a pose when the signal gives no
field (`POSE_TYPES`): `geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped`
and `sensor_msgs/msg/JointState` (the six joints, by the model's joint names).
For the other types `value_type` needs a field, except `std_msgs` types, which
default to `data`.

`show(value)` returns `(text, known)`. Unknown is `("", False)`. It does not
convert units: the text is in the units the expressions use, metres for a
pose's `x`, `y`, `z` and degrees for its angles and joints, so that what is
read on the screen is what a condition compares.

## The header

`compile_routine` reads, in this order: `signals:`, `variables:`,
`subroutines:`, the pose names (`read_pose` and `capture` declare a pose
variable by being written) and the recursion check; the `watch:` header is read
with the steps. Every problem is
found at load and said with the step it is on, so a routine that cannot run is
refused before it moves.

- Signals: `sub` or `pub` (one of the two), `type`, `field`, `stale` [s] (only
  for a signal it reads) and `qos` (`reliable`, `best_effort` or `latched`;
  `reliable` by default). A name is lowercase letters, digits and `_`, starts
  with a letter and is not reserved.
- Writing is limited by `forbidden_pub(topic, type)`: it refuses message types
  starting with `barc_interfaces/` or `arm_interfaces/`, the topics in
  `FORBIDDEN_PUB_TOPICS` and those starting with one of
  `FORBIDDEN_PUB_PREFIXES` (`/arm_`, `/ui/`, `/barc/`), so no signal arms the
  arm, releases a stop or changes a mode.
- Variables: the initial value is a number, `true`/`false` or text, and that
  fixes the type.
- Subroutines: keys `params`, `locals`, `returns`, `steps`, `description`;
  `returns` is one of `number`, `boolean`, `string`, `pose`. Their parameters
  and locals go to the variables with the subroutine as scope. A subroutine
  may call others, never itself, directly or through another
  (`_check_recursion`), so the call stack is never deeper than the number of
  subroutines.
- Watches: keys `when`, `do`, `then`, `resume_when`, `description`.

`LATER_STEPS`, `LATER_POINT_KEYS` and `LATER_HEADER` are tables of words
recognised but refused with the version that would bring them. All three are
empty, so no word is refused through them.

## The compiled steps

`compile_routine` returns a `Compiled`:

| Field | What |
|-------|------|
| `signals` | one dict per signal: `name`, `dir` (`sub` or `pub`), `topic`, `type`, `field` (resolved by `default_field`), `stale`, `qos`, `value_type` |
| `variables` | one dict per variable: `name`, `type`, `initial`, `scope`, `param`. The header's, each pose declared by `read_pose` or `capture`, and each subroutine's parameters and locals |
| `steps` | the flat list that runs |
| `header_problems` | what is wrong outside the steps |
| `step_problems` | `(index into steps, reason)` |
| `one_to_one` | whether `steps[i]` is the file's `points[i]`; false once a block, a subroutine or a watch's steps were flattened |
| `watches` | one dict per watch: `when`, `action` (`pause`, `stop` or `steps`), `resume_when`, `resume`, `entry` |

A step is a dict with `kind` (`move`, `tool` or `logic`), `op`, `condition`,
`seconds`, `has_timeout`, `names`, `exprs`, `jump_to`, `text`, `label`,
`depth`, `src`, `scope` (the subroutine; empty for the points), `motion`,
`stop_when` and `capture`. The `op` of a logic step is one of `WAIT`,
`WAIT_UNTIL`, `SET`, `PUBLISH`, `END`, `FAIL`, `READ_POSE`, `JUMP`, `BRANCH`,
`LOOP`, `CALL`, `RETURN`, `MOVE_BY`, `PAUSE` or `NONE` (a step that could not
be compiled; its problem is in `step_problems`).

Blocks become jumps. `wait_until` with `on_timeout`:

```
i    WAIT_UNTIL cond, timeout -> i+2
i+1  JUMP -> after
i+2  ...the on_timeout steps (depth + 1)...
after
```

`if`, `while`, `break`, `continue`:

```
i    BRANCH cond -> B          (jumps when cond is false or unknown)
     ...then (depth + 1)...
     JUMP -> after             (only with an else)
B    ...else (depth + 1)...
after

head LOOP cond, [max_passes] -> after   (out when false, or at max_passes,
     ...do (depth + 1)...                as a break: the routine goes on)
     JUMP -> head              (break: JUMP -> after; continue: JUMP -> head)
after
```

With subroutines or watches that have steps, the points end with a `JUMP` past
them, which is the end of the lap. Each subroutine follows, ending in a
`RETURN`, then the steps of each `watch` with steps, each ending in a `RETURN`
labelled "(end of watch k)". `CALL` carries its arguments in `names`/`exprs`
(worked out in the caller's names), the variable that takes the result in
`text`, and the subroutine's first step in `jump_to`. `break` and `continue`
belong to the innermost `while` of the same subroutine.

Other rules of the compilation:

- Every number of a point may be an expression (`POINT_NUMBERS`, the groups
  `position`, `orientation_rpy` and `aux_position`), and a point may take
  `at:` a pose. The point is a move whose `names`/`exprs` carry what is an
  expression, with 0 in its place in `src`. A computed point is cartesian.
- `move_by` is a `MOVE_BY` step: its amounts in `names`/`exprs`, the frame
  (`base` or `tool`) in `text`, the motion (`LIN` or `PTP`) in `motion`.
- `wait`, `timeout` and `max_passes` may be an expression, which goes in
  `exprs[0]`. A literal `wait` or `timeout` goes in `seconds`.
- A point or a `move_by` with `stop_when` carries it, and its `capture`, in
  the step. `capture` needs `stop_when`.
- `pause` is a `PAUSE` step.
- `home` compiles to a `PTP` move to the joints passed to `compile_routine` as
  `home`.
- A value in `set` or `publish`: for a string target a YAML string is literal
  text; otherwise it is an expression; `{expr: ...}` is always one. Everything
  travels as expression text, and the runner parses it again with the same
  module.
- `set` writes only variables of the routine; `publish` writes only `pub`
  signals; neither writes `tcp` or a signal the routine reads.

## Tests

`colcon test --packages-select barc_routine_logic` runs 31 tests:

| File | Tests | What |
|------|-------|------|
| `test/test_expr.py` | 13 | grammar and precedence, types at load, the unknown-value rules, strings, functions, runtime errors, pose fields, reserved words |
| `test/test_program.py` | 15 | the compiler on an example routine and on every refusal: header problems, step problems, jumps, subroutines, computed points and `move_by`, watches and guarded moves, `forbidden_pub`, and the read, build and round trip of fields and poses |
| `test/test_show.py` | 2 | `show` of values and of a pose |
| `test/test_flake8.py` | 1 | flake8, rules `F` and `E9`, over the package |

Real message types (`std_msgs`, `sensor_msgs`, `geometry_msgs`) are read, so
the tests need a sourced ROS 2.
