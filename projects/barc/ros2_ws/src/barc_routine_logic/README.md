# barc_routine_logic

The logic of routines, shared by the node that **loads** them
(`routine_manager`) and the one that **runs** them (`motion_controller`): the
expression language, where a signal's value is inside its message, and the
compiler that turns a routine file into the flat list of steps that runs.
No node and no ROS 2 graph here: only what both sides must read the same way.

What a routine can write, for the operator, is in
[`barc_routine_manager`'s README](../barc_routine_manager/README.md),
"Signals and logic". This README is about the code.

## Modules

| Module | What | Who uses it |
|---|---|---|
| `expr.py` | the expression language: `parse` (text to a tree), `check` (types, at load), `evaluate` / `condition` / `value` (while running), `literal` (a YAML value back to an expression), `RESERVED` | both |
| `fields.py` | a signal's message type and field: `load_type`, `field_type`, `extract` (read a received message), `build` (a message to publish), whole poses (`pose_of`, `pose_msg`) for `Pose`, `PoseStamped` and `JointState` | both |
| `program.py` | `compile_routine`: the header (`signals:`, `variables:`) and the steps, checked and flattened into jumps; `uses_logic`; `forbidden_pub` | `routine_manager` (and `motion_controller` for `forbidden_pub`) |

## Not Python, on purpose

`expr.py` parses its own small grammar and walks the tree itself. Nothing
reaches `eval`: an expression reads signals, variables, poses and the time,
and computes a value, and there is no way in it to call, import or write
anything. The functions are a fixed table (`FUNCTIONS`).

## Unknown values

A signal never heard from, or older than its `stale`, evaluates to `UNKNOWN`.
`UNKNOWN` is **not a third truth value**: the comparison or boolean reference
it appears in is false *right where it appears* (`_truth`), so `not deadman`
is **true** when the dead-man is lost and a reaction on it fires. Arithmetic
on `UNKNOWN` stays `UNKNOWN`; where a value is needed (to publish, to set),
`value()` raises `EvalError` naming the signal.

## The compiled steps

`compile_routine` returns a `Compiled`:

| Field | What |
|---|---|
| `signals` | one dict per signal: name, `dir` (sub/pub), topic, type, field (resolved: `data` for `std_msgs`, empty for a whole pose), `stale`, `qos`, `value_type` |
| `variables` | the header's, plus each pose a `read_pose` writes (declared by being written) |
| `steps` | the flat list that runs: `kind` move / tool / logic, and for logic `op` (`WAIT`, `WAIT_UNTIL`, `SET`, `PUBLISH`, `END`, `FAIL`, `READ_POSE`, `JUMP`, `NONE`), `condition`, `seconds`, `has_timeout`, `names`, `exprs`, `jump_to`, `text`, `label`, `depth` |
| `header_problems` | what is wrong outside the steps |
| `step_problems` | `(index into steps, reason)` |
| `one_to_one` | whether `steps[i]` is the file's `points[i]` (false once a block was flattened) |

Blocks become jumps. `wait_until` with `on_timeout`:

```
i    WAIT_UNTIL cond, timeout -> i+2
i+1  JUMP -> after
i+2  ...the on_timeout steps (depth + 1)...
after
```

`home` compiles to a move to the joints given as `home` (`routine_manager`'s
`home_position`). Values in `set`/`publish` follow the README's rule: for a
string target a YAML string is literal text; otherwise it is an expression;
`{expr: ...}` is always one. Everything travels as expression text
(`literal()` turns a YAML value into one), and the runner parses it again.

## What later stages bring

The plan's later stages (`if`, `while`, subroutines, computed points,
`move_by`, `watch`, `stop_when`, `capture`, `pause`) are **recognised and
refused** with the stage that brings them (`LATER_STEPS`, `LATER_POINT_KEYS`,
`LATER_HEADER`), so a routine written ahead of the code says so at load.

## Tests

`test/test_expr.py` holds the README's grammar, types, the unknown-value table
and the functions; `test/test_program.py` the compiler on the README's
example and on every refusal. Real message types (`std_msgs`, `sensor_msgs`,
`geometry_msgs`) are read, so the tests need a sourced ROS 2.
