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
| `show.py` | `show(value)`: a value as the operator reads it, and whether it is known (`/routine_values`) | `motion_controller` |
| `program.py` | `compile_routine`: the header (`signals:`, `variables:`, `subroutines:`) and the steps, checked and flattened into jumps; `uses_logic`; `forbidden_pub` | `routine_manager` (and `motion_controller` for `forbidden_pub`) |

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
| `variables` | the header's, plus each pose a `read_pose` writes (declared by being written), plus each subroutine's parameters and locals (`scope`: the subroutine, `param`) |
| `steps` | the flat list that runs: `kind` move / tool / logic, and for logic `op` (`WAIT`, `WAIT_UNTIL`, `SET`, `PUBLISH`, `END`, `FAIL`, `READ_POSE`, `JUMP`, `BRANCH`, `LOOP`, `CALL`, `RETURN`, `MOVE_BY`, `NONE`), `condition`, `seconds`, `has_timeout`, `names`, `exprs`, `jump_to`, `text`, `label`, `depth`, `scope` (the subroutine; '' the points), `motion` (`MOVE_BY`); a computed point is a move with `names`/`exprs` and 0 in their place in `src` |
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

`if`, `while`, `break`, `continue` and subroutines (stage 2):

```
i    BRANCH cond -> B          (jumps when cond is false or unknown)
     ...then (depth + 1)...
     JUMP -> after             (only with an else)
B    ...else (depth + 1)...
after

head LOOP cond, [max_passes] -> after   (out when false, or at max_passes:
     ...do (depth + 1)...                as a break, and the routine goes on)
     JUMP -> head              (break: JUMP -> after; continue: JUMP -> head)
after

     ...the points...
     JUMP -> len(steps)        (the end of the lap; only with subroutines)
s    ...the steps of s (depth 1, scope s)...
     RETURN                    (falling off its end)
```

The steps of a `watch` with steps come after the subroutines, each ending in a
`RETURN` ("(end of watch k)"); `Compiled.watches` says, for each watch, its
`when`, its action (`pause`, `stop`, `steps`), `resume_when`, `resume` and the
`entry` of its steps. A point or a `move_by` with `stop_when` carries it, and
its `capture`, in the step; `pause` is a `PAUSE` step.

`CALL` carries its arguments in `names`/`exprs` (worked out in the caller's
names), the variable that takes the result in `text`, and the subroutine's
first step in `jump_to`. Recursion, direct or through another subroutine, is
refused at load (`_check_recursion`), so the call stack is never deeper than
the number of subroutines. `break`/`continue` belong to the innermost `while`
of the same subroutine. Every number of a point may be an expression
(`_is_computed`); `at:` a pose variable; `move_by` a `MOVE_BY` step with
its amounts in `names`/`exprs`, the frame in `text`; `wait`, `timeout` and
`max_passes` an expression in `exprs[0]`.

`home` compiles to a move to the joints given as `home` (`routine_manager`'s
`home_position`). Values in `set`/`publish` follow the README's rule: for a
string target a YAML string is literal text; otherwise it is an expression;
`{expr: ...}` is always one. Everything travels as expression text
(`literal()` turns a YAML value into one), and the runner parses it again.

## What later stages bring

Stages 0 to 5 are built: nothing of the language is refused as "to come"
today (lists and `call: {routine: name}` stay "(to come)" in the
format). The tables (`LATER_STEPS`, `LATER_POINT_KEYS`, `LATER_HEADER`) stay, empty,
for what a later stage may bring: it is recognised and refused with the stage
that brings it (`LATER_STEPS`, `LATER_POINT_KEYS`,
`LATER_HEADER`), so a routine written ahead of the code says so at load.

## Tests

`test/test_expr.py` holds the README's grammar, types, the unknown-value table
and the functions; `test/test_program.py` the compiler on the README's
example and on every refusal. Real message types (`std_msgs`, `sensor_msgs`,
`geometry_msgs`) are read, so the tests need a sourced ROS 2.
