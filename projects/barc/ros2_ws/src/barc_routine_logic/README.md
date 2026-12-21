# barc_routine_logic

The logic of routines, shared by the node that loads them (`routine_manager`)
and the node that runs them (`motion_controller`): the expression language, the
place of a signal's value inside its message, and the compiler that turns a
routine file into the flat list of steps that runs. It has no node and no
ROS 2 graph.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_routine_logic/program.py` | The entry: `compile_routine`, `uses_logic`, the order of a compilation |
| `barc_routine_logic/language.py` | The words of the routine file shared by the header and the steps |
| `barc_routine_logic/header.py` | Reading `signals:`, `variables:` and `subroutines:`; `forbidden_pub` |
| `barc_routine_logic/steps.py` | The steps: the flat list with its jumps |
| `barc_routine_logic/expr.py` | The expression language: parse, check, evaluate |
| `barc_routine_logic/fields.py` | Where a signal's value is inside its message; whole poses |
| `barc_routine_logic/show.py` | A value as text for whoever watches the routine run |
| `test/test_expr.py` | The expression language |
| `test/test_program.py` | The compiler |
| `test/test_show.py` | `show` |
| `test/test_flake8.py` | The flake8 check |

## Documentation

- [English](../../../../../docs/en/packages/barc_routine_logic.md)
- [Spanish](../../../../../docs/es/packages/barc_routine_logic.md)
