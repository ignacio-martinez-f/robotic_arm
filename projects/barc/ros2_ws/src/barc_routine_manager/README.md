# barc_routine_manager

The routine library. It stores, serves and edits routines (one YAML file each),
runs the teaching session and checks that a routine is for the tool fitted. It
never moves the arm and does not know whether a routine is running:
`motion_controller` loads a routine into memory before playing it.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_routine_manager/routine_manager_node.py` | The map of the node: header, wiring, `main` |
| `barc_routine_manager/routine.py` | A routine in memory and on disk: names, the file read, `work_zeros:` |
| `barc_routine_manager/library.py` | The library folder: location, scan, broken files, catalogue, atomic write, `~/list_routines`, `~/set_library_path` |
| `barc_routine_manager/joints.py` | `/joint_states` and the fresh reading a point is taught from |
| `barc_routine_manager/validation.py` | Whether a step of a routine will work: limits, coordinates, tool steps |
| `barc_routine_manager/loading.py` | `~/load_routine`: the routine as it runs, compiled logic included |
| `barc_routine_manager/editing.py` | `~/save_waypoint` and `~/edit_routine` |
| `barc_routine_manager/teaching.py` | The teaching session, its draft and cursor, `~/teach`, `/teach_state` |
| `barc_routine_manager/conversions.py` | YAML entry to `RoutineStep`, `WorkZero` and `RoutineSummary` |
| `barc_routine_manager/routine_tool.py` | The tool a routine is for: `/tool_library`, `/tool_state`, refusals, `OP_DECLARE_TOOL` |
| `barc_routine_manager/tool_ref.py` | Which tool a routine says it is for; moves its programmed poses from the flange to that TCP |
| `launch/routine_manager.launch.py` | Brings the node up with `library_path` |
| `test/` | Tests of the tool reference, tool values and work zeros, and the flake8 check |

The tests are `test_tool_ref.py`, `test_tool_values.py`, `test_work_zeros.py`
and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_routine_manager
```

## Documentation

- [English](../../../../../docs/en/packages/barc_routine_manager.md)
- [Spanish](../../../../../docs/es/packages/barc_routine_manager.md)
