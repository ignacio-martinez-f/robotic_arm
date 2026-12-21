# barc_motion_controller

The only node that moves the arm. It turns goals, stored routines and jog steps
into trajectories for the arm's controller, owns the claim on the arm, reports
what the arm is doing on `/execution_state` and `/playback_state`, and holds or
stops it on request.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_motion_controller/motion_controller_node.py` | The map of the node: header, wiring, `main` |
| `barc_motion_controller/readings.py` | `/system_state`, `/joint_states` and the halt edge |
| `barc_motion_controller/activity.py` | The claim on the arm, authority, `/execution_state` |
| `barc_motion_controller/goals.py` | `MoveToPosition`: target to joints, plan, execute |
| `barc_motion_controller/approach.py` | A goal pose out of reach: why, or what gives way |
| `barc_motion_controller/kinematics.py` | Model, TF poses and frames, IK, FK, the wrist |
| `barc_motion_controller/routines.py` | `ExecuteRoutine`: laps, program counter, tools, dwells |
| `barc_motion_controller/routine_loading.py` | Fetching a routine, its zeros, its points as joints |
| `barc_motion_controller/logic_steps.py` | Signals, logic steps, watches, guards, `/routine_values` |
| `barc_motion_controller/runs.py` | A run of moves as one Pilz sequence; going on after a pause |
| `barc_motion_controller/execution.py` | The trajectory on the controller, the hold, the arm at rest |
| `barc_motion_controller/server_waits.py` | Giving up a wait whose server is gone or silent |
| `barc_motion_controller/playback.py` | Play, pause, stop and `/playback_state` |
| `barc_motion_controller/jog.py` | The jog stream: one step at a time, its refusals |
| `barc_motion_controller/jog_targets.py` | Joint targets of a jog step, and why one is refused |
| `barc_motion_controller/model_check.py` | Whether `move_group` plans for the fitted tool |
| `barc_motion_controller/logic.py` | Pure state machine of a routine's logic, no ROS |
| `barc_motion_controller/resume.py` | Pure geometry of going on after a pause, no ROS |
| `barc_motion_controller/signals.py` | A routine's signals: its topics while it runs |
| `launch/motion_controller.launch.py` | Launch file (frames, `use_sim_time`) |
| `test/` | Tests of the node and of the pure modules, and the flake8 check |

The tests are `test_flake8.py`, `test_jog_refusals.py`, `test_logic.py`,
`test_resume.py` and `test_signals.py`.

## Tests

```
colcon test --packages-select barc_motion_controller
```

## Documentation

- [English](../../../../../docs/en/packages/barc_motion_controller.md)
- [Spanish](../../../../../docs/es/packages/barc_motion_controller.md)
