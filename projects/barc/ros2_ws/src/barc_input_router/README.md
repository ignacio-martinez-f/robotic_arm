# barc_input_router

The door every operator command comes through. A GUI, a gamepad, a touch panel
or a script asks here, by action name, through the `~/ui_action` service, and
the node turns the request into calls on `mode_manager`, `motion_controller`,
`routine_manager`, `tool_manager`, `link_manager` and the others. It arbitrates
jogging between peripherals and refuses at the door what the mode, the port or
the link already rule out. It never moves the arm itself.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_input_router/input_router_node.py` | The map of the node: header, wiring, `main` |
| `barc_input_router/arguments.py` | Pure parsing of the operator's argument strings |
| `barc_input_router/readings.py` | What is stored from the system's topics |
| `barc_input_router/door.py` | `~/ui_action`, dispatch by name, refusals, service calls |
| `barc_input_router/jog.py` | Jogging, arbitration between peripherals, step size |
| `barc_input_router/estop.py` | The stop and the alarms |
| `barc_input_router/work_spaces.py` | Work spaces, zeros and reference frames |
| `barc_input_router/routines.py` | Pad teaching, stored routines, playback |
| `barc_input_router/goals.py` | One joint, HOME, a taught point, a point as numbers |
| `barc_input_router/drives.py` | Power-on protocol, drivers, encoder zero, control mode, DISABLE |
| `barc_input_router/teach_session.py` | The teaching session on the routine draft |
| `barc_input_router/tool.py` | The tool by hand and the tool library |
| `barc_input_router/port.py` | Open, close, rescan the port; reset the world |
| `barc_input_router/commands.py` | Loads and formats the command catalogue (also run by `barc_cmd.sh`) |
| `config/commands.yaml` | The command catalogue every console's help reads |
| `launch/input_router.launch.py` | Launch file for the router alone |
| `test/` | Tests of the node and of the catalogue, and the flake8 check |

The tests are `test_arguments.py`, `test_commands.py`, `test_disable.py`,
`test_door_refusals.py`, `test_rearm_by_hand.py` and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_input_router
```

## Documentation

- [English](../../../../../docs/en/packages/barc_input_router.md)
- [Spanish](../../../../../docs/es/packages/barc_input_router.md)
