# barc_mode_manager

The node that reports what the system is doing and decides what it will accept.
It publishes `/system_state` (the mode, the permission flags, the stop latch, the
standing alarm, the drives, the work spaces), serves the requests that change
that state, and publishes `/arm_position` and the work spaces as `/tf_static`
frames. It authorises, it never commands motion: `motion_controller` is the only
node that moves the arm.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_mode_manager/mode_manager_node.py` | The map of the node: header, wiring, `main` |
| `barc_mode_manager/names.py` | Names of modes and alarm causes for logs and status texts |
| `barc_mode_manager/mode.py` | The reported mode, the hold after a goal, what may start, `~/set_mode` |
| `barc_mode_manager/system_state.py` | Building and publishing `/system_state` |
| `barc_mode_manager/link.py` | NO_PORT and DISCONNECTED, `/link_ok`, `/link_state`, the banner text |
| `barc_mode_manager/tool_change.py` | TOOL_CHANGE: entering, leaving, its timeout alarm |
| `barc_mode_manager/alarms.py` | The standing alarm: raise, clear, withdraw a notice, drop the port's alarms |
| `barc_mode_manager/estop.py` | The stop latch: the button, `~/estop`, silent stops, `~/rearm` |
| `barc_mode_manager/drives.py` | `~/enable`, `~/disable`, `~/homed`, `~/set_driver`, arm readiness |
| `barc_mode_manager/work_spaces.py` | Reference frame, work spaces and zeros, `/tf_static` frames |
| `barc_mode_manager/position.py` | `/arm_position`: BPos, MPos, WPos |
| `launch/mode_manager.launch.py` | Brings the node up on its own (`require_link`) |
| `test/` | Tests of the node and the flake8 check |

The tests are `test_estop_qos.py`, `test_session_alarms.py`, `test_tool_change.py`,
`test_drives.py`, `test_drivers_by_hand.py` and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_mode_manager
```

## Documentation

- [English](../../../../../docs/en/packages/barc_mode_manager.md)
- [Spanish](../../../../../docs/es/packages/barc_mode_manager.md)
