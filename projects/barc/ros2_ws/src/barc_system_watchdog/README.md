# barc_system_watchdog

The node that watches the other nodes and bridges the arm's own safety. It
judges heartbeats, joint travel and the arm's reported faults, publishes
`/active_alarms` and `/link_ok`, raises the worst alarm to `mode_manager`, and
orders the arm's emergency stop and drives through `arm_control`.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_system_watchdog/system_watchdog_node.py` | The map of the node: header, wiring, `main` |
| `barc_system_watchdog/alarm_rules.py` | Pure rules: fault, joint travel and node state to an alarm |
| `barc_system_watchdog/seams.py` | Simulated button and faults, and who drives them |
| `barc_system_watchdog/readings.py` | What is stored from nodes and arm, and forgetting it |
| `barc_system_watchdog/arm_bridge.py` | Orders to the arm: stop, drives, power cut |
| `barc_system_watchdog/judging.py` | The periodic check and `/link_ok` |
| `barc_system_watchdog/notices.py` | Announced restarts and on-demand stops |
| `barc_system_watchdog/alarms.py` | `/active_alarms` and raising to `mode_manager` |
| `launch/system_watchdog.launch.py` | Launch file (`startup_grace`, `simulated_estop_button`) |
| `test/` | Tests of the node, of `alarm_rules.py` and the flake8 check |

The tests are `test_arm_estop.py`, `test_on_demand.py`, `test_restart_window.py`,
`test_session_fault.py`, `test_alarm_rules.py` and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_system_watchdog
```

## Documentation

- [English](../../../../../docs/en/packages/barc_system_watchdog.md)
- [Spanish](../../../../../docs/es/packages/barc_system_watchdog.md)
