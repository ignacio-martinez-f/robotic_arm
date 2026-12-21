# barc_link_manager

The node that knows which port the arm is reached through (the simulator, USB or
WiFi) and in what phase that is. It publishes `/link_state`, latched, and is the
only node that starts and stops a port's stack: Gazebo, or the micro-ROS agent
and its companions. It also restarts the clock nodes on the port's clock and
walks the reconnection ladder when a link is lost.

```
ros2 launch barc_link_manager link_manager.launch.py initial_port:=sim
```

## Files

| Path | Responsibility |
|------|----------------|
| `barc_link_manager/link_manager_node.py` | The map of the node: header, wiring, the tick, `main` |
| `barc_link_manager/readings.py` | `/link_ok`, `/system_state` and heartbeats heard |
| `barc_link_manager/reporting.py` | `/link_state`, the heartbeat state, refusals in the event log |
| `barc_link_manager/rescan.py` | What each port offers, and `~/rescan` |
| `barc_link_manager/clock_restart.py` | The clock restart's protocol with `restart_clock_nodes.sh` |
| `barc_link_manager/opening.py` | `~/set_port`, the initial port, adopting a stack found up |
| `barc_link_manager/closing.py` | `~/disconnect` and the `DISCONNECTING` phase |
| `barc_link_manager/bringup.py` | `CONNECTING`: the steps, and a start that fails |
| `barc_link_manager/connected.py` | `CONNECTED`: the fitted tool for the planner, `~/reset_world` |
| `barc_link_manager/ladder.py` | `LINK_LOST` and `FAILED`: the reconnection ladder |
| `barc_link_manager/processes.py` | A stack's processes seen from outside ROS |
| `barc_link_manager/stack_sim.py` | The simulator port, its worlds, `reset_world` |
| `barc_link_manager/stack_arm.py` | What USB and WiFi share: agent and wall-clock stack |
| `barc_link_manager/stack_usb.py` | The USB port: serial devices and chips |
| `barc_link_manager/stack_wifi.py` | The WiFi port: the arm's network |
| `barc_link_manager/world_file.py` | Reading the objects of a world file (no ROS) |
| `launch/link_manager.launch.py` | The node alone (`initial_port`, `initial_option`) |
| `launch/real_stack.launch.py` | `robot_state_publisher`, `move_group`, `arm_control` of the real stack |
| `launch/sim_move_group.launch.py` | `move_group` alone, for the simulator's stack |
| `test/` | `test_world_objects.py` and the flake8 check |

## Tests

```
colcon test --packages-select barc_link_manager
```

## Documentation

- [English](../../../../../docs/en/packages/barc_link_manager.md)
- [Spanish](../../../../../docs/es/packages/barc_link_manager.md)
