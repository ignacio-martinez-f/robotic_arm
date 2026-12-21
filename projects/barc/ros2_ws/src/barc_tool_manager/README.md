# barc_tool_manager

The node that holds the tool library (one YAML sheet per tool), knows which
tool is fitted on the arm, and runs what that tool does: its actions, its
outputs and inputs, the stop. It publishes the tool's working point as the
`end_efector -> tcp` static transform, and drives the tool either in simulation
or through the firmware (`/arm_tool_config`, `/arm_tool_outputs`,
`/arm_tool_status`). A tool with its own node (`driver: external`) is brought up
and down from here.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_tool_manager/tool_manager_node.py` | The map of the node: header, wiring, `main` |
| `barc_tool_manager/motion.py` | Pure: an output on its way, where it is over time |
| `barc_tool_manager/library.py` | The folder of sheets and the arm's ports |
| `barc_tool_manager/editing.py` | `~/edit_tool`: check, save, delete, save an action |
| `barc_tool_manager/fitting.py` | `~/set_tool`: fit, refit, remove; an external tool's node |
| `barc_tool_manager/tcp.py` | The TCP on `/tf_static` and the file `move_group` starts with |
| `barc_tool_manager/model_view.py` | The tool's 3D model, and its joints in Gazebo |
| `barc_tool_manager/channels.py` | Outputs and inputs of the fitted sheet; setting outputs |
| `barc_tool_manager/firmware_driver.py` | The firmware driver's ROS side |
| `barc_tool_manager/actions.py` | `~/command`: running an action, setting a channel |
| `barc_tool_manager/own_action.py` | What one press of "the tool" means |
| `barc_tool_manager/link.py` | Following `/link_state`: which driver |
| `barc_tool_manager/stop.py` | Following `/system_state`: the stop and the arm enabled |
| `barc_tool_manager/initial.py` | The sheet's `initial` action |
| `barc_tool_manager/messages.py` | `/tool_state` and `/tool_library` |
| `barc_tool_manager/tool_schema.py` | Pure: the sheet format and its checks |
| `barc_tool_manager/firmware.py` | Pure: a sheet as raw values, the firmware messages |
| `barc_tool_manager/external.py` | An external tool as this node drives it |
| `launch/tool_manager.launch.py` | Launch file (`library_dir`, `fitted_tool`, `use_sim_time`) |
| `test/` | Tests of the node, of `tool_schema.py` and `firmware.py`, and the flake8 check |

The tests are `test_external_tool.py`, `test_firmware_driver.py`,
`test_initial.py`, `test_toggle.py`, `test_tool_schema.py` and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_tool_manager
```

## Documentation

- [English](../../../../../docs/en/packages/barc_tool_manager.md)
- [Spanish](../../../../../docs/es/packages/barc_tool_manager.md)
