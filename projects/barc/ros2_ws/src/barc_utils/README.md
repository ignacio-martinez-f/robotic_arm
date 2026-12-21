# barc_utils

The little that every node in this system does the same way: the heartbeat, a
line for the operator, the QoS profile of a state topic, where the repo and the
data folder are, how roll/pitch/yaw turn into a rotation, and the tool fitted
on the arm. It is a Python library with no node and no entry point; other
packages import its modules, so their paths and names do not change.

## Files

| File | Responsibility |
|------|----------------|
| `barc_utils/heartbeat.py` | `Heartbeat`: what "this node is alive" looks like on `/node_heartbeat`. |
| `barc_utils/eventlog.py` | `EventLogger`: a line for the operator on `/ui/event_log`, mirrored in the node's logger. |
| `barc_utils/qos.py` | `LATCHED`: the QoS profile of a state topic, for both ends. |
| `barc_utils/paths.py` | `repo_root`, `data_root`, `data_path`, `resolve`, `gz_resource_dirs`: where the repo, the data folder and Gazebo's resources are. |
| `barc_utils/link_env.py` | `load`: `projects/barc/config/link.env` (serial chips, the agent's UDP port and address, the arm's network). |
| `barc_utils/rotations.py` | Roll/pitch/yaw, quaternions and matrices in one convention. |
| `barc_utils/fitted.py` | The tool on the arm as files in the data folder: what `move_group` and the simulator are started with. |
| `barc_utils/base_correction.py` | The arm's base correction (`base_correction.yaml`): reads and checks it, gives the xacro arguments, the real arm's description and the event-log text. |
| `barc_utils/tool_model.py` | `ToolModel`: a tool's URDF, checked once and joined to the arm for the planner, the view and the simulator. |
| `test/` | Tests of the above, plus the flake8 check. |
| `setup.py`, `package.xml`, `resource/` | Package build; no entry points. |

## Documentation

- English: [docs/en/packages/barc_utils.md](../../../../../docs/en/packages/barc_utils.md)
- Spanish: [docs/es/packages/barc_utils.md](../../../../../docs/es/packages/barc_utils.md)
