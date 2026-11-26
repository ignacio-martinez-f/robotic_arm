# barc_tool_examples

External tools for BARC, written with `barc_tool_sdk`, to copy from. The guide
is `barc_tool_sdk/NEW_TOOL_NODE.md`.

| Example | Way | Python | C++ |
|---|---|---|---|
| screwdriver that stops at a torque (simulated hardware) | from scratch | `scripts/screwdriver.py` → `screwdriver_py` | `src/screwdriver.cpp` → `screwdriver_cpp` |
| gripper on ros2_control's `parallel_gripper_controller` (mock hardware) | adapter | `scripts/gripper_adapter.py` → `gripper_adapter_py` | `src/gripper_adapter.cpp` → `gripper_adapter_cpp` |

The screwdriver has no real hardware: it runs only with `simulated:=true`, and
without it says so with a fault instead of pretending to be ready.

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

The gripper's adapter needs its driver: `gripper_driver/gripper_driver.launch.py`
stands for a maker's ROS 2 driver -- ros2_control with
`parallel_gripper_controller` on mock hardware, all of it under the
namespace `example_gripper` so that its `joint_states`, `robot_description`
and tf never mix with the arm's.

```bash
ros2 launch barc_tool_examples gripper_driver.launch.py
ros2 run barc_tool_examples gripper_adapter_py
ros2 action send_goal /gripper_adapter/execute barc_interfaces/action/ToolAction   "{action: close_to, has_value: true, value: 30}"
```

Their sheets are in `sheets/`: `example_screwdriver.yaml` (one entry, the
node) and `example_gripper.yaml` (two: the driver's launch file, then the
adapter). `check` starts them from there:

```bash
ros2 run barc_tool_sdk check $(ros2 pkg prefix barc_tool_examples)/share/barc_tool_examples/sheets/example_screwdriver.yaml
```

`test/test_contract.py` plays BARC against both languages: the state, an
action with its results and progress, an unknown action, one at a time,
cancelling, the stop without BARC cancelling, and the node without its
hardware; and for the adapter, that it waits for its driver, drives the
gripper through it, and notices the driver gone. `test/test_generated.py`
builds the four kinds of package `new_tool` writes (Python and C++, from
scratch and adapter) in a workspace of their own and starts each node.
`test/test_check.py` runs `check` on both sheets in both languages, and on a
sheet asking for an action the node does not serve and a node that never
comes. The same tests on both are
the proof that both SDKs keep one contract.
