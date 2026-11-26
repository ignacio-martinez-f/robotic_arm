# barc_tool_examples

External tools for BARC, written with `barc_tool_sdk`, to copy from. The guide
is `barc_tool_sdk/NEW_TOOL_NODE.md`.

| Example | Way | Python | C++ |
|---|---|---|---|
| screwdriver that stops at a torque (simulated hardware) | from scratch | `scripts/screwdriver.py` → `screwdriver_py` | `src/screwdriver.cpp` → `screwdriver_cpp` |
| gripper on ros2_control's `parallel_gripper_controller` | adapter | *(to come)* | *(to come)* |

The screwdriver has no real hardware: it runs only with `simulated:=true`, and
without it says so with a fault instead of pretending to be ready.

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

`test/test_contract.py` plays BARC against both languages: the state, an
action with its results and progress, an unknown action, one at a time,
cancelling, the stop without BARC cancelling, and the node without its
hardware. The same tests on both are the proof that both SDKs keep one contract.
