# barc_tool_examples

External tools for BARC, written with `barc_tool_sdk`, to copy from: a
screwdriver written from scratch and a gripper adapter to a ROS 2 driver that
already exists, each in Python and in C++. They are held to the contract by
their tests.

## Files

| Path | What it holds |
|------|---------------|
| `scripts/screwdriver.py`, `src/screwdriver.cpp` | The screwdriver (simulated hardware), from scratch |
| `scripts/gripper_adapter.py`, `src/gripper_adapter.cpp` | The gripper adapter to `parallel_gripper_controller` |
| `sheets/example_screwdriver.yaml`, `sheets/example_gripper.yaml` | Their tool sheets |
| `gripper_driver/` | The stand-in driver: launch file, controllers and URDF (ros2_control on mock hardware) |
| `CMakeLists.txt`, `package.xml` | Build, installation and tests |
| `test/` | `test_contract.py`, `test_generated.py`, `test_check.py`, `test_flake8.py` |

## Tests

```
colcon test --packages-select barc_tool_examples
```

## Documentation

- [English](../../../../../docs/en/packages/barc_tool_examples.md)
- [Spanish](../../../../../docs/es/packages/barc_tool_examples.md)
