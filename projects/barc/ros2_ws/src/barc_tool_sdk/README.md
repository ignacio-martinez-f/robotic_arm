# barc_tool_sdk

BARC's side of an external tool's node, written once, in Python and C++ with
the same names: a tool's programmer subclasses `BarcTool`, registers one method
per action of the tool's sheet, and ends `main()` with `run()`. The SDK serves
the action `~/execute`, publishes the latched state `~/state`, follows the stop
on `/system_state`, and reads the parameters `simulated` and `tool`. It also
holds the generator (`new_tool`) and the checker (`check`) of a tool.

## Files

| Path | What it holds |
|------|---------------|
| `barc_tool_sdk/barc_tool.py`, `barc_tool_sdk/__init__.py` | Python: `BarcTool`, `Goal`, `ToolError`, `run` |
| `include/barc_tool_sdk/barc_tool.hpp`, `src/barc_tool.cpp` | C++: `BarcTool`, `Goal`, `Result`, `Value`, `run<T>` |
| `barc_tool_sdk/sheet.py` | An external sheet's driver block and actions, read and checked |
| `barc_tool_sdk/processes.py` | The `start` entries brought up in order and down in reverse |
| `barc_tool_sdk/check.py`, `scripts/check` | The checker: `ros2 run barc_tool_sdk check SHEET` |
| `barc_tool_sdk/new_tool.py`, `scripts/new_tool` | The generator: `ros2 run barc_tool_sdk new_tool NAME` |
| `NEW_TOOL_NODE.md` | A pointer to the guide |
| `CMakeLists.txt`, `package.xml` | Build and tests |
| `test/` | `test_python_sdk.py`, `test_new_tool.py`, `test_sheet.py`, `test_flake8.py` |

## Tests

```
colcon test --packages-select barc_tool_sdk
```

## Documentation

- [English](../../../../../docs/en/packages/barc_tool_sdk.md)
- [Spanish](../../../../../docs/es/packages/barc_tool_sdk.md)
