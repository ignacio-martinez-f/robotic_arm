# barc_tool_sdk

BARC's side of an external tool's node, written once, in **Python and C++**
with the same names: subclass `BarcTool`, register one method per action of
the tool's sheet, end `main()` with `run()`. The SDK serves the action
`~/execute` (`barc_interfaces/action/ToolAction`), publishes the latched state
`~/state` (`ExternalToolState`) every 0.5 s and at every change, listens to the
stop on `/system_state` (`goal.stopped`, `on_estop()`), and reads the
parameters `simulated` and `tool`. The rest of the node is the programmer's.

- The guide, for whoever writes a tool's node: [`NEW_TOOL_NODE.md`](NEW_TOOL_NODE.md)
  (in Spanish): adapter or driver from scratch, the template, the API, the
  rules, the package, how BARC starts it.
- The design from the sheet's side: `config/tools/README.md`, "External tools".
- Working examples, held to the contract by their tests: `barc_tool_examples`
  (a driver from scratch and an adapter to an existing ROS 2 driver).

Files:

```
barc_tool_sdk/barc_tool.py        Python: BarcTool, Goal, ToolError, run
include/barc_tool_sdk/barc_tool.hpp   C++: BarcTool, Goal, Result, Value, run<T>
src/barc_tool.cpp
barc_tool_sdk/sheet.py            an external sheet's driver block and actions, read and checked
                                  (tool_manager's validator uses it too)
barc_tool_sdk/processes.py        the `start` entries brought up in order and down in reverse,
                                  each in its own process group (BARC uses it too)
barc_tool_sdk/check.py            the checker: ros2 run barc_tool_sdk check SHEET ...
barc_tool_sdk/new_tool.py         the generator: ros2 run barc_tool_sdk new_tool NAME ...
scripts/new_tool                  its entry point
test/test_python_sdk.py           what the Python SDK asks of a tool and does with results
test/test_new_tool.py             what the generator writes, read
test/test_sheet.py                the sheet's checks, and the command each entry runs
```

`ros2 run barc_tool_sdk check SHEET [--real] [--action NAME[=VALUE]]
[--no-start] [--domain N] [--logs DIR]` starts a tool from its sheet as BARC
does, in a ROS domain of its own, and holds it to the contract and its sheet:
the state, the actions served, an unknown action, every action with its
results, the stop and a cancel, and everything brought down again. Tested on
the examples and on broken tools in `barc_tool_examples` (`test_check.py`).

`ros2 run barc_tool_sdk new_tool NAME [--lang python|cpp] [--adapter]
[--actions a,b] [--sheet FILE] [--dest DIR] [--no-sheet]` writes a tool's
package from a template, its actions from the sheet when there is one, and a
draft sheet in the library when there is not. That what it writes builds and
runs is tested in `barc_tool_examples` (`test_generated.py`).
