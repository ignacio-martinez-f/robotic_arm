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
test/test_python_sdk.py           what the Python SDK asks of a tool and does with results
```
