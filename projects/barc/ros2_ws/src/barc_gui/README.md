# barc_gui

The operator window of BARC: a C++ and Qt5 program with RViz's own render panel
embedded as the 3D view. It is one more peripheral of the system: it sends its
orders through `input_router` (`ui_action`) and shows only what the other nodes
publish.

## Files

| Path | Responsibility |
|---|---|
| `src/main.cpp` | Starts rclcpp and Qt; ROS spins in its own thread. |
| `src/bridge*.cpp` | The only code that touches ROS: parameters, subscriptions, clients, the request queue, translations. |
| `src/window*.cpp` | The main window: menus, layout, commands, language, restart, closing. |
| `src/view.cpp` | The 3D view. |
| `src/status_logic.cpp` and the panels (`*_panel.cpp`) | The Status tab: mode, alarms, link, position, joints, drivers, control mode, nodes. |
| `src/motion_tab*.cpp`, `src/routines_tab*.cpp`, `src/teach_*.cpp`, `src/tool_tab*.cpp` | The Motion, Routines (with Teach) and Tool tabs. |
| `src/pad_map.cpp`, `src/pad_canvas.cpp` | The gamepad map. |
| `src/texts.cpp`, `src/translator.cpp` | The window's texts in Spanish and English. |
| `include/barc_gui/` | One header per source file, and `readings.hpp` with the digested readings. |
| `test/` | Five gtest executables. |
| `icons/` | The window icons. |

## Tests

```bash
colcon test --packages-select barc_gui
```

## Documentation

The manual is [docs/en/packages/barc_gui.md](../../../../../docs/en/packages/barc_gui.md)
([Spanish](../../../../../docs/es/packages/barc_gui.md)): files, threads, the
interfaces, the parameters and every control of the window.
