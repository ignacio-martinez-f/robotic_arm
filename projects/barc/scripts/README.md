# projects/barc/scripts

The scripts that install, start, stop and repair BARC on a machine. Each one
carries a header that explains what it is for, how it is called and what it does
not do.

| File | What it is for |
|------|----------------|
| `install.sh` | Installs BARC on a machine in one command; skips what is already done. |
| `bootstrap.sh` | Creates the operator's data folder with the example routines. |
| `install_launcher.sh` | Writes the desktop entry (icon, "BARC" and "Stop BARC" actions). |
| `launch_barc.sh` | Starts the application layer and the peripherals asked for; never kills anything. |
| `barc_headless.sh` | Starts BARC with no interface, opens a port and waits for CONNECTED. |
| `barc_cmd.sh` | Gives orders to a running BARC, reads its state, opens the interface, switches the pad. |
| `stop.sh` | Brings the whole of BARC down and checks that nothing is left. |
| `restart_app.sh` | Restarts the application layer only (the interface's "Restart the layer"). |
| `restart_clock_nodes.sh` | Restarts `motion_controller` and `tool_manager` on the simulated or the wall clock. |
| `sim_stack.sh` | Raises, lowers and reports the simulator's stack (Gazebo and MoveIt). |
| `arm_stack.sh` | Raises, lowers and reports the real arm's stack (micro-ROS agent, MoveIt, `arm_control`). |
| `gazebo_gui.sh` | Opens Gazebo's own window on the running simulator. |
| `gamepad.sh` | Starts, stops and reports the pad while the rest runs. |
| `nodes_common.sh` | Sourced by the others: process patterns, log paths and shared functions. Never run. |
| `reset_p4.sh` | Firmware reset of last resort for the ESP32-P4. Nothing in BARC calls it. |

What each one does inside, the launcher's rules, the logs and the real arm's
stack: [../../../docs/en/barc/scripts.md](../../../docs/en/barc/scripts.md).

Running BARC from a terminal, with no screen, and every order it takes:
[../../../docs/en/barc/terminal.md](../../../docs/en/barc/terminal.md).
