# Manual

The Spanish manual is in [`../es/`](../es/), file for file.

## BARC

- [getting_started.md](barc/getting_started.md): what BARC is, and how do I install it and run it for the first time?
- [dependencies.md](barc/dependencies.md): how do I install it by hand, and what does it depend on?
- [architecture.md](barc/architecture.md): how are the layers and nodes organised, and how do they talk?
- [routines_guide.md](barc/routines_guide.md): how do I write a routine, and what does the language allow?
- [terminal.md](barc/terminal.md): how do I run BARC with no screen, and which commands does it take?
- [scripts.md](barc/scripts.md): what does each script do, and how does the launcher behave?
- [tools.md](barc/tools.md): how do I describe a tool, and what can BARC drive?
- [base_correction.md](barc/base_correction.md): how do I tell BARC where this arm's base really is?
- [not_done.md](barc/not_done.md): what does BARC not do today?

## Packages

- [arm_interfaces.md](packages/arm_interfaces.md): what do the host and the arm's firmware say to each other?
- [barc_arm_control.md](packages/barc_arm_control.md): how does a trajectory reach the real arm?
- [barc_description.md](packages/barc_description.md): what is the arm's model, shared by simulator and real arm?
- [barc_gamepad_driver.md](packages/barc_gamepad_driver.md): what does each gamepad control do?
- [barc_gazebo.md](packages/barc_gazebo.md): how does the simulator work?
- [barc_gui.md](packages/barc_gui.md): what does the operator's window show and send?
- [barc_input_router.md](packages/barc_input_router.md): how does an operator command become a system action?
- [barc_interfaces.md](packages/barc_interfaces.md): which messages, services and actions do the nodes speak?
- [barc_link_manager.md](packages/barc_link_manager.md): which port is the arm reached through, and in what phase is it?
- [barc_mode_manager.md](packages/barc_mode_manager.md): what is the system doing, and what will it accept?
- [barc_motion_controller.md](packages/barc_motion_controller.md): who moves the arm, and how are routines played?
- [barc_moveit_config.md](packages/barc_moveit_config.md): how is MoveIt set up for the arm?
- [barc_routine_logic.md](packages/barc_routine_logic.md): how are expressions and logic steps parsed and compiled?
- [barc_routine_manager.md](packages/barc_routine_manager.md): how are routines stored, served and edited?
- [barc_signal_examples.md](packages/barc_signal_examples.md): which example producers of signals exist for routines?
- [barc_system_watchdog.md](packages/barc_system_watchdog.md): who watches the nodes and bridges the arm's emergency stop?
- [barc_tool_examples.md](packages/barc_tool_examples.md): which external tools can I copy from?
- [barc_tool_manager.md](packages/barc_tool_manager.md): who owns the tool library and the fitted tool?
- [barc_tool_sdk.md](packages/barc_tool_sdk.md): how do I write the node of an external tool?
- [barc_translator.md](packages/barc_translator.md): how are the system's messages translated?
- [barc_utils.md](packages/barc_utils.md): what do all the nodes share?

## Firmware

- [overview.md](firmware/overview.md): what runs on the arm's two boards, and how is it built and tested?
- [central.md](firmware/central.md): what does the PCB-Central firmware do?
- [node.md](firmware/node.md): what does the PCB-Nodo firmware do?
- [can_protocol.md](firmware/can_protocol.md): which frames pass between the two boards?
- [first_flash.md](firmware/first_flash.md): how do I flash the boards and calibrate the arm?

## Test bench

- [index.md](test_bench/index.md): what is the test bench?
- [firmware.md](test_bench/firmware.md): what do the test bench's two boards run?
- [ros.md](test_bench/ros.md): what is in the test bench's ROS 2 workspace?

## Probe tower

- [probe_tower.md](probe_tower.md): how does the probe tower calibrate the arm physically?

## MATLAB study

- [matlab_sizing.md](matlab_sizing.md): how were the motors, reducers and belts sized?

## Conventions and repository

- [conventions.md](conventions.md): which rules do code, comments and folders follow?
- [repository.md](repository.md): how do I clone the repository, or take one project alone?
