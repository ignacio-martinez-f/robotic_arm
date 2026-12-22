> Spanish version: [../../es/barc/not_done.md](../../es/barc/not_done.md)
> Both files have the same structure; change them together.

# What BARC does not do

This page lists what the program does not do today and matters to a reader.
Each item is a fact about the current program, not a promise. The page of the
area says what the program does.

## Operation

- The Motion tab has no arc goal. PTP and LIN work; the CIRC option and its
  fields are disabled. See [barc_gui](../packages/barc_gui.md).
- The Xbox pad over USB (driver `xpad`) has no layout. It is handled by the
  default `glap` layout. The Bluetooth Xbox pad has its own. See
  [barc_gamepad_driver](../packages/barc_gamepad_driver.md).
- BARC cannot tell which tool is on the arm. It takes the operator's word at
  the mount confirmation. See [tools.md](tools.md).

## Routines

- The screen does not edit a routine that has logic steps. Teaching into it,
  editing its points by index and declaring its tool are refused; such a
  routine is written in its file. See [routines_guide.md](routines_guide.md).
- The language has no lists, no `elif`, no subroutines held in another file and
  no step that runs another whole routine (`call: {routine: name}`).
- There is no way to adapt a routine to another tool. A copy with a different
  `tool:` is not re-checked against the new tool's tip.

## Tools

- An action cannot close a loop between a sensor and the arm's motion (force
  control, following what a camera sees). Actions are discrete steps.
- Nothing processes a stream. The Tool tab shows that it is there.
- Sensors on a bus (I2C, SPI, UART) have no driver in the firmware.
- Tools are not changed automatically. One tool is mounted at a time.

See [tools.md](tools.md).

## Real arm and firmware

- The real arm is not driven through ros2_control. `barc_arm_control` is a
  `FollowJointTrajectory` server of its own that streams trajectory chunks to
  the firmware; the simulator uses `gz_ros2_control`, so the two sides take
  different paths. See [architecture.md](architecture.md) and
  [barc_arm_control](../packages/barc_arm_control.md).
- The probe tower's touches are recorded and summed up, but nothing fits them
  into corrections of the arm. The only touch routine is `probe_tower_z`. The
  study the tower was built for is paused, not finished. See
  [probe tower](../probe_tower.md).
- The limit stored in the board for J2's acceleration is 0.25 rad/s^2, left by
  the calibration of 2026-12-09
  ([the record](../../../projects/barc/firmware/calibration/2026-12-08.md)).
  The arm works with 0.35 rad/s^2, the planner's figure: the board's is still
  to be set to it, from its console.
- When `arm_control` is started again while the board keeps running with
  drivers on, a first "drives off" (DISABLE) is ignored by the firmware: it goes
  out with the `seq` 0 the node starts from, below the last one the board took.
  The drivers stay on, and `/arm_readiness` shows them on while BARC says
  DISABLED. ENABLE and then DISABLE clear it. See
  [barc_arm_control](../packages/barc_arm_control.md), *Known limits*.

## Simulator

- A tool change in Gazebo removes the arm and spawns it again with the new tool
  built into it. Tools are not separate models held by a detachable joint, so
  there is no rack to leave a tool in. See
  [barc_gazebo](../packages/barc_gazebo.md).
- `reset_world` does not follow a pose relative to a frame inside a model
  (`table::top`), `<placement_frame>`, or overrides inside an `<include>` other
  than name, pose and static. That object is reported or created as its own file
  has it.
- At rest the simulator costs about 80 % of a core for `gz sim` and 87 to 95 %
  for each node on simulated time, because `/clock` runs at the physics rate
  (500 Hz with the 2 ms step). `/clock` is not published at a lower rate than
  the physics.
- When the planner is relaunched to take the fitted tool, `move_group` sometimes
  dies on the way up (exit code -11). The planner then does not answer within
  60 s and the layer goes to ALARM saying that the planner did not take the
  fitted tool. Stopping the stack and starting it again clears it. It was seen
  in one start out of three on a new data folder with a tool already fitted.

## Installation

- There is no container image (Docker or devcontainer).
- The system is started by the scripts in `scripts/`. There is no
  `barc_bringup` package with `ros2 launch` files. See
  [getting_started.md](getting_started.md) and [scripts.md](scripts.md).
