# BARC — roadmap

What is planned, and what is to be studied before deciding. Done work goes to
[`../../CHANGELOG.md`](../../CHANGELOG.md); this page is what is not done yet.

## To 1.0

- **The Tool menu** (the `Herramienta` tab). Done: the library of sheets, mounting
  with confirmation, the fitted tool's description, its channels and actions
  (see CHANGELOG, Unreleased). Left: the tool's model in the 3D view and in
  MoveIt's collisions, and how tool steps are taught and shown in the Routines
  tab with the new channels. With it every menu is finished, and that is 1.0.

## After 1.0: to study

Each of these is a decision, not a task: study it, then do it or write down
why not.

- **ros2_control for the real arm.** Today the simulator is driven by
  `gz_ros2_control` and the real arm by `barc_arm_control`, a
  FollowJointTrajectory server of our own that streams trajectory chunks to
  the firmware over micro-ROS. Most open arm stacks (AR4, UR, Franka, Kinova,
  PAROL6) write a ros2_control `SystemInterface` instead, so simulation and
  hardware share one path. The open question is whether streaming chunks over
  micro-ROS fits the read/write cycle of ros2_control; no arm combining the
  two was found. If it does not fit, the README says why.
- **A `barc_bringup` package.** The system is brought up by the scripts in
  `scripts/` (`launch_barc.sh`, `stop.sh`...), which is not usual but works and
  is documented. Study moving the orchestration to `ros2 launch` files (sim,
  real, headless) with the scripts as thin wrappers. Not required.
- **`arm_interfaces` → `barc_firmware_msgs`.** The one package without the
  prefix. Its name is compiled into the firmware's micro-ROS library, so it is
  renamed only together with a firmware rebuild.
- **The arm's firmware in this repo** (`projects/barc/firmware/`) once it
  exists, versioned beside `arm_interfaces`, the contract it implements.

## After 1.0: planned

- **Complex tools with a node of their own.** A tool whose logic is its own
  (a camera that finds parts, a screwdriver that controls torque, a tool
  changer) runs in its own ROS 2 node, and BARC talks to it through a fixed
  contract instead of driving pins: its actions asked as a ROS 2 action
  (name and parameters; feedback while it works; a result with success, a
  message and named values such as `torque: 1.2`), and its state on a latched
  topic. Its sheet says `driver: external` and which node; the Tool tab is
  built the same way, and tool_manager forwards the actions instead of
  running set/until. Results can be read by a routine.
- **Decisions in the routines.** The logic that coordinates arm and tool
  lives in the routine, not in the tool's sheet: a step that reads the
  result of a tool action (simple or external) and branches (`if`), repeats
  with a bound (`while` with a mandatory timeout or count), and combines
  conditions (`and`, `or`, `not`). Tool actions stay gestures: set, until,
  wait. See "Good use" in projects/barc/config/tools/README.md.

- **Closed loop in the firmware**: a PID per joint with the encoders, keeping
  the open-loop mode with braking by acceleration working.
- **Teaching**: CIRC points, and a button to try the draft before saving it.
- **The distrobox installation** tested end to end on a distribution that is
  not Ubuntu 24.04 (Debian, Fedora).
- **The arm's hardware in `docs/`**: bill of materials, PCB (under
  CERN-OHL, not CC BY) and wiring diagrams.
- **A container image** (Docker or devcontainer) and, if the documentation
  grows, a docs site.
