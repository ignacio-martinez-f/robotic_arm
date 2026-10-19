# BARC — roadmap

What is planned, and what is to be studied before deciding. Done work goes to
[`../../CHANGELOG.md`](../../CHANGELOG.md); this page is what is not done yet.

## To 1.0

- **The Tool menu** (the `Herramienta` tab). Done: the library of sheets, mounting
  with confirmation, the fitted tool's description, its channels and actions
  (see CHANGELOG, Unreleased). Left: the tool's model in the 3D view and in
  MoveIt's collisions, and how tool steps are taught and shown in the Routes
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

- **Closed loop in the firmware**: a PID per joint with the encoders, keeping
  the open-loop mode with braking by acceleration working.
- **Teaching**: CIRC points, and a button to try the draft before saving it.
- **The distrobox installation** tested end to end on a distribution that is
  not Ubuntu 24.04 (Debian, Fedora).
- **The arm's hardware in `docs/`**: bill of materials, PCB (under
  CERN-OHL, not CC BY) and wiring diagrams.
- **A container image** (Docker or devcontainer) and, if the documentation
  grows, a docs site.
