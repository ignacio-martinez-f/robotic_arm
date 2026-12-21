# BARC — roadmap

What is planned, and what is to be studied before deciding. Done work goes to
[`../../CHANGELOG.md`](../../CHANGELOG.md); this page is what is not done yet.

## Pending, asked for on 2026-11-24 (next session)

Independent of the Tool menu and of each other, so they can go in parallel
(each on a branch of its own off `tool-model`):

- ~~**The origin of the coordinate systems, and TCP vs flange.**~~ Done on
  branch `coord-frames` (2026-11-25): MPos is the flange (FCP) from the
  machine zero, WPos and BPos the TCP; mode_manager computes them
  (`/arm_position`) and publishes the spaces as TF frames; zeros may carry
  the TCP's orientation, be given as BPos numbers, or come with a routine
  (`work_zeros:`). Open: whether the work frame's Z should be the tool's
  approach axis (today the TCP's axes as they are: +x out of the tool).
- ~~**`reset_world` for any simulated world.**~~ Done on branch
  `reset-world` (2026-11-25): Gazebo's models but the arm and the file's
  static ones are removed and the file's objects created again, at rest;
  what was added while running is removed (the user's choice). Includes,
  `relative_to`, nested models; objects in `models/` (data folder and
  `barc_gazebo`). Not followed: a pose relative to a frame inside a model
  (`table::top`), `<placement_frame>`, and overrides inside an `<include>`
  other than name, pose and static (its plugins): that object is reported,
  or created as its own file has it.
- ~~**Home with the wrist bent.**~~ Done on branch `coord-frames`
  (2026-11-25): `home_position` and the SRDF `home` have joint_3 at -8° and joint_5 at +8° (tool level, TCP 30 mm under the TCP origin), the
  origins stay at the joint zeros. Was: the zero posture has joint_5 straight, a
  wrist singularity (joint_4 and joint_6 on one axis): the IK of a pose
  solved from it can come out with the wrist turned half a turn. Change the
  home posture's joint_5 (SRDF `home`, input_router's `home_position`, the
  HOME button) and re-measure what is derived from it (mode_manager's note
  next to `home_position`). The example routines' `ready` posture is the
  workaround until then. The real arm's encoder zero is not home and does
  not change.
- ~~**A new gamepad.**~~ Done (branch `gamepad`): the Xbox Wireless
  Controller over Bluetooth has its layout (`xbox_bt`), picked from the
  device. Left: the same pad over USB (`xpad`), not measured.

## The probe tower (`projects/probe_tower`, 2026-12-04)

The arm's physical calibration with a probe: a tower of three limit switches
(X, Y, Z) on an A3 template, touched by a tip held in the gripper. Built in
parallel with `routine-logic`, which gives routines the signals they need
(`stop_when`, `capture`, `watch`). A project of its own, outside BARC: it
meets BARC only through topics and the data folder. Done: `probe_tower` (the board's sketch,
the node in serial and simulated modes, tests; the tower in Gazebo,
world `probe_calibration.sdf`; the tool `ar4_gripper_tip`, the gripper
with its TCP at the tip's end, from `make_tip_tool`). The tower's CAD, its
generator and the template are in the owner's folder, outside the repo.
To do, in order:

- **Measured on the real parts** (`projects/probe_tower/REAL_MEASUREMENTS.md`, for
  the agent on arthos-IX with the owner, who flashes the board): the
  discs' faces at rest (the lever's preload), trip, release and
  overtravel, `active_level`, the tip's length (then `make_tip_tool
  --tip-mm`), the template's print.
- **The touch routines.** Done (2026-12-04, with `routine-logic` and
  `fix-cartesian-reach` merged into `probe`): the node records every
  capture against its disc's trip plane (`/routine_capture`, a CSV per
  run, `probe_touch_report`), and the routine `probe_tower_z` (Z's disc
  at C, double touch, `watch` on `/probe/ok`) ran in Gazebo. Left: X's and
  Y's discs (the tip horizontal at z 100 mm: reach to be tried), and I and D.
- **The corrections**: the fit that turns many touches (several postures
  and positions) into the arm's corrections (joint offsets, link lengths),
  after the slow touch's bias is known on the real probe.
- The sketch compiled in CI (`arduino-cli`, both boards), as the arm's
  firmware is.

## To 1.0

- **The Tool menu** (the `Herramienta` tab). Done: the library of sheets, mounting
  with confirmation, the fitted tool's description, its channels and actions;
  the planner working to the tool's TCP, with TOOL_CHANGE while move_group is
  relaunched; every routine saying its tool; the tool's 3D model in the view
  and in MoveIt's collisions (see CHANGELOG, Unreleased). Left, in this order:
  1. ~~the tool's model~~ done: the sheet's `model` and the outputs' `joint`,
     in the 3D view and in MoveIt's collisions (Gazebo: point 3);
  2. ~~arguments for tool actions~~ done: `arg` in the sheet, `value` in the
     routine step, a box in the Tool tab;
  3. **the tool in the simulator**, so that a routine made in simulation runs
     as it is on the real arm, in this order:
     - ~~the fitted tool in Gazebo~~ done: loaded with the arm, its joints
       driven by effort through a PID (the servo), tool_manager sending the
       positions at the sheet's speed and drawing where Gazebo has them;
     - ~~changing tools there~~ done: the arm is removed and spawned again
       with the new tool, where the old one was (2026-12-04; it used to come
       back at its zeros, with the wrist singular), and the world is kept;
     - ~~a world for the example~~ done: `cube_stacking.sdf`, three 20 mm
       cubes held by friction, `stack_cubes` / `unstack_cubes`, and
       Extras → Put the world back (`reset_world`);
     - for the same routine to run on the real arm, the cubes must be where
       the world says from the arm's base: a plate with marked places,
       measured once against the arm;
  4. ~~**tools with a node of their own**~~ done in 0.5.0 (branch `tool-external`): a tool
     whose logic is its own runs in its own ROS 2 node -- a driver written
     from scratch, or an adapter to a ROS 2 driver that already exists -- and
     BARC talks to it through a fixed contract instead of driving pins:
     - the contract, in `barc_interfaces`: the action `<node>/execute`
       (`ToolAction`: the action and its value; progress; success, message
       and named values) and the state `<node>/state` (`ExternalToolState`,
       latched, at least 2 Hz: ready, busy, its actions, live values, fault);
     - `barc_tool_sdk`, Python and C++: a base class that does all of BARC's
       side (the action server, the state, the stop, cancelling, the
       `simulated` parameter) so the programmer writes only the tool; a
       generator (`new_tool`, from scratch or `--adapter`) and a checker
       (`check`); examples: a screwdriver from scratch, and an adapter to
       ros2_control's `parallel_gripper_controller` on mock hardware;
     - the sheet: `driver: {type: external, node, start, ready_timeout}`,
       `actions` with `arg`, a mandatory `timeout` and their `results`, no
       outputs/inputs/streams; `start` lists what the tool needs running,
       in order -- each entry a node (`run`), a launch file (`launch`) or any
       program (`command`), with its args/params and how it tells it is
       `ready` -- and BARC brings them up when fitting (shown at the mount
       confirmation) and down in reverse when removing; what was already
       running it uses and leaves alone;
     - tool_manager forwards the actions and reads the state; the Tool tab
       shows the node's values and the progress; a tool is changed only in
       IDLE (done).
  With it every menu is finished. Before 1.0 is declared (the user's
  decision, 2026-11-26): ~~`/help` in the command consoles~~ (done); ~~the
  simulator's performance and the gripper's routines when it starts~~ (done
  on branch `sim-gripper`: the simulated servo's gains, the jaws as boxes,
  the toggle from where the outputs are; measurements in
  `ros2_ws/src/docs/en/packages/barc_gazebo.md`, "Performance"); and a full audit of
  the program in several aspects.

## After 1.0: to study

Each of these is a decision, not a task: study it, then do it or write down
why not.

- **What the cube world still costs at rest.** Measured on 2026-11-26
  (`docs/en/packages/barc_gazebo.md`, "Performance"): with nothing moving, `gz sim`
  takes 80 % of a core, and the two nodes on simulated time,
  `motion_controller` and `tool_manager`, 95 % and 89 %, because the 2 ms
  step puts `/clock` at 500 Hz (arm_world.sdf's 4 ms: about 55 and 45).
  Tried and left: the 4 ms step in the cube world (half of all that, but the
  grip let a cube go) and DART's `bullet` collision detector (worse: the
  real-time factor fell to 0.1 at times, and cubes were lost). To study:
  `/clock` at a lower rate than the physics (a relay, or a bridge option, if
  the nodes can live with it); primitives for the arm's links in Gazebo only
  (their meshes have 59 000 triangles, and the base sits on the ground plane
  all the time), not measured yet.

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
- **Telling tools apart by hardware.** BARC takes the operator's word for
  which tool is on the arm (the mount confirmation). A tool reporting its own
  identity to the firmware is a project of its own, tied to each tool's
  design; if it ever exists, it only replaces where "the tool fitted" comes
  from, and the checks of the routines stay as they are.
- ~~**The arm's firmware in this repo**~~ planned (2026-11-29):
  `projects/barc/firmware/`, versioned beside `arm_interfaces`, the contract
  it implements ([`firmware/PLAN.md`](firmware/PLAN.md)).

## After 1.0: planned

- **The tool as a model of its own in the simulator, on a detachable joint.**
  Today a tool change in Gazebo removes the arm and spawns it again with the
  new tool built into it. Closer to a real tool changer: each tool a model of
  its own in the world, with its own controller manager (gz_ros2_control in
  its own namespace), held to the flange by Gazebo's DetachableJoint plugin
  and let go on a change, so a tool can be left in a rack and picked up from
  it. The arm is never spawned again and keeps its posture. The price: two
  controller managers, namespaced topics for the tool's controllers, and the
  physics of attaching and detaching. Worth it with a tool station.

- ~~**Complex tools with a node of their own.**~~ Moved to 1.0, point 4. A tool whose logic is its own
  (a camera that finds parts, a screwdriver that controls torque, a tool
  changer) runs in its own ROS 2 node, and BARC talks to it through a fixed
  contract instead of driving pins: its actions asked as a ROS 2 action
  (name and parameters; feedback while it works; a result with success, a
  message and named values such as `torque: 1.2`), and its state on a latched
  topic. Its sheet says `driver: external` and which node; the Tool tab is
  built the same way, and tool_manager forwards the actions instead of
  running set/until. Results can be read by a routine.
- ~~**Decisions in the routines.**~~ Done on branch `routine-logic`
  (2026-12-04), wider than written here: signals, variables, `if`,
  `while`, subroutines, `watch:`, guarded moves (see CHANGELOG, Unreleased,
  and `ROUTINE_LOGIC_PLAN.md`). Was: the logic that coordinates arm and tool
  lives in the routine, not in the tool's sheet: a step that reads the
  result of a tool action (simple or external) and branches (`if`), repeats
  with a bound (`while` with a mandatory timeout or count), and combines
  conditions (`and`, `or`, `not`). Tool actions stay gestures: set, until,
  wait. See "Good use" in projects/barc/config/tools/README.md.

- **Adapting a routine to another tool.** A copy of the routine with
  another `tool:`, checked again by MoveIt in one of two ways chosen by the
  operator: the same joint movements (the new tip lands elsewhere), or the
  same TCP positions (the points are solved again for the new tip; some may
  fall out of reach). Its tool steps are valid when the new tool has actions
  of the same names, which may do something else inside, so the copy carries
  a note of what changed -- the mode, the points moved and by how much, the
  actions it calls -- for the operator to read before running it. Needs the
  new tool fitted, at least in the simulator, for MoveIt to have its model.

- **The arm's firmware, both boards** (PCB-Central and PCB-Nodo), outside
  the road to 1.0 (the owner, 2026-11-27): planned in
  [`firmware/PLAN.md`](firmware/PLAN.md) (2026-11-29), each board with its
  own version. It takes in the drives' order (`arm_interfaces/Drives`,
  defined 2026-11-27: boot with the drives off, on and off as the host says,
  off with the stop and 3 s of silence, off after a stop until the rearm;
  BARC's side is done and tried in the simulator, and until the firmware
  does its part the arm cannot be enabled over USB or WiFi), the closed loop
  (a PID per joint, keeping the open-loop mode with braking by
  acceleration), and calibration as a mode of the same firmware.
- **Teaching**: CIRC points, and a button to try the draft before saving it.
- **Routines with logic, on the screen.** Today they are written in their
  file and the screen only shows them (the owner, 2026-12-04): teaching
  into one, editing its points by index and declaring its tool are
  refused. To come: re-teaching or retiming a point that is already there
  (points have names, so they can be found inside any block), then
  inserting `if`/`while`/`wait_until`/`publish` around the cursor.
- **The probe, with its routine.** `barc_signal_examples`'
  `probe_example.yaml` reads `/probe/z` and says `tool: none` until the
  probe has a tool sheet; the probe itself is `projects/probe_tower`,
  outside BARC, which now has its tool (`ar4_gripper_tip`) and a touch routine
  tried in Gazebo (`barc_data/routines/probe_tower_z.yaml`). Left: on the
  real arm.
- **The serial bridge on a board.** `serial_bridge.ino` (Arduino Uno,
  ESP32-S3) was only syntax-checked: compile it, load it and try the
  dead-man example with a real button.
- **Routine logic, still "(to come)" in the format**: lists, and running
  another whole routine with `call: {routine: name}`.
- **The distrobox installation** tested end to end on a distribution that is
  not Ubuntu 24.04 (Debian, Fedora).
- **The arm's hardware in `docs/`**: bill of materials, PCB (under
  the same noncommercial terms) and wiring diagrams.
- **A container image** (Docker or devcontainer) and, if the documentation
  grows, a docs site.
