# Changelog

BARC's versions, newest first.

## How versions are numbered

`vX.Y.Z`, read against the interface:

- **X** — the complete program. `0` while it is being built; `1.0` is the
  first version with every menu finished, which is when tool management is
  done.
- **Y** — a feature: one menu of the interface (a tab of the ribbon) finished,
  or something of that size.
- **Z** — a sub-menu completed, an internal feature added, or a fix.

The version is the git tag (`git tag v0.3.2`); the interface shows it in
Help → About, read from the tree it runs from. The packages' `package.xml`
and `setup.py` carry the same number.

## [0.3.2] — 2026-10-18

The first numbered version. Everything before it is in the git history only;
this entry says what that history adds up to.

Menus finished (Y = 3): **Status**, **Motion**, **Routes**.
Sub-menus of Routes (Z = 2): **Library** and **Teach**.

### The system
- Application layer of ROS 2 Jazzy nodes: `mode_manager` (modes, virtual
  emergency stop, alarms), `system_watchdog`, `link_manager` (ports),
  `input_router` (the one door every order comes through), `motion_controller`
  (jog, goals and routes on MoveIt and Pilz), `route_manager` (route library
  and teaching session), `tool_manager` (tool library and TCP).
- Three ports to the arm: the simulator (Gazebo Harmonic + MoveIt), USB and
  WiFi (the real arm through the micro-ROS agent and `arm_control`).
- Terminal operation without interface: `barc_headless.sh`, `barc_cmd.sh`.

### Interface (`barc_gui`, Qt 5 with embedded RViz, Spanish and English)
- **Status**: mode, alarms, the port (open, close, choose simulator, USB or
  WiFi) and the arm's position.
- **Motion**: jog by steps in cartesian or joint space, work spaces and zero,
  the Goals box with saved points, the pad and its live map.
- **Routes → Library**: play, pause, resume and stop routes, progress by step,
  speed and acceleration, rehearsing step by step.
- **Routes → Teach**: teaching session with a draft that survives a stop,
  points numbered by place, PTP/LIN, speed, dwell and description per point,
  points joined into one movement (blend as a percentage, up to 45 %), tool
  steps, rehearsing, emergency-stop handling, saving to any folder.

### Pad
- Jog in mm and degrees from x0.25 to x10, combined translations and turns,
  braking on release, speed and space kept for the session.
- Profiles per mode (idle, teach, auto, estop, alarm) that reach what the
  menus already offer.

### Installation
- `projects/barc/scripts/install.sh`: checks the machine, installs what is missing
  after asking once, builds, and puts BARC in the desktop and the
  applications menu. Native on Ubuntu 24.04 and its derivatives; in an
  Ubuntu 24.04 distrobox elsewhere.

### Licenses
- Software under Apache-2.0, documentation and 3D models under CC BY 4.0
  (`NOTICE`).

### Next: 1.0
- The **Tool** menu: tool management from the interface.
