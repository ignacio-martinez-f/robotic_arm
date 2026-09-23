# tool_manager

What tool is fitted, where its TCP is, and what it can be asked to do.

A tool is **not an accessory**. It sets the working point every route was taught
against, and its mass and centre of mass feed the torque budget that decides how
much the arm can carry. Changing tools changes both.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/tool_state` | `barc_interfaces/ToolState` | **Latched**, plus a 2 s heartbeat. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/tf_static` `end_efector -> tcp` | `tf2_msgs/TFMessage` | **Latched.** Sent at startup and on every change of tool. See below. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/command` | `barc_interfaces/ToolCommand` | Run one of the fitted tool's actions. |
| `~/set_tool` | `barc_interfaces/SetTool` | Fit a tool, or remove the one fitted. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_file` | set by the launch file | Where `tools.yaml` is. See below. |
| `fitted_tool` | `""` | Fitted at startup; empty for a bare flange. |
| `flange_frame` | `end_efector` | Where the tool bolts on. |
| `tcp_frame` | `tcp` | The frame this node publishes. |
| `use_sim_time` | `false` | The port's clock, set by `restart_clock_nodes.sh` on each connection. See *The clock and the TCP*. |

`launch_barc.sh` starts this node with `fitted_tool:=ar4_gripper` unless
you pass `--sin-herramienta`, so on a normal start a bare flange is something
you ask for rather than what you get. `restart_app.sh` runs the same command,
but only for a `tool_manager` that was already up: it notes what was running
before it kills anything and puts back exactly that (`restart_app.sh:46` and
`:80`). Restarting the application layer therefore gives you the tool you had,
not the tool the launcher would have fitted — if you started without one, you
still have none afterwards.

## Where the library lives

`tools.yaml` is configuration of a particular arm, not code, so it sits beside
the routes in the project's out-of-git external tree — the one
`scripts/barc/bootstrap.sh` creates next to the repo. `tool_manager.launch.py` fills
`library_file` with `external_path("barc", "tools.yaml")`, which is the
same answer `route_manager` gets for its routes and for the same reason: one
derivation, in `barc.rutas`, so the two cannot drift apart.

Run bare, with no parameter, the node falls back to `$ARM_TOOL_LIBRARY` and then
to the literal `~/tesis_robotic_arm/robotic_arm_external/barc/tools.yaml`,
which is only correct on a machine laid out that way.

A **starter library is written on first run** if the file is not there, parent
directories included, and the log says where it went:

```
wrote a starter tool library at /home/…/robotic_arm_external/barc/tools.yaml
```

Seeding it rather than starting empty means the node is usable on a machine
where nobody has authored a tool yet, and the file that appears is an example of
the format. If the write fails — a read-only path, most likely — the node runs
on the built-in copy of that same starter library, so `ar4_gripper` is still
fittable and the TCP still goes out. The failure is a log line rather than a
stop, which is worth knowing: what it looks like from outside is a tool library
nobody can edit, because there is no file to edit.

## The library

```yaml
tools:
  ar4_gripper:
    description: AR4 servo gripper, TD-8120MG
    tcp_offset: [0.100, 0.0, 0.0]      # [m] from the flange
    tcp_rotation_rpy: [0.0, 0.0, 0.0]  # [rad]
    mass: 0.076                        # [kg]
    com_offset: 0.015                  # [m] from the flange
    actions:
      open:  {duration: 0.6, description: servo to 55 deg}
      close: {duration: 0.6, description: servo to 0 deg}
  probe:
    tcp_offset: [0.060, 0.0, 0.0]
    mass: 0.030
    actions: {}                        # read, not commanded
```

`mass` and `com_offset` are not decoration: the tool hangs at the end of the
longest lever the arm has, so they are part of what the wrist has to hold. A
tool declared lighter than it is makes every torque figure the system reports
optimistic.

They must agree with the figures the arm was sized with, which live outside this
package in the project's sizing study. If the two drift apart, the simulated arm
and the sized arm stop being the same machine.

A tool with **no actions** is legitimate: a probe is read, not commanded, and
its reading publishes on its own topic.

## The TCP is a static transform, sent again when the tool changes

`end_efector -> tcp` goes out on `/tf_static` **once at startup and once per
change of tool** — every fit, every removal — and at no other time (D16 in the
link protocol note). Static transforms hold for all time, so the stamp does not
matter, and `/tf_static` is latched, so anyone who starts listening later gets
the current TCP without waiting for anything.

It used to be a dynamic transform on a 20 Hz timer stamped with this node's
clock, and that was the fault: this node changes clock on every connection
(`link_manager` restarts it with the port's clock), so every buffer that
outlived the change — `move_group`, RViz, the GUI — held `tcp` on two timelines.
The result was `TF_OLD_DATA` for `tcp` for the whole session, about 160 log
lines a second, and a `tcp` frame the planner and RViz placed wrong (E-07 of
the selector audit).

The timer was there because a static TCP "never moved when the tool changed".
**That was not tf2**, which replaces a static transform with the next one for
the same child. It is rclpy's `StaticTransformBroadcaster` in Jazzy: it only
appends a `child_frame_id` it has not seen before and otherwise republishes the
**first** message it got for that child, so sending a new `TransformStamped`
for `tcp` changes nothing. The node therefore keeps one message for its whole
life and rewrites it in place before each send; the broadcaster holds that same
object, so what it republishes is always the tool fitted now. Build a fresh
message per send and you are back to a TCP that never moves.

Going through TF rather than baking the tool into the URDF is what makes it
swappable at runtime: jogging in the tool frame and tool-relative goals both
resolve through TF, so a different tool changes where they point with no code
change. **With no tool the TCP sits on the flange**, so the frame always exists
and nothing downstream has to special-case a bare arm.

## The clock and the TCP

This node runs on the port's clock: it is one of the two nodes `link_manager`
restarts after connecting (`restart_clock_nodes.sh`), simulated time for SIM
and wall time otherwise. What still reads that clock here is the simulated
driver — `wait_for_completion` sleeps the action's `duration` on it — and the
stamps of `/tool_state` and `/ui/event_log`.

**The TCP no longer does.** While it went out on `/tf` it had to share a
timeline with `robot_state_publisher`, because a lookup of `base_link -> tcp`
composes those links with this one and TF cares that the stamps line up. On the
wrong clock the chain stopped resolving:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

and on a clock that changed under a running buffer it went stale instead (see
above). A static transform holds for all time, so neither can happen to `tcp`
now. The rule that stays: **a node here that publishes a dynamic transform
inherits the port's clock for it**; a static one does not.

**Nothing in the system asks for `tcp` by name today.** `mode_manager` and
`barc_gui` declare a `tcp_frame` parameter that still defaults to
`end_efector`, and `mode_manager`'s `available_frames` — the list the
operator's reference frame toggles through — is `base_link` and `end_efector`.
So the frame this node adds is the one the design is built on and the one
nothing has switched over to yet: a tool-frame jog, a route point with
`work_frame: tcp`, `tcp` added to `available_frames`. The check is one command
against a running simulator:

```
ros2 run tf2_ros tf2_echo base_link tcp
```

## What it does not do

**It never moves the arm and never decides when to act.** `motion_controller`
calls it between motion segments, because the arm has to be still to close a
gripper on something.

**It does not read sensors.** Those publish on their own topics in the usual ROS
way and whoever needs them subscribes. Funnelling telemetry through here would
turn a device manager into a data logger.

**It does not validate actions stored in routes.** A route can hold `close` for
a tool that is not fitted yet; the refusal happens when the action runs, which is
when the answer is actually true.

## Declaration is separate from driving

This node knows what a tool **is** and what it **claims** to do. Actually doing
it belongs to a driver: simulated here, the microcontroller on the real arm.

That separation is what lets the library, the routes and the TCP be finished now
and the firmware arrive later without any of it changing. The simulated driver
is the `duration` in the library: `wait_for_completion` waits that long and
reports success. The real one waits for the tool to say it is done.

## If you are extending this

**To add a tool**: add an entry to the YAML. No code changes — the actions a
tool declares are its own vocabulary, and nothing upstream interprets them.

**To add an action to a tool**: add it under `actions`. A request for an action
the fitted tool does not declare fails with the list of the ones it does, rather
than doing nothing silently.

**To write a real driver**: replace the sleep in `_srv_command` with the call to
the hardware, and report what actually happened instead of assuming success.
Everything above that line stays as it is.

**To use the TCP from another node**: look up `flange_frame -> tcp_frame` in TF.
Do not read `tcp_offset` from `/tool_state` and apply it yourself; TF already
composes it with the arm's pose.
