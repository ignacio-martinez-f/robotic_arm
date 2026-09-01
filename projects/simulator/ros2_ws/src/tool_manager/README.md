# tool_manager

What tool is fitted, where its TCP is, and what it can be asked to do.

A tool is **not an accessory**. It sets the working point every route was taught
against, and its mass and centre of mass feed the torque budget that decides how
much the arm can carry. Changing tools changes both.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/tool_state` | `sim_interfaces/ToolState` | **Latched**, plus a 2 s heartbeat. |
| `/ui/event_log` | `sim_interfaces/EventLog` | |
| **TF** `end_efector -> tcp` | | At 20 Hz. See below: not a static transform. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/command` | `sim_interfaces/ToolCommand` | Run one of the fitted tool's actions. |
| `~/set_tool` | `sim_interfaces/SetTool` | Fit a tool, or remove the one fitted. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_file` | set by the launch file | Where `tools.yaml` is. See below. |
| `fitted_tool` | `""` | Fitted at startup; empty for a bare flange. |
| `flange_frame` | `end_efector` | Where the tool bolts on. |
| `tcp_frame` | `tcp` | The frame this node publishes. |
| `use_sim_time` | `true` | Set by the launch file and **not optional here**. See below. |

`launch_simulator.sh` starts this node with `fitted_tool:=ar4_gripper` unless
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
`scripts/bootstrap.sh` creates next to the repo. `tool_manager.launch.py` fills
`library_file` with `external_path("simulator", "tools.yaml")`, which is the
same answer `route_manager` gets for its routes and for the same reason: one
derivation, in `sim_common.rutas`, so the two cannot drift apart.

Run bare, with no parameter, the node falls back to `$ARM_TOOL_LIBRARY` and then
to the literal `~/tesis_robotic_arm/robotic_arm_external/simulator/tools.yaml`,
which is only correct on a machine laid out that way.

A **starter library is written on first run** if the file is not there, parent
directories included, and the log says where it went:

```
wrote a starter tool library at /home/…/robotic_arm_external/simulator/tools.yaml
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

## The TCP is a dynamic transform, not a static one

This looks like a static transform and is not. **tf2 treats static transforms as
immutable**: it keeps the first one it sees and later publications do not
replace it. A TCP published that way never moves when the tool changes — the
tool was fitted, swapped and removed while the frame stayed put.

A tool-dependent frame is dynamic by definition, so it goes out on a timer like
any other.

Going through TF rather than baking the tool into the URDF is what makes it
swappable at runtime: jogging in the tool frame and tool-relative goals both
resolve through TF, so a different tool changes where they point with no code
change. **With no tool the TCP sits on the flange**, so the frame always exists
and nothing downstream has to special-case a bare arm.

## Publishing TF is why this node keeps the simulator's clock

The rule everywhere else in the application layer is that **a node which does
not deal with the simulator directly does not take its clock**: `/clock` at
200 Hz costs a rclpy node about 40 points of a core, and `route_manager`,
`mode_manager`, `input_router` and `system_watchdog` all run on wall time
because of it. Two nodes are exempt. `motion_controller`, which coordinates both
clocks and reaches for the wall one by name where the measurement is about the
operator rather than about the arm. And this one, which is exempt for a reason
that is easy to miss: **it publishes TF.**

The rest of the arm's tree comes from `robot_state_publisher`, which runs on
simulation time alongside Gazebo. A lookup of `base_link -> tcp` composes those
links with the one this node sends, and TF does not care who published what — it
cares that the stamps sit on the same timeline. Put this node on the wall clock
and the chain stops resolving:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

Those are the two clocks side by side, 453 seconds of simulation against a Unix
epoch, and neither number is wrong. Nothing in the message names the tool, the
frame or the clock setting, which is what makes it expensive to chase.

It is also slow to show up, because **nothing in the system asks for `tcp` by
name today**. `mode_manager` and both GUIs declare a `tcp_frame` parameter that
still defaults to `end_efector`, and `mode_manager`'s `available_frames` — the
list the operator's reference frame toggles through — is `base_link` and
`end_efector`. Every one of those is a frame `robot_state_publisher` already
provides. So the frame this node adds is the one the design is built on and the
one nothing has switched over to yet: a tool-frame jog, a route point with
`work_frame: tcp`, `tcp` added to `available_frames`. Whoever does that first is
who would find it broken. The check is one command against a running simulator:

```
ros2 run tf2_ros tf2_echo base_link tcp
```

So the 40 points are the price of the frame. **If a node here starts publishing
TF, it inherits this**; if one stops, it can give the clock back.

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
