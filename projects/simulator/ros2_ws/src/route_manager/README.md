# route_manager

The route library. It **stores, serves and edits**; it never moves the arm and
does not know whether one is running.

`motion_controller` loads a route into memory before playing it, so editing one
mid-playback changes the **next** run instead of corrupting the one in progress.

## Interfaces

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/save_waypoint` | `sim_interfaces/SaveWaypoint` | Teach: store where the arm is now. |
| `~/load_route` | `sim_interfaces/LoadRoute` | Fetch a route's steps, with validation. |
| `~/list_routes` | `sim_interfaces/ListRoutes` | Catalogue, summaries only. |
| `~/edit_route` | `sim_interfaces/EditRoute` | Delete, reorder, rename, retime, insert an action. |
| `~/set_library_path` | `sim_interfaces/SetLibraryPath` | Point at a different library. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/joint_states` | `sensor_msgs/JointState` | Read directly when teaching. |

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/route_catalogue` | `sim_interfaces/RouteCatalogue` | **Latched**, and only when the list actually changes. Summaries plus the library path in use. |
| `/ui/event_log` | `sim_interfaces/EventLog` | |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_path` | set by the launch file | See below. |
| `joint_names` | `joint_1..6` | |
| `joint_state_timeout` | 2.0 | Seconds. Older than this and teaching is refused. |
| `joint_limits_lower` | from the URDF | What `load_route` validates against. |
| `joint_limits_upper` | from the URDF | |

## Where the library lives

Routes are **runtime data, not code**, so the library lives in the project's
out-of-git external tree rather than beside the source — the tree
`scripts/bootstrap.sh` creates next to the repo.

`route_manager.launch.py` fills `library_path` with
`external_path("simulator", "routes")`, and `sim_common.rutas` is the one place
that decides what that means: `$ARM_EXTERNAL_ROOT` if it is set, otherwise a
path derived from where this workspace is installed. Nothing here works it out
for itself: path arithmetic that is one directory off still returns a string, so
nothing raises and the operator is simply told there are no routes. The
derivation and its history are in `sim_common`'s README.

The node keeps its own fallback for being run bare, `ros2 run` with no
parameter: `$ARM_ROUTES_DIR`, and then the literal path
`~/tesis_robotic_arm/robotic_arm_external/simulator/routes`. That last one is a
guess about somebody's home directory and is **only right on a machine laid out
that way** — through the launch file it never gets used.

**A missing or empty folder is not an error.** The library is scanned at
startup and the count goes to the log:

```
route library /home/…/robotic_arm_external/simulator/routes: 6 route(s)
```

Read that line before believing routes are lost. `0 route(s)` against a path
that is not the one you expected is the whole diagnosis.

## It runs on the wall clock

**This node does not set `use_sim_time`**, and the launch file says so out loud.
A node that does not deal with the simulator directly has no reason to share its
clock: all this one stamps is the header of an `EventLog` and of a
`RouteCatalogue`, and nothing it writes to disk comes off the node's clock at
all. The times a route does carry are of another kind — `dwell_time` is a
duration, and `recorded_at` and `taught_at` are calendar dates written with
`datetime.now()` (`route_manager_node.py:101` and `:414`). Those are an argument
for leaving the simulator's clock alone, not against it: a date that jumps back
to zero every time the simulator restarts dates nothing.

Subscribing to `/clock` is not free, and this node was near the top of the bill
before it came off: `route_manager.launch.py:27-32` keeps the reading beside the
parameter it is an argument about. The rates, the measurement and the rule they
produced are in [`ARCHITECTURE.md`](../../../ARCHITECTURE.md) under *The two
clocks*, and deliberately not repeated here: the two rates were changed
together once already, and a figure written into every package README is a
figure that gets updated in one of them.

What that leaves behind: this node's `EventLog` stamps are wall clock while
`motion_controller`'s, which does keep the simulator's, are simulation seconds.
Nothing compares them today — the GUI's log panel keeps level, source and text
and never looks at the stamp — but anything that starts ordering the log by
stamp has to reckon with that first.

## Storage

**One YAML file per route.** A route is a unit an operator copies, renames and
throws away, so one file each makes those ordinary file operations, keeps a
corrupted write from taking the library with it, and leaves every route readable
and repairable in a text editor — which matters when one misbehaves.

**Writes go through a temporary file and a rename.** Losing a taught route to a
power flicker is not acceptable when teaching one costs real time, and the arm
runs on switched power.

**The file is the truth; the cache is a copy.** Routes are meant to be written by
hand as well as taught, so `load_route` re-reads a file whose mtime moved and
`list_routes` rescans when files appear or vanish. Without that, an edited route
would keep serving its startup version and you would be debugging a file the
system never read.

## The format

```yaml
name: pick                     # the file is <name>.yaml
description: recogida de la pieza
velocity_scaling: 0.2          # stored and reported, but NOT wired to the
acceleration_scaling: 0.2      # planner -- see "What sets the speed"
recorded_at: '2026-08-27T15:39:32'
points:
  - name: aprox                # a MOVE step, programmed
    motion: PTP                # PTP | LIN | CIRC
    coordinates: CARTESIAN     # the only one that flies; see below
    position: {x: 0.37, y: 0.11, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 54, yaw: 17}
    blend_radius: 0.02         # [m] 0 stops on the point
    dwell_time: 0.0            # [s] pause on arrival
  - name: descenso
    motion: PTP
    position: {x: 0.35, y: 0.11, z: 0.14}
    # no orientation: INHERITED from the previous point
  - name: P1                   # a MOVE step, taught
    joint_positions: [-0.004, 0.297, 0.202, 0.003, -0.400, -0.0001]
    taught_at: '2026-08-27T15:39:44'
  - action: close              # a TOOL step
    value: 0.0
    wait: true
```

**`coordinates` is `CARTESIAN` and nothing else, frozen since 2026-08-30.**
`CYLINDRICAL` and `SPHERICAL` are still in `Waypoint.msg` with their numbers
reserved, and this node still reads them, but `motion_controller` no longer
converts either one: a route holding a point written that way is refused whole,
before it moves, with

```
route cannot be flown: 'aprox': unknown coordinate system
```

Refusing is the intent — better not to leave than to leave for somewhere else —
but note where the refusal lands. The file loads, the point validates, and the
failure arrives at playback. Write programmed points in cartesian.

**Angles are degrees on disk and radians on the wire.** That is
`orientation_rpy` — nobody reasons in roll-pitch-yaw in radians while typing a
route, and everything in ROS works in radians, so the conversion happens when
the file is read. It is also `phi` under `CYLINDRICAL` and `theta`/`phi` under
`SPHERICAL` (`route_manager_node.py:688-693`), which still get converted even
though nothing downstream will fly them. **`joint_positions` is the one thing
that is radians on disk**: those are written by teaching and read back against
the joint limits, never typed.

**Orientation is roll-pitch-yaw, not a quaternion**, for the same reason: nobody
writes or reviews a quaternion by hand. That is why industrial controllers use
Euler angles too.

**A step with `joint_positions` is a taught point**; one with `position` is
programmed. Both are the same format — teaching and programming differ only in
which fields end up filled.

**Either half of a pose may be omitted** and is inherited from the previous
point. A point with neither is rejected.

**Keys the example leaves out.** On a move step, `description` is free text;
`work_frame` names the TF frame the pose is read against, and empty means
`base_link`; `aux_position: {x, y, z}` is the point a `CIRC` arc passes through,
and an arc has nowhere to pass through without it; `velocity_scaling` and
`acceleration_scaling` set the speed of that point alone, and what they beat is
in the next section. Missing keys fall back to defaults, so a hand-written route
can be as short as a name, a motion and a position.

`taught_at` is written by teaching and read by nobody: it is there for whoever
opens the file wondering how old that particular point is, which the route's own
`recorded_at` does not answer once a point has been re-taught.

**`recorded_at` is when the route was first saved, on the wall clock**, and it
is the one date that travels: it is on every `RouteSummary`, which is what
`/route_catalogue` and `list_routes` are made of, so a list of routes can be
dated without opening a single file. Stamped in simulation time instead, the
whole library would date from the last few minutes of whatever run happened to
read it. A file that carries no date, or one written in a shape nobody agreed
on, comes back as zero rather than as today: nobody wrote it down, and zero is
the only honest way to say so.

## What sets the speed

Three places can name a scaling factor. Only two of them reach the planner, and
they are tried in this order:

| Where | Who fills it | Wins when |
|-------|--------------|-----------|
| the point's own `velocity_scaling` / `acceleration_scaling` | the YAML by hand, or `OP_UPDATE_POINT` | it is not 0 |
| the `ExecuteRoute` goal | `input_router`, from the fourth field of `ruta:ciclica:desde:velocidad` | the point's is 0 |
| `motion_controller`'s `default_velocity_scaling` / `default_acceleration_scaling`, both 0.2 | the node's own parameters | the other two are 0 |

The order is one line, `motion_controller_node.py:1373`:
`s.point.velocity_scaling or req.velocity_scaling or self._def_vel`. Teaching
writes every point with `velocity_scaling: 0.0` (`route_manager_node.py:411`),
so a freshly taught route runs at 0.2 until the file is edited or the fourth
field is typed. And `input_router` is the only client of `execute_route` there
is, so that middle row only ever gets filled by hand.

**The route-level keys are not in that chain.** They are read
(`route_manager_node.py:122`), kept, and copied onto every `RouteSummary`, which
is why they come back from `list_routes` and ride on `/route_catalogue`. But the
only thing that could carry them to `motion_controller` is `LoadRoute`'s
`summary` field, and `_fetch_route` returns `list(res.steps)` and drops the
summary on the floor: `motion_controller_node.py:1236`, and
`grep -rn '\.summary' motion_controller/` finds nothing. **A route whose file says
`velocity_scaling: 0.05` flies at 0.2.** The example above uses 0.2 for both,
which is exactly the node default — running it as written cannot show the
difference, which is the whole reason this is easy to miss.

Two message comments describe the wiring that is missing rather than the one
that exists: `Waypoint.msg:57`, "Zero means 'use the route default'", and
`ExecuteRoute.action:22`, "overrides the route default; 0 keeps it". Until
`_fetch_route` passes the summary through, read "the route default" as "the
node's default", and treat the route-level keys as documentation of intent that
the catalogue happens to display.

## Validation

`load_route` checks **what arithmetic can settle**: joint values against the
current limits. A route is taught against the model of the day, and when the
model changes nothing on disk records it — a joint limit tightened by three
degrees leaves a route that looks fine and stalls halfway through, months later,
for no visible reason.

The route still loads so it can be repaired, with the offending steps in
`invalid_indices` and a reason naming the point and the angle.

**Two things it deliberately does not check.** Whether a *programmed* pose is
reachable needs the kinematics, which this node does not have;
`motion_controller` resolves those before starting and reports them the same
way. And whether the fitted tool supports an action is `tool_manager`'s
business, decided when the action runs, because the tool may well be swapped
between saving a route and playing it.

Reasons name the **point, not a line number**: a name survives editing the file
and can be searched for, a line number goes stale on the first comment.

## Teaching

`save_waypoint` reads `/joint_states` itself and refuses a reading older than
`joint_state_timeout`. Teaching means "save exactly where it is", so a stale
reading is worse than none: it would store a position the arm left seconds ago.

Re-teaching a point **keeps its place in the route and its timing** — the
operator is correcting where it is, not what it is for.

`OP_UPDATE_POINT` changes timing and blending but never joint values: positions
are re-taught from the arm rather than trusted from a caller that may hold stale
numbers.

## Known defect: it stops answering

After a while under use this node **stops serving its services** — `list_routes`
and `save_waypoint` never return — while the process stays alive and burning
CPU. Freshly started it works.

Not diagnosed. Ruled out by measurement: not the `MultiThreadedExecutor` and not
the `ReentrantCallbackGroup` (a bare node with both sits at 0 %), and a minimal
node with `use_sim_time` plus a `/joint_states` subscription survived 90 s with
no symptom. `motion_controller` once wedged the same way for a different and now
fixed reason — `rclpy.spin_until_future_complete()` called from a worker thread,
which adds the node to the global executor while another already owns it — so
the shape can have more than one cause.

Most of the CPU in that description has since been accounted for: the node ran
on the simulator's clock when it was measured, and `/clock` is most of what a
node in that state pays for. It does not run on it any more. **That explains the
burn, not the silence** — do not read a quiet `top` as this being fixed.

**If something downstream behaves strangely, restart the application layer
before hunting the fault anywhere else.** A caller that fires and forgets, as
`input_router` does, sees a service that never answers as one that succeeded.

## If you are extending this

**To add a field to a step**: extend `RouteStep.msg` or `Waypoint.msg`, then
handle it in `_to_msg` (YAML to message) and in `_srv_save` (what teaching
writes). Old files stay readable: missing keys fall back to defaults.

**To add an edit operation**: add the constant to `EditRoute.srv` and a branch
in `_srv_edit` or `_edit_point`. Route-level operations write and return; point
level ones return and let `_srv_edit` write once.

**To read routes from a new node**: call `~/load_route` rather than reading the
YAML. The service applies the validation and the inheritance rules; parsing the
file yourself would skip both.

**Do not** execute anything from here, and do not make this node aware of what
is running. Being unable to move the arm is what makes it safe to edit a route
at any time.
