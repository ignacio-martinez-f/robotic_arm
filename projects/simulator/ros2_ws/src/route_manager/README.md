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
| Topic | Type |
|-------|------|
| `/ui/event_log` | `sim_interfaces/EventLog` |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_path` | external tree | Falls back to `$ARM_ROUTES_DIR`, then `~/tesis_robotic_arm/robotic_arm_external/simulator/routes`. |
| `joint_names` | `joint_1..6` | |
| `joint_state_timeout` | 2.0 | Seconds. Older than this and teaching is refused. |
| `joint_limits_lower` | from the URDF | What `load_route` validates against. |
| `joint_limits_upper` | from the URDF | |

Routes are **runtime data, not code**, so the library lives in the project's
out-of-git external tree rather than beside the source.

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
name: pick
velocity_scaling: 0.2
points:
  - name: aprox                # a MOVE step
    motion: PTP                # PTP | LIN | CIRC
    coordinates: CYLINDRICAL   # CARTESIAN | CYLINDRICAL | SPHERICAL
    position: {rho: 0.39, phi: 17.0, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 54, yaw: 17}
    blend_radius: 0.02
  - name: descenso
    motion: PTP
    position: {x: 0.35, y: 0.11, z: 0.14}
    # no orientation: INHERITED from the previous point
  - action: close              # a TOOL step
    value: 0.0
    wait: true
```

**Angles are degrees on disk and radians on the wire.** Nobody reasons in
radians while typing a route, and everything in ROS works in radians; the
conversion happens when the file is read.

**Orientation is roll-pitch-yaw, not a quaternion**, for the same reason: nobody
writes or reviews a quaternion by hand. That is why industrial controllers use
Euler angles too.

**A step with `joint_positions` is a taught point**; one with `position` is
programmed. Both are the same format — teaching and programming differ only in
which fields end up filled.

**Either half of a pose may be omitted** and is inherited from the previous
point. A point with neither is rejected.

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
