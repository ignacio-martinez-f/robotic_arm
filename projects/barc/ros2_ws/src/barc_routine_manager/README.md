# barc_routine_manager

The routine library. It **stores, serves and edits**; it never moves the arm and
does not know whether one is running.

`motion_controller` loads a routine into memory before playing it, so editing one
mid-playback changes the **next** run instead of corrupting the one in progress.

## Interfaces

### Services
`~/teach` (`TeachCommand`) — one operation on the teaching session: start,
resume, save a point, re-teach, tool step, delete, move, cursor, finish,
discard. See "Teaching: a session works on a draft".

| Service | Type | Purpose |
|---------|------|---------|
| `~/save_waypoint` | `barc_interfaces/SaveWaypoint` | Teach: store where the arm is now. |
| `~/load_routine` | `barc_interfaces/LoadRoutine` | Fetch a routine's steps, with validation. |
| `~/list_routines` | `barc_interfaces/ListRoutines` | Catalogue, summaries only. |
| `~/edit_routine` | `barc_interfaces/EditRoutine` | Delete, reorder, rename, retime, insert an action. |
| `~/set_library_path` | `barc_interfaces/SetLibraryPath` | Point at a different library. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/joint_states` | `sensor_msgs/JointState` | Read directly when teaching. |

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | **Latched**, and only when the list actually changes. Summaries plus the library path in use. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `library_path` | set by the launch file | See below. |
| `joint_names` | `joint_1..6` | |
| `joint_state_timeout` | 2.0 | Seconds. Older than this and teaching is refused. |
| `joint_limits_lower` | from the URDF | What `load_routine` validates against. |
| `joint_limits_upper` | from the URDF | |

## Where the library lives

Routines are **runtime data, not code**, so the library lives in the project's
out-of-git data folder rather than beside the source — the tree
`projects/barc/scripts/bootstrap.sh` creates next to the repo.

`routine_manager.launch.py` fills `library_path` with
`data_path("routines")`, and `barc_utils.paths` is the one place
that decides what that means: `$BARC_DATA_DIR` if it is set, otherwise a
path derived from where this workspace is installed. Nothing here works it out
for itself: path arithmetic that is one directory off still returns a string, so
nothing raises and the operator is simply told there are no routines. The
derivation is explained in `barc`'s README.

Run bare, `ros2 run` with no parameter, the node falls back to
`$BARC_ROUTINES_DIR` and then to the data folder derived by `barc_utils.paths`, the
same derivation every node uses (`_resolve_default_path`, through
`barc_utils.paths.resolve()`).

**A missing or empty folder is not an error.** The library is scanned at
startup and the count goes to the log:

```
routine_manager ready; library /home/…/.local/share/barc/routines: 6 routine(s)
```

Read that line before believing routines are lost. `0 routine(s)` against a path
that is not the one you expected is the whole diagnosis.

## It runs on the wall clock

**This node does not set `use_sim_time`**, and the launch file says so out loud.
A node that does not deal with the simulator directly has no reason to share its
clock: all this one stamps is the header of an `EventLog` and of a
`RoutineCatalogue`, and nothing it writes to disk comes off the node's clock at
all. The times a routine does carry are of another kind — `dwell_time` is a
duration, and `recorded_at` and `taught_at` are calendar dates written with
`datetime.now()` (in `Routine.__init__` and `_srv_save`). Those are an argument
for leaving the simulator's clock alone, not against it: a date that jumps back
to zero every time the simulator restarts dates nothing.

Subscribing to `/clock` is not free: on simulated time this node would burn
about half a core on nothing else, and `routine_manager.launch.py` keeps that
reading beside the parameter it is an argument about. The rates, the
measurement and the rule they produced are in
[`ARCHITECTURE.md`](../../../ARCHITECTURE.md) under *The two clocks*, and
deliberately not repeated here: a figure written into every package README is
a figure that gets updated in one of them.

What that leaves behind: this node's `EventLog` stamps are wall clock while
`motion_controller`'s, which follows the port's clock, are simulation seconds
while the simulator port is open. Nothing compares them — the GUI's log panel keeps level, source and text
and never looks at the stamp — but anything that starts ordering the log by
stamp has to reckon with that first.

## Storage

**One YAML file per routine.** A routine is a unit an operator copies, renames and
throws away, so one file each makes those ordinary file operations, keeps a
corrupted write from taking the library with it, and leaves every routine readable
and repairable in a text editor — which matters when one misbehaves.

**Writes go through a temporary file and a rename.** Losing a taught routine to a
power flicker is not acceptable when teaching one costs real time, and the arm
runs on switched power.

**The file is the truth; the cache is a copy.** Routines are meant to be written by
hand as well as taught, so `load_routine` re-reads a file whose mtime moved and
`list_routines` rescans when files appear or vanish. Without that, an edited routine
would keep serving its startup version and you would be debugging a file the
system never read.

## The format

```yaml
name: pick                     # the file is <name>.yaml
description: picking the part
velocity_scaling: 0.2          # for the points that set none; see
acceleration_scaling: 0.2      # "What sets the speed"
recorded_at: '2026-08-27T15:39:32'
points:
  - name: approach             # a MOVE step, programmed
    motion: PTP                # PTP | LIN | CIRC
    coordinates: CARTESIAN     # the only one that flies; see below
    position: {x: 0.37, y: 0.11, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 54, yaw: 17}
    blend_radius: 0.02         # [m] 0 stops on the point
    dwell_time: 0.0            # [s] pause on arrival
  - name: descent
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

**`coordinates` is `CARTESIAN` and nothing else: the curvilinear systems are frozen.**
`CYLINDRICAL` and `SPHERICAL` keep their numbers in `Waypoint.msg` and this node
reads them, but `motion_controller` converts neither: a routine holding a point
written that way is refused whole, before it moves, with

```
routine cannot be flown: 'approach': unknown coordinate system
```

Refusing is the intent — better not to leave than to leave for somewhere else —
but note where the refusal lands. The file loads, the point validates, and the
failure arrives at playback. Write programmed points in cartesian.

**Angles are degrees on disk and radians on the wire.** That is
`orientation_rpy` — nobody reasons in roll-pitch-yaw in radians while typing a
routine, and everything in ROS works in radians, so the conversion happens when
the file is read. It is also `phi` under `CYLINDRICAL` and `theta`/`phi` under
`SPHERICAL` (`_to_msg`), which still get converted even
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
in the next section. Missing keys fall back to defaults, so a hand-written routine
can be as short as a name, a motion and a position.

`taught_at` is written by teaching and read by nobody: it is there for whoever
opens the file wondering how old that particular point is, which the routine's own
`recorded_at` does not answer once a point has been re-taught.

**`recorded_at` is when the routine was first saved, on the wall clock**, and it
is the one date that travels: it is on every `RoutineSummary`, which is what
`/routine_catalogue` and `list_routines` are made of, so a list of routines can be
dated without opening a single file. Stamped in simulation time instead, the
whole library would date from the last few minutes of whatever run happened to
read it. A file that carries no date, or one written in a shape nobody agreed
on, comes back as zero rather than as today: nobody wrote it down, and zero is
the only honest way to say so.

## What sets the speed

Four places can name a scaling factor, tried in this order:

| Where | Who fills it | Wins when |
|-------|--------------|-----------|
| the point's own `velocity_scaling` / `acceleration_scaling` | the YAML by hand, or `OP_UPDATE_POINT` | it is not 0 |
| the `ExecuteRoutine` goal | `input_router`, from the fourth field of `routine:cyclic:from:velocity` | the point's is 0 |
| the routine's own `velocity_scaling` / `acceleration_scaling`, the keys at the top of the file | the YAML by hand | the two above are 0 |
| `motion_controller`'s `default_velocity_scaling` / `default_acceleration_scaling`, both 0.2 | the node's own parameters | the other three are 0 |

The routine's keys reach `motion_controller` on `LoadRoutine`'s `summary`, the
same `RoutineSummary` that `list_routines` and `/routine_catalogue` carry. The
choice is made in two places there: the three routine-wide sources are folded
into one speed when the routine starts (`_execute_routine`), and each point's own
beats it when its move is planned (`_plan_run`).

Teaching writes every point with `velocity_scaling: 0.0` (`_srv_save`), and a
routine created by teaching gets 0.0 at the top too, so a freshly taught routine
runs at 0.2 until the file is edited or the fourth field is typed.

## Validation

`load_routine` checks **what arithmetic can settle**: joint values against the
current limits, and a programmed position written in a frozen coordinate
system (`CYLINDRICAL`, `SPHERICAL`), which `motion_controller` would refuse
when the routine starts. A routine is taught against the model of the day, and
when the model changes nothing on disk records it — a joint limit tightened by
three degrees leaves a routine that looks fine and stalls halfway through,
months later, for no visible reason.

The routine still loads so it can be repaired, with the offending steps in
`invalid_indices` and a reason naming the point: the angle and its limits, or
`'aprox': CYLINDRICAL coordinates are not supported`. The Routines tab paints
those rows red before anybody presses play, and `motion_controller` refuses a
routine that has any.

**A file that does not read is listed, not dropped.** One colon too many in a
hand-written description is enough to break the YAML, and a routine that
vanishes from the list reads as a routine lost. So it stays in the catalogue
with an empty body and `problem` on its `RoutineSummary`, saying what is wrong
and at which line (`mapping values are not allowed here at line 10`);
`load_routine` refuses it with the same words. Nothing writes over it —
teaching into it, editing it, or renaming another routine onto its name is
refused — because the file on disk is the only copy of whatever it held. Fix
the file and the next sweep reads it again.

**Two things it deliberately does not check.** Whether a *programmed* pose is
reachable needs the kinematics, which this node does not have;
`motion_controller` resolves those before starting and reports them the same
way. And whether the fitted tool supports an action is `tool_manager`'s
business, decided when the action runs, because the tool may well be swapped
between saving a routine and playing it.

Reasons name the **point, not a line number**: a name survives editing the file
and can be searched for, a line number goes stale on the first comment.

## Teaching: a session works on a draft

A teaching session does not write into a routine. `~/teach` (`TeachCommand`)
opens a **draft** — empty, or a copy of a routine of the library — and what is
taught goes into it. It becomes a routine when the session is **finished**,
which is when its name and its folder are given (the library's by default,
any other if one is named); **discarded**, it is deleted, and the routine it was
copied from is as it was. So a session can always be thrown away whole, and
teaching over a routine never leaves it half rewritten.

- **The draft is a file**, `teach_draft.yaml` beside the library's default
  folder (`draft_file` moves it), written atomically on every change like any
  routine. It is not in the library, so it is in no catalogue and does not move
  when the library is pointed elsewhere. It carries, besides the routine, where
  it came from and where the cursor was.
- **A session cut short leaves it there.** With no session open and a draft
  on disk, `/teach_state` says `pending`: `OP_START` is refused until it is
  resumed (`OP_RESUME`) or discarded.
- **The cursor is the session's.** A point or a tool step goes in **after**
  it and becomes the cursor; re-teaching, deleting and moving act on the step
  under it. Deleting leaves the cursor on the step before, so the next point
  taught lands where the deleted one was. It stops at the ends.
- **The points are numbered by place.** `p1` is the first point and `pN` the
  last, whatever was inserted, moved or deleted in between: the numbers are
  put in order every time the draft is saved. Only the names this node gives
  (`pN`) are renumbered; a point somebody named keeps its name and counts for
  its place. A routine copied into a draft is renumbered the same way.
- **A session starts from a file too.** `OP_START` with a path to a `.yaml`
  copies that file, wherever it is, and finishing proposes its folder: the
  library is where routines go by default, not the only place one can be.
- **What a point is** (`OP_UPDATE`): its name, description, PTP or LIN, blend,
  speed and dwell. Where it is does not come from there: that is re-taught,
  from the arm. CIRC is refused, since nothing teaches the arc's point yet.
- **Blending is joining points** (`OP_BLEND`). A run of consecutive points,
  three or more, becomes one movement: the arm reaches the first and the last
  exactly and passes near the ones in between without stopping. It is written
  as a blend on the points in between and zero on the two ends, either
  `blend_radius` in metres or `blend_percent`, a percentage of the way to
  the nearer neighbouring point, which motion_controller turns into a radius
  when the routine runs. **45 % is the safe maximum**
  (`RoutineStep.BLEND_MAX_PERCENT`): asked for more, 45 is set and the log says
  so. Refused: a tool step in the range (the arm stops for it), fewer than
  three points, a point that waits in the middle. A radius and a percentage
  of 0 split the range. A joined point cannot be given a dwell (`OP_UPDATE`).
- **`load_routine` serves the draft** under the name `_draft` — not a name a
  routine can have — so going to one of its points is going to a taught point.
- **Finishing** refuses an empty draft (discard it) and a name that is
  already in the folder, unless `overwrite` is set or it is the routine the
  session started from. Written into the library, the catalogue is refreshed.

`/teach_state` (`TeachState`, latched) is published after every call, refused
or not: whether a session is open, whether a draft was left, the origin, the
cursor and the draft's steps. The pad and the screen act on the same session
because it lives here and not in either of them.

## Teaching a point

`save_waypoint` reads `/joint_states` itself and refuses a reading older than
`joint_state_timeout`. Teaching means "save exactly where it is", so a stale
reading is worse than none: it would store a position the arm left seconds ago.

Re-teaching a point **keeps its place in the routine and its timing** — the
operator is correcting where it is, not what it is for.

`OP_UPDATE_POINT` changes timing and blending but never joint values: positions
are re-taught from the arm rather than trusted from a caller that may hold stale
numbers.

## One callback at a time on the library

Every service and the 2 s sweep of the folder read and rewrite the same
dictionary of routines, and the sweep empties and refills it whenever a file
appears or vanishes. Side by side, a service could walk that dictionary while
the sweep cleared it, or answer "no routine named" for a routine that was only
being reloaded. So the five services, the sweep and the heartbeat share **one
mutually exclusive callback group**, and `/joint_states` has one of its own,
so that a point taught right after a move reads where the arm is now.

**The heartbeat is in the library's group on purpose.** It beats only while
the library is being served: a call that never ended would silence it, and
`system_watchdog` would raise "stopped responding: routine_manager" instead of
the fault staying invisible. That matters because `input_router` fires and
forgets, and a caller like that reads a service that never answers as one
that succeeded.

Measured on a copy of the library, three callers alternating `list_routines`
and `load_routine` as fast as they could, with `/joint_states` at 100 Hz:

| | calls | over 0.5 s | unanswered in 5 s |
|---|---|---|---|
| 60 s | 41 457 | 0 | 0 |
| 90 s, a file appearing or vanishing every 0.3 s | 2 566 | 0 | 0 |

With files coming and going every call rereads the folder, which is why the
second row is slower; the calls queue instead of overlapping, and none waits.
Nor does a simulated clock jumping back to zero change anything: the node
does not follow it.

**It runs on the wall clock, and that is also about CPU.** Left alone it uses
nothing measurable; the same node subscribed to a 1 kHz `/clock` spends about
70 % of a core doing nothing else.

## If you are extending this

**To add a field to a step**: extend `RoutineStep.msg` or `Waypoint.msg`, then
handle it in `_to_msg` (YAML to message) and in `_srv_save` (what teaching
writes). Old files stay readable: missing keys fall back to defaults.

**To add an edit operation**: add the constant to `EditRoutine.srv` and a branch
in `_srv_edit` or `_edit_point`. Routine-level operations write and return; point
level ones return and let `_srv_edit` write once.

**To read routines from a new node**: call `~/load_routine` rather than reading the
YAML. The service applies the validation and the inheritance rules; parsing the
file yourself would skip both.

**Do not** execute anything from here, and do not make this node aware of what
is running. Being unable to move the arm is what makes it safe to edit a routine
at any time.
