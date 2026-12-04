# barc_motion_controller

**The only node that moves the arm.** Everything else asks: `mode_manager`
authorises, the GUI and `input_router` request, `routine_manager` stores. Motion
happens here, which is what keeps "who moved the arm" answerable with one name.

It also **reports the state rather than asking for one**. `mode_manager` does
not grant MOVE and wait for it to be used: this node publishes what it is
executing on `/execution_state`, and the system reports the state that follows,
the way a CNC shows `Run` because a line is running. Asking for the work selects
the state; finishing it returns the system to IDLE.

That is also why **mutual exclusion lives here**. Only this node knows the
instant a motion starts, and a permission read from a topic is always at least
one message out of date — two goals arriving together would both see
`allow_goal` true. `_claim()` settles it under a lock.

## Interfaces

### Serves
| Action / Service | Type | Purpose |
|------------------|------|---------|
| `move_to_position` | `barc_interfaces/MoveToPosition` | One destination: joints, pose or stored waypoint. |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | Play a stored routine, actions included. |
| `~/set_playback` | `barc_interfaces/SetPlayback` | Play, pause, stop whatever is running: a goal or a routine. |

**The two action servers are created with relative names**, no leading slash, and
`input_router`'s clients match them. Namespace this node and both sides move
together; write either one absolute and they part company without anything
raising, the symptom being actions that never answer. In the default namespace
they are `/move_to_position` and `/execute_routine`, which `ros2 action list`
confirms.

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/execution_state` | `barc_interfaces/ExecutionState` | What the arm is doing, so `mode_manager` can report it. |
| `/playback_state` | `barc_interfaces/PlaybackState` | **Latched**, and published once at startup, so a transport panel opened while the arm is idle is not blank until somebody runs a routine. While a routine is loaded it is republished at 5 Hz, since the progress of the action in progress moves between events. |
| `/routine_values` | `barc_interfaces/RoutineValues` | **Latched.** The signals and variables of the running routine with logic, at 5 Hz while it runs, and an empty message when it ends. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** Read before **every** request. |
| `/joint_states` | `sensor_msgs/JointState` | Current configuration, and the IK seed. |
| `/jog_step` | `barc_interfaces/JogStep` | One increment. Dropped if one is already running. |
| `/robot_description` | `std_msgs/String` | **Latched.** The joint **axes**, for the singularity handling at the end of this file. |

The axes come from the published model and not from a parameter for the same
reason the limits do in `input_router`: a hand-copied axis goes stale the day
somebody edits the URDF, and the symptom would be a jog that rotates about
something else.

Also listens to **TF** for `base_frame -> tip_frame`, which is the live TCP pose
used by jogging and by the inheritance chain in routines.

### Calls
| Target | Type | Used for |
|--------|------|----------|
| `/move_action` | `moveit_msgs/MoveGroup` | Single goals (OMPL, collision aware), planned only. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | Routine segments, blended by Pilz, planned only. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | Poses become joint values. |
| `/compute_fk` | `moveit_msgs/GetPositionFK` | The TCP of a point given in joints, for a routine paused partway; and, once a second, the planner's TCP (see *The planner's model*). |
| `controller_action` | `control_msgs/FollowJointTrajectory` | Every planned trajectory, the jog steps and the stop order. |
| `routine_manager/load_routine` | `barc_interfaces/LoadRoutine` | Fetch a routine or a waypoint. Relative name. |
| `tool_manager/command` | `barc_interfaces/ToolCommand` | Tool actions between segments. Relative name. |
| `mode_manager/raise_alarm` | `barc_interfaces/RaiseAlarm` | A routine whose own logic failed: `ALARM_ROUTINE_FAILED`, `SEVERITY_HALT` (see *Routines with signals and logic*). Relative name. |

And, **while a routine with a `signals:` header runs**, the topics it
declares: a subscription for each `sub`, a publisher for each `pub`, created
when it starts and removed when it ends, however it ends.

**MoveIt plans, this node executes.** Goals and routine segments go to
`move_group` with `plan_only`, and the planned trajectory goes from here to
the controller. Two things need it. A pause partway through a routine has to
know how far along the plan the arm got, which only whoever holds the plan
can tell (see *Stop and pause*). And when the controller gives up on a
trajectory, its reason travels in the result — the arm's ring ran dry, its
status went quiet — where through `move_group` it would arrive as a bare
"control failed".

### The planner's model

`move_group` plans for the `tcp` link of its own model, built when it starts
with the TCP of the tool fitted then. A tool changed later is in TF at once but
not in the planner, and a goal planned meanwhile would put the old tool's
working point where the new one was asked for. So once a second this node asks
`/compute_fk` for `flange_frame` and `tip_frame` in `base_frame`, in the same
posture, and compares the planner's TCP with TF's `end_efector -> tcp` (0.5 mm,
0.002 rad). The answer goes out in `/execution_state`: `model` (UNKNOWN, OK or
STALE), `model_detail` with both TCPs when they differ, and `model_tcp`, the
planner's. STALE is what makes `link_manager` relaunch `move_group` and
`mode_manager` hold the system in TOOL_CHANGE.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `group_name` | `arm` | Planning group in the SRDF. |
| `base_frame` / `tip_frame` | `base_link` / `tcp` | `tcp` is the fitted tool's working point, the link the MoveIt chain ends at. |
| `flange_frame` | `end_efector` | Where the tool bolts on. The planner's TCP is measured from it, to compare with the tool's (see *The planner's model*). |
| `controller_action` | `/arm_controller/follow_joint_trajectory` | The same on every port: Gazebo's controller serves it with the simulator, `arm_control` with USB and WiFi. |
| `planning_time` | 5.0 | |
| `default_velocity_scaling` | 0.2 | See below: blending, not caution, sets this. |
| `default_acceleration_scaling` | 0.2 | |
| `jog_max_joint_speed` | 0.5 | rad/s. With the next one, decides how long a jog takes. |
| `jog_max_joint_accel` | 1.5 | rad/s². Per joint, capped at `jog_accel_fraction` of that joint's limit in `joint_limits.yaml`: a jog happens with somebody standing next to the arm, and never reaches, nor equals, the limits studied for it. J2 and J3 (limit 1.0) jog at 0.9; the rest (2.0 and up) at 1.5. |
| `jog_accel_fraction` | 0.9 | Of each joint's studied acceleration limit. |
| `jog_accel_fallback` | 0.5 | rad/s². For a joint the limits file does not limit, or with no file. |
| `joint_limits_file` | `""` | Empty is `barc_moveit_config/config/joint_limits.yaml`. |
| `jog_min_duration` | 0.005 | A floor for VALIDITY, not for shaping: one controller tick. |
| `planning_attempts` | 5 | |
| `jog_idle_timeout` | 0.3 | Quiet time before the JOG state is dropped. Also what tells a stick held against the same refusal from a new press. See below. |
| `jog_axis_tol_deg` | 2.0 | How close to a joint's axis a rotation has to be to count as that joint's. |
| `jog_axis_dist` | 0.005 | m. And how close that axis has to pass to the TCP. |
| `jog_max_joint_jump` | 0.35 | rad (20°). The floor of the per-step bound: an IK answer that moves a joint further than the bound is not the increment that was asked for. At a wrist singularity it is the whole bound for the two parallel wrist joints. See the singularity section. |
| `jog_max_joint_jump_per_m` | 10.0 | rad per metre of TCP travel, added to the bound, so a 100 mm step may cost the 43° of J3 it really needs. |
| `jog_max_joint_jump_per_rad` | 2.0 | rad per radian of TCP rotation, added to the bound. |
| `jog_free_yaw_at_singularity` | true | With the wrist straight (J5 at zero), a cartesian translation keeps pitch and roll and lets the tool yaw with J1, saying so in `/ui/event_log`. False refuses that translation instead. Read at startup. See the singularity section. |
| `jog_wrist_near_straight_deg` | 10.0 | Wrist bent less than this and more than `jog_axis_tol_deg`: a step refused by the bound says the wrist is nearly straight and suggests a shorter step or more J5. Only the sentence changes. See the singularity section. |
| `joint_names` | `joint_1..6` | |

The two `jog_axis_*` tolerances cannot be zero — the
arm is never exactly where it thinks it is, and in the simulator the settling
error alone is a couple of millimetres.

## It carries the port's clock, and it is the node that has to hold both

`launch_barc.sh` starts it on the wall clock; `link_manager` restarts it with
`use_sim_time:=true` when the simulator port opens, and on the wall clock
again when the port closes (`restart_clock_nodes.sh`). It is one of only
**two application nodes** that follow the port's clock. The other is
`tool_manager`, for reasons of its own — its simulated driver sleeps the
action's duration, and it stamps `/tool_state` and `/ui/event_log`. That one is
written up in `tool_manager/README.md`, beside the code it constrains.

**Application** is doing work in that sentence. The layer underneath sets
`use_sim_time` as well, and is right to: `move_group`, `robot_state_publisher`
and RViz are part of the simulator rather than users of it, so the parameter
turning up on `move_group` is not a node somebody forgot to fix.

The rule is that **a node that does not deal with the simulator directly does
not need its clock**, and it is not a free setting: every subscriber to `/clock`
pays for it whether or not it does anything with the time. The two rates, the
measurement and the roster of which node carries which clock are in
[`ARCHITECTURE.md`](../../../ARCHITECTURE.md) under *The two clocks*.

Here it is earned. Everything this node hands to Gazebo or waits on from it runs
on simulation time — the `FollowJointTrajectory` goals, the MoveIt plans, the
`execution_time` a finished goal reports, the stamps on `/execution_state` and
`/playback_state`, all taken from `self.get_clock()`.

**And everything that measures a person, or a timeout, runs on
`time.monotonic()`**: the jog idle deadline, the gap that tells a stick held
against a refusal from a new press, the two-second brake on a repeated jog
notice, and the loops that poll a future rather than spinning on it. Those measure how long a hand has been off a stick, or how long the
controller has had to answer, and neither has anything to do with simulation
time. On the node clock a paused Gazebo would freeze every one of them, and the
system would report JOG for as long as the pause lasted.

Both clocks are in this file on purpose, and which of the two a line uses is the
question to ask of any new timer added here.

## Two paths, on purpose

```
goal  ->  IK if it came as a pose  ->  MoveGroup (OMPL, collisions, plan only)  ->  controller
jog   ->  IK  ->  one-point trajectory  ->  controller          (no planner at all)
```

Half a millimetre of jog does not need obstacle avoidance, and spending tens of
milliseconds planning per stick tick would make jogging feel like wading. Goals
do go through MoveIt, where it earns its keep.

**Every target becomes joint values before planning**, poses included. That
keeps one execution path, and it makes an unreachable pose report `IK_FAILED`
instead of the generic no-plan a pose constraint would return.

## Routines with signals and logic

A routine may declare ROS 2 topics it reads and writes and hold logic steps
(the format is `barc_routine_manager`'s README, "Signals and logic").
`routine_manager` compiles it into the flat list `load_routine` serves, blocks
already turned into jumps; this node runs that list.

**A program counter walks the steps** (`_run_once`). From each step, the
action that starts there (`_segment_at`): a run of moves to the next step that
is not a move, a tool action, or a **logic step** (`_do_logic`). A logic step
cuts the Pilz sequence exactly as a tool action does, so every decision is
taken **with the arm still**, between motions. A jump (a `wait_until` out of
time into its `on_timeout`, the end of the block over it) moves the counter;
the next run is planned from where the arm is, as always.

| Step | Here |
|---|---|
| `wait` | `_dwell`: time on hold does not count |
| `wait_until` | `_wait_until`: the condition every 20 ms; time on hold does not count toward the timeout; out of time, into `on_timeout`, or the routine fails |
| `set`, `publish`, `read_pose` | `logic.py` |
| `end` | finishes the routine as a success, **all of it**: a cyclic routine does not start another lap |
| `fail` | the routine fails with that reason |
| `home` | a move to `routine_manager`'s `home_position`, like any taught point |
| `if` (`BRANCH`) | to `jump_to` when the condition is false or unknown |
| `while` (`LOOP`) | counts its passes in the call it runs in; out to `jump_to` when the condition is false, or at `max_passes` (said in the log, **not** a failure: the owner, 2026-12-04). A jump back to its head (`_loop_again`) is the next pass; reaching it otherwise starts the count afresh. A pass that neither moved nor waited (`_moves_and_waits` did not change) takes at least 10 ms (`MIN_PASS`) |
| `call`, `return` | `logic.py`: a frame per call with the subroutine's parameters (the arguments, worked out in the caller's names, or their defaults) and locals, where to go back, the variable for the result. A name is looked up in the frame first, then in the routine |
| `move_by` | `_move_by`: from the TCP's pose now (TF), along `base_link`'s axes or the tool's, one move resolved and flown as a segment of its own (pause and play work as on any run) |

**Computed points are worked out when their segment starts** (stage 2).
A routine with a computed point or a `move_by` is *dynamic* (`_dynamic`):
before each run of moves `_live_segment` fills in the computed numbers with
the values of that moment (`_computed_step`) and resolves every point of the
run **from where the arm is**, as the up-front pass does for the whole
routine. The points that are only numbers are still resolved before the first
move, so one that cannot be reached refuses the routine before it moves. A
computed number with an unknown signal, out of its range, a computed point
with no IK or a run that cannot be planned **fail the routine** (the alarm
below). A computed `dwell_time` ends its run, as a literal one does.

**During a motion** (stage 3). `_logic_tick` checks the guarded move in flight
and the watches on every message of the routine's signals (`SignalManager`'s
`on_message`) and every `LOGIC_TICK` (20 ms). It only marks and interrupts,
from the callback; the routine's coroutine does the rest:

| What fired | Here |
|---|---|
| a guard (`stop_when`) | `_cut = ("guard", i)`, the joints at that instant (`_joints_at`, from a short history of `/joint_states`), `_interrupt()` (the hold the Stop button sends). `_do_segment` returns `"cut"`; `_capture` works out the pose (`/compute_fk`), puts it in the variable and on `/routine_capture`; the routine goes on with the next step. A guarded move is a segment of its own (`_segment_at`) |
| a watch, `pause` | the Pause button (`_srv_playback`); its `resume_when`, on its rising edge, is the Play button |
| a watch, `stop` | the Stop button |
| a watch, steps | `_watch_pending`, `_cut = ("watch", k)`, `_interrupt()` if moving. The motion stops, `_do_segment` says which move it was cut on (`_cut_at`, as a pause works it out), and at the top of the next step `_enter_watch` runs the watch's steps as a call (`Logic.enter_watch`) that goes back to the step after the cut one, or to the cut one with `then: resume`. A `wait`/`wait_until` is cut the same way; a tool step is not |

**A lap may not start inside a subroutine**: `start_index` on a step of one is
refused, since there is no call to go back to.

**Its signals live as long as it runs** (`signals.py`). `_start_logic`, last
thing before the first move, checks them against the graph and refuses the
routine, before anything moves, when a `pub` topic is already published with
another type or is read by one of BARC's own nodes (`BARC_NODES`): no signal
arms, releases a stop or changes a mode. It says in the log, without
refusing, a `pub` that injects into a topic others publish and a `sub` whose
publishers are `best_effort` against a `reliable` subscription. Then it
subscribes and publishes; the `finally` of `_execute_routine` removes them
whatever ended the routine. Every value is kept with the moment it arrived,
**on the wall clock**, so a `stale` signal reads as unknown; while a
`wait_until` waits, the signals that were unknown are said once each.

**The variables start afresh every lap** (`Logic.reset`, the owner,
2026-12-03). `time()` counts from the start of the routine.

**A failure of the routine's own logic is an alarm** (the owner, 2026-12-03):
a `fail:`, a `wait_until` out of time with no `on_timeout`, an expression that
cannot give a value (a division by zero, an unknown signal where a value is
needed), a pose that cannot be read, a computed point or a `move_by` that
cannot be reached or planned, a subroutine that ends with no value when its
caller keeps one. `_raise_routine_alarm` asks
`mode_manager` for `ALARM_ROUTINE_FAILED` with `SEVERITY_HALT` (the arm halts,
power kept) and the detail `routine '<name>', step '<step>': <why>`. A routine
that stops for any other reason (Stop, an estop, a plan that failed) ends as
it always has.

**`/playback_state` says what it waits for**: `waiting_for` holds the
condition of a `wait_until` or the seconds of a `wait`, and the action is
`ACTION_LOGIC`. A watch that paused the routine puts its `resume_when` there
while the pause lasts.

**`/routine_values` says what it sees**: every signal of the header in
declared order (an input with its last value, an output with the last value
the routine published), then every variable, each as text
(`barc_routine_logic.show`: `true`, `3`, `0.25`, `"text"`, a pose as
`x .. y .. z .. roll .. pitch .. yaw`). An input never received or gone stale,
or an output not yet published, is `known: false` and empty: the screen shows
`?`. It is latched and published every 0.2 s while the routine runs, so a
panel opened in the middle sees it at once; when the routine ends, an empty
message clears it. It is for watching, nothing reads it to decide.

**It is not a safety function.** A signal is a topic: late, lost or wrong.
Logic runs inside AUTO, below the stop; Stop, Pause and the E-stop act on a
routine with logic exactly as on one without.

## Routines are cut by their tool actions

```
[P1 -blend- P2 -blend- P3]  [close]  [P4 -blend- P5]  [open]
 one MotionSequenceRequest   action   another sequence
```

Each run of consecutive moves goes to Pilz as **one** sequence, which blends the
corners so the arm does not stop at every point. The action then happens with
the arm already still — which it has to be, to close a gripper on something. The
stop between segments is required, not a shortcoming.

Sending each run whole is also why there is **no lookahead machinery** here:
MoveIt plans the run together, so there is nothing to overlap by hand.

**The whole routine is resolved before the first move.** A routine that cannot be
flown says so up front with every bad point named, instead of being discovered
one failure per run. Inheritance is resolved in that same pass: a point that
leaves out its position or orientation takes it from the previous one, starting
from where the arm is.

**How wide a blend is, is settled here** (`_blend_radii`). Pilz rounds a
corner inside a sphere about the point, and the spheres of two neighbouring
corners may not touch: a little under half the way to the nearer neighbour
(`BLEND_ROOM`, 0.45) is the widest that always fits. Measured: three corners
40 mm apart fail at 20 mm ("Blend radius too large") and fly at 18. That room
is only known here, where the points are positions and not joint values.
`blend_percent` is a percentage of the way to the nearer neighbour, and that
room is its maximum, 45 % (`RoutineStep.BLEND_MAX_PERCENT`): any value up to it
is valid, and one above it, in a routine written by hand, is flown as 45 and
said. `blend_radius` is taken as written and **cut to the room**
if it is more, with a line in the log, once per point: asked for whole, Pilz
refuses the entire sequence, and a routine that will not start over one radius
is a poor answer to "round this corner".

**A point with a dwell ends its run too.** `dwell_time` is seconds the arm
stands ON the point, and a move blended into the next never stands anywhere:
so the run is cut after that point, which makes it the last item -- reached
exactly, zero blend -- and the wait is done once the arm has arrived, as part
of the same action. It can be paused, and time on hold does not count; a stop
ends it. A dwell and a blend on the same point are therefore not two settings
to combine: the dwell wins.

**The last item of every sequence is forced to zero blend radius.** There is no
following motion to blend into, and Pilz rejects the whole sequence otherwise.

**A routine is flown as actions**, and `/playback_state` reports it that way:
each run of consecutive moves (one Pilz sequence, one trajectory) is an
action, and each tool action another. It says which action is in progress,
the steps it spans, and how far along it is. For a run, by trajectory time:
the time since execution started over the plan's length, because the
controller follows the plan's timing. A pause replans the rest as a new
trajectory, so what was made before it is kept and the new plan fills what is
left. A tool action reports only when it ends, so its progress is -1 and only
its time is given. The time of an action is how long it has been at work: the
time it spends on hold is left out, so the figure traces what the arm did.

**The speed of each move** is the point's own scaling if it sets one, and
otherwise one speed for the whole routine, chosen when it starts: the
`ExecuteRoutine` goal's, then the routine's own (the keys at the top of its file,
which arrive on `LoadRoutine`'s `summary`), then `default_velocity_scaling` and
`default_acceleration_scaling`. The same order for acceleration.
`routine_manager`'s README has the table.

**A routine can start partway**, at `start_index`: an index into the steps as
`load_routine` returns them, 0 for the first, which is also the row an
interface shows. Only the first lap starts there; a cyclic routine's next laps
start at step 0. The whole routine is still resolved first, so a bad point
before the start refuses it all the same: the next lap would reach it.

The first move of such a lap is **flown as PTP**, whatever the routine says it
is. A straight move or an arc is defined by the point before it, and the arm
is not there but wherever it was left, so flown as written a line would start
somewhere the routine never passes and an arc would bend through its auxiliary
point on a circle nobody asked for. A free move to the point is the approach;
every move after it flies as written. A pause before the approach arrives
keeps it a free move, since a free move has no path to keep. `/playback_state`
counts the moves before the start as behind, so its index keeps numbering the
routine's points and not the lap's.

## Jog

Steps that arrive while one is running are **dropped, never queued**. A queue
would keep the arm moving after the stick is released, which is the exact
failure incremental jogging exists to avoid.

**The frame in the message decides what the increment means**, and TF does the
work:

| `header.frame_id` | The delta is |
|-------------------|--------------|
| `base_frame` | absolute — world-aligned, added to the TCP position as it stands |
| anything else | relative — carried through the current orientation first |

**The orientation the delta is carried through is always `tip_frame`'s**, not
the message's. `_tcp_pose` looks up `base_frame -> tip_frame` and nothing else,
so `header.frame_id` chooses *absolute or relative* and does not name where the
rotation comes from. The two agree, which is why it works: both publishers
stamp the step with `active_frame`, `mode_manager` will only accept an
`active_frame` from its `available_frames` — `base_link` and `tcp` —
and `tip_frame` is `tcp`. The only relative frame that can arrive is
therefore the one the arithmetic already uses. Jogging along the tool's axes is
what an operator lining a part up actually wants, and no code here knows
anything about tools to provide it: `tool_manager` publishes `end_efector ->
tcp` with the fitted tool's offset (none with a bare flange), and TF does the
rest. Read the table as tool-relative.

**A step is finished when the arm has finished it**, not when the controller
accepts it. `send_goal_async` completes as soon as the trajectory is admitted,
which is almost immediately; releasing there would leave the system reporting
IDLE with the arm still moving. Invisible at one millimetre — the move ends
before the linger does — and obvious at a hundred. There is still a ceiling: if the result
never arrives, the step is released anyway after its own computed duration plus
two seconds, because a jog that stays stuck blocks every one after it.

## Frozen: curvilinear coordinates, and the single-goal arc

Both **refuse rather than approximate**:

| Asked for as | Where it is refused | What the caller sees |
|--------------|--------------------|----------------------|
| a jog step in `SPACE_CYLINDRICAL` / `SPACE_SPHERICAL` | `_jog_targets` | `could not work out the jog (curvilinear coordinates are frozen)` on `/ui/event_log`, once per gesture |
| a goal in `COORD_CYLINDRICAL` / `COORD_SPHERICAL` | `_pose_in_cartesian` returns `None` | the goal is rejected as `unknown coordinate system <n>` |
| a routine point stored in either | `_point_position` returns `None` | the point is named in the up-front check as `'<name>': unknown coordinate system`, and the **whole routine is refused at load** |
| `PATH_CIRC` on a `move_to_position` goal | `_resolve_targets` | `the arc is frozen; use ptp or lin` |

The curvilinear systems are frozen because three coordinate systems in every
layer triple the cost of each change, and a `d_rho` read as a `dx` would send the
arm somewhere nobody asked for. The single-goal arc is frozen because from the
rest posture the wrist is singular and no arc leaves it. A routine step of type
`MOTION_CIRC` is not affected: `_do_segment` still gives it `planner_id = "CIRC"`
and its interim point through `_arc_constraint`.

## Authority

**No `SystemState` means every request is refused.** The absence of
`mode_manager` means nobody is authorising, not that everything is permitted:
the default on failure is no motion.

Authority is also rechecked **between routine segments**, so an estop or an alarm
raised mid-routine stops it at the next boundary rather than at the end.

**An estop acts on the edge, not at the boundary.** A segment can be seconds
long and a goal longer, and a stop that waits for the current motion to finish
is not a stop — so `_on_state` watches for the transition into ESTOP or ALARM
and issues the stop order immediately. Measured, the arm is still 0.018 s after
the service returns; without it, a software estop mid-goal would do nothing at
all until the goal completed on its own.

On a **physical** estop the arm has already stopped by the time the state
arrives: the button is wired to the firmware and resolved there, without ROS,
exactly so that the stop does not depend on the health of the software it is
stopping (ISO 13850 — see `mode_manager`'s README for the protocol). Issuing the
order anyway is harmless and keeps one path for both cases. What matters here is
that whatever was running is **abandoned rather than resumed** when the arm
comes back.

A motion killed by an estop reports `ERROR_ESTOP`, not a generic execution
failure, so nobody debugging a stopped routine goes looking at the planner.

## Jog is a stream, so the state lingers

A jog has no natural end to report: the stick emits continuously and each
increment finishes in a tenth of a second. Publishing `NONE` after every one
would flicker the reported state at the rate of the gesture.

So the JOG activity is held for `jog_idle_timeout` after the last increment
**completes**, and dropped when the stick goes quiet. Measured against Gazebo, a
burst of twelve increments produces exactly `IDLE -> JOG -> IDLE`: one
transition each way, not one per step.

The timer runs on the **wall clock**, deliberately, not this node's clock — it
is the clearest case of the split described further up. It measures how long a
hand has been off a stick, which has nothing to do with simulation time: on the
node clock a paused Gazebo would freeze the deadline and leave the system
reporting JOG for as long as the pause lasted.

And the timer is armed from the **end** of the increment, not its start: the
operator has not let go until the arm has finished the step they asked for.

## Stop and pause

Both act on **whatever is running**, a goal or a routine. A single goal can take as
long to cross the workspace as a short routine, and an operator watching the arm
head somewhere they did not intend should not have to know which of the two they
started in order to stop it.

**Stop takes effect now**, mid-trajectory, and returns the system to IDLE on its
own — the activity ends, so the reported state follows. An operator pressing
stop does not mean "stop at the next convenient point".

**Pause holds where the arm is, on every port, and `play` replans the rest.**
A goal replans from there to the same target. A routine replans the rest of
the run of moves it was in, along the same path. A pause asked for while a
plan is being made or a tool action runs holds when that ends, before the
next motion: interrupting those would only cut short work that has to be
done again.

### A routine paused partway through a run

Pilz plans a run of blended moves as **one** trajectory and reports nothing
about progress inside it. Holding the plan is what answers the one question
a pause leaves open, which of the run's points are behind the arm; that is
why this node executes what MoveIt plans. The decisions are in `resume.py`,
plain numpy with its own tests (`test/test_resume.py`):

1. **Hold, then wait for rest.** The hold order goes to the controller, and
   the arm counts as still when no joint moves more than 0.5 mrad in 0.2 s
   (3 s at most). The real arm brakes along its path for a while after the
   order, and a plan made while it still moves would start from the wrong
   place.
2. **Where it stopped along the plan**: the sample of the planned trajectory
   the arm rests at, the first local minimum of the distance in joint space,
   looked for from 1 s before the pause was asked for, because a run may pass
   the same place twice.
3. **Which moves are behind**: where the plan passes each move's destination,
   looked for in joint space and, if the plan never comes near one, by where
   the tool is (within that move's blend radius plus 5 mm, through
   `/compute_fk`), because the plan may reach a point in the other wrist
   posture than the one its joint values were written in. The first
   destination ahead of the stop is the point being travelled to, and
   `/playback_state` says so; one within 1 mrad of where the arm rests counts
   as passed, because going on to it would be a move of nothing.
4. **On `play`, the rest of the run is planned from where the arm is**: that
   move with its own type to its own destination, and the ones after it
   blended as they were planned. A straight move keeps its line by going from
   a point of it to the same end; a free move just goes there; an arc is
   asked for by the centre of its original circle, worked out from its start,
   its `aux_position` and its end, while less than 170° remain, and through
   the point halfway along what remains beyond that (by its centre an arc is
   ambiguous at half a turn). The blend of the first move is kept below half
   of what is left of it. Pausing again does the same on the new plan.

The IK of each routine point starts from the joints of the move before it, the
first one's from where the arm is. The same pose is reached with the wrist
one way round or the other, and a straight move or an arc keeps the posture
it starts in; solved from anywhere else, a point may come out in the other
posture, and a pause could not tell whether it was behind.

Measured with a routine of a free move, a 148 mm straight move, a 150° arc of
70 mm radius and a free move given in joints, paused at about half of the
straight move, of the arc and of the last free move, and resumed each time:

| | simulator | USB, test firmware |
|---|---|---|
| travel after the order | 0.00 mm on the line and on the arc; 5.9 to 7.1 mm on the free move | 14, 8.5 and 24 mm in about 0.65 s, along the path |
| where it rests | 0.022 mm off the line, 0.041 mm inside the circle | 0.005 to 0.031 mm off the line, 0.003 to 0.094 mm off the radius, 0.000 mm off the plane |
| the whole routine, before and after the pauses | line within 0.042 mm, radius within 0.093 mm, plane 0.000 mm | line within 0.041 mm, radius within 0.115 mm, plane 0.000 mm |
| from `play` to motion | 0.17 to 0.26 s | 0.22 to 0.36 s |
| the end of the routine | 0.000 mm from its last point | 0.000 mm |

The cost of resuming is the new plan, a few tenths of a second, on every
port. What changes between ports is only how the arm brakes (below).

## Stopping issues an order, it does not shape the motion

Bringing the arm to rest is the **driver's** job. On the real arm that is the
firmware, which pauses by scaling its own playback clock from one to zero and so
holds the programmed path exactly. This node only says *stop*.

That means **the simulated arm stops abruptly**, and that is deliberate. A
deceleration ramp built here would be code that can only ever run in
simulation, in the node whose whole purpose is to be the same on the bench.
And a ramp computed here extrapolates the current joint velocities and
therefore leaves the path: a paused arm would come to rest off the line or
the circle it was on, and the rest of it could not be flown from there. The
firmware's ramp slows its playback clock along the samples it already has,
so the real arm brakes on its path, and the pause above works the same on
both. One node, one behaviour.

**The stop order is "hold where you are"**: a single trajectory point at the
current position. No profile, no limits, nothing about how the arm comes to
rest.

Two things about sending it were found by measuring, and both are easy to get
wrong:

**It has to go as an action goal.** The JTC ignores its topic interface while an
action goal is active, so the empty trajectory that normally means "stop" is
dropped on the floor mid-motion. Only a new goal preempts the running one.

**The hold goes first, whoever sent the trajectory running.** Cancelling a
planner does not always stop what it sent: measured against Gazebo, a
cancelled `/sequence_move_group` execution carried on for six seconds,
accelerating, until it ran out of points. The hold stops the arm whatever put
it in motion. The cancel of the trajectory goal this node sent comes after,
and is what lets the action report that it was stopped: on the real arm,
`arm_control` ends it CANCELED once the firmware holds.

**An abort that a hold of ours caused is a pause, not a fault**
(`hold_preempted`). The JTC ends the running trajectory ABORTED, "preempted
by new incoming action", when the hold arrives. A pause lifted again within
tens of milliseconds -- a dead-man that chatters, a watch's `resume_when`
right after its `when` -- leaves nothing saying "paused" when that result
comes back, and a hold sent async can even reach the JTC after the
trajectory of the resume and preempt that one. So `_execute` reads an abort
as "preempted" when one of this node's holds went out since `HOLD_LOOKBACK`
(1 s) before the trajectory did; `_do_segment` then replans the rest from
where the arm is, as after any pause. Found in the simulator with two
publishers fighting over a dead-man: the routine failed before this.

With both right, stop takes 0.05 s to return the system to IDLE and the
simulated arm is still 0.027 s after the press. With the test firmware on the
controller board the ramp and the link bring the arm to rest within 1.4 s,
after 30 mm or so of TCP along its path at routine speed (measured with the
firmware's old fixed 300 ms ramp; it now brakes by acceleration, see
`arm_interfaces`).

## What it does not do: judge its servers. What it does: not hang

**It does not judge its servers.** A missing `move_group` is not reported here
as `degraded`: with no port open it is what is expected, and an alarm on top of
the expected state teaches that alarms are noise. Whoever knows whether the
stack should be there is `link_manager`, which watches it and relaunches what
dies: motion_controller is the only client of move_group, and link_manager
watches the stack without ever talking to it.

**But it does not wait for ever.** If a server dies with an answer pending —
`move_group` while it plans a goal or a routine segment, the controller's
action (Gazebo's, or `arm_control`) with a trajectory under way, or
`tool_manager` with a tool action — the result never arrives: the rclpy
client does not see the server go. Waiting on it would leave the goal "under
way", `motion_active` true, the mode in MOVE or AUTO and Close refused until
somebody restarted this node by hand, even with `link_manager` having
relaunched the dead piece and the link back in CONNECTED.

`move_group` only plans, so killed while a trajectory executes it takes
nothing with it: the controller has the trajectory, and the goal arrives.

So every wait on a server (sending the goal, its result, `tool_manager`'s
answer) is in view of the 1 Hz heartbeat. If its server has been out of the
graph for **2 s** (`server_is_ready()` or `service_is_ready()` false), the wait
is given up as failed:

- the stop order goes to the controller, as in any stop;
- an error line goes to `/ui/event_log` ("move_group disappeared with the
  answer pending...", or "arm_controller disappeared ...");
- the goal ends as `ENDED_FAILED`, "move_group disappeared", the arm is
  released and the mode goes back to its base.

A **Stop** with the server already gone does not wait for the margin: nobody
will answer the cancel, so the wait is given up at once.

**And a server that is there but does not answer a stop does not hold the arm
either.** Measured: a `SIGTERM` to `move_group` with a Pilz segment under way
leaves it hung on its way out, with the process alive and its action in the
graph, answering neither the result nor the cancel. Neither `link_manager`
(which looks at the process) nor the graph sees it die. So if 2 s after asking
to stop the result has not arrived, the wait is given up all the same
("move_group did not answer the stop"). The order to the controller already
went out with the stop, so the arm is still.

The 2 s are wall time, not the node's clock, for the same reason as every other
margin in this file, and they are enough for a blink of discovery not to bring
down a healthy goal.

**The server that counts is the one that received the goal**, not any one with
that name. Measured: `link_manager` relaunches `move_group` and the new one
serves `/move_action` 3.3 s after the old one was killed, a second past the
margin. With plain `server_is_ready()` the new one would hide the dead one and
the goal would hang again, because the new one knows nothing about it. So the
GIDs of the publishers of `<action>/_action/status` are noted when the goal is
sent, and the wait holds while any of them remains (`_same_server`).
`tool_manager` is a service and rclpy does not give the GIDs of a service
server; there `service_is_ready()` is what counts.

A process killed with `SIGKILL` does not say goodbye: its trace stays in the
graph until DDS declares it dead, and the goal ends that much later. It ends
all the same.

This is not a verdict on the server: it is only the end of one request, and the
next one finds whatever `link_manager` has brought back.

## When the controller gives up

The controller's reason reaches the operator. A trajectory the controller
ends ABORTED ends the goal as `ERROR_EXECUTION_FAILED` with its
`error_string` inside, in the lines this node writes to `/ui/event_log` and
translates through `barc_translator`'s catalogue:

| Where | The line |
|---|---|
| a goal | `goal failed: arm_controller aborted the trajectory: <the controller's reason>` |
| a routine | `routine '<name>' failed: arm_controller aborted the trajectory: <the controller's reason>` |
| a jog step | `jog step failed: arm_controller aborted the trajectory: <the controller's reason>` |
| no reason given | `arm_controller aborted the trajectory (<error_code>)` in place of the reason |
| the action not there, or the goal refused | `arm_controller not available`, `arm_controller refused the trajectory` |

On the real arm the reasons are `arm_control`'s (its README lists them): the
ring ran dry, the physical stop was pressed, a chunk was refused, the status
went quiet. A trajectory ended by a hold from this node — a stop, a pause or
an estop — is not a failure and says nothing here; a jog step ended that way
neither.

## Why the default scaling is 0.2

Single moves manage 0.3 comfortably. **Blending does not.** Cutting a corner
adds deceleration on top of the move, and J5 has the least margin of any joint
in this arm. Measured against Gazebo, 0.3 makes Pilz refuse a plain three-point
routine (`joint deceleration limit of joint_5 violated`, 2.11 against a limit of
2.25); 0.2 goes through.

Those limits live in `barc_moveit_config/config/joint_limits.yaml` and are the
arm's, not MoveIt's — see that package's README. Raising the scaling here asks
the arm to chain motions harder than it can perform, and the refusal arrives at
execution rather than at planning.

## If you are extending this

**To add a target type**: extend `MoveToPosition.action`, then handle it in
`_resolve_targets`. Everything downstream expects joint values, so resolve it
there and the rest works unchanged.

**To add a motion type**: it must be one Pilz understands (`PTP`, `LIN`,
`CIRC`), and it has to be set in **both** places — `item.req.planner_id` in
`_do_segment` for a routine segment, and `goal.request.planner_id` in
`_plan_and_move` for a single goal. The two differ: a routine segment always goes
through `pipeline_id = "pilz_industrial_motion_planner"`, while a single goal
only switches pipeline for `LIN` and `CIRC` and leaves `PTP` with the default
planner. Setting one side and not the other makes "straight" quietly plan a
free path, with the log saying otherwise.

**To drive a different arm**: change `controller_action`, `group_name` and the
frames. Nothing else here is specific to this robot — the real arm swaps the
controller, not this node.

**To stop through a driver that has its own stop command**: replace the hold
goal in `_interrupt` with that command. That one method is the whole of the
difference between stopping here and stopping through another driver. The
real arm needs none: `arm_control` takes the hold as the firmware's STOP.

**Do not call `rclpy.spin_until_future_complete()` from a worker thread here.**
It adds this node to the *global* executor while the `MultiThreadedExecutor` in
`main()` already owns it, and two executors competing for one node's callbacks
deadlock it. A single jog step spaced well apart survives that; a real stick
burst wedges the node outright. Poll the future instead — the executor thread
completes it either way.

**Do not** publish trajectories from another node. If you need a new way to move
the arm, add it as a request served here; that invariant is what makes the
system diagnosable.

## The floor does not exist for the arm, and that is left as it is

Lower the arm far enough and in Gazebo it hits the floor. The controller does
not prevent it, and **that is not an oversight**: it is the most direct
demonstration of a limit of the design.

This arm **senses nothing**. No sensor sees the floor, the table, the part or a
hand. All it knows are its own joint limits and its own geometry. Gazebo having
a floor is right — that is its job, to simulate reality — but the controller
not reflecting it is not a fault of the controller: it is what can be known
with what the robot carries.

### It was tried, and taken out

`move_group` accepts a floor collision object through `/apply_planning_scene`,
and this node's IK requests already carry `avoid_collisions`, so the constraint
would be honoured on its own and — this matters — **would hold the same on the
real arm**, because MoveIt runs in both places. It was not a simulator trick.

It was implemented, the object was registered in the scene, and even so **it
could not be shown to restrict anything**: in every posture reached the arm
stopped at the same point with the floor and without it, because its own joint
limits bind first. A protection that has never been seen to act is worse than
none — it invites trust in something that has not earned it.

What is learnt, for whoever takes it up:

- `avoid_collisions` is already on in the IK requests.
- `/apply_planning_scene` works and the object persists; it is read with
  `GetPlanningScene` asking for `components: 24`, not `3` — with `3` the world
  objects do not come out and it looks as if it was not applied.
- The reasonable routine is not a plate but **a minimum height, entered by
  hand**: it is directly verifiable, and does not depend on the geometry of the
  surroundings being modelled.

### What this means when operating

The arm will do exactly what it is asked while its joints allow it, including
putting the tool where it does not fit. The 3D view and the simulator are there
to see it coming; the controller will not prevent it.

## The wrist singularity, and why the jog does not always go through the IK

In the rest posture, and in any other with **J5 at zero**, the axes of J4 and
J6 line up: both turn about the same line. It is the classic wrist
singularity. With the model's axes (`joint_4` and `joint_6` about `1 0 0`,
`joint_5` about `0 -1 0`) that line is the base's X, and it passes through the
TCP.

That leaves **infinitely many solutions** for the same turn: any pair
`J4 + J6` that adds up to what was asked is valid. KDL's inverse kinematics —
the one in this package's `kinematics.yaml` — does not look for the solution
closest to where the arm is, it looks for any, starting from random seeds.
Measured against this arm, asking to turn **one degree** about X from rest:

| asked | answer | J4 | J6 |
|---|---|---|---|
| RX +1° | solution | −154.3° | +155.4° |
| RX +5° | no solution (−31) | | |
| RX +5°, with 5 s | solution | −125.7° | +130.8° |
| RX +30° | no solution (−31) | | |
| RX +90° | solution | +112.7° | −22.6° |

Both are bad. Failing leaves the operator without a movement the arm can
easily make. Succeeding is worse: the sum comes out right, but the arm sweeps
150° of wrist for one press of an arrow.

### What the controller does

**One: a turn that falls on a joint's axis is solved by turning that joint.**
Before asking the IK, `_jog_per_axis` checks whether the turn asked for is
about a single axis and whether that axis is the axis of some joint **that
also passes through the TCP**. If it is, turning that joint gives exactly the
rotation asked for and leaves the tip where it was, so that is done. The axes
come from the published URDF, not from parameters: copied by hand they would
go stale the day the model is touched.

The condition that the axis **passes through the TCP** is what separates this
from a dangerous shortcut. J5 also turns about a clean axis, but it is 125 mm
from the tip: turning it drags the TCP, and that is not "turn about Y".
That case is left to the IK, which is what knows how to coordinate several
joints.

They are tried from the tip towards the base. The last joint moves the least
arm, and at the singularity it is the one expected to turn. When it runs out
of travel the next one that meets the condition comes in — here **J4, not J5**
— and between the two they give the **360°** of turn about X the arm really
has: ±180° of J6 plus ±180° of J4. With both spent, it says which and why.

**Two: an IK solution that moves a joint more than the step justifies is not a
jog.** A small increment has to be solved close to where the arm is. If the IK
answers with a big jump, what it has found is not the increment asked for but
another posture that ends up looking the same, or the price of being next to a
singularity. It is refused, saying so, instead of being executed.

The bound is **per step**, not one for all:

    bound = jog_max_joint_jump                          20°
          + jog_max_joint_jump_per_m   · |translation|   10 rad/m
          + jog_max_joint_jump_per_rad · |rotation|       2 rad/rad

A single bound cannot serve a 1 mm step and a 100 mm one: either it lets a
wrist sweep through in the small one or it refuses the normal work of the big
one. No button or stick increment needs the 20° floor; the proportional part
lets through what was measured as normal work, the 43° of J3 of a 100 mm jog
in Z (bound of that step: 77°).

**Three: with the wrist singular, the wrist pair does not get the proportional
part.** Before sending a cartesian step that went through the IK,
`_wrist_singular()` is consulted — the same one that explains the impossible
arcs — and if it says the wrist has lost an axis, the two parallel joints
(here J4 and J6) keep the floor alone. There, any step that asks to change the
orientation in the lost plane, however small, only comes out by turning that
pair close to a quarter turn; what does not touch it, like a +x from rest,
stays well below. With point four a translation does not ask that turn of the
pair, but this check stays behind as a net. Its refusal reaches
`/ui/event_log`:

    jog refused: near a singularity the wrist would turn 90 degrees
    (joint_4, joint_6; the limit is 20). joint_5 is at zero: move it off zero
    with a joint jog and try again

and that of a big jump away from the singularity, as
`jog refused: the IK moves <joint> N degrees and this step allows M ...`.

With the wrist **nearly** straight — bent more than `jog_axis_tol_deg` and
less than `jog_wrist_near_straight_deg` — the orientation is kept whole, and a
sideways step pays for it in the wrist: at 5° of J5 a 15 mm step in Y asks J6
for 38°, over the 29° that step allows, while 1 mm goes through. Neither the
tolerance nor the bound moves for it. The sentence does, and says why and the
two ways out:

    jog refused: the wrist is nearly straight (joint_5 at 5 degrees) and a
    step of 15 mm would turn joint_6 38 degrees, where this step allows 29;
    try a shorter step, or move joint_5 further from zero with a joint jog first

`_wrist_bend()` finds the wrist the way `_wrist_singular()` does, from the model
and TF: the two joints two apart whose axes meet, the outer one through the TCP.

**Every jog refusal reaches `/ui/event_log`, every time it is asked for.** A
brake by time would eat the refusal of a press that follows another within it,
and that press would look like one that reached a dead system. What is
collapsed is a gesture: the same sentence, numbers aside, asked for again less
than `jog_idle_timeout` after the last refusal — a stick held against the same
wall, asking at 25 Hz. Two presses of a button are two lines.

The door's answer (`/input_router/ui_action`) cannot give these: the jog
travels over a topic and `input_router` answers when it publishes it, before
the IK is solved here. What the door can check on its own — the mode, the
port, the link — it refuses there, with the reason in its answer.

**Four: full orientation if the wrist can; if not, the plane.** That is the
rule of the cartesian jog, and the geometry that explains it fits in two
sentences. At rest the arm is stretched along X, the tool points along X, J4
and J6 turn about X and J5 is the pitch about Y, so with J5 at zero the wrist
has no vertical axis left and cannot turn in yaw. Moving the tip in Y needs J1
to turn, and J1 turns the tool with it by `atan(dy / reach)` — about 2.5° per
15 mm from rest —: keeping the whole orientation from there only comes out
with J4 at +90°, J5 doing the yaw and J6 at −90°, the sweep nobody wants.

So, depending on where the wrist is:

- **Away from the singularity** (J5 outside the tolerance of
  `_wrist_singular()`): full orientation, as always.
- **At the singularity, a translation** keeps pitch and roll and frees only
  the yaw. The orientation target is the current one turned about J1's axis by
  as much as J1 is going to turn: the difference in azimuth of the arm's plane
  between the target point and the current one (`atan2` in plan view, minus
  `asin(offset / radius)` if the plane does not pass through J1's axis; in this
  model the offset is zero). So J4 and J6 do not move and J5 only picks up the
  minimal pitch that J2 and J3 introduce. The IK is seeded from the current
  posture and the bound of point two is still behind. Each such step leaves a
  notice line, at most one every two seconds:

      jog with free yaw: the wrist is straight; the tool turns +2.5 degrees
      with the base

  A step whose yaw rounds to zero (a +x or a +z from rest) gives no notice:
  its orientation is the full one.
- **At the singularity, a turn that asks for yaw** (a +rz from rest) is
  refused: it has no answer but the sweep.

      jog refused: with the wrist straight, a yaw turn takes a quarter turn of
      J4 and J6; bend the wrist with a jog of J5 and try again

  RX and RY do not change: they are J6 (by point one) and J5 (by the IK).

`jog_free_yaw_at_singularity` (true by default) switches on the second branch;
false, the translation keeps the full orientation and point three refuses it.
It is read when the node starts.

The joint jog goes through none of this: it is the way out of the singularity.

### What this means when operating

From rest, turning about **X** works and is cheap: one joint, the angle asked
for, 360° of travel. Turning about **Y** goes through the IK and comes out
normally, as does moving the tip in X or Z, with the full orientation.

Moving the tip in **Y** comes out in a straight line over the base, and the
tool turns in yaw with J1: the plane, not the full orientation, and a notice
says so. Turning about **Z** asks the straight wrist for the turn it has lost,
and is refused. Measured in the simulator through the door, from all joints at
zero except where stated, with the largest joint jump of each case:

| from | asked | result | largest jump |
|---|---|---|---|
| joints at zero | +y 15 mm | done, yaw notice +2.5°; Y +15.00, X and Z unchanged, pitch and roll unchanged, yaw +2.50° | J1 2.5°, J2/J3 0.1°, J4/J5/J6 0.00° |
| joints at zero | −y 15 mm | symmetric, yaw −2.50° | J1 −2.5° |
| joints at zero | +y 15 mm five times | Y +75.00, X and Z unchanged; accumulated yaw 12.30° = J1 | J1 2.4° per step, J5 0.05° in total |
| joints at zero | +x 15 mm | done, full orientation, no notice | J3 4.7° |
| joints at zero | +z 10 mm | done, full orientation, no notice | J3 3.1°, J5 2.7° |
| joints at zero | +z 100 mm | done, step bound 77° | J3 42.5° |
| joints at zero | +rz 5° | refused, straight wrist | 0° |
| joints at zero | +rx 5° / +ry 5° | done | J6 5.0° / J5 7.9° |
| rest posture (`home`) | +x 15 mm | done, full orientation except 0.004° of yaw | J3 4.7° |
| J5 at 30° | +y 15 mm | done, full orientation, no notice | J6 7.8°, J4 6.7° |
| J5 at 5° | +y 15 mm | refused, step bound 29°, with the nearly-straight sentence | 0° (it asked 38° of J6) |
| J5 at 5° | +y 1 mm | done, full orientation | J4/J6 3.0° |

The `home` row is the door's action, which leaves J5 a tenth of a degree off
and the tip half a millimetre from Y = 0: it is still the straight wrist, and
a +x there moves J1 a few thousandths of a degree. With the full orientation
that tiny yaw would have to come from the almost singular wrist, and the IK
does not converge (`-31`); with the yaw free, J1 gives it.

The last two are the edge: at 5° of J5 the wrist does not count as singular
for `_wrist_singular()` (its tolerance is `jog_axis_tol_deg`), so the step
carries the full orientation, and the big one is stopped by the proportional
bound; the one-millimetre one goes through, and with the stick that is the
wrist turning a few degrees at a time, at jog speed and in sight.

The way out of the singularity is the usual one: **move J5**. With the wrist
bent, J4 and J6 stop being the same axis and the three turns cost what they
should again.
