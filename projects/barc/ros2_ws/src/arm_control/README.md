# arm_control

The trajectory server of the real arm. It serves
`/arm_controller/follow_joint_trajectory` on the USB and WiFi ports and turns
each goal into what the arm's firmware plays: samples at a fixed period, sent
in chunks into its ring as the ring empties. It is the role
`gz_ros2_control`'s joint trajectory controller plays with the simulator:
code of the real ports only, the way that controller is code of the simulator
only. `motion_controller` is the same on the three ports and does not change.

## Why

`motion_controller` executes everything through
`/arm_controller/follow_joint_trajectory`: the trajectories MoveIt plans for
it, its jog steps and its hold order. It is also the action
`arm_moveit_config/config/moveit_controllers.yaml` names, so `move_group`
would execute through it too. Serving that action on the real ports is what
lets all of them work without knowing which arm is at the other end.

Neither the USB cable nor WiFi can carry a control loop at motor rate, so the
arm is not sent set-points. Its firmware keeps a ring of samples and plays them
back with its own clock, interpolating between two neighbouring samples; it
computes nothing about the trajectory. The contract is `arm_interfaces`. This
node is the host side of it.

## What it owns

- **The trajectory on the arm**: at most one executing, and at most one goal
  waiting for it to stop. A new goal **preempts** the one executing: STOP, wait
  for the firmware to hold, then execute the new one. The preempted goal ends
  CANCELED if its client had asked to cancel it (what `motion_controller`
  does right after its hold order, to stop or pause) and ABORTED otherwise.
- **The trajectory ids**: growing, never 0, and always above the one the
  firmware reports, so an id it still holds is never reused (the firmware
  takes the chunks of a held id as repeats).
- **What is in flight**: a chunk goes out only when the last status leaves room
  for a whole one after what was sent and not yet loaded.

## Reads

| Topic | Type | What for |
|---|---|---|
| `<firmware_node>/exec_status` | `arm_interfaces/ExecStatus` | flow control, progress and the end. Silence longer than `status_timeout` ends the goal |
| `/joint_states` | `sensor_msgs/JointState` | where the arm is: the start of a trajectory whose first point is not at t = 0, and the feedback's `actual` |

## Serves

`/arm_controller/follow_joint_trajectory`, `control_msgs/FollowJointTrajectory`.

| Result | When |
|---|---|
| SUCCESSFUL | the firmware played the last sample and holds, with no error |
| ABORTED, with `error_string` | the ring ran dry, the physical stop was pressed, a chunk was refused, the status went quiet, the goal was preempted, or the goal could not be executed |
| CANCELED | after a cancel, once the firmware holds |

A goal whose joints are not the arm's six, or whose times do not grow, is
refused before it can preempt anything. The feedback, once per status, carries
the sample being played (`desired`), the last `/joint_states` (`actual`) and
their difference.

## Publishes

| Topic | Type | Notes |
|---|---|---|
| `<firmware_node>/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | RELIABLE; only while a goal executes |
| `<firmware_node>/exec_command` | `arm_interfaces/ExecCommand` | RELIABLE; STOP only |
| `/ui/event_log` | `barc_interfaces/EventLog` | startup, and every result that is not SUCCESSFUL, with its reason |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | busy while a trajectory executes |

## What a goal becomes

1. **Checked**: the six joints, in any order (reordered to `joint_names`), a
   position for each at every point, times that grow.
2. **Resampled** to `period_ms` with linear interpolation of position and
   velocity over `time_from_start`, the way the firmware joins samples. A
   trajectory without velocities has them derived from the resampled
   positions. A first point later than t = 0 is reached from where the arm
   is, the way a joint trajectory controller starts from its current state; a
   first point at t = 0 is the start, and must be within `start_tolerance` of
   the arm.
3. **Sent** in chunks of 32 samples, the last one marked `last`. Until the
   firmware reports the new id, only the first chunk goes out: a later chunk of
   a new id that arrived first would be refused.
4. **Followed** on the status: feedback while it plays, the result when the
   firmware holds.

A chunk lost on the way shows as `loaded_index` standing still behind what
went out; after `resend_after` everything from `loaded_index` goes again, and
the firmware, which drops out-of-order chunks, carries on. That is the only
resend: the reliable topics already resend while the session lives, and a
session that drops empties the ring, which ends the goal like any other
failure.

**The hold order.** `motion_controller` stops the arm with a goal of one point
at the position it read, all velocities zero. When that goal preempts a
trajectory, the firmware has already brought the arm to rest along its path
with its stop ramp, a little past where the order was computed; driving it
back there would undo the braking. So a hold that preempts a trajectory ends
SUCCESSFUL as soon as the arm holds, and sends nothing. A hold with the arm
still is executed like any other goal: it holds where it is.

**A trajectory nobody owns** — its first chunk arrived after its goal had
ended, or it was left playing by an earlier run of this node — is stopped.
Nothing here would ever end it.

**What the operator reads.** Every result that is not SUCCESSFUL goes to
`/ui/event_log` as "trajectory aborted: <reason>" or "trajectory cancelled
at sample N of M", and travels in `error_string` to the client.
`motion_controller` puts it into its own line ("arm_controller aborted the
trajectory: the arm's ring ran dry at sample 125 of 248: the chunks did not
arrive in time"), so a goal or a route that fails on the real arm says why in
the words of the arm, not as a bare execution failure.

## Parameters

| Name | Default | Why |
|---|---|---|
| `action_name` | `/arm_controller/follow_joint_trajectory` | the name MoveIt's controller configuration gives, the same as the simulator's |
| `firmware_node` | `/barc_link_mock` | the firmware's node; its three topics are private to it |
| `joint_names` | `joint_1` .. `joint_6` | the order a chunk carries them |
| `period_ms` | 10 | close to MoveIt's curves between straight segments; a chunk is then 0.32 s of motion, a few chunks a second |
| `status_timeout` | 1.0 s | the status comes at 20 Hz: a second is the link, not a slow message |
| `resend_after` | 0.5 s | above the time a burst of chunks takes down the serial line, below the seconds the ring holds ahead |
| `stop_timeout` | 2.0 s | a STOP takes the 300 ms ramp plus the link both ways; past this the goal waiting behind it is aborted |
| `stop_repeat` | 0.2 s | a STOP that overtook the first chunk is ignored by the firmware, so it is repeated while the trajectory still plays |
| `start_tolerance` | 0.05 rad | the first sample of a trajectory at t = 0 is played in one period: farther than this, it would be a jump |

## Where it runs

`scripts/barc/arm_stack.sh up` starts it with `robot_state_publisher` and
`move_group`, from `link_manager`'s `real_stack.launch.py`, on the wall clock.
`link_manager` counts it as one more piece of the real arm's stack: if it dies,
`arm_stack.sh up` relaunches it alone. `arm_stack.sh down` and `stop.sh` bring
it down with the rest of that stack. With the simulator there is no
`arm_control`: Gazebo's controller serves the action. Its output goes to
`/tmp/arm_launch.log` with the other nodes'.

`firmware_node` names the firmware's node, whose three topics are private to
it. Its default is the node of the test firmware for the controller board;
a firmware of another name is one more entry in the node's `parameters` in
`real_stack.launch.py`, and nothing else changes.

## Measured

With the test firmware on the controller board (an ESP32-P4 with no motors,
which plays the samples and reports them as its joint states), through the
door, with the GUI up:

| | USB (921600 baud) | WiFi |
|---|---|---|
| a goal (`goto demo/P1`) | reached, 3.6 s | reached, 3.0 s |
| the route `demo` | finished, 5.8 s | finished, 5.8 s |
| each `/joint_states` sample while playing, against the polyline of the samples sent | 0.00000° at most, 348 samples | 0.00000° at most |
| jog `+x`, `-x`, `+j1`, `-j1` | back to the same TCP, 0.00 mm | |
| stop 0.3 s into the route | "cancelled at sample 150 of 566", still 1.4 s after the order, 2.66° of joint travel and 30.5 mm of TCP along the path while braking | "cancelled at sample 156 of 567", 2.92°, 32.9 mm |
| ring emptied by the firmware 0.3 s into a goal | ABORTED, "the arm's ring ran dry at sample 125 of 248: the chunks did not arrive in time"; the next goal reached | |
| a route paused in the middle of a straight move, an arc and a free move | braked 14, 8.5 and 24 mm along the path in about 0.65 s, stayed within 0.031 mm of the line and 0.094 mm of the circle's radius, moved again 0.22 to 0.36 s after play, and ended 0.000 mm from its last point | |

The braking is the firmware's 300 ms ramp plus the link: the hold order goes
out when the stop is asked for, and the arm comes to rest a little further
along its path.

## What it does not do

**It does not decide.** It knows nothing of modes, jog, routes or IK, and it
never moves the arm on its own: with no goal it sends nothing at all.

**It does not build a ramp.** Stopping is the firmware's, along the samples it
already has; the physical stop is the firmware's too, without a ramp. The host
cannot brake without the link's latency.

**It does not replan.** A goal that fails fails; what comes next (replanning
from where the arm stands, resuming a paused route) is `motion_controller`'s.
