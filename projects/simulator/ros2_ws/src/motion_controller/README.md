# motion_controller

**The only node that moves the arm.** Everything else asks: `mode_manager`
authorises, the GUI and `input_router` request, `route_manager` stores. Motion
happens here, which is what keeps "who moved the arm" answerable with one name.

## Interfaces

### Serves
| Action / Service | Type | Purpose |
|------------------|------|---------|
| `move_to_position` | `sim_interfaces/MoveToPosition` | One destination: joints, pose or stored waypoint. |
| `execute_route` | `sim_interfaces/ExecuteRoute` | Play a stored route, actions included. |
| `~/set_playback` | `sim_interfaces/SetPlayback` | Play, pause, stop the running route. |

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/motion_active` | `std_msgs/Bool` | So `mode_manager` refuses mode changes while moving. |
| `/playback_state` | `sim_interfaces/PlaybackState` | So an observer can follow a route it did not start. |
| `/ui/event_log` | `sim_interfaces/EventLog` | |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `sim_interfaces/SystemState` | Read before **every** request. |
| `/joint_states` | `sensor_msgs/JointState` | Current configuration, and the IK seed. |
| `/jog_step` | `sim_interfaces/JogStep` | One increment. Dropped if one is already running. |

Also listens to **TF** for `base_frame -> tip_frame`, which is the live TCP pose
used by jogging and by the inheritance chain in routes.

### Calls
| Target | Type | Used for |
|--------|------|----------|
| `/move_action` | `moveit_msgs/MoveGroup` | Single goals (OMPL, collision aware). |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | Route segments, blended by Pilz. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | Poses become joint values. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | Jog steps, straight to the controller. |
| `/route_manager/load_route` | `sim_interfaces/LoadRoute` | Fetch a route or a waypoint. |
| `/tool_manager/command` | `sim_interfaces/ToolCommand` | Tool actions between segments. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `group_name` | `arm` | Planning group in the SRDF. |
| `base_frame` / `tip_frame` | `base_link` / `end_efector` | |
| `controller_action` | `/arm_controller/follow_joint_trajectory` | Swap this for the real arm. |
| `planning_time` | 5.0 | |
| `default_velocity_scaling` | 0.2 | See below: blending, not caution, sets this. |
| `default_acceleration_scaling` | 0.2 | |
| `jog_step_duration` | 0.12 | Seconds given to one increment. |
| `jog_min_radius` | 0.02 | Below this the curvilinear angle degenerates. |
| `joint_names` | `joint_1..6` | |

## Two paths, on purpose

```
goal  ->  IK if it came as a pose  ->  MoveGroup (OMPL, collisions)  ->  execute
jog   ->  IK  ->  one-point trajectory  ->  JTC          (no planner at all)
```

Half a millimetre of jog does not need obstacle avoidance, and spending tens of
milliseconds planning per stick tick would make jogging feel like wading. Goals
do go through MoveIt, where it earns its keep.

**Every target becomes joint values before planning**, poses included. That
keeps one execution path, and it makes an unreachable pose report `IK_FAILED`
instead of the generic no-plan a pose constraint would return.

## Routes are cut by their tool actions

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

**The whole route is resolved before the first move.** A route that cannot be
flown says so up front with every bad point named, instead of being discovered
one failure per run. Inheritance is resolved in that same pass: a point that
leaves out its position or orientation takes it from the previous one, starting
from where the arm is.

**The last item of every sequence is forced to zero blend radius.** There is no
following motion to blend into, and Pilz rejects the whole sequence otherwise.

## Jog

Steps that arrive while one is running are **dropped, never queued**. A queue
would keep the arm moving after the stick is released, which is the exact
failure incremental jogging exists to avoid.

Curvilinear spaces (cylindrical, spherical) are defined about the **base**. A
step asked for in a tool frame is refused rather than computed into something
meaningless. Near the axis the angular jog fades on its own (it moves the TCP by
`rho * d_phi`) and only warns; the radius is clamped at zero, since a negative
radius is the same point mirrored half a turn away and would throw the arm
across the base in one step.

## Authority

**No `SystemState` means every request is refused.** The absence of
`mode_manager` means nobody is authorising, not that everything is permitted:
the default on failure is no motion.

Authority is also rechecked **between route segments**, so an estop or an alarm
raised mid-route stops it at the next boundary rather than at the end.

## Stop and pause

**Pause waits between segments**, never mid-trajectory: interrupting a planned
motion would leave the arm somewhere the plan never described.

**Stop takes effect immediately**, cancelling the trajectory in flight so the
controller decelerates the arm. Waiting for the segment to end would make stop
mean "stop eventually", and an operator pressing stop means now. A cancelled
segment reports `"stopped"`, not a failure.

## Why the default scaling is 0.2

Single moves manage 0.3 comfortably. **Blending does not.** Cutting a corner
adds deceleration on top of the move, and J5 has the least margin of any joint
in this arm. Measured against Gazebo, 0.3 makes Pilz refuse a plain three-point
route (`joint deceleration limit of joint_5 violated`, 2.11 against a limit of
2.25); 0.2 goes through.

Those limits come from `joint_limits.yaml`, which mirrors the design profile in
`arm_config.m`. If you raise the scaling here, you are asking the arm to chain
motions harder than it was sized for.

## If you are extending this

**To add a target type**: extend `MoveToPosition.action`, then handle it in
`_resolve_targets`. Everything downstream expects joint values, so resolve it
there and the rest works unchanged.

**To add a motion type**: it must be one Pilz understands (`PTP`, `LIN`,
`CIRC`), set through `item.req.planner_id` in `_do_segment`.

**To drive a different arm**: change `controller_action`, `group_name` and the
frames. Nothing else here is specific to this robot — the real arm swaps the
controller, not this node.

**Do not** publish trajectories from another node. If you need a new way to move
the arm, add it as a request served here; that invariant is what makes the
system diagnosable.
