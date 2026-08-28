# system_watchdog

**Watches the other nodes, and bridges the arm's own safety.** It is the only
node that talks to the arm about the emergency stop — in both directions — and
the only one that decides whether a symptom is a fault.

Everything else reports. This judges. `mode_manager` is told.

## Why the judging is here

A node that raised its own alarms would be setting policy from inside the thing
being watched, and a single bad reading would stop the arm. Symptoms arrive on
`/node_heartbeat`, are debounced against a count, and only then become an alarm.

**A false alarm is not a harmless conservative choice.** It leaves an operator
with a machine that will not move and no fault to find.

## Why it watches heartbeats at all

There is no other way to tell an **idle** node from a **wedged** one. Both are
alive in `ps`, both hold their topics open, and a node that has stopped
servicing anything looks exactly like a node with nothing to do.

`route_manager` has done precisely that — alive, burning a core, answering
nothing — and a caller that fires and forgets read the silence as success. When
a node's executor stops turning, the timer behind its heartbeat stops too, and
**the silence is the signal**.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/link_ok` | `std_msgs/Bool` | Is the arm reachable. |
| `/estop_button` | `std_msgs/Bool` | **Latched.** The physical button. On change only. |
| `/ui/event_log` | `sim_interfaces/EventLog` | |
| `/node_heartbeat` | `sim_interfaces/Heartbeat` | Its own. It is not exempt. |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/node_heartbeat` | `sim_interfaces/Heartbeat` | Liveness and reported symptoms. |
| `/joint_states` | `sensor_msgs/JointState` | Link health, and joint travel. |
| `/system_state` | `sim_interfaces/SystemState` | Commanding the virtual estop. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/simulate_estop_button` | `std_srvs/SetBool` | Press or release the button by hand. **Simulator only.** |

### Calls
`mode_manager/raise_alarm`

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `expected_nodes` | the five app nodes | A node absent from this list is not watched. |
| `check_rate` | 2.0 | Hz. |
| `heartbeat_timeout` | 3.0 | Silence before a node counts as gone. |
| `joint_state_timeout` | 1.0 | Silence before the link counts as down. |
| `startup_grace` | 20.0 | See below. |
| `alarm_debounce` | 3 | Consecutive bad checks before raising. |
| `joint_limits_lower` / `_upper` | from the URDF | What travel is checked against. |
| `joint_limit_margin` | 0.02 | A joint parked on its stop is not a fault. |
| `simulated_estop_button` | true | **The seam.** False with real hardware. |

**`startup_grace` is not politeness.** `app.sh` brings the nodes up seconds
apart, and alarming on one that has not been launched yet would make the system
unusable exactly when it is being started.

## `/link_ok`, and the workaround it retires

Says whether the arm is talking. In simulation the arm's stand-in is the
simulator, so it means `/joint_states` is arriving.

`mode_manager` gates every motion on this, which is why the whole system ran
with `require_link_for_motion:=false` until this node existed. **That workaround
can now go.**

Deliberately **not** debounced against a count: at 200 Hz, a second of silence
is already two hundred missing messages, and waiting longer to admit the arm is
gone is not caution.

## The emergency stop, both directions

The task at the arm is identical whichever way it starts — de-energise and stop
— and only the propagation differs. The full protocol, and why it follows ISO
13850, is in `mode_manager`'s README. This node is the half that touches the arm.

```
fisico    boton --> firmware (sin ROS) --> AQUI --> mode_manager: enclava
virtual   mode_manager enclava --> AQUI --> firmware --> confirma
```

**Inbound**: `/estop_button` carries the physical button. It is published **on
change, never on a timer** — a node repeating "not pressed" twice a second would
be asserting something it cannot know, and would fight anything else driving the
topic. It is latched, so a `mode_manager` that starts later learns the button is
down instead of believing the arm is safe to move.

**Outbound**: a virtual estop is commanded by **watching `estop_sw`** on
`/system_state`, not by a service call. Going through the state topic is what
keeps the hardware and the reported state from disagreeing: if the GUI could
de-energise the arm without `mode_manager` knowing, the two would drift apart in
the one situation where they must not.

**The order says STOP.** It does not say which joints to de-energise — that is
firmware policy and must never travel as a ROS message. J2 and J3 hold the arm
against gravity, and a stale config that dropped them would turn a safety stop
into a fall.

### `simulated_estop_button` is the whole difference

True here, false on the bench. It is what makes the entire ISO 13850 sequence
demonstrable without a mushroom to twist: press, watch `rearm` be refused,
release, rearm.

**Faking an engage is harmless; faking a release is not.** Releasing a physical
latch from software is exactly what the protocol exists to prevent, so on the
real arm the service does not exist at all and the firmware drives the topic.
Going to real hardware is flipping this parameter.

## Alarms it can actually raise

Only what it can genuinely detect from here:

| Condition | Alarm |
|-----------|-------|
| A joint outside its travel | `ALARM_JOINT_LIMIT` |
| A node that stopped beating | `ALARM_OTHER`, naming it |
| A node that never appeared | `ALARM_OTHER`, naming it |
| A node reporting itself degraded | `ALARM_OTHER`, with its own words |

**Stopped and never-appeared are reported differently on purpose.** The first is
usually a node that died or wedged; the second is usually somebody who did not
launch it. Sending an operator after the wrong one wastes the time an alarm is
supposed to save.

Tilt and encoder mismatch belong to the real arm and are not detectable here.

**It never calls `clear_alarm`.** The condition going away is not the operator
having seen it. They clear it, and if it is still there this node raises it again
on the next check — the self-correcting loop `mode_manager` is built around.

## Busy is not degraded

`Heartbeat.busy()` means working and possibly slow to answer; `degraded()` means
something is wrong. Keeping them apart is what lets a route in flight stay
ordinary. A watchdog that could not tell them apart would either alarm on every
movement or learn to ignore the alarms that matter.

## If you are extending this

**To watch a new node**: add it to `expected_nodes`. It only needs to construct
a `Heartbeat`; nothing else is required of it.

**To add a detectable fault**: add a `_check_*` returning
`(cause, detail, action)`, and chain it in `_check` in order of severity. Give it
an `action` an operator can actually perform — an alarm without a way out is a
machine that has stopped for reasons of its own.

**To connect real hardware**: set `simulated_estop_button` to false, drive
`/estop_button` from the firmware bridge, and replace the body of
`_command_arm_estop` with the outbound message. Nothing above those two points
changes.

**Do not** call `mode_manager/raise_alarm` from anywhere else. Nodes report
symptoms through their heartbeat; the debouncing that keeps a single bad reading
from stopping the arm only works if everything comes through here.
