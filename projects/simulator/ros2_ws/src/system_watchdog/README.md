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
| `/active_alarms` | `sim_interfaces/ActiveAlarms` | **Latched.** Everything wrong right now, not just the worst. |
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
| `/arm_fault` | `sim_interfaces/ArmFault` | What the arm says is wrong with itself. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/expect_restart` | `std_srvs/Trigger` | "Voy a matar nodos a proposito." Ver abajo. |
| `~/simulate_estop_button` | `std_srvs/SetBool` | Press or release the button by hand. **Simulator only.** |
| `~/simulate_arm_fault` | `sim_interfaces/SimulateFault` | Make the arm report a fault. **Simulator only.** |

### Calls
`mode_manager/raise_alarm`

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `core_nodes` | `mode_manager`, `motion_controller`, `input_router` | Must be there. Absent is an alarm. |
| `optional_nodes` | `route_manager`, `tool_manager`, `gamepad_driver` | May simply not have been launched. |
| `restart_hint` | `""` | Appended to the remedy, if the deployment has one. |
| `check_rate` | 2.0 | Hz. |
| `restart_grace` | 35.0 | Limite de paciencia de `expect_restart`, no su duracion. |
| `heartbeat_timeout` | 3.0 | Silence before a node counts as gone. |
| `joint_state_timeout` | 1.0 | Silence before the link counts as down. |
| `startup_grace` | 20.0 | See below. |
| `alarm_debounce` | 3 | Consecutive bad checks before raising. |
| `joint_limits_lower` | from the URDF | What travel is checked against. |
| `joint_limits_upper` | from the URDF | |
| `joint_names` | `joint_1..6` | |
| `joint_limit_margin` | 0.02 | A joint parked on its stop is not a fault. |
| `simulated_estop_button` | true | **The seam.** False with real hardware. |
| `simulated_arm_faults` | true | The same seam for `/arm_fault`. |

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

## What it works out, and what it is told

Two different things, and keeping them apart is the point.

**Worked out from ROS**, because that is what this node can see:

| Condition | Alarm | Severity |
|-----------|-------|----------|
| A joint outside its travel | `ALARM_JOINT_LIMIT` | `HALT` |
| A node that stopped beating | `ALARM_OTHER`, naming it | `BLOCK` * |
| A node that never appeared | `ALARM_OTHER`, naming it | `BLOCK` |
| A node reporting itself degraded | `ALARM_OTHER`, its own words | `BLOCK` |

\* except `motion_controller`, which is `HALT`: with the node that moves the arm
gone, stopping is moot, but saying `HALT` keeps the reported state honest.

**Told by the arm** on `/arm_fault`, and only translated here:

| Fault | Alarm | Severity |
|-------|-------|----------|
| `FAULT_TILT_WARN` | `ALARM_TILT` | `HALT` |
| `FAULT_TILT_CRITICAL` | `ALARM_TILT` | **`DEENERGISE`** |
| `FAULT_ENCODER_LOST` | `ALARM_ENCODER_LOST` | `HALT` |
| `FAULT_ENCODER_BUS` | `ALARM_ENCODER_BUS` | `HALT` |
| `FAULT_DRIVER` | `ALARM_DRIVER_FAULT` | `HALT` |

**The thresholds are not here, and must not be.** The firmware holds the sensor
and has to act on it whether or not ROS is listening, so a tilt limit living in
a ROS parameter would be a second opinion that is wrong exactly when it matters.
The arm names the fault; this node maps it. That mapping is a table, not a
judgement — the deciding already happened where the sensor is.

### Core and optional

An **optional** node may simply not have been launched, and alarming about one
nobody asked for teaches an operator that the alarm state means nothing.

But being optional buys silence about **never appearing**, not about **dying**:
a node that was running and went quiet is still a crash, and is still reported
whichever list it is in. That is the whole distinction — absent versus gone.

Measured: an optional node that never existed raises nothing; the same node
killed while running raises in 3.8 s, naming it.

### The remedy is always "restart the layer"

Never "launch that node". A node that is wedged rather than dead is still
holding its topics, and launching another on top gives two instances fighting
over them — which has happened here once already, with `input_router`. One
instruction covers both cases and cannot produce that.

## It reports every condition, and raises one

The checks used to be chained with `or`. That is a short circuit, so with the
arm past its travel nobody ever asked whether a node had also gone quiet: the
second condition was true, standing, and invisible to everyone. An interface
asking "how many alarms are there" could only invent the answer.

Now every check runs, and all of them are published on **`/active_alarms`**
(`sim_interfaces/ActiveAlarms`, latched). What gets **raised** through
`mode_manager/raise_alarm` is unchanged: still one, still the first in priority
order — arm fault, then joint travel, then nodes — so the decision about whether
the arm may move is made exactly as it was.

```
/active_alarms      everything wrong, for reporting        <- new
raise_alarm         the first in priority, for deciding    <- unchanged
```

Keeping those apart is the point. A list is for a human reading a screen; a
decision needs one answer, and the order that produces it was chosen for a
reason — the arm being outside its travel outranks a node being quiet, because
one is about the machine and the other about the software watching it.

The topic is **latched**, so an interface that opens later still learns what is
wrong, and an empty list is published as a real answer rather than by saying
nothing.

**The codes are not redefined in `Alarm.msg`.** `cause` and `severity` take
`SystemState`'s `ALARM_*` and `SEVERITY_*`, which is where the state machine
reads them. Two lists that have to agree for ever eventually do not, and a
renumbered code would keep compiling while quietly meaning something else.

## A deliberate restart is announced, because it cannot be told apart

This node cannot see the difference between a node that crashed and one that
somebody killed on purpose. Both look identical: the heartbeat stops.

That turned the remedy into the disease. "Restart the application layer" is what
almost every node alarm tells the operator to do — and doing it killed the
nodes, this node missed them, and it raised a **HALT** that blocked the arm
immediately after it had been fixed. Measured, not theorised: the log read

```
ALARMA parada (fault): dejo de responder:
    motion_controller, input_router, route_manager
```

So whoever is about to kill nodes says so first, through **`~/expect_restart`**.
`restart_app.sh` calls it before it kills anything.

**It does not turn the watching off.** Conditions are still evaluated and still
published on `/active_alarms`, so nothing is hidden. The only thing that stops
is a missing node becoming an *alarm* while the window lasts.

**Only nodes go quiet.** An arm fault or a joint outside its travel still alarms
during a restart, and that is the point of doing it per-check instead of with a
blanket mute: somebody restarting software does not explain the arm falling
over.

**The window closes when the layer comes back, not when the timer runs out.**
`restart_grace` is a limit of patience, not a duration — letting it run out in
full would turn every restart into half a minute in which a node could really
die with nobody saying so.

It closes only after it has **seen** somebody leave. The announcement arrives
*before* the kill, so for the first seconds everything is still alive; without
that condition the window shut itself before the thing it existed to cover had
begun, and the alarm came back exactly as before. That bug survived one round of
testing and was caught by the second half of the check — the half that asks
whether an *unannounced* death still alarms.

## Severity: what an alarm DOES

The categories are IEC 60204-1's, and the one that is **missing** matters most.

```
NOTICE       shown and logged; nothing blocked
BLOCK        start nothing new; what is running may finish
HALT         controlled stop NOW, power kept          (cat. 2)
DEENERGISE   power removed, rearm required           (cat. 0)
```

**Nothing de-energises except the arm actually going over.** De-energising a
gravity-loaded joint to protect somebody can create the hazard it meant to
prevent: the arm falls. A lost encoder is serious for the machine and dangerous
to nobody, so it stops the arm and leaves it holding.

`FAULT_TILT_CRITICAL` is the single exception, and it earns it. Past the tipping
point the assembly is going over on gravity; holding position is a fiction, the
motors are being back-driven, and staying energised damages them without helping
anyone. It is also the one hazard the system can see and a person cannot — which
is exactly what the estop button covers the other way round.

**If you are adding an alarm and reaching for `DEENERGISE`, the answer is almost
certainly `HALT`.**

Note also that a node dying is `BLOCK`, not `HALT`: nothing about the arm has
changed, its position is still trustworthy, and clamping it between two taught
points because the gripper manager died is the sort of over-reaction that
teaches operators to ignore alarms.

Measured: an encoder fault announced mid-goal stops the arm 0.75 s later,
holding, with the drivers live.

**It never calls `clear_alarm`.** The condition going away is not the operator
having seen it. They clear it, and if it is still there this node raises it again
on the next check — the self-correcting loop `mode_manager` is built around.

## Busy is not degraded

`Heartbeat.busy()` means working and possibly slow to answer; `degraded()` means
something is wrong. Keeping them apart is what lets a route in flight stay
ordinary. A watchdog that could not tell them apart would either alarm on every
movement or learn to ignore the alarms that matter.

## If you are extending this

**To watch a new node**: add it to `core_nodes` or `optional_nodes`. It only
needs to construct a `Heartbeat`; nothing else is required of it.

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
