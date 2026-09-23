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
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **Latched.** Everything wrong right now, not just the worst. Republished on every check, empty list included. |
| `/link_ok` | `std_msgs/Bool` | **Volatile**, and republished on every check. Is the arm reachable. |
| `/estop_button` | `std_msgs/Bool` | **Latched.** The physical button. On change only. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Its own. It is not exempt. |
| `/arm_fault` | `barc_interfaces/ArmFault` | Only while `simulated_arm_faults` is true, standing in for the firmware. It then subscribes to its own topic, which is the point: the path is identical to the real one. |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Liveness and reported symptoms. |
| `/joint_states` | `sensor_msgs/JointState` | Link health, and joint travel. |
| `/system_state` | `barc_interfaces/SystemState` | Commanding the virtual estop. |
| `/arm_fault` | `barc_interfaces/ArmFault` | What the arm says is wrong with itself. Kept until the arm says otherwise **or the phase leaves CONNECTED**. |
| `/link_state` | `barc_interfaces/LinkState` | **Latched**, like `mode_manager`. Only to see the phase leave CONNECTED and forget the arm's last fault and joint positions. See *What the arm said belongs to its session*. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/expect_restart` | `std_srvs/Trigger` | "Voy a matar nodos a proposito." Ver abajo. |
| `~/simulate_estop_button` | `std_srvs/SetBool` | Press or release the button by hand. **Simulator only.** |
| `~/simulate_arm_fault` | `barc_interfaces/SimulateFault` | Make the arm report a fault. **Simulator only.** |

### Calls
`mode_manager/raise_alarm`

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `core_nodes` | `mode_manager`, `motion_controller`, `input_router` | Must be there. Absent is an alarm. `input_router` is core because it is the only door: without it no command from anybody gets in. |
| `optional_nodes` | `route_manager`, `tool_manager`, `gamepad_driver` | May simply not have been launched. **The launcher overrides this**, see below. |
| `restart_hint` | `""` | Appended to the remedy, if the deployment has one. |
| `check_rate` | 2.0 | Hz. |
| `restart_grace` | 35.0 | Limite de paciencia de `expect_restart`, no su duracion. Pasado, la ventana caduca. |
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

**`startup_grace` is not politeness.** `launch_barc.sh` brings the nodes up
two to three seconds apart, and alarming on one that has not been launched yet
would make the system unusable exactly when it is being started. Nothing at all
is judged while it lasts: the check returns early and reports `busy`, so
`/active_alarms` is not published either.

### How the launcher actually starts it

`launch_barc.sh` runs this node **last**, and by hand rather than through
`launch/system_watchdog.launch.py`:

```
ros2 run system_watchdog system_watchdog --ros-args -p optional_nodes:="[...]"
```

Starting it earlier would be judging a system that is still coming up.
`launch/system_watchdog.launch.py` exposes only `startup_grace` and
`simulated_estop_button`, and `optional_nodes` is exactly the one the launcher
has to compute, which is why that path is not used.

The list it is given is built by **looking at what is running**, not at what was
asked for: a node that was requested and failed to start must not go in, or the
watchdog would alarm about something nobody can find. With no optional node up
the parameter arrives as `[]`, which is why the runtime list rarely matches the
default in the table above.

The launcher's candidate list is wider than this package's default. It is
`route_manager tool_manager gamepad_driver barc_gui barc_translator`,
filtered by what it finds alive — so the interface normally ends up on the
watched list too.

**Of those, `barc_gui` is the one that never beats.** It subscribes to
`/node_heartbeat` to draw the panel and publishes nothing on it;
`barc_translator` builds a `barc.heartbeat.Heartbeat`. A node in the
optional list that has never spoken is silently ignored — that is what the
never-appeared check being core-only buys — so naming `barc_gui` there is
harmless, and it also means **a `barc_gui` that dies or wedges is invisible
here**. Giving it a heartbeat is what would change that; nothing else has to.

That is also why relaunching over a live watchdog leaves it alone instead of
reconfiguring it: the running one keeps the optional list it was born with, so
the launcher prints a warning naming the list it would have used and tells you
to `stop.sh` first.

## `/link_ok`, and the workaround it retires

Says whether the arm is talking. In simulation the arm's stand-in is the
simulator, so it means `/joint_states` is arriving.

`mode_manager` gates every motion on this, which is why the whole system ran
with `require_link_for_motion:=false` until this node existed. **That workaround
can now go**, and `launch_barc.sh` runs `mode_manager` with no parameters
at all, so it takes the true default.

Deliberately **not** debounced against a count: at 200 Hz, a second of silence
is already two hundred missing messages, and waiting longer to admit the arm is
gone is not caution.

**Republished on every check, not only when it changes**, and with the default
(volatile) profile. Both halves matter, and they are the opposite of the choice
made for `/estop_button` one section down. `mode_manager` gives the report an
expiry date — silence stops authorising motion — so a topic that only spoke on
change would look exactly like a dead watchdog. And because this publisher is
volatile, a reader asking for `TRANSIENT_LOCAL` would be QoS-incompatible and
would never connect at all. `mode_manager/test/test_estop_qos.py` pins both
sides of that asymmetry.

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

**Publishing it latched only works if the other end reads it latched**, and that
is the half that lives in the other package: `mode_manager` subscribes to this
topic with `TRANSIENT_LOCAL` and to `/link_ok` with the default volatile
profile. Read one way it is inconsistent; it is the two publishers here that
make it right, and `mode_manager/test/test_estop_qos.py` is what stops somebody
tidying them into agreement. The symptom of getting `/estop_button` wrong is
specific and bad: restart the application layer with the button pressed and
`mode_manager` comes back reporting IDLE with all three permissions true.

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
| `motion_controller` stopped beating | `ALARM_OTHER`, naming it | `HALT` |
| Another **core** node stopped beating | `ALARM_OTHER`, naming it | `BLOCK` |
| Only **optional** nodes stopped beating | `ALARM_OTHER`, naming them | `NOTICE` |
| A **core** node that never appeared | `ALARM_OTHER`, naming it | `BLOCK` |
| A node reporting itself degraded | `ALARM_OTHER`, its own words | `BLOCK` |
| Only **`link_manager`** reporting itself degraded | `ALARM_OTHER`, its own words | `NOTICE` |

**A node going quiet is three different answers, not one.** With the node that
moves the arm gone, stopping is moot, but saying `HALT` keeps the reported state
honest. Another core node is `BLOCK`: nothing about the arm has changed and its
position is still trustworthy, so refusing new work is enough.

**Losing an optional node only warns**, and that is the one that had to be
argued. It holds no privilege over the arm — a screen or a pendant that goes
away takes nothing with it: closing the interface's window stops nothing, and
the system runs without it. Making it `BLOCK` left
the arm refusing every command because somebody had shut the GUI, which is both
a lie about the danger and the fastest way to teach an operator that alarms are
noise. It is still reported, with the same detail, so the disappearance is
never silent. And the remedy line changes with it: core nodes get *"reinicia la
capa de aplicacion, y revisa su log"*, an optional one gets *"no bloquea nada;
vuelve a lanzarlo cuando quieras"*.

**Never appearing is checked for core nodes only.** An optional node that was
never launched produces nothing at all, not even a notice — see below.

Only one of these ever becomes the **raised** alarm. The node check returns the
first of silent / never-appeared / degraded that it finds, and across the three
checks the priority is arm fault, then joint travel, then nodes. Everything
found is still reported; that distinction has its own section further down.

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
whichever list it is in. That is the whole distinction — absent versus gone. What
being optional changes is the severity, `NOTICE` instead of `BLOCK`, so the
arm keeps working while the operator reads it.

Measured: an optional node that never existed raises nothing; the same node
killed while running raises in 3.8 s, naming it.

### The remedy for a core node is always "restart the layer"

Never "launch that node". A node that is wedged rather than dead is still
holding its topics, and launching another on top gives two instances fighting
over them — which has happened here once already, with `input_router`. One
instruction covers both cases and cannot produce that.

An **optional** node is the exception, and only because the danger it creates is
none: nothing is blocked, so the remedy says so — *"no bloquea nada; vuelve a
lanzarlo cuando quieras"*. Restarting the whole layer to get a pendant back
would be a heavier cure than the disease.

`restart_hint` is appended to the core remedy, for deployments where "restart
the layer" needs a command or a location to be actionable. It is empty by
default, and `launch_barc.sh` does not set it.

## It reports every condition, and raises one

The checks used to be chained with `or`. That is a short circuit, so with the
arm past its travel nobody ever asked whether a node had also gone quiet: the
second condition was true, standing, and invisible to everyone. An interface
asking "how many alarms are there" could only invent the answer.

Now every check runs, and all of them are published on **`/active_alarms`**
(`barc_interfaces/ActiveAlarms`, latched). What gets **raised** through
`mode_manager/raise_alarm` is unchanged: still one, still the first in priority
order — arm fault, then joint travel, then nodes — so the decision about whether
the arm may move is made exactly as it was.

There are **three checks, so at most three entries**, not one per node: the node
check produces a single `Alarm` whose detail names everyone it found — `dejo de
responder: motion_controller, input_router`. The list is a list of *conditions*,
not of nodes.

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

**And when nobody leaves, the timer closes it.** After `restart_grace`
seconds the window expires whatever has happened, and a core node that is
absent is an alarm again. That is the backstop for whoever announces and then
kills nobody, or kills and never relaunches.

It did not use to expire. `~/expect_restart` stamped the deadline from the
node's ROS clock while `_check` compared it against `time.monotonic()` — epoch
seconds against seconds since boot — so the comparison stayed true for the life
of the process. The only way out was seeing somebody leave and come back, and
a start from the icon never shows that: the announcement arrives during the
startup grace, before this node is judging anything. From then on a core node
could die with no alarm for the rest of the session (E-02 of the connection
audit). Both ends now use `time.monotonic()`, and
`test/test_restart_window.py` announces a restart, kills nobody, and checks
that `no esta corriendo: motion_controller` is raised once the window runs out.

## A lost link is not an alarm here

`link_manager` reports itself **degraded** only in `LINK_LOST`, while it
relaunches a piece of the open port that died — `move_group`, with the
simulator — and says which in its detail. That
arrives here like any other degraded heartbeat, and it used to be turned into
the same `BLOCK` — which blocked nothing new: with `/link_state` out of
`CONNECTED`, `mode_manager` is already `DESCONECTADO` and has already taken
every permission away.

What it did do was **latch**. This node never calls `clear_alarm`, so once the
link came back the header went from `DESCONECTADO` straight to `ALARMA
"link_manager: ..."`, with `/active_alarms` already empty: a stop with no cause
left to find, which is exactly what this node exists not to produce (E-06 of
the connection audit; it only became visible once the restart window started
expiring, because the window that never closed was muting it).

So when **every** degraded heartbeat comes from `link_manager`, the alarm is
`NOTICE`: still raised, still in `/active_alarms` and the event log with the
node's own words, and blocking nothing. `mode_manager` shows a `NOTICE` rather
than entering `ALARMA`, so on reconnecting the mode goes back to `REPOSO`. If
any other node is degraded in the same check it stays `BLOCK` — that symptom is
not one `DESCONECTADO` covers.

Measured with `--puerto sim`, the restart window already expired: `move_group`
killed while connected gives `ALARMA aviso (fault): link_manager: move_group se
cerró, relanzando`, the link comes back 1.6 s later, and the mode goes
`DESCONECTADO -> IDLE` with `/active_alarms` empty. Before, it went to `ALARMA`
and stayed there. What was still left, `alarm_cause` 6 with severity *aviso*
in `/system_state` until somebody called `clear_alarm`, went with E-05:
`mode_manager` withdraws a `NOTICE` on its own once this node stops listing
its cause in `/active_alarms` (its README, *Alarms say what they DO*).

## What the arm said belongs to its session

A fault from `/arm_fault` used to be kept with no expiry: the last one
received stayed in `/active_alarms`, and was re-raised every twentieth check,
until the arm said `FAULT_NONE`. After a Close nothing says that — the port is
gone — so a lost encoder reported before closing showed as `1 activa(s)` in SIN
PUERTO and again on reconnecting (E-05 of the connection audit).

So this node reads `/link_state` (latched, the same profile as
`mode_manager`) and, **on the way out of CONNECTED** — to `LINK_LOST`,
`DISCONNECTING`, whatever — forgets the last `/arm_fault` and the last joint
positions, with a line in the log (`se olvida el fallo del brazo de la sesion
que termina (...)`). One connection is one session (D16); a real arm that
still has the fault reports it again when it comes back, and that report is
the one that counts (D5). The joint positions go for the same reason: a joint
left past its travel would otherwise keep re-raising `JOINT_LIMIT` in SIN
PUERTO from the old session's last sample.

**Only on leaving CONNECTED**, not on every other phase: `link_manager`
republishes CONNECTING as its detail advances, and a bridge that reports a
fault while the link is still being made must not have it wiped by the next
step. And **this node still never clears an alarm** in `mode_manager`:
whether the latched alarm survives the Close is decided there, and the stop
and the safety alarms (`TILT`, `DRIVER_FAULT`, `DEENERGISE`) do.

`test/test_fallo_sesion.py` pins it: a fault reported in CONNECTED is gone
after CONNECTED -> DISCONNECTING, and one reported during CONNECTING survives
the next CONNECTING.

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

Note also that a node dying is `BLOCK` or `NOTICE`, never `HALT` — with the one
exception of `motion_controller`, in the table above. Nothing about the arm has
changed, its position is still trustworthy, and clamping it between two taught
points because the gripper manager died is the sort of over-reaction that
teaches operators to ignore alarms.

Measured: an encoder fault announced mid-goal stops the arm 0.75 s later,
holding, with the drivers live.

**`DEENERGISE` is the one alarm this node acts on itself.** Everything else is
reported to `mode_manager` and left there; raising a `DEENERGISE` also calls
`_command_arm_estop(True)` on the spot. It goes out that way rather than through
`estop_sw` because it is a fault the system detected, not a stop anybody asked
for — the arm still ends up de-energised, and the reported state still says
ALARM rather than ESTOP, which is the honest description.

**Raising never blocks.** The alarm goes out with `call_async` and is not
awaited, and if `mode_manager/raise_alarm` is not ready the condition is written
to the log instead. A watchdog that could be stalled by the node it is reporting
to would go quiet at the exact moment it matters. The same cause is re-raised
every twentieth consecutive check rather than twice a second, which keeps the
alarm true while the condition holds without burying the log.

**It never calls `clear_alarm`.** The condition going away is not the operator
having seen it. They clear it, and if it is still there this node raises it again
on the next check — the self-correcting loop `mode_manager` is built around.

## Busy is not degraded

`Heartbeat.busy()` means working and possibly slow to answer; `degraded()` means
something is wrong. Keeping them apart is what lets a route in flight stay
ordinary. A watchdog that could not tell them apart would either alarm on every
movement or learn to ignore the alarms that matter.

## Which clock this node runs on

**Wall clock.** It is not launched with `use_sim_time`, and it does not need to
be: it never talks to the simulator, and everything it measures — how long since
a heartbeat, how long since `/joint_states` — is elapsed real time, taken with
`time.monotonic()`.

There is a second reason, particular to this node and worth stating on its own:
**a watchdog on a clock that Gazebo can pause is a watchdog that stops
watching.** Pausing the simulator to look at something is exactly when the ages
it keeps must go on advancing, and on `use_sim_time` every one of them would
freeze while the arm sat there unwatched.

The same reasoning reaches the nodes it watches. Their heartbeat timer
(`barc.heartbeat`) runs on the system's steady clock even in a node launched
with `use_sim_time`, so a heartbeat says whether that node's executor is
turning, not whether `/clock` is advancing. **A paused simulator no longer
raises a HALT**: before this, a 10 s pause of Gazebo silenced the heartbeats of
`motion_controller` and `tool_manager` and this node declared them dead 2.7 s
in (measured 2026-09-22). Their other timers still follow `/clock`; only the
heartbeat was moved.

The general rule, what `/clock` costs per subscriber, and which nodes carry it
are in [`ARCHITECTURE.md`](../../../ARCHITECTURE.md) under *The two clocks*.

It spins on a `MultiThreadedExecutor` with every callback in one
`ReentrantCallbackGroup`, so the periodic check is never blocked behind an
inbound heartbeat or the service call it makes.

## If you are extending this

**To watch a new node**: add it to `core_nodes` or `optional_nodes`. It only
needs to construct a `Heartbeat`; nothing else is required of it. If it is
optional, `launch_barc.sh` also has to know about it — the list it passes
is built there from the nodes it finds running, and the parameter default never
reaches the real system.

**To add a detectable fault**: add a `_check_*` returning
`(cause, severity, detail, action)` or `None`, and call it in `_check` alongside
the others, placing it in the list in order of severity — the list order is what
decides which one is *raised*, and everything in it is *reported*. Give it an
`action` an operator can actually perform — an alarm without a way out is a
machine that has stopped for reasons of its own.

**To connect real hardware**: set `simulated_estop_button` to false, drive
`/estop_button` from the firmware bridge, and replace the body of
`_command_arm_estop` with the outbound message. Nothing above those two points
changes.

**Do not** call `mode_manager/raise_alarm` from anywhere else. Nodes report
symptoms through their heartbeat; the debouncing that keeps a single bad reading
from stopping the arm only works if everything comes through here.
