> Spanish version: [../../es/packages/barc_system_watchdog.md](../../es/packages/barc_system_watchdog.md)

# barc_system_watchdog

**Watches the other nodes, and bridges the arm's own safety.** It is the only
node that talks to the arm about the emergency stop. It stands in for the arm's
button while there is no arm, and it orders the arm's stop, which `arm_control`
carries to the firmware over USB and WiFi. It is also the only node that decides
whether a symptom is a fault.

Everything else reports. This judges. `mode_manager` is told.

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_system_watchdog/`, and the
Python module is `barc_system_watchdog/` inside it. The node class is gathered
from partial classes (mixins), one per responsibility. They share the state of
one object, and each lists in its module docstring the node attributes it reads
and writes. Every function is described in the file it lives in.

| File | Responsibility |
|------|----------------|
| `system_watchdog_node.py` | The map of the node: header, imports, the class that gathers the partial classes, its wiring (`__init__`: every parameter, publisher, subscription, client, service and timer) and `main`. |
| `alarm_rules.py` | Pure logic, no ROS node. Turns what the watchdog sees into an alarm tuple `(cause, severity, detail, action)` or `None`: `arm_fault_alarm`, `joint_limit_alarm`, `nodes_alarm`. |
| `seams.py` (`SeamsMixin`) | Who drives `/estop_button` and `/arm_fault`: the simulated button and faults, and handing them to the firmware over USB and WiFi. |
| `readings.py` (`ReadingsMixin`) | What is stored from the nodes and the arm (heartbeats, joint positions, the arm's fault), and forgetting the arm's readings when its session ends. |
| `arm_bridge.py` (`ArmBridgeMixin`) | The orders to the arm: the emergency stop, the drives, the release of the power cut, retrying an unconfirmed stop. Holds `ARM_ESTOP_TIMEOUT` and `ALL_DRIVERS`. |
| `judging.py` (`JudgingMixin`) | The periodic check: what is wrong, what is listed, what is raised; `/link_ok`. Holds `_check` and the three thin `_check_*` methods that call `alarm_rules`. |
| `notices.py` (`NoticesMixin`) | Announced absences: the restart window and the on-demand stops. Holds `BACK_FRESH`. |
| `alarms.py` (`AlarmsMixin`) | The output: `/active_alarms`, and raising to `mode_manager` with the one automatic power cut. Holds `RERAISE_EVERY`. |
| `launch/system_watchdog.launch.py` | Launch file; exposes `startup_grace` and `simulated_estop_button`. |
| `test/` | Tests of the node, of the pure rules in `test_alarm_rules.py`, and the flake8 check. |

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

A node can do precisely that (alive, burning a core, answering nothing), and a
caller that fires and forgets reads the silence as success. When a node's
executor stops turning, the timer behind its heartbeat stops too, and **the
silence is the signal**.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **Latched.** Everything wrong right now, not just the worst. Republished on every check, empty list included. |
| `/link_ok` | `std_msgs/Bool` | **Volatile**, and republished on every check. Is the arm reachable. |
| `/estop_button` | `std_msgs/Bool` | **Latched.** The physical button. On change only. Only while it simulates the button: with USB or WiFi open the publisher is destroyed and the arm's firmware publishes the topic. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Its own. It is not exempt. |
| `/arm_fault` | `arm_interfaces/ArmFault` | Only while `simulated_arm_faults` is true and a fault is injected with SIM or no port, standing in for the firmware. The node then receives its own message through its subscription, so the path is identical to the real one. |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Liveness and reported symptoms. |
| `/joint_states` | `sensor_msgs/JointState` | Link health, and joint travel. |
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** Commanding the virtual estop (`estop_sw`) and the arm's drivers (`drives`, a mask). |
| `/arm_fault` | `arm_interfaces/ArmFault` | What the arm says is wrong with itself: the fault and the joint (1..6, 0 for none), no text. Kept until the arm says otherwise **or the phase leaves CONNECTED**. |
| `/link_state` | `barc_interfaces/LinkState` | **Latched**, like `mode_manager`. For two things: the port, which decides who drives the button and the faults (see *The port decides who drives them*), and the phase leaving CONNECTED, to forget the arm's last fault and joint positions (see *What the arm said belongs to its session*). |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/expect_restart` | `std_srvs/Trigger` | "I am about to kill nodes on purpose." See *A deliberate restart is announced*. |
| `~/expect_stop/<node>` | `std_srvs/Trigger` | One per on-demand node: "I am about to stop this one on purpose." See *On-demand nodes*. |
| `~/simulate_estop_button` | `std_srvs/SetBool` | Press or release the button by hand. Exists only while `simulated_estop_button` is true. **SIM or no port only**: refused, saying why, while USB or WiFi is open. |
| `~/simulate_arm_fault` | `barc_interfaces/SimulateFault` | Make the arm report a fault. Exists only while `simulated_arm_faults` is true. **SIM or no port only**, like the button. |

### Calls
| Service | Type | Purpose |
|---------|------|---------|
| `mode_manager/raise_alarm` | `barc_interfaces/RaiseAlarm` | The alarm it judged. |
| `arm_control/estop` | `std_srvs/SetBool` | The arm's emergency stop over USB and WiFi: `true` engages it, `false` releases it. See *The emergency stop, both directions*. |
| `arm_control/set_drives` | `barc_interfaces/SetDrives` | The arm's drivers over USB and WiFi, a mask (bit j = `joint_(j+1)`) from `SystemState.drives`. See *The drivers, the same way*. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `core_nodes` | `mode_manager`, `link_manager`, `motion_controller`, `input_router` | Must be there. Absent is an alarm. `input_router` is core because it is the only door: without it no command from anybody gets in. `link_manager` is core because without it no port is opened or closed. |
| `optional_nodes` | `routine_manager`, `tool_manager` | May simply not have been launched. **The launcher overrides this**, see below. |
| `on_demand_nodes` | `gamepad_driver` | Switched on and off while the rest runs. See *On-demand nodes*. A node listed here and in `optional_nodes` is on-demand; one in `core_nodes` is never on-demand. |
| `restart_hint` | `""` | Appended to the remedy of a core node, if the installation has one. |
| `check_rate` | 2.0 | Hz. |
| `restart_grace` | 35.0 | s. The limit of patience of `expect_restart` and `expect_stop`, not their length. Past it, the window expires. |
| `heartbeat_timeout` | 3.0 | s. Silence before a node counts as gone. |
| `joint_state_timeout` | 1.0 | s. Silence before the link counts as down. |
| `startup_grace` | 20.0 | s. See below. |
| `alarm_debounce` | 3 | Consecutive bad checks before raising. |
| `joint_names` | `joint_1`..`joint_6` | The joints whose travel is checked, in the order of the limits. |
| `joint_limits_lower` | from the URDF | rad. What travel is checked against. |
| `joint_limits_upper` | from the URDF | rad. |
| `joint_limit_margin` | 0.02 | rad. A joint parked on its stop is not a fault. |
| `simulated_estop_button` | true | **The seam**: whether this install can simulate the button at all. When it can, the port decides when: never over USB or WiFi. |
| `simulated_arm_faults` | true | The same seam for `/arm_fault`. |

**`startup_grace` is not politeness.** `launch_barc.sh` brings the nodes up
several seconds apart, and alarming on one that has not been launched yet would
make the system unusable exactly when it is being started. Nothing at all is
judged while it lasts: the check returns early and reports `busy`, so
`/active_alarms` is not published either. `/link_ok` is published throughout.

### How the launcher starts it

`launch_barc.sh` runs this node **second**, right after `mode_manager` and
before `link_manager`, and by hand rather than through
`launch/system_watchdog.launch.py`:

```
ros2 run barc_system_watchdog system_watchdog --ros-args -p core_nodes:="[...]" -p optional_nodes:="[...]" -p on_demand_nodes:="[...]"
```

Second because it is the only publisher of `/link_ok` and the one that answers
`expect_restart`, and `link_manager` does not move on to the clock restart
without `/link_ok`. Not judging a half-started system is `startup_grace`'s job:
the core nodes after it are launched within the next 12 s and beat before it
ends. `launch/system_watchdog.launch.py` exposes only `startup_grace` and
`simulated_estop_button`, and the two lists are exactly what the launcher has to
compute, which is why that path is not used.

`core_nodes` comes from the same list `launch_barc.sh --status` reports:
`mode_manager link_manager motion_controller input_router`. The optional list
cannot come from **looking at what is running**, because nothing is running yet:
it is what this launch asks for, plus whatever was already up. The launcher's
candidates are wider than this package's default: `routine_manager
tool_manager barc_gui barc_translator`, so the interface normally ends up on the
watched list too. The pad is never among them: the launcher always passes it as
on-demand, asked for or not, because it can be switched on later from the
interface or a terminal (see *On-demand nodes*). A requested optional node that
fails to start raises nothing, because an optional node is only spoken of once it
has beaten and gone quiet (`alarm_rules.nodes_alarm`), and the launcher's
closing count names it instead.

**Of those, `barc_gui` only listens.** It subscribes to `/node_heartbeat` to
draw the panel (`barc_gui/src/bridge.cpp`); `barc_translator` builds a
`barc_utils.heartbeat.Heartbeat`. A node in the optional list that has never
spoken is silently ignored, which is what the never-appeared check being
core-only buys, so naming `barc_gui` there is harmless. It also means that a
`barc_gui` that dies or wedges is not seen here, because it sends no heartbeat.

If a watchdog is already running, the launcher leaves it alone ("already up,
left alone: watchdog"). The running one keeps the lists it was started with.

## `/link_ok`

Says whether the arm is talking: `/joint_states` is arriving, fresher than
`joint_state_timeout`. In simulation the arm's stand-in is the simulator; over
USB and WiFi the samples are the firmware's, through the micro-ROS agent. The
same test serves the three ports.

`mode_manager` gates every motion on this, through its parameter
`require_link_for_motion` (default true).

Deliberately **not** debounced against a count: at 200 Hz, a second of silence is
already two hundred missing messages, and waiting longer to admit the arm is
gone is not caution.

**Republished on every check, not only when it changes**, and with the default
(volatile) profile. Both halves matter, and they are the opposite of the choice
made for `/estop_button` one section down. `mode_manager` gives the report an
expiry date (silence stops authorising motion), so a topic that only spoke on
change would look exactly like a dead watchdog. And because this publisher is
volatile, a reader asking for `TRANSIENT_LOCAL` would be QoS-incompatible and
would never connect at all.
[`test_estop_qos.py`](../../../projects/barc/ros2_ws/src/barc_mode_manager/test/test_estop_qos.py)
in `barc_mode_manager` pins both sides of that asymmetry.

## The emergency stop, both directions

The task at the arm is identical whichever way it starts (de-energise and stop),
and only the propagation differs. The full protocol is in the
[`barc_mode_manager` README](../../../projects/barc/ros2_ws/src/barc_mode_manager/README.md#the-estop-follows-iso-13850).
This node is the half that touches the arm.

```
physical  button --> firmware (no ROS) --> /estop_button --> mode_manager: latches
                     (HERE instead, simulated, with SIM or no port)
virtual   mode_manager latches --> HERE --> arm_control ~/estop --> firmware
                                   firmware --> ExecStatus.stop --> arm_control
                                   (with SIM or no port: logged, no more)
```

**Inbound**: `/estop_button` carries the physical button: the firmware publishes
it over USB and WiFi, and this node with the simulator or no port. It is
published **on change, never on a timer**: a node repeating "not pressed" twice
a second would be asserting something it cannot know, and would fight anything
else driving the topic. It is latched, so a `mode_manager` that starts later
learns the button is down instead of believing the arm is safe to move.

**Publishing it latched only works if the other end reads it latched**, and that
is the half that lives in the other package: `mode_manager` subscribes to this
topic with `TRANSIENT_LOCAL` and to `/link_ok` with the default volatile
profile. Read one way it is inconsistent; it is the two publishers here that
make it right, and `test_estop_qos.py` is what stops somebody tidying them into
agreement. The symptom of getting `/estop_button` wrong is specific and bad:
restart the application layer with the button pressed and `mode_manager` comes
back reporting IDLE with all three permissions true.

**Outbound**: a virtual estop is commanded by **watching `estop_sw`** on
`/system_state`, not by a service call (`ArmBridgeMixin._on_state`). Going
through the state topic is what keeps the hardware and the reported state from
disagreeing: if the GUI could de-energise the arm without `mode_manager`
knowing, the two would drift apart in the one situation where they must not.

**The order says STOP.** It does not say which joints to de-energise: that is
firmware policy and must never travel as a ROS message. J2, J3 and J5 hold the
arm against gravity, and a stale config that dropped them would turn a safety
stop into a fall.

**Over USB and WiFi the order goes through `arm_control`**, the only node that
talks to the firmware. `_command_arm_estop` (in `arm_bridge.py`) calls its
`~/estop` (`std_srvs/SetBool`) with `estop_sw`: `true` when the stop is latched
and `false` on the rearm. `arm_control` publishes it as `arm_interfaces/Estop`
and repeats it every `estop_repeat` seconds (0.5 by default) while it holds. On
the firmware side the stop brakes every joint at its maximum deceleration (not
along the path), empties its ring, cuts the drivers but J2, J3 and J5, and stays
stopped until released. The call never blocks this node: it goes out with
`call_async`, and one line says how it went:

| What happened | The line in `/ui/event_log` |
|---|---|
| `arm_control` took the stop | WARN "STOP sent to the arm over USB" (or WiFi) |
| `arm_control` took the release | INFO "stop release sent to the arm over USB" |
| `arm_control` refused it | WARN "STOP not sent to the arm over USB: `<why>`" (the same for a release) |
| `arm_control` is not there, or did not answer within `ARM_ESTOP_TIMEOUT` (1 s) | WARN "STOP not sent to the arm over USB: arm_control did not answer; the motion is held through motion_controller" |
| the same for a release | WARN "stop release not sent to the arm over USB: arm_control did not answer; the arm stays stopped: stop and rearm again" |
| with the simulator or no port | WARN "[sim] would be sent to the arm: STOP (no firmware connected)" |

A stop that was not confirmed is sent again, quietly, as soon as `arm_control`'s
service is there (`_retry_arm_estop`, called by every check), for as long as the
stop stands: an `arm_control` that starts or restarts holds no stop of its own.
Meanwhile the motion is held anyway: `motion_controller` holds the arm on the
estop edge and `mode_manager` refuses every motion until the rearm.

**The rearm stays `mode_manager`'s.** A release from here clears only the host's
stop in the firmware; with the physical button down, `rearm` is refused and the
firmware keeps `STOP_BUTTON` until the button is released.

### The drivers, the same way

The drivers are commanded the way the stop is: by **watching `drives`** on
`/system_state`, the mask of the drivers `mode_manager` orders on. It is 63 when
the arm is armed and 0 when it is disarmed (also on a stop, whose own cut needs
no order, but the mask is sent all the same so the firmware keeps them off after
the release), and another mask after one driver was changed by hand. Every
change of the mask goes to `arm_control`'s `~/set_drives`
(`barc_interfaces/SetDrives`), which sends `arm_interfaces/Drives`, with `armed`
= `drives_enabled`: whether the order is BARC's arming. Energised is not armed:
all six on by hand go as 63 with `armed` false, and a change of `armed` alone is
sent too. The firmware gets the mask only; `arm_control` keeps `armed` for BARC's
own rule (no zero nor control-mode change while armed). A single bool could not
say "J2, J3 and J5 only" nor "every driver but one", which is why the order is a
mask.

| What happened | The line in `/ui/event_log` |
|---|---|
| `arm_control` took the order | INFO "drives on sent to the arm over USB" (the arming), "every driver on by hand ...", "drives off ...", or "drivers J1, J2, J3, J5, J6 on, the rest off ..." |
| `arm_control` refused it | WARN "drives on not sent to the arm over USB: `<why>`" |
| `arm_control` is not there | WARN "drives on not sent to the arm over USB: arm_control is not answering" |
| with the simulator or no port | INFO "[sim] would be sent to the arm: drives on (no firmware connected)" |

It is not retried: with the drives off the arm does not follow the HOME that
comes next, `motion_controller`'s goal fails saying so, and the operator
disables and enables again. Whether the firmware obeyed is not this node's to
judge: it answers in `ExecStatus.drives`, and `arm_control` publishes it on
`/arm_readiness`.

### The port decides who drives them

With the simulator, or with no port, nobody else can drive `/estop_button` or
`/arm_fault`, so this node does: the button through `~/simulate_estop_button`,
which is what makes the entire ISO 13850 sequence demonstrable without a
mushroom to twist (press, watch `rearm` be refused, release, rearm), and the
faults through `~/simulate_arm_fault`. This is the block `seams.py`.

**Faking an engage is harmless; faking a release is not.** Releasing a physical
latch from software is exactly what the protocol exists to prevent. So the
moment `/link_state` says USB or WiFi, the button and the faults are the arm's
own, reported by its firmware through the micro-ROS agent, and this node lets go
of them:

- its `/estop_button` publisher is **destroyed**, not just silenced, so that its
  last latched sample is not handed to a reader that joins later; a second voice
  on that topic would be software able to contradict the mushroom;
- both services still exist and **refuse**, saying why: "the stop button is the
  arm's own over USB: its firmware reports it, and it is not simulated";
- one INFO line in `/ui/event_log` says so ("over USB the stop button and the arm
  faults come from the arm's firmware: not simulated").

Back on the simulator or with no port, the publisher is created again and the
simulated button is republished in the position it was left in, with a line
saying so. `simulated_estop_button` and `simulated_arm_faults` say whether an
install has the seams at all; the port says when they apply, and nobody flips a
parameter to go to the real arm.

The firmware's `/estop_button` has to be what this node's was: `std_msgs/Bool`,
RELIABLE and TRANSIENT_LOCAL, so that `mode_manager`'s latched subscription
receives it, including the sample already published when it joins.

## What it works out, and what it is told

Two different things, and keeping them apart is the point.

**Worked out from ROS**, because that is what this node can see (`nodes_alarm`
and `joint_limit_alarm` in `alarm_rules.py`):

| Condition | Alarm | Severity |
|-----------|-------|----------|
| A joint outside its travel | `ALARM_JOINT_LIMIT` | `HALT` |
| `motion_controller` stopped beating | `ALARM_OTHER`, naming it | `HALT` |
| Another **core** node stopped beating | `ALARM_OTHER`, naming it | `BLOCK` |
| Only **optional** (or on-demand) nodes stopped beating | `ALARM_OTHER`, naming them | `NOTICE` |
| A **core** node that never appeared | `ALARM_OTHER`, naming it | `BLOCK` |
| A node reporting itself degraded | `ALARM_OTHER`, its own words | `BLOCK` |
| Only **`link_manager`** reporting itself degraded | `ALARM_OTHER`, its own words | `NOTICE` |

**A node going quiet is three different answers, not one.** With the node that
moves the arm gone, stopping is moot, but saying `HALT` keeps the reported state
honest. Another core node is `BLOCK`: nothing about the arm has changed and its
position is still trustworthy, so refusing new work is enough.

**Losing an optional node only warns.** It holds no privilege over the arm: a
screen or a pendant that goes away takes nothing with it, and closing the
interface's window stops nothing. Making it `BLOCK` would leave the arm refusing
every command because somebody had shut the GUI, which is both a lie about the
danger and the fastest way to teach an operator that alarms are noise. It is
still reported, with the same detail, so the disappearance is never silent. And
the remedy line follows the severity: core nodes get *"restart the application
layer, and check its log"*, an optional one gets *"it blocks nothing; launch it
again whenever you like"*.

**Never appearing is checked for core nodes only.** An optional node that was
never launched produces nothing at all, not even a notice.

Only one of these ever becomes the **raised** alarm. The node check returns the
first of silent / never-appeared / degraded that it finds, and across the three
checks the priority is arm fault, then joint travel, then nodes. Everything found
is still reported; that distinction has its own section further down.

**Told by the arm** on `/arm_fault`, and only translated here
(`arm_fault_alarm` in `alarm_rules.py`):

| Fault | Alarm | Severity |
|-------|-------|----------|
| `FAULT_TILT_WARN` | `ALARM_TILT` | `HALT` |
| `FAULT_TILT_CRITICAL` | `ALARM_TILT` | **`DEENERGISE`** |
| `FAULT_ENCODER_LOST` | `ALARM_ENCODER_LOST` | `HALT` |
| `FAULT_ENCODER_BUS` | `ALARM_ENCODER_BUS` | `HALT` |
| `FAULT_DRIVER` | `ALARM_DRIVER_FAULT` | `HALT` |
| `FAULT_FOLLOWING` | `ALARM_ENCODER_MISMATCH` | `HALT` |

**The words are this node's.** `ArmFault` lives in `arm_interfaces`, with fixed
sizes for the firmware: a fault number and a `joint` number (1..6, 0 when the
fault is about no joint), no header and no text. Each fault's detail and action
are written here, the joint shown as "(joint_N)": "no encoder reading (joint_3)",
"driver de-energised for no reason (joint_5)", "a joint does not follow its
order (joint_2)". A fault number this node does not know is "the arm reports an
unknown fault (N)", `ALARM_OTHER`, `HALT`.

**The thresholds are not here, and must not be.** The firmware holds the sensor
and has to act on it whether or not ROS is listening, so a tilt limit living in a
ROS parameter would be a second opinion that is wrong exactly when it matters.
The arm names the fault; this node maps it. That mapping is a table, not a
judgement: the deciding already happened where the sensor is.

### Core and optional

An **optional** node may simply not have been launched, and alarming about one
nobody asked for teaches an operator that the alarm state means nothing.

But being optional buys silence about **never appearing**, not about **dying**: a
node that was running and went quiet is still a crash, and is still reported
whichever list it is in. That is the whole distinction: absent versus gone. What
being optional changes is the severity, `NOTICE` instead of `BLOCK`, so the arm
keeps working while the operator reads it.

An optional node that never existed raises nothing; the same node killed while
running raises after `heartbeat_timeout` plus `alarm_debounce` checks, naming it.

### On-demand nodes

An **on-demand** node is switched on and off while the rest runs: the pad, from
the interface's Utilities menu or `barc_cmd.sh pad on|off`, both through
[`projects/barc/scripts/gamepad.sh`](../../../projects/barc/scripts/gamepad.sh).
For it, going away is not a fault in itself either, and this node cannot tell a
stop that was asked for from a crash: both are a heartbeat that stops. So
whoever stops it says so first, through `~/expect_stop/<node>`, as a restart
does through `~/expect_restart`:

| What happens | What this node does |
|--------------|---------------------|
| Never switched on | Nothing: it is not missing, like an optional node |
| Stopped after its notice | Forgotten as soon as it has been quiet for `BACK_FRESH` (1.5 s), before the heartbeat timeout could call it silent: nothing listed, nothing raised, and a line `<node> stopped on request; watched again when it beats` on `/ui/event_log`. Watched again from its first beat when switched back on |
| Quiet with no notice | It died on its own: listed and raised as an optional node is, `NOTICE`, which blocks nothing |
| Notice, and still beating after `restart_grace` | The notice is dropped and it is watched as ever |

A notice for a node that is already quiet forgets it too: switching off a pad
that died is the operator saying it is not wanted, and its `NOTICE` goes.
`test/test_on_demand.py` pins the four rows. The block lives in `notices.py`.

### The remedy for a core node is always "restart the layer"

Never "launch that node". A node that is wedged rather than dead is still
holding its topics, and launching another on top gives two instances fighting
over them. One instruction covers both cases and cannot produce that.

An **optional** node is the exception, and only because the danger it creates is
none: nothing is blocked, so the remedy says so: *"it blocks nothing; launch it
again whenever you like"*. Restarting the whole layer to get a pendant back would
be a heavier cure than the disease.

`restart_hint` is appended to the core remedy (`restart the application layer:
<hint>`), for installations where "restart the layer" needs a command or a
location to be actionable. It is empty by default, and `launch_barc.sh` does not
set it.

## It reports every condition, and raises one

All checks run: a short circuit would hide every fault behind the first. With the
arm past its travel, nobody would ask whether a node had also gone quiet, and an
interface asking "how many alarms are there" could only invent the answer.

Every condition found is published on **`/active_alarms`**
(`barc_interfaces/ActiveAlarms`, latched). What gets **raised** through
`mode_manager/raise_alarm` is one, the first in priority order: arm fault, then
joint travel, then nodes.

There are **three checks, so at most three entries**, not one per node: the node
check produces a single `Alarm` whose detail names everyone it found, as in
`stopped responding: motion_controller, input_router`. The list is a list of
*conditions*, not of nodes.

```
/active_alarms      everything wrong, for reporting
raise_alarm         the first in priority, for deciding
```

Keeping those apart is the point. A list is for a human reading a screen; a
decision needs one answer, and the order that produces it was chosen for a
reason: the arm being outside its travel outranks a node being quiet, because one
is about the machine and the other about the software watching it. The order is
set in `JudgingMixin._check` (`judging.py`).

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

That would turn the remedy into the disease. "Restart the application layer" is
what almost every node alarm tells the operator to do, and doing it kills the
nodes, this node misses them, and it would raise a **HALT** that blocks the arm
immediately after it had been fixed:

```
ALARM halt (fault): stopped responding:
    motion_controller, input_router, routine_manager
```

So whoever is about to kill nodes says so first, through **`~/expect_restart`**.
`restart_app.sh`, `restart_clock_nodes.sh` and `link_manager` call it before they
kill anything. `link_manager` calls it before the clock restart it runs on the
port's clock (`restart_clock_nodes.sh sim` or `real`), which restarts
`motion_controller` and `tool_manager`, and the two go quiet for the seconds that
takes.

**It does not turn the watching off.** Conditions are still evaluated and still
published on `/active_alarms`. What stops is a missing node becoming an *alarm*
while the window lasts, and the nodes being restarted are not listed either: a
node that stopped beating inside the window, and one seen leaving it (a beat and
a half without a heartbeat) that is back and still settling. The relaunched
`motion_controller`, for example, says "no /system_state" until the latched state
reaches it. They are not facts yet, and listing them would put "stopped
responding" on every screen for the seconds between the kill and the first
heartbeat. If one does not come back, or does not settle, the window expires and
it is listed, and raised, as ever.

**Only nodes go quiet.** An arm fault or a joint outside its travel still alarms
during a restart, and that is the point of doing it per-check instead of with a
blanket mute: somebody restarting software does not explain the arm falling over.

**The window closes when the layer comes back, not when the timer runs out.**
`restart_grace` is a limit of patience, not a duration: letting it run out in
full would turn every restart into half a minute in which a node could really die
with nobody saying so.

It closes only after it has **seen** somebody leave. The announcement arrives
*before* the kill, so for the first seconds everything is still alive; without
that condition the window would shut itself before the thing it exists to cover
had begun. Leaving is going quiet: a node that reports itself degraded is still
there, and taking that for a departure would close the window as soon as it
recovered, before anybody was killed.

And **back means every node beating within a beat and a half** (`BACK_FRESH`,
1.5 s), not within the heartbeat timeout. The nodes of one restart are killed
together and come back one by one; judged on the timeout, the first one back
would close the window while the last beat of the one still starting is younger
than 3 s, and that one would read as "stopped responding" a moment later, with
the window already shut.

**And when nobody leaves, the timer closes it.** After `restart_grace` seconds
the window expires whatever has happened, and a core node that is absent is an
alarm again. That is the backstop for whoever announces and then kills nobody, or
kills and never relaunches.

Both ends use `time.monotonic()`: on the ROS clock a `use_sim_time` node would
make the window last whatever Gazebo says, and a node could die inside it
unreported. At a start from the desktop icon the announcement arrives during the
startup grace, before this node is judging anything, so nobody is ever seen
leaving and coming back, and the expiry is what ends the window.
`test/test_restart_window.py` announces a restart, kills nobody, and checks that
`not running: motion_controller` is raised once the window runs out. The block
lives in `notices.py`.

## A lost link is not an alarm here

`link_manager` reports itself **degraded** only in `LINK_LOST`, while it
relaunches a piece of the open port that died, and says which in its detail. That
arrives here like any other degraded heartbeat, but a `BLOCK` would block nothing
new: with `/link_state` out of `CONNECTED`, `mode_manager` is already
`DISCONNECTED` and has already taken every permission away.

What a `BLOCK` would do is **latch**. This node never calls `clear_alarm`, so once
the link came back the header would go from `DISCONNECTED` straight to `ALARM
"link_manager: ..."`, with `/active_alarms` already empty: a stop with no cause
left to find, which is exactly what this node exists not to produce. A degraded
`link_manager` is NOTICE, not BLOCK: the loss of link already blocks through
`DISCONNECTED`.

So when **every** degraded heartbeat comes from `link_manager`, the alarm is
`NOTICE`: still raised, still in `/active_alarms` and the event log with the
node's own words, and blocking nothing. `mode_manager` shows a `NOTICE` rather
than entering `ALARM`, so on reconnecting the mode goes back to `IDLE`. If any
other node is degraded in the same check it stays `BLOCK`: that symptom is not
one `DISCONNECTED` covers. `mode_manager` withdraws the `NOTICE` on its own once
this node stops listing its cause in `/active_alarms` (see *Alarms say what they
DO* in the
[`barc_mode_manager` README](../../../projects/barc/ros2_ws/src/barc_mode_manager/README.md#alarms-say-what-they-do)).

## What the arm said belongs to its session

A fault from `/arm_fault` is kept while the port lasts: the last one received
stays in `/active_alarms`, and is re-raised every twentieth check
(`RERAISE_EVERY`), until the arm says `FAULT_NONE`. After a Close nothing says
that, because the port is gone, so a fault is forgotten when leaving CONNECTED.

So this node reads `/link_state` (latched, the same profile as `mode_manager`)
and, **on the way out of CONNECTED** (to `LINK_LOST`, `DISCONNECTING`, whatever)
forgets the last `/arm_fault` and the last joint positions, with a line in the
log (`forgetting the arm fault of the session that ends (...)`). One connection
is one session; a real arm that still has the fault reports it again when it
comes back, and that report is the one that counts. The joint positions go for
the same reason: a joint left past its travel would otherwise keep re-raising
`JOINT_LIMIT` in NO_PORT from the old session's last sample. The block lives in
`readings.py` (`_on_link_state`).

**Only on leaving CONNECTED**, not on every other phase: `link_manager`
republishes CONNECTING as its detail advances, and a bridge that reports a fault
while the link is still being made must not have it wiped by the next step. And
**this node still never clears an alarm** in `mode_manager`: whether the latched
alarm survives the Close is decided there, where the stop and the safety alarms
are kept.

`test/test_session_fault.py` pins it: a fault reported in CONNECTED is gone after
CONNECTED -> DISCONNECTING, and one reported during CONNECTING survives the next
CONNECTING.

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
anyone. It is also the one hazard the system can see and a person cannot, which
is exactly what the estop button covers the other way round.

**If you are adding an alarm and reaching for `DEENERGISE`, the answer is almost
certainly `HALT`.**

Note also that a node dying is `BLOCK` or `NOTICE`, never `HALT`, with the one
exception of `motion_controller`, in the table above. Nothing about the arm has
changed, its position is still trustworthy, and clamping it between two taught
points because the gripper manager died is the sort of over-reaction that teaches
operators to ignore alarms.

**`DEENERGISE` is the one alarm this node acts on itself.** Everything else is
reported to `mode_manager` and left there; raising a `DEENERGISE` also calls
`_command_arm_estop(True)` on the spot (`AlarmsMixin._raise`, `alarms.py`). It
goes out that way rather than through `estop_sw` because it is a fault the system
detected, not a stop anybody asked for: the arm still ends up de-energised, and
the reported state still says ALARM rather than ESTOP, which is the honest
description. The power cut is released when `mode_manager` stops showing the
alarm (`_follow_power_cut`, `arm_bridge.py`).

**Raising never blocks.** The alarm goes out with `call_async` and is not
awaited, and if `mode_manager/raise_alarm` is not ready the condition is written
to the log instead. A watchdog that could be stalled by the node it is reporting
to would go quiet at the exact moment it matters. The same cause is re-raised
every twentieth consecutive check rather than twice a second, which keeps the
alarm true while the condition holds without burying the log.

**It never calls `clear_alarm`.** The condition going away is not the operator
having seen it. They clear it, and if it is still there this node raises it again
on the next check: the self-correcting loop `mode_manager` is built around.

## Busy is not degraded

`Heartbeat.busy()` means working and possibly slow to answer; `degraded()` means
something is wrong. Keeping them apart is what lets a routine in flight stay
ordinary. A watchdog that could not tell them apart would either alarm on every
movement or learn to ignore the alarms that matter.

## Which clock this node runs on

**Wall clock.** It is not launched with `use_sim_time`, and it does not need to
be: it never talks to the simulator, and everything it measures (how long since a
heartbeat, how long since `/joint_states`) is elapsed real time, taken with
`time.monotonic()`.

There is a second reason, particular to this node: **a watchdog on a clock that
Gazebo can pause is a watchdog that stops watching.** Pausing the simulator to
look at something is exactly when the ages it keeps must go on advancing, and on
`use_sim_time` every one of them would freeze while the arm sat there unwatched.

The same reasoning reaches the nodes it watches. Their heartbeat timer
(`barc_utils.heartbeat`) runs on the system's steady clock even in a node
launched with `use_sim_time`, so a heartbeat says whether that node's executor is
turning, not whether `/clock` is advancing. **A paused simulator does not raise a
HALT**: on the node's clock, a pause of Gazebo would silence the heartbeats of
`motion_controller` and `tool_manager`, and this node would declare them dead
after `heartbeat_timeout`. Their other timers still follow `/clock`; only the
heartbeat runs on the steady clock.

The general rule, what `/clock` costs per subscriber, and which nodes carry it
are in [`ARCHITECTURE.md`](../../../projects/barc/ARCHITECTURE.md#the-two-clocks)
under *The two clocks*.

It spins on a `MultiThreadedExecutor` with every callback in one
`ReentrantCallbackGroup`, so the periodic check is never blocked behind an
inbound heartbeat or the service call it makes.

## If you are extending this

**To watch a new node**: add it to `core_nodes`, `optional_nodes` or
`on_demand_nodes`. It only needs to construct a `Heartbeat`; nothing else is
required of it. If it is optional or on-demand, `launch_barc.sh` also has to know
about it (`OPTIONAL_NODES`, `ON_DEMAND_NODES`): the list it passes is built
there, and the parameter default never reaches the real system. A new core node
goes in its `APP_NODES`.

**To add a detectable fault**: add a pure function to `alarm_rules.py` returning
`(cause, severity, detail, action)` or `None`, add a thin `_check_*` method in
`judging.py` that calls it, and call that in `_check` alongside the others,
placing it in the list in order of severity: the list order is what decides
which one is *raised*, and everything in it is *reported*. Give it an `action` an
operator can actually perform: an alarm without a way out is a machine that has
stopped for reasons of its own. Add its cases to `test/test_alarm_rules.py`.

**To connect real hardware**: nothing to set. With USB or WiFi open the firmware
drives `/estop_button` and `/arm_fault` and this node stops simulating them (*The
port decides who drives them*), and the outbound order goes to the firmware
through `arm_control`'s `~/estop` (*The emergency stop, both directions*), and
the drivers' through its `~/set_drives`. A firmware that honours
`arm_interfaces`, `Estop` and `Drives` included, is all the arm needs on its
side; `_command_arm_estop` and `_command_arm_drives` (in `arm_bridge.py`) are the
two points here that know how the orders travel. How `arm_control` forwards them
is in its
[README](../../../projects/barc/ros2_ws/src/barc_arm_control/README.md).

**Do not** call `mode_manager/raise_alarm` from anywhere else. Nodes report
symptoms through their heartbeat; the debouncing that keeps a single bad reading
from stopping the arm only works if everything comes through here.
