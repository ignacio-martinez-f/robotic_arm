# mode_manager

Reports **what the system is doing** and decides **what it will accept**. It is
the only place where that policy lives, so no other node has to work it out:
they read the flags and obey.

It **authorises, it never commands motion**. Nothing here publishes a
trajectory, a jog or a goal. `motion_controller` is the only node that turns an
authorised request into movement, and keeping those two jobs apart is what makes
"who moved the arm" answerable with a single name.

## The state is reported, not granted

Modelled on a CNC controller, which shows `Idle` / `Run` / `Jog` rather than
asking an operator to declare a mode before sending a `G1`. **IDLE is the base
state**; asking for the work is what selects the others, and they end on their
own.

```
IDLE  --a jog step-->  JOG    --increment done-------->  IDLE
IDLE  --a goal------>  MOVE   --destination reached--->  IDLE
IDLE  --a route----->  AUTO   --route finished-------->  IDLE
IDLE  <--set_mode-->   TEACH   the one state you ask for
```

So this node does not hand out MOVE and then wait for somebody to use it. It
subscribes to `/execution_state`, which `motion_controller` publishes because it
is the only node that can know, and reports the state that follows.

What it still decides is whether the work may **start at all**: an estop, an
alarm or a dead link refuse every request, and that refusal is the authority.

**`set_mode` accepts only IDLE and TEACH.** Asking for JOG, MOVE or AUTO is
refused with the way to actually enter it — `"MOVE is not requested, it is
reported: send a goal to move_to_position"` — so a caller written against the
old model is told what replaced it instead of getting a bare rejection.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `sim_interfaces/SystemState` | **Latched** (`TRANSIENT_LOCAL`) and republished at `publish_rate`. |
| `/ui/event_log` | `sim_interfaces/EventLog` | State changes, estops, alarms. Already localised. |

`/system_state` is latched so a node or GUI starting later gets the current
state at once instead of sitting blind until the next tick. It is *also*
republished on a timer: a latched topic alone would keep serving a stale state
for ever if this node died, and a watchdog needs to notice that.

### Subscribes
| Topic | Type | Meaning if absent |
|-------|------|-------------------|
| `/execution_state` | `sim_interfaces/ExecutionState` | Assumed idle: the system reports its base state. |
| `/link_ok` | `std_msgs/Bool` | See `require_link_for_motion` below. |
| `/estop_button` | `std_msgs/Bool` | Is the **physical** button engaged. Mirrored, never written. |

`/link_ok` **expires**. Without that, a `system_watchdog` that died while the
link was green would leave this node authorising motion for ever on the strength
of one old message — and the node that would have noticed the watchdog was gone
is the watchdog. Silence has to mean no.

That is also what makes the watchdog safe to lose: the system stops authorising
work instead of collapsing, and the arm has already stopped by itself, because
the firmware halts when *it* stops hearing ROS. Each side fails safe without
depending on the other. Measured: motion refused 3.0 s after the watchdog dies,
authorised again 2.5 s after it comes back.

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/set_mode` | `sim_interfaces/SetMode` | Request IDLE or TEACH. Nothing else. |
| `~/set_reference_frame` | `sim_interfaces/SetReferenceFrame` | Frame for jog and cartesian goals. |
| `~/estop` | `std_srvs/Trigger` | Engage the stop. Never refused. |
| `~/rearm` | `std_srvs/Trigger` | Clear the estop latch. |
| `~/raise_alarm` | `sim_interfaces/RaiseAlarm` | Report a detected fault. |
| `~/clear_alarm` | `std_srvs/Trigger` | Leave the alarm state. |
| `~/set_zero` | `std_srvs/Trigger` | Mark the work origin **where the tip is now**. |
| `~/clear_zero` | `std_srvs/Trigger` | Forget it. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `publish_rate` | 5.0 | Hz for the state heartbeat. |
| `require_link_for_motion` | true | Refuse motion until `/link_ok` is true. |
| `link_timeout` | 3.0 | How long a `/link_ok` report stays believable. See below. |
| `default_frame` | `base_link` | |
| `available_frames` | `[base_link, end_efector]` | What `set_reference_frame` accepts. |
| `tcp_frame` | `end_efector` | The tip, for `set_zero`. A parameter because a gripper moves it. |

## The work origin lives here, not in a screen

`set_zero` reads where the tip is **from TF** and publishes it in `work_origin`
/ `work_origin_set`. It takes no argument on purpose: the zero is where the arm
IS, and letting it be typed would let somebody put the zero somewhere the arm
has never been.

**It is published because it must be shared.** A zero that only one interface
knew about would have the pendant and the screen measuring from different
places, and a `goto 0,0,0` would not go to the zero anybody marked.

`work_origin_set` is a separate field and not a convention about three zeros:
"no zero" and "zero at the base" are different answers, and a reader that only
looked at the numbers could not tell them apart.

**Translation only**, like GRBL's work offsets. Rotating the work frame changes
what a jog along +X means, so it belongs with the jog panel, not with a readout.

**Nothing moves relative to it yet.** For now it only changes what interfaces
display. Whoever wires goals to it has to decide what a relative goal means with
no zero set, and must refuse rather than quietly fall back to absolute.

## `mode` and `base_mode` are different questions

`mode` is what the arm is doing **now**. `base_mode` is what it returns to when
that ends: IDLE or TEACH.

**An interface should key on `base_mode`, not `mode`.** Jogging inside a
teaching session honestly reports `mode` JOG for as long as the arm moves, and
an interface keyed on `mode` would tear its teach panel down and rebuild it on
every nudge of the stick. `mode` belongs in the header; `base_mode` decides what
is on screen.

## The permission flags say what is authorised, not what may start

`allow_jog` / `allow_goal` / `allow_route` answer "is this **kind** of motion
authorised", not "may one start this instant".

`motion_controller` rereads its own flag **while it runs** — between the
segments of a route, before every jog increment — so the flag belonging to
whatever holds the arm stays true. Clearing it because the arm is busy makes a
running route withdraw its own authority at the first segment boundary and abort
itself, which is exactly what happened when it was written the other way.

The other two go false, so the flags still say what is on offer. **Whether a
second request of the same kind may start is settled inside
`motion_controller`**, which claims the arm under a lock: mutual exclusion needs
an instant, and a topic is always at least one message behind. To grey out a
control, read `motion_active`.

## The rules, and why

**It starts in IDLE.** Coming up in a session state would mean an operator found
the system already teaching without having asked.

**Estop is the one transition that is never refused**, from any state, with no
conditions. It also drops `base_mode` to IDLE: a session does not survive a
stop, for the same reason rearming does not resume one.

**Rearming drops to IDLE**, never back into what was running. Resuming motion
has to be a separate, deliberate act.

## The estop follows ISO 13850

Two sources, one latch, and the standard decides how they compose.

```
estop_latched   the stop itself. Survives its source; only rearm clears it.
estop_hw        the physical button, mirrored from the arm. ROS never writes it.
estop_sw        asked for by a peripheral: a screen, a pad, anything.
```

**The latch is separate from its sources, because releasing the actuator must
not restart the machine** (ISO 13850, 4.1.4). A mushroom is often released by
whoever is closest rather than by whoever knows why it was hit, so untwisting it
makes rearming *possible* and does nothing else. `estop_hw` goes false, the
latch stays, and the arm waits for a deliberate reset.

**`rearm` releases the software latch and nothing else.** With the button still
down it refuses and says where to go: *"el paro fisico sigue activo: libera el
boton de emergencia en el brazo"*. A screen that could clear a physical latch
would report a ready machine with the mushroom pressed, which is the one failure
this whole arrangement exists to prevent.

**The task at the arm is identical either way** — de-energise and stop — and
only the propagation differs:

```
fisico    boton --> firmware                    (sin ROS)
                    firmware --> watchdog --> mode_manager: enclava

virtual   intent --> mode_manager: enclava
                     --> watchdog --> firmware
                     firmware --> watchdog --> mode_manager: confirma
```

So **the fast path never passes through ROS, and the ROS path never has to be
fast**: the button is resolved in hardware, and a virtual stop is pressed by a
human whose reaction time dwarfs a topic hop. By the time `/estop_button`
arrives here the arm has already stopped; this node is doing bookkeeping.

**Peripherals are deliberately not distinguished.** Nothing downstream cares
which screen or which thumb it came from. The only distinction
that matters is whether clearing it needs somebody to walk to the machine.

**A stop button must work whether or not its peripheral is armed**, and it must be
two services rather than one toggle: a toggle service would release the stop on
a repeated or retried call, which is normal on a network. The *button* toggles,
in `input_router` and the GUI; the service does not.

### For whoever writes `system_watchdog`

A virtual estop is commanded by **watching `estop_sw`** on `/system_state`, not
by a service call, so the hardware and the reported state cannot disagree.

**What the arm reports is the truth about the drivers.** Do not assume the order
arrived; if the confirmation does not come back, that is an alarm.

**Which joints de-energise is firmware policy and must never travel as a ROS
message.** J2 and J3 hold the arm against gravity, and a stale config that
dropped them would turn a safety stop into a fall. The wire carries *stop*, not
a list of joints.

**Losing the link mid-motion latches the estop.** That is a fault, not a state
change, so recovery goes through an explicit rearm.

**Permissions ship already combined with link health.** A node reads
`allow_jog` and obeys; it never has to cross "authorised" with "is the arm
reachable". The policy lives in one place.

**An alarm outranks an estop.** While one is active, requests are refused and
`rearm` redirects to `clear_alarm`. An estop is something somebody asked for; an
alarm is something the system detected, and clearing it without fixing the cause
would paper over the fault.

**Every alarm carries the way out.** `RaiseAlarm` may set `action`; when it does
not, the default for that cause is filled in from `ALARM_ACTIONS`. An alarm that
reaches the operator without a remedy is a machine that has stopped for reasons
of its own, which is the thing GRBL's numbered alarms exist to avoid.

**`clear_alarm` does not check that the cause is gone.** This node is not the
one watching for it and cannot know. It lets the arm out, and whatever raised
the alarm raises it again on its next check if the condition still holds — the
same self-correcting pattern GRBL uses for `$X`. An operator cannot talk their
way past a real fault, and this node never has to learn how to measure one.

## Alarms say what they DO

An alarm carries a **severity** as well as a cause, and it is the severity that
decides what happens. The categories are IEC 60204-1's.

```
NOTICE       shown and logged; nothing blocked, and the mode is NOT ALARM
BLOCK        start nothing new; what is running may finish
HALT         controlled stop NOW, power kept            (cat. 2)
DEENERGISE   power removed, rearm required              (cat. 0)
```

**The one that is missing matters most.** De-energising a gravity-loaded joint
to protect somebody can create the hazard it meant to prevent: the arm falls. A
lost encoder is serious for the machine and dangerous to nobody, so it stops the
arm and leaves it holding. Only the base going past its tipping point cuts
power, and only because holding position there is a fiction — the assembly is
going over on gravity and the motors are being back-driven.

**`SEVERITY_HALT` is numbered zero**, which looks like a mistake and is not: a
`uint8` defaults to 0, and a caller who forgets the field must end up stopping
the arm rather than silencing a fault. Compare through `SEVERITY_RANK`, never
with `<` and `>`.

**The worst standing alarm wins.** A lost encoder arriving after a route-invalid
notice must not be softened by it.

A `NOTICE` does not put the system in `MODE_ALARM`. Reporting an alarm state for
something that blocks nothing would make the header lie, and teach an operator
that the alarm state means nothing in particular.

## If you are extending this

**To add a session state** (something like TEACH, entered deliberately): add the
constant to `SystemState.msg`, a branch in `_permissions`, an entry in
`MODE_NAMES` and `SOURCE_FOR_MODE`, and add it to `REQUESTABLE`.

**To add an execution state** (something the arm *does*): add the constant, an
`ACTIVITY_*` to `ExecutionState.msg`, a row in `ACTIVITY_MODE`, and publish it
from `motion_controller`. Do **not** add it to `REQUESTABLE` — that is the
distinction this node is built around.

**To add an alarm cause**: add the constant to `SystemState.msg`, a label to
`ALARM_NAMES` and a remedy to `ALARM_ACTIONS`. Detection belongs in
`system_watchdog`, not here — this node takes reports, it does not look for
faults.

**To read the state from a new node**: subscribe to `/system_state` with
`TRANSIENT_LOCAL` durability, or you will miss the latched message and wait for
the next tick. Check `allow_*` rather than inferring anything from `mode`.

**Do not** call `~/raise_alarm` from a node that merely suspects something. The
intended flow is that nodes report symptoms to `system_watchdog`, which
validates, debounces and correlates them, and only then raises the alarm here.
