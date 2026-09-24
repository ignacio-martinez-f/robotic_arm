# input_router

**The door every operator command comes through.** One place where a request
becomes a system action, whoever is asking. A GUI, a gamepad, a touch panel, a
script: all of them ask here, and nothing downstream learns which it was.

## Why one door

Two interfaces that could each move the arm are **two hands on it**, and the
arbitration between them has to live somewhere. Here it can be decided; spread
across the peripherals it cannot.

It is also what keeps the input layer replaceable. This node knows how to ask
`mode_manager`, `motion_controller`, `route_manager` and `tool_manager` for
things; **no peripheral does**. Adding one is writing something that calls
`~/ui_action`.

The gamepad used to live inside this node, which made the pad a resident and a
screen a visitor — and the next peripheral would have had to pick which of the
two to imitate. It is now `gamepad_driver`, a peer with no privilege a GUI does
not also have. That split is what makes this a door rather than a house with a
side entrance.

## Commands through the door, data through topics

**Only commands come through here.** Reading cannot put two hands on the arm,
and proxying every read would make this a bottleneck coupled to every data shape
in the system.

```
COMMANDS   ~/ui_action  and the jog topics
DATA       /system_state · /route_catalogue · /tool_state
           /playback_state · /controller_bindings · /ui/event_log
```

An interface subscribes to those directly and stays current, instead of polling
and being a little behind.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/jog_step` | `barc_interfaces/JogStep` | Increments, whichever source they came from. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Where a refused action says why. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc.heartbeat`. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | Gates what may be asked for. |
| every topic in `jog_sources` | `barc_interfaces/JogStep` | One per peripheral asking for an increment. |
| `/joint_states` | `sensor_msgs/JointState` | Where the joints are, so `joint` moves one and leaves five alone. |
| `/robot_description` | `std_msgs/String` | **Latched.** Joint limits, read from the same model the planner uses. |

Reading is not a hole in the one-door rule. Two commands could put two hands on
the arm; two subscriptions cannot, and the limits used to **validate** a request
before sending it have to come from somewhere. They come from the URDF rather
than from a parameter because a copy goes stale the day somebody edits the
model, and the symptom would be a move accepted here and refused below.

### Serves
| Service | Type | Purpose |
|---------|------|---------|
| `~/ui_action` | `barc_interfaces/TriggerAction` | Any peripheral running one of the actions by name. |

### Calls
| Target | Names asked for |
|--------|-----------------|
| `mode_manager` | `estop`, `rearm`, `clear_alarm`, `set_mode`, `set_reference_frame`, `set_work_space`, `set_zero`, `clear_zero` |
| `motion_controller` | `set_playback`, and the two actions below |
| `route_manager` | `save_waypoint`, `list_routes`, `edit_route`, `set_library_path` |
| `tool_manager` | `command`, `set_tool` |
| `system_watchdog` | `simulate_estop_button` |
| `link_manager` | `set_port`, `disconnect`, `rescan` |

### The two actions are asked for by RELATIVE name

`move_to_position` and `execute_route` are the two long-running things the arm
does, so they are actions and not services. Both clients are created **without a
leading slash**, because `motion_controller` creates both servers with relative
names too: a relative name resolves against the node's own namespace, so the two
sides travel together the day the simulator is launched inside one to hold two
arms. Absolute, the servers would move under the namespace and these clients
would stay pointing at the root — nothing raises, and the symptom is actions
that never answer. In the default namespace they are still `/move_to_position`
and `/execute_route`, which `ros2 action list` confirms.

**The sixteen service clients are still absolute**, and that is a known
loose end rather than a decision: `/mode_manager/estop` and the rest are written
out in `self._cli`. They have the same trap, it just has not been paid yet
because nothing has been namespaced. **The work is entirely in this file**:
drop the leading slash from those sixteen names — `mode_manager/estop` instead
of `/mode_manager/estop` — and they resolve against this node's namespace like
the two actions do. The other side is already correct and needs no touching:
`mode_manager`, `route_manager`, `tool_manager` and `system_watchdog` declare
every one of these with a **private** name, `~/estop` and the rest, which under
a namespace `/arm1` becomes `/arm1/mode_manager/estop` on its own. The client
here is the only thing that would stay pointing at the root.

**`set_zero` takes no POSITION**, and that is the rule and not an omission: the
work origin is where the arm IS. Accepting a typed one would accept a zero in a
place the arm has never been. What its argument does carry is *which axes* —
`x`, `y`, `z` or any combination, empty for all three — so a real part can be
zeroed one face at a time instead of by putting the tip on an exact corner that
often does not exist. Who reads the tip, and who publishes the result for
everyone, is `mode_manager`.

## The vocabulary is the specification

Dispatch is by method name: `_run("goto")` looks up `_act_goto`. So the table
below **is** the code — the two cannot drift apart, and an unknown action fails
by name instead of doing nothing at all. What is not in it is something a
peripheral cannot do, and would therefore have to reach around this node to do,
which is the one thing that must not happen. When something is missing, the fix
is a new action here, not a client somewhere else.

Twenty-seven of them. The argument is always one string, because that is what
`TriggerAction` carries and what a YAML binding in a pad profile can hold —
hence the `:`-separated forms below rather than typed fields.

### Stopping and faults
| Action | Argument | Asks for |
|--------|----------|----------|
| `estop` | — | Engage, or rearm if something is already latched. See below. |
| `estop_button` | `0`/`1`, or empty to toggle | Press or release the **simulated** physical mushroom, through `system_watchdog`. |
| `clear_alarm` | — | `mode_manager/clear_alarm`. |

### Where the numbers are measured from
| Action | Argument | Asks for |
|--------|----------|----------|
| `set_work_space` | `abs`, or `1`..`3` | Which work space is active. Choosing is not marking. |
| `set_zero` | `x`, `y`, `z`, any combination, or empty for all three | Mark that space's origin **where the tip is**. |
| `clear_zero` | — | Drop it. |
| `set_frame` | frame name | The reference frame, said by name — what a dropdown wants. |
| `frame_next` | — | Toggle `base_link` ↔ `end_efector`. The same control shaped for a thumb. |

### Moving
| Action | Argument | Asks for |
|--------|----------|----------|
| `jog` | `+x`, `-z:5`, `+rx`, `+j3`, `+x+y` | One increment. mm for `x y z`, degrees for `rx ry rz` and `j1`..`j6`; `:n` overrides the step for this press. |
| `set_jog_step` | mm, or `deg:<degrees>` | What one press is worth from now on. |
| `joint` | `j3:45` | One joint **to** an angle in degrees, as a joint goal. The other five stay where `/joint_states` says they are. |
| `move` | `cart:100,200,300`, `;rpy:0,90,0`, `;lin`, `;ptp` | A destination written as numbers, in mm and degrees. |
| `goto` | `route/point` | A destination somebody taught and named. |
| `home` | — | Back to the origin being worked from. |

`+x+y` travels as **one** `JogStep` — the message carries a `Vector3` — because
in two requests `motion_controller` drops the second while the first is running,
and the arm would move on one axis with nothing saying so. It combines cartesian
linear axes only: a joint and an axis do not share a space or a unit, and there
is nowhere in one message to put both.

An **empty slot in `move` is not an error**: `cart:150,,` says where X has to end
up and says nothing about the other two. The more slots are filled the more
constrained the move is, and `motion_controller` fills the rest with where the
arm already is. Without `rpy:` the tool is left as it is.

`home` means *back to the origin I am measuring from*, and the two cases are
genuinely different moves: with the absolute space active it is a **posture**
(the joint zeros, sent as a joint goal, no IK and no ambiguity); with a relative
space active it is a **point** (that space's marked zero, sent as a cartesian
goal, orientation untouched). With a relative space and no zero marked it is
refused rather than quietly meaning the other thing.

### Teaching and routes
| Action | Argument | Asks for |
|--------|----------|----------|
| `teach_toggle` | optional route name | Enter or leave TEACH. The name is how a screen picks the route a pad cannot name. |
| `save_point` | `[route][:point]`, or empty | Append the next `pN`, or re-teach a point by name. TEACH only. |
| `route_edit` | `op:route[:point[:extra]]` | Six operations: `borrar`, `mover`, `renombrar`, `vaciar`, `borrar_ruta`, `renombrar_ruta`. |
| `set_library` | a directory | Point `route_manager` at another route library; it is created if missing. |
| `run_route` | `route[:cyclic[:from[:velocity]]]` | **Start** a stored route. |
| `play` · `pause` · `stop` | — | Act on whatever is running, a goal or a route. |

`run_route` and `play` are not the same button: one starts a route, the other
resumes one already loaded. Until `run_route` existed there was no way to start
one through this node at all, and a GUI would have had to reach past it to the
action server.

`route_edit` exposes six of `EditRoute`'s eight operations. The two left out —
`OP_UPDATE_POINT` and `OP_INSERT_TOOL` — carry a `RouteStep`, and a `RouteStep`
does not fit in a string argument.

### The fitted tool
| Action | Argument | Asks for |
|--------|----------|----------|
| `tool` | an action the tool declares | Work the tool by hand, waiting for it to finish. |
| `set_tool` | a tool name, empty to remove | Fit or remove a tool. |

The tool's vocabulary belongs to the **tool**: `open` and `close` are strings the
library declares, and a probe that only reads declares none at all. This node
passes the string through and lets `tool_manager` answer with the list of what
the fitted tool does have.

Working the tool by hand is what makes teaching possible: an operator has to be
able to open the jaws, place the part and close them before saving the point.

### The port
| Action | Argument | Asks for |
|--------|----------|----------|
| `connect` | `sim`, `usb` or `wifi`, then optionally the option: `sim arm_world_cubo.sdf` | `link_manager/set_port`. Empty option = the port's default, which `link_manager` announces in `LinkPort.help`. |
| `disconnect` | — | `link_manager/disconnect`: close whichever port is open. |
| `rescan` | `sim` (the default), `usb` or `wifi` | `link_manager/rescan`: look again at what that port offers — the worlds folder, the serial devices, the arms on the network. |

**None of the three looks at a permission**, like the stop: opening or closing a
port moves nothing, and the one who refuses is `link_manager` — a port already
open ("cierra el puerto primero"), a port not available on this machine (its
`unavailable_reason`), a world that does not exist, a disconnect while the arm
is moving ("para primero"). `link_manager` writes that refusal to
`/ui/event_log` itself, once — `connect rechazado: ...`, `disconnect
rechazado: ...`, `rescan rechazado: ...` — so this node does not repeat it
(`SE_REGISTRAN_SOLOS`; it used to, and every refusal read twice). The answer
still goes back to whoever asked, and a call with no answer at all is still
logged here. A word that is not a port is refused here, before asking anyone:
`puerto desconocido: lpt1`.

This node turns the word into a number through one table, `PUERTO_DE`, and
knows nothing else about ports. What each port needs is `link_manager`'s
business, one module per port there.

## Frozen, so nobody goes looking for them

These were built, measured against the arm, and then taken out of the
vocabulary on 2026-08-30 and 2026-08-31. They are commented in place rather than
deleted, with the reason beside them:

| Was | Wrote | Why it is out |
|-----|-------|---------------|
| curvilinear jog axes | `jog +rho`, `+phi`, `+r`, `+theta` | Three coordinate systems in every layer triples the cost of every change to the one layer that is used. `motion_controller` refuses a curvilinear `JogStep` too, so publishing one by hand does not get around it. |
| curvilinear destinations | `move cyl:...`, `sph:...` | Same freeze. `'cyl' no es un sistema; hoy solo cart`. |
| arcs | `move cart:...;circ:90,0` | The arc works, but from the rest posture J5 is at zero, the wrist loses an axis, and no arc leaves there. A path that fails where the arm starts is not offered. |
| a free plane vector | `jog vec:12.5,-7.3` | Frozen with the GUI stick that sent it. It comes back with the pad, which gives a free direction rather than eight. |

Unfreezing any of them takes more than this file — the conversions and
`_curvilinear_step` in `motion_controller`, the coordinate selector in
`barc_gui`. The message constants stay alive on purpose: they are vocabulary,
not code, and removing them would mean recompiling half the stack to gain
nothing. What is refused is *using* them.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `jog_sources` | `~/ui_jog`, `/gamepad_driver/jog` | One topic per peripheral. See below. |
| `owner_hold` | 0.5 | How long the last source to jog keeps the arm. |
| `teach_route` | `ensenada` | Route a keyboardless peripheral teaches into. |
| `home_position` | the six joint zeros | Where `home` goes with the absolute space active. A parameter, not a taught point. |
| `jog_step_mm` | 1.0 | What one `jog` press is worth. |
| `jog_step_deg` | 1.0 | The same, for rotations and joints. |
| `jog_step_warn_mm` | 20.0 | Past this a discrete jog is warned about, not refused. |
| `base_frame` | `base_link` | Where `home` sends a work-space zero. Not guessed from the state: `active_frame` says which frame is *fitted*, not which one is the machine's base. |

`home_position` is the joint **zeros**, not a posture picked by eye: home means
"back to the origin of the model", the place every joint angle is measured from
and the one an operator can recognise without consulting anything. All six zeros
fall inside their joints' travel — checked against the URDF limits — so the
posture is legal by construction rather than by luck. It is a parameter and not
a taught point because a taught point belongs to a route and can be deleted,
while this has to exist on a machine that has never been taught anything.

Nothing here describes a device. Axis indices, button layouts, arming and
profiles belong to the peripheral — see `gamepad_driver`.

## How it is started

`scripts/barc/launch_barc.sh` runs it with a plain
`ros2 run input_router input_router`: every parameter at its default, and **no
`use_sim_time`**. This node never touches Gazebo — it validates, arbitrates and
forwards — so it has no reason to carry the simulator's clock, and a node that
carries it pays for `/clock` at the rate Gazebo publishes it.

`launch/input_router.launch.py` is for the router **alone**: trying a change
against a system that is already up, or putting it back after `stop.sh` took it
down, without having to remember the parameters by hand. It takes one argument,
`teach_route`.

**That file does not start `joy_node`, and does not start the pad.** Both belong
to `gamepad_driver.launch.py`. Two launch files each starting a `joy_node` would
leave two of them publishing on `/joy`, which fails without an error: just
duplicated messages and a pad that looks like it is sticking.

## Two kinds of jog, because there are two kinds of gesture

```
stick    continuous    hold to move; the distance comes from how far you push
button   incremental   press to move exactly the distance you asked for
```

**Only the incremental one lives here.** The continuous kind belongs to whatever
has a stick: `gamepad_driver` builds its own increments and publishes them on
its own jog topic. This node offers the other model to anything with buttons,
and a joint by name (`+j3:2`) for the pose where the cartesian one has no
solution at all.

A screen has arrow buttons, and a button is a **distance**, not a speed: ask for
a millimetre and the arm moves a millimetre. A stick has no such number in it.
Neither replaces the other, and a GUI built on the continuous model would make
an operator hold a button and guess.

**Both travel as the same `JogStep`**, and `motion_controller` cannot tell them
apart -- it gets a delta and resolves it. All that differs is who decides the
distance. That is why the incremental half needed no new plumbing, only a
command to emit it.

**An incremental jog is a short move, and *short* is load-bearing.** It goes the
unplanned way: one point straight to the controller, no collision checking, and
interpolated in JOINT space. At a millimetre that is indistinguishable from a
straight line; at a hundred it visibly is not. Past `jog_step_warn_mm` it says
so and still does it -- the operator is watching, and refusing would be deciding
for them. If the tool has to travel in a straight line, that is a route with a
`LIN` segment, not a jog.

**The limits decide how long it takes, not a duration.** Nothing prescribes a
time: it comes out of the distance and the speed and acceleration bounds, so a
small step is quick because it is small. A fixed duration would force every
increment into the same time and therefore command whatever speed that implied
-- measured, a 60 mm step turns the wrist 0.457 rad, and in the 0.12 s a 1 mm
step used to get that is 3.8 rad/s, nearly eight times the bound. It now takes
912 ms, which is 0.457 / 0.5 to the millisecond.

## Arbitration: last active source wins

Whoever jogged most recently keeps the arm for `owner_hold` after they stop.

**It applies to jogging only.** Actions are never arbitrated: a stop pressed on
one peripheral while somebody is jogging from another has to work, and who "owns"
the arm is not a question an emergency stop should be asking.

## One jog topic per peripheral

Arbitration is last-active-source-wins, and **that is not decidable if two
peripherals arrive on the same channel**: the source is the topic a message came
in on. So each gets its own name in `jog_sources`, and adding a peripheral is
adding a name to that list.

## The estop button is a toggle; the service is not

One button, two meanings, decided by the state: engage when nothing is latched,
rearm when something is. But the *service* stays `estop` and `rearm` separately,
because **a toggling service would release the stop on a repeated or retried
call**, which is ordinary on a network.

With the physical button down, this refuses and says so rather than
calling `rearm` to be refused there — the operator gets the answer at the button
they pressed. See `mode_manager`'s README for the ISO 13850 protocol behind that.

## Teaching through the door

`save_point` appends `p1`, `p2`… to `teach_route`. The counter is **seeded from
the route on entering TEACH**, because `route_manager` matches points by name:
starting at `p1` again in a second session would silently replace the first
session's points instead of continuing the route.

That same name-matching is what makes **re-teaching one point** work:
`save_point pick:p3` overwrites `p3` of `pick` and leaves the rest of the route
alone. Correcting where a point is is half of teaching.

A screen passes a route name through `TriggerAction.argument`. A pad cannot
— it has no keyboard — which is exactly why that field exists.

## What it does not do

**It never moves the arm and never decides whether a request is allowed.** It
reads `/system_state` like everyone else and asks. `motion_controller` executes,
`mode_manager` authorises.

**Service calls are dispatched, not awaited.** `~/ui_action` answering
`success` means the request **left**, not that it worked: the calls behind it
run inside that same callback, and awaiting one on a round trip would hold the
callback while the next press waits behind it. What actually happened arrives
where the operator is already watching — `/system_state` for the outcome,
`/ui/event_log` for the refusal, quoting the request that was refused and the
reason the far side gave. The label is the key in `self._cli`, not the node
name, so a refusal from `system_watchdog` reads `sim_button: ...` and one from
`route_manager` reads `library: ...` or `edit: ...`. Not awaited is not the same
as not read: without that callback, an action that was refused would be
indistinguishable from one that reached a dead node.

## If you are extending this

**To add an action**: add a `_act_<name>` method. Dispatch is by method name, so
the vocabulary and the code cannot drift apart and an unknown action fails by
name instead of doing nothing. A screen then calls it by name; a pad binds it in
its profile YAML, which is `gamepad_driver`'s file and not this node's.

**To add a peripheral**: give it a jog topic, add that topic to `jog_sources`,
and have it call `~/ui_action`. That is the entire contract — see
`gamepad_driver`, which is the first one and holds no privilege beyond it.

**Do not** publish `/jog_step` from a peripheral directly. Going through `~/ui_jog`
is what gives the arbitration somewhere to live; a second publisher is a second
hand on the same arm with nothing deciding between them.

**Do not proxy reads through here.** Commands come through one door because two
of them could put two hands on the arm; reading cannot, and proxying every read
would make this a bottleneck coupled to every data shape. Data travels as
topics: `/system_state`, `/route_catalogue`, `/tool_state`, `/playback_state`,
`/controller_bindings`, `/ui/event_log`. An interface subscribes and stays
current instead of polling and being a little behind.

## Not built yet

**Routes bound to a button, and a step-by-step mode.** Both are additions to the
vocabulary rather than to the structure, which is why the vocabulary is a
dispatch table and not a chain of conditionals.

Anything about a particular device — rebinding, profiles, a mapping wizard —
belongs to that device's node, not here. See `gamepad_driver`.
