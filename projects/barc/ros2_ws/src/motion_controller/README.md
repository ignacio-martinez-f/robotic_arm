# motion_controller

**The only node that moves the arm.** Everything else asks: `mode_manager`
authorises, the GUI and `input_router` request, `route_manager` stores. Motion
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
| `execute_route` | `barc_interfaces/ExecuteRoute` | Play a stored route, actions included. |
| `~/set_playback` | `barc_interfaces/SetPlayback` | Play, pause, stop whatever is running: a goal or a route. |

**The two action servers are created with relative names**, no leading slash, and
`input_router`'s clients match them. Namespace this node and both sides move
together; write either one absolute and they part company without anything
raising, the symptom being actions that never answer. In the default namespace
they are `/move_to_position` and `/execute_route`, which `ros2 action list`
confirms.

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/execution_state` | `barc_interfaces/ExecutionState` | What the arm is doing, so `mode_manager` can report it. |
| `/playback_state` | `barc_interfaces/PlaybackState` | **Latched**, and published once at startup. A transport panel opened while the arm is idle was blank until somebody happened to run a route. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc.heartbeat`. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | Read before **every** request. |
| `/joint_states` | `sensor_msgs/JointState` | Current configuration, and the IK seed. |
| `/jog_step` | `barc_interfaces/JogStep` | One increment. Dropped if one is already running. |
| `/robot_description` | `std_msgs/String` | **Latched.** The joint **axes**, for the singularity handling at the end of this file. |

The axes come from the published model and not from a parameter for the same
reason the limits do in `input_router`: a hand-copied axis goes stale the day
somebody edits the URDF, and the symptom would be a jog that rotates about
something else.

Also listens to **TF** for `base_frame -> tip_frame`, which is the live TCP pose
used by jogging and by the inheritance chain in routes.

### Calls
| Target | Type | Used for |
|--------|------|----------|
| `/move_action` | `moveit_msgs/MoveGroup` | Single goals (OMPL, collision aware). |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | Route segments, blended by Pilz. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | Poses become joint values. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | Jog steps, straight to the controller. |
| `/route_manager/load_route` | `barc_interfaces/LoadRoute` | Fetch a route or a waypoint. |
| `/tool_manager/command` | `barc_interfaces/ToolCommand` | Tool actions between segments. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `group_name` | `arm` | Planning group in the SRDF. |
| `base_frame` / `tip_frame` | `base_link` / `end_efector` | |
| `controller_action` | `/arm_controller/follow_joint_trajectory` | Swap this for the real arm. |
| `planning_time` | 5.0 | |
| `default_velocity_scaling` | 0.2 | See below: blending, not caution, sets this. |
| `default_acceleration_scaling` | 0.2 | |
| `jog_max_joint_speed` | 0.5 | rad/s. With the next one, decides how long a jog takes. |
| `jog_max_joint_accel` | 1.0 | rad/s². Deliberately below the design profile: a jog happens with somebody standing next to the arm. |
| `jog_min_duration` | 0.005 | A floor for VALIDITY, not for shaping: one controller tick. |
| `planning_attempts` | 5 | |
| `jog_idle_timeout` | 0.3 | Quiet time before the JOG state is dropped. See below. |
| `jog_axis_tol_deg` | 2.0 | How close to a joint's axis a rotation has to be to count as that joint's. |
| `jog_axis_dist` | 0.005 | m. And how close that axis has to pass to the TCP. |
| `jog_max_joint_jump` | 0.35 | rad (20°). The floor of the per-step bound: an IK answer that moves a joint further than the bound is not the increment that was asked for. At a wrist singularity it is the whole bound for the two parallel wrist joints. Was a flat 1.5708 until E-18, see the singularity section. |
| `jog_max_joint_jump_per_m` | 10.0 | rad per metre of TCP travel, added to the bound, so a 100 mm step may cost the 43° of J3 it really needs. |
| `jog_max_joint_jump_per_rad` | 2.0 | rad per radian of TCP rotation, added to the bound. |
| `jog_singularity_dodge_m` | 0.001 | m. With the wrist singular, a cartesian step that is not a pure Z move and whose direct answer was refused is retried as Z down this much, the step, Z back up, in one trajectory. Inside the dodge the wrist pair may also turn a quarter turn over the step's bound, the sweep a goal makes too. 0 turns it off and brings back the E-18 refusal. See the singularity section. |
| `jog_min_radius` | 0.02 | **Inert.** Only the frozen curvilinear jog read it. |
| `joint_names` | `joint_1..6` | |

`jog_min_radius` is still declared and still read into a field nothing uses, on
purpose: a configuration file that carries it must not fail at startup against a
parameter nobody declares. The two `jog_axis_*` tolerances cannot be zero — the
arm is never exactly where it thinks it is, and in the simulator the settling
error alone is a couple of millimetres.

## It carries the simulator's clock, and it is the node that has to hold both

`launch_barc.sh` starts this one with `--ros-args -p use_sim_time:=true`,
and it is one of only **two application nodes** that get it. The other is
`tool_manager`, for a reason of its own — it publishes TF, and the chain breaks
at its joint on any other clock. That one is written up in
`tool_manager/README.md`, beside the code it constrains.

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
`time.monotonic()`**: the jog idle deadline, the two-second throttle on a
repeated jog complaint, and the loops that poll a future rather than spinning on
it. Those measure how long a hand has been off a stick, or how long the
controller has had to answer, and neither has anything to do with simulation
time. On the node clock a paused Gazebo would freeze every one of them, and the
system would report JOG for as long as the pause lasted.

Both clocks are in this file on purpose, and which of the two a line uses is the
question to ask of any new timer added here.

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

**The frame in the message decides what the increment means**, and TF does the
work:

| `header.frame_id` | The delta is |
|-------------------|--------------|
| `base_frame` | absolute — world-aligned, added to the TCP position as it stands |
| anything else | relative — carried through the current orientation first |

**The orientation the delta is carried through is always `tip_frame`'s**, not
the message's. `_tcp_pose` looks up `base_frame -> tip_frame` and nothing else,
so `header.frame_id` chooses *absolute or relative* and does not name where the
rotation comes from. Today the two agree, which is why it works: both publishers
stamp the step with `active_frame`, `mode_manager` will only accept an
`active_frame` from its `available_frames` — `base_link` and `end_efector` —
and `tip_frame` is `end_efector`. The only relative frame that can arrive is
therefore the one the arithmetic already uses. Jogging along the flange axes is
what an operator lining a part up actually wants, and no code here knows
anything about tools to provide it.

What it does **not** do yet is follow the fitted tool. `tool_manager` publishes
`end_efector -> tcp`, moving the TCP by the tool's offset, and neither
`tip_frame` nor `available_frames` mentions `tcp` — so a fitted gripper changes
where the tool point is without changing the frame the jog rotates through. The
missing piece is `tip_frame`: it is a fixed parameter here, this node never
reads which tool is fitted, and pointing it at `tcp` is all the arithmetic above
needs. Until that happens, read the table as flange-relative, not
tool-relative.

**A step is finished when the arm has finished it**, not when the controller
accepts it. `send_goal_async` completes as soon as the trajectory is admitted,
which is almost immediately; releasing there left the system reporting IDLE with
the arm still moving. Invisible at one millimetre — the move ends before the
linger does — and obvious at a hundred. There is still a ceiling: if the result
never arrives, the step is released anyway after its own computed duration plus
two seconds, because a jog that stays stuck blocks every one after it.

## Frozen: curvilinear coordinates, and the single-goal arc

Two things this node could do are **switched off, and refuse rather than
approximate**. Both are commented in place with their reason, not deleted: the
work is done and measured, and rewriting it would be paying for it twice.

### Cylindrical and spherical, frozen 2026-08-30

The four conversions, `_curvilinear_step` and `_warn_near_axis` are commented
out, and the three branches that called them return `None` instead:

| Asked for as | Where it is refused | What the caller sees |
|--------------|--------------------|----------------------|
| a jog step in `SPACE_CYLINDRICAL` / `SPACE_SPHERICAL` | `_jog_targets` | `no se pudo calcular el jog (las coordenadas curvilineas estan congeladas)` on `/ui/event_log`, throttled to one every two seconds |
| a goal in `COORD_CYLINDRICAL` / `COORD_SPHERICAL` | `_pose_in_cartesian` returns `None` | the goal is rejected as `unknown coordinate system <n>` |
| a route point stored in either | `_point_position` returns `None` | the point is named in the up-front check as `'<name>': unknown coordinate system`, and the **whole route is refused at load** |

That last one is the shape of the whole decision: a route is resolved before the
first move, so a point written in a frozen system stops the route from starting
at all rather than being discovered halfway through. **Better not to leave than
to leave towards somewhere else** — a `d_rho` read as a `dx` sends the arm
somewhere nobody asked for, and there is no reading of the numbers that makes
that safe. Today no stored point uses them: the screen never had a way to write
one.

`input_router` no longer offers the curvilinear jog axes or the `cyl:`/`sph:`
prefixes, so reaching the first two refusals means publishing the message by
hand, and the third means a route file written before the freeze.

The message constants — `JogStep.SPACE_*`, `MoveToPosition.Goal.COORD_*`,
`Waypoint.COORD_*` — stay **alive** on purpose. They are vocabulary, not code,
and removing them would mean recompiling half the stack to gain nothing. What is
refused is using them. Unfreezing takes three packages at once: the conversions
here, the `rho`/`phi`/`r`/`theta` axes and `cyl`/`sph` prefixes in
`input_router`, and the coordinate-system selector in `barc_gui`.

### Arcs as a single goal, frozen 2026-08-31

`PATH_CIRC` on a `move_to_position` goal is refused before planning —
`el arco esta congelado; usa ptp o lin` — and everything under that refusal is
left standing. The geometry works: `punto_intermedio` computes the point the arc
passes through, and `_restriccion_arco` hands it to Pilz as a `path_constraints`
named `interim`, which is the only way Pilz accepts one.

The reason is the posture, not the maths. **From the rest posture J5 sits at
zero, the wrist loses an axis, and no arc leaves there** (the singularity section
at the end of this file is the same fact from the other side). A path that fails
exactly where the arm starts is not something to offer.

**The freeze is on single goals only.** A route step of type `MOTION_CIRC` still
gets `planner_id = "CIRC"` and its interim point in `_do_segment`; nothing on the
route path was switched off.

## Authority

**No `SystemState` means every request is refused.** The absence of
`mode_manager` means nobody is authorising, not that everything is permitted:
the default on failure is no motion.

Authority is also rechecked **between route segments**, so an estop or an alarm
raised mid-route stops it at the next boundary rather than at the end.

**An estop acts on the edge, not at the boundary.** A segment can be seconds
long and a goal longer, and a stop that waits for the current motion to finish
is not a stop — so `_on_state` watches for the transition into ESTOP or ALARM
and issues the stop order immediately. Measured, the arm is still 0.018 s after
the service returns; before this existed, a software estop mid-goal did nothing
at all until the goal completed on its own.

On a **physical** estop the arm has already stopped by the time the state
arrives: the button is wired to the firmware and resolved there, without ROS,
exactly so that the stop does not depend on the health of the software it is
stopping (ISO 13850 — see `mode_manager`'s README for the protocol). Issuing the
order anyway is harmless and keeps one path for both cases. What matters here is
that whatever was running is **abandoned rather than resumed** when the arm
comes back.

A motion killed by an estop reports `ERROR_ESTOP`, not a generic execution
failure. The constant existed from the start and nothing ever set it, which sent
anyone debugging a stopped route to look at the planner.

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

Both act on **whatever is running**, a goal or a route. A single goal can take as
long to cross the workspace as a short route, and an operator watching the arm
head somewhere they did not intend should not have to know which of the two they
started in order to stop it.

**Stop takes effect now**, mid-trajectory, and returns the system to IDLE on its
own — the activity ends, so the reported state follows. An operator pressing
stop does not mean "stop at the next convenient point".

**Pause differs between the two, for a reason that is not arbitrary.** A goal
holds where it is and `play` replans from there, because a goal has no point
along the way to stop at. A route holds at the end of the segment in flight:
Pilz plans a blended run as **one** motion and reports no progress inside it, so
a mid-segment pause could stop the arm correctly but could not resume correctly
— nothing says which of its points are done. Holding at a segment boundary also
leaves the arm on a taught point rather than between two.

**The real arm will not have that limit.** The firmware knows where it is in its
own table, so it can hold mid-path and carry on. This is the planner's
constraint, not the machine's, and it is one of the few places where the
simulator is the more restricted of the two.

## Stopping issues an order, it does not shape the motion

Bringing the arm to rest is the **driver's** job. On the real arm that is the
firmware, which pauses by scaling its own playback clock from one to zero and so
holds the programmed path exactly. This node only says *stop*.

That means **the simulated arm stops abruptly**, and that is deliberate. An
earlier version built a deceleration ramp here and it worked -- measured, a
clean monotonic decay from 0.256 rad/s to zero in 0.25 s -- but it was code that
could only ever run in simulation, in the node whose whole purpose is to be the
same on the bench. A ramp computed here extrapolates the current joint
velocities and therefore leaves the path, so pausing needed a replan to resume,
while the real arm just lets its clock run again. One node, one behaviour. See
commit `93e782f` if the ramp is ever wanted back for a demonstration.

**The stop order is "hold where you are"**: a single trajectory point at the
current position. No profile, no limits, nothing about how the arm comes to
rest.

Two things about sending it were found by measuring, and both are easy to get
wrong:

**It has to go as an action goal.** The JTC ignores its topic interface while an
action goal is active, so the empty trajectory that normally means "stop" is
dropped on the floor mid-motion. Only a new goal preempts the running one.

**Cancelling the planner is not enough.** Cancelling a `/move_action` goal does
stop the arm. Cancelling a `/sequence_move_group` goal does **not**: measured
against Gazebo, the route carried on for six seconds, accelerating, and ended
only when it ran out of points. Pilz keeps feeding the controller regardless. So
the order goes to the controller first, and the cancel afterwards is what lets
the action report that it was stopped.

With both right, stop takes 0.05 s to return the system to IDLE and the arm is
still 0.027 s after the press.

## Lo que no hace: juzgar a sus servidores. Lo que sí: no quedarse colgado

**No juzga a sus servidores.** Un `move_group` ausente no se informa aquí como
`degraded`: sin puerto abierto es lo esperado, y una alarma encima del estado
esperado enseña que las alarmas son ruido. Quien sabe si la pila debería estar
es `link_manager`, que la vigila y relanza lo que muere (D11 de la nota del
protocolo de conexión).

**Pero no espera para siempre.** Si `move_group` muere con una meta o un tramo de
ruta en marcha, o `tool_manager` con una acción de herramienta, el resultado no
llega nunca: el cliente de rclpy no ve irse al servidor. El nodo se quedaba con
la meta "en curso", `motion_active` en verdadero, el modo en MOVE o AUTO y
Cerrar rechazado hasta reiniciarlo a mano, aunque `link_manager` ya hubiera
relanzado `move_group` y el enlace hubiera vuelto a CONNECTED.

Ahora cada espera a un servidor (el envío de la meta, su resultado, la
respuesta de `tool_manager`) queda a la vista del latido de 1 Hz. Si su servidor
lleva **2 s** fuera del grafo (`server_is_ready()` o `service_is_ready()` en
falso), la espera se da por perdida:

- se manda la orden de parar al controlador, como en cualquier parada: sin
  `move_group` nadie vigila la trayectoria que ya tenía el controlador;
- sale una línea de error en `/ui/event_log` ("move_group desaparecio con la
  respuesta pendiente...");
- la meta acaba como `ENDED_FAILED`, "move_group desaparecio", suelta el brazo y
  el modo vuelve a su base.

Un **Parar** con el servidor ya ausente no espera al plazo: nadie va a contestar
la cancelación, así que la espera se da por perdida en el acto.

**Y un servidor que está pero no contesta a una parada tampoco retiene el
brazo.** Medido: un `SIGTERM` a `move_group` con un tramo de Pilz en marcha lo
deja colgado al cerrarse, con el proceso vivo y su acción en el grafo, sin
contestar ni al resultado ni a la cancelación. Ni `link_manager` (que mira el
proceso) ni el grafo lo ven morir, y la ruta se quedaba en AUTO aunque se
pulsara Parar o el paro. Ahora, si 2 s después de pedir parar no ha llegado el
resultado, la espera se da por perdida igual ("move_group no contesto a la
parada"). La orden al controlador ya salió con la parada, así que el brazo está
quieto.

Los 2 s son de pared, no del reloj del nodo, por la misma razón que el resto de
plazos de este fichero, y bastan para que un parpadeo del descubrimiento no
tumbe una meta sana.

**El servidor que cuenta es el que recibió la meta**, no uno cualquiera con ese
nombre. Medido: `link_manager` relanza `move_group` y el nuevo sirve
`/move_action` 3,3 s después de matar al viejo, un segundo más tarde que el
plazo. Con `server_is_ready()` a secas el nuevo taparía al muerto y la meta
volvería a quedarse colgada, porque el nuevo no sabe nada de ella. Por eso se
apuntan los GID de los publicadores de `<acción>/_action/status` al mandar la
meta, y la espera vale mientras quede alguno de ellos (`_mismo_servidor`).
`tool_manager` es un servicio y rclpy no da los GID de un servidor de servicio;
ahí vale `service_is_ready()`.

Un proceso matado con `SIGKILL` no se despide: su rastro sigue en el grafo hasta
que DDS lo da por muerto, y la meta acaba ese tiempo más tarde. Acaba igual.

Esto no es un veredicto sobre el servidor: es solo el final de una petición, y
la siguiente encuentra lo que `link_manager` haya traído de vuelta.

## Why the default scaling is 0.2

Single moves manage 0.3 comfortably. **Blending does not.** Cutting a corner
adds deceleration on top of the move, and J5 has the least margin of any joint
in this arm. Measured against Gazebo, 0.3 makes Pilz refuse a plain three-point
route (`joint deceleration limit of joint_5 violated`, 2.11 against a limit of
2.25); 0.2 goes through.

Those limits live in `arm_moveit_config/config/joint_limits.yaml` and are the
arm's, not MoveIt's — see that package's README. Raising the scaling here asks
the arm to chain motions harder than it can perform, and the refusal arrives at
execution rather than at planning.

## If you are extending this

**To add a target type**: extend `MoveToPosition.action`, then handle it in
`_resolve_targets`. Everything downstream expects joint values, so resolve it
there and the rest works unchanged.

**To add a motion type**: it must be one Pilz understands (`PTP`, `LIN`,
`CIRC`), and it has to be set in **both** places — `item.req.planner_id` in
`_do_segment` for a route segment, and `goal.request.planner_id` in
`_plan_and_move` for a single goal. The two differ: a route segment always goes
through `pipeline_id = "pilz_industrial_motion_planner"`, while a single goal
only switches pipeline for `LIN` and `CIRC` and leaves `PTP` with the default
planner. Setting one side and not the other is how "straight" quietly planned a
free path once before, with the log saying otherwise.

**To drive a different arm**: change `controller_action`, `group_name` and the
frames. Nothing else here is specific to this robot — the real arm swaps the
controller, not this node.

**To stop through a driver that has its own stop command**: replace the hold
goal in `_interrupt` with that command. That one method is the whole of the
difference between stopping here and stopping on the real arm.

**Do not call `rclpy.spin_until_future_complete()` from a worker thread here.**
It adds this node to the *global* executor while the `MultiThreadedExecutor` in
`main()` already owns it, and two executors competing for one node's callbacks
deadlock it. A single jog step spaced well apart survives that; a real stick
burst wedges the node outright. Poll the future instead — the executor thread
completes it either way.

**Do not** publish trajectories from another node. If you need a new way to move
the arm, add it as a request served here; that invariant is what makes the
system diagnosable.

## El suelo no existe para el brazo, y eso se deja así

Baja el brazo lo suficiente y en Gazebo choca contra el suelo. El controlador no
lo impide, y **no es un descuido**: es la demostración más directa de un límite
del diseño actual.

Este brazo **no percibe nada**. No hay sensor que vea el suelo, ni la mesa, ni la
pieza, ni una mano. Lo único que conoce son sus propios límites articulares y su
propia geometría. Que Gazebo tenga suelo es correcto —esa es su misión, simular
la realidad— pero que el controlador no pueda reflejarlo no es un fallo del
controlador: es lo que se puede saber con lo que el robot lleva encima.

### Se probó a meterlo, y se retiró

`move_group` acepta un objeto de colisión de suelo por `/apply_planning_scene`, y
las peticiones de IK de este nodo ya llevan `avoid_collisions`, así que la
restricción se respetaría sola y —esto importa— **valdría igual en el brazo
real**, porque MoveIt va en los dos sitios. No era un truco del simulador.

Se implementó, el objeto quedó registrado en la escena, y aun así **no se pudo
demostrar que restringiera nada**: en todas las posturas alcanzadas el brazo se
detenía en el mismo punto con el suelo puesto y sin él, porque sus propios
límites articulares atan antes. Una protección que nunca se ha visto actuar es
peor que ninguna — invita a confiar en algo que no se ha ganado esa confianza.

Lo que queda aprendido, para quien lo retome:

- `avoid_collisions` ya está encendido en las peticiones de IK.
- `/apply_planning_scene` funciona y el objeto persiste; se lee con
  `GetPlanningScene` pidiendo `components: 24`, no con `3` — con `3` no salen los
  objetos del mundo y parece que no se aplicó.
- La vía razonable no es una plancha, sino **una cota mínima de altura, entrada a
  mano**: es directamente verificable, y no depende de que la geometría del
  entorno esté modelada.

### Lo que esto significa al operar

El brazo hará exactamente lo que se le pida mientras sus juntas lo permitan,
incluido meter la herramienta donde no cabe. La vista 3D y el simulador están
para verlo venir; el controlador no lo va a impedir.

## La singularidad de muñeca, y por qué el jog no siempre pasa por la IK

En la postura de reposo, y en cualquier otra con **J5 en cero**, los ejes de J4 y
J6 quedan alineados: las dos giran sobre la misma recta. Es la singularidad de
muñeca clásica. Con los ejes del modelo (`joint_4` y `joint_6` sobre `1 0 0`,
`joint_5` sobre `0 -1 0`) esa recta es la X de la base, y pasa por el TCP.

Eso deja **infinitas soluciones** para el mismo giro: cualquier par `J4 + J6`
que sume lo pedido vale. La cinemática inversa de KDL — la que trae el
`kinematics.yaml` de este paquete — no busca la solución más cercana a donde
está el brazo, busca una cualquiera, arrancando de semillas al azar. Medido
contra este brazo, pidiendo girar **un grado** sobre X desde reposo:

| se pidió | contestó | J4 | J6 |
|---|---|---|---|
| RX +1° | solución | −154.3° | +155.4° |
| RX +5° | sin solución (−31) | | |
| RX +5°, con 5 s | solución | −125.7° | +130.8° |
| RX +30° | sin solución (−31) | | |
| RX +90° | solución | +112.7° | −22.6° |

Las dos cosas son malas. Que falle deja al operador sin un movimiento que el
brazo puede hacer sobrado. Que acierte es peor: la suma sale, pero el brazo
barre 150° de muñeca por haber pulsado una flecha una vez.

### Lo que hace el controlador

**Uno: el giro que cae sobre el eje de una junta se resuelve girando esa junta.**
Antes de preguntar a la IK, `_jog_por_eje` mira si el giro pedido es sobre un
solo eje y si ese eje es el de alguna junta **que además pasa por el TCP**. Si
lo es, girar esa junta da exactamente la rotación pedida y deja la punta donde
estaba, así que se hace y ya está. Los ejes salen del URDF publicado, no de
parámetros: copiarlos a mano los dejaría viejos el día que se toque el modelo.

La condición de que el eje **pase por el TCP** es la que separa esto de un atajo
peligroso. J5 también gira sobre un eje limpio, pero lo tiene a 125 mm de la
punta: girarla arrastra el TCP, y eso ya no es «gira sobre Y». Ese caso se deja
para la IK, que es quien sabe coordinar varias juntas.

Se prueban de la punta hacia la base. La última junta es la que menos brazo
mueve, y en la singularidad es la que se espera que gire. Cuando se le acaba el
recorrido entra la siguiente que cumple la condición — aquí **J4, no J5** — y
entre las dos salen los **360°** de giro sobre X que el brazo tiene de verdad:
±180° de J6 más ±180° de J4. Agotadas las dos, se dice cuáles y por qué.

**Dos: una solución de IK que mueva una junta más de lo que el paso justifica no
es un jog.** Un incremento pequeño tiene que resolverse cerca de donde está el
brazo. Si la IK contesta con un salto grande, lo que ha encontrado no es el
incremento pedido sino otra postura que acaba mirando igual, o el precio de
estar junto a una singularidad. Se rechaza diciéndolo, en vez de ejecutarlo.

El tope es **de cada paso**, no uno para todos:

    tope = jog_max_joint_jump                          20°
         + jog_max_joint_jump_per_m   · |desplazamiento|   10 rad/m
         + jog_max_joint_jump_per_rad · |giro|              2 rad/rad

Hasta E-18 era un cuarto de vuelta fijo, «tosco a propósito», y resultó corto
por el lado que importa: **+y 15 mm desde reposo daba J4 = −87° y J6 = +87°**,
por debajo de los 90°, y se ejecutaba. En el brazo real eso es barrer la muñeca
por pulsar una flecha, con alguien al lado. Un tope único no puede servir a un
paso de 1 mm y a uno de 100: o deja pasar el barrido del pequeño o rechaza el
trabajo normal del grande. El suelo de 20° no lo necesita ningún incremento de
botón o de palanca; la parte proporcional deja pasar lo medido como trabajo
normal, los 43° de J3 de un jog de 100 mm en Z (tope de ese paso: 77°).

**Tres: con la muñeca singular, el par de la muñeca no cobra la parte
proporcional.** Antes de mandar un paso cartesiano que ha pasado por la IK se
consulta `_muneca_singular()` — la misma que explica los arcos imposibles —, y
si dice que la muñeca ha perdido un eje, las dos juntas paralelas (aquí J4 y J6)
se quedan con el suelo solo. Ahí cualquier paso que pida cambiar la orientación
en el plano perdido, por pequeño que sea, solo sale girando ese par cerca de un
cuarto de vuelta; lo que no la toca, como un +x desde reposo, queda muy por
debajo. El rechazo llega a `/ui/event_log`:

    jog rechazado: cerca de una singularidad, la muneca giraria 90 grados
    (joint_4 y joint_6; el tope es 20). joint_5 esta en cero: sacala con un
    jog articular y repite

y el de un salto grande fuera de la singularidad, como
`jog rechazado: la IK mueve <junta> N grados y este paso admite M ...`. Los dos
van con el mismo freno de uno cada dos segundos que el resto de quejas del jog.
La respuesta de la puerta (`/input_router/ui_action`) no lo puede decir: el jog
viaja por un tópico y `input_router` contesta al publicarlo, antes de que aquí
se resuelva la IK.

**Cuatro: antes de rechazar, un rodeo de un milímetro (R2).** Si el paso
directo no sale, la muñeca está singular y el paso no es solo en Z, se prueba
otra vez en tres tramos encadenados: bajar `jog_singularity_dodge_m` en Z, el
paso pedido y volver a subir. Cada IK se siembra desde el tramo anterior y cada
tramo se mide contra su propio tope (con la salvedad de abajo); si pasan los
tres, van al controlador como **una sola** trayectoria de tres puntos, cada uno
con el tiempo que pide la velocidad articular del jog. Bajar un milímetro dobla
J5 un poco (J2 y J3 cambian y J5 compensa para conservar la orientación), así
que el paso ya no cae en la singularidad exacta y la IK deja de elegir un par
cualquiera de la familia. Un paso solo en Z no rodea nunca: no pide nada a la
muñeca.

**Lo que el rodeo no quita: el barrido de la muñeca, medido.** Quita la
redundancia, no el precio. Un +y desde reposo gira J1 y con ella la
herramienta; conservar la orientación exige deshacer ese giro sobre Z, que es
justo el que la muñeca pierde con J5 en cero. Con J5 a 0,27° después de bajar
el milímetro, la solución continua pide J4 ≈ 84–86° y J6 ≈ −84–86°: el ángulo de
J4 sale de `atan(ΔJ1 / J5)`, y con J5 tan pequeño eso es casi un cuarto de
vuelta. Para que el par girase menos de los 20° del suelo, J5 tendría que estar
por encima de unos 11°, que son unos 40 mm de Z, no uno. Es geometría: ningún
rodeo corto lo evita.

**Así que el rodeo lo paga, como las metas (R3).** Las metas tampoco lo evitan:
`move cart:0,15,0` desde reposo llega con J4 −90° y J6 +90°, planificada, y se
da por buena. El jog rodeado hace lo mismo: **dentro del rodeo, el par de la
muñeca (las dos juntas a los lados de la que está en cero) se mide contra el
tope del tramo más un cuarto de vuelta**, que es lo más que ese par tiene que
girar para llevar el eje de J5 sobre el giro perdido. Las demás juntas siguen
con su tope de siempre, y un salto del par mayor que eso — otra postura, como
los 154° de un RX en reposo — se rechaza igual:
`jog rechazado: cerca de una singularidad, aun rodeando 1 mm en Z el paso, la
muneca giraria N grados (...; el rodeo admite M). No es el barrido de la
singularidad: es otra postura del brazo`. Fuera del rodeo no cambia nada, y
con `jog_singularity_dodge_m` a 0 vuelve el rechazo de E-18 tal cual.

Lo que se ve: el barrido de 90° va a la velocidad articular del jog (0,5 rad/s,
unos 3,5 s), no de golpe. Mientras dura, la punta no sigue una recta: el
controlador interpola en juntas entre los tres puntos y, con J4 girando y J5
doblándose a la vez, la Z de la punta se sale del camino (medido: +1,8 mm y
−0,9 mm en el +y de 15 mm, +4,8 mm en el +rz de 5°). Al final llega exacta.
Después, J4 y J6 se quedan a ±90°: la misma pose que en reposo (su suma es
cero), y el −y de vuelta ya no rodea ni barre, porque J5 está doblada a 3,9°.

El jog articular no pasa por nada de esto: es la salida de la singularidad.

### Lo que esto significa al operar

Desde reposo, girar sobre **X** funciona y es barato: una junta, el ángulo
pedido, 360° de recorrido. Girar sobre **Y** pasa por la IK y sale normal, igual
que mover la punta en X o en Z.

Mover la punta en **Y**, o girar sobre **Z**, pide a la muñeca singular el giro
que ha perdido. No es un fallo de la IK, es la amplificación que define una
singularidad — cerca de ella, un movimiento pequeño de la punta exige uno
grande de las juntas —, y el jog lo resuelve con el rodeo, barriendo la muñeca
como una meta. Medido en el simulador por la puerta, con el máximo salto
articular de cada caso:

| desde | se pidió | resultado | mayor salto |
|---|---|---|---|
| reposo | +y 15 mm | hecho, con rodeo; Y +15,00, Z vuelve a +0,00 | J4 90°, J6 −90°, J1 3.9°, J5 3.9° |
| reposo | −y 15 mm | hecho, con rodeo, simétrico | J4 −90°, J6 90° |
| tras el +y | −y 15 mm | hecho, sin rodeo; vuelve a la pose de reposo | J1 3.9°, J5 3.9° (J4/J6 se quedan en ±90°) |
| reposo | +rz 5° | hecho, con rodeo | J4 −90°, J6 90°, J5 7.8° |
| reposo | +x 15 mm | hecho, sin rodeo | J3 4.7° |
| reposo | +z 10 mm | hecho, sin rodeo | J3 3.1° |
| reposo | +z 100 mm | hecho, tope del paso 77° | J3 42.8° |
| J5 a 30° | +y 15 mm | hecho, sin rodeo | J6 7.8° |
| J5 a 5° | +y 15 mm | rechazado, tope del paso 29°; no rodea, no es singular | 0° (pedía 38° de J6) |
| J5 a 5° | +y 1 mm | hecho | J6 3.0° |

Las filas se midieron otra vez con el rodeo pagando el barrido (R3), salvo la de
+z 100; «sin rodeo» es que Z no bajó durante el paso.

Los dos últimos son el borde: a 5° de J5 la muñeca ya no cuenta como singular
para `_muneca_singular()` (su tolerancia es la de `jog_axis_tol_deg`), pero el
paso grande sigue parado por el tope proporcional; el de un milímetro pasa, y
con la palanca eso es la muñeca girando de a pocos grados, a la velocidad del
jog y mirándola. Es un borde raro a sabiendas: en la singularidad exacta el
+y de 15 mm pasa barriendo 90° y a 5° de J5 se rechaza pidiendo 38°, porque el
rodeo, y con él el barrido pagado, solo existe donde la muñeca es singular.

La forma de salir de la singularidad es la de siempre: **mover J5**. Con la
muñeca doblada, J4 y J6 dejan de ser el mismo eje y los tres giros vuelven a
costar lo que deben.
