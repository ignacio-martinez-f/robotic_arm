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
| `move_to_position` | `sim_interfaces/MoveToPosition` | One destination: joints, pose or stored waypoint. |
| `execute_route` | `sim_interfaces/ExecuteRoute` | Play a stored route, actions included. |
| `~/set_playback` | `sim_interfaces/SetPlayback` | Play, pause, stop whatever is running: a goal or a route. |

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/execution_state` | `sim_interfaces/ExecutionState` | What the arm is doing, so `mode_manager` can report it. |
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
| `jog_max_joint_speed` | 0.5 | rad/s. With the next one, decides how long a jog takes. |
| `jog_max_joint_accel` | 1.0 | rad/s². Deliberately below the design profile: a jog
happens with somebody standing next to the arm. |
| `jog_min_duration` | 0.005 | A floor for VALIDITY, not for shaping: one controller tick. |
| `planning_attempts` | 5 | |
| `jog_idle_timeout` | 0.3 | Quiet time before the JOG state is dropped. See below. |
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

The timer runs on the **wall clock**, deliberately, not the node clock. It
measures how long a hand has been off a stick, which has nothing to do with
simulation time — under `use_sim_time` a paused Gazebo would freeze the deadline
and leave the system reporting JOG for as long as the pause lasted.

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

## Why the default scaling is 0.2

Single moves manage 0.3 comfortably. **Blending does not.** Cutting a corner
adds deceleration on top of the move, and J5 has the least margin of any joint
in this arm. Measured against Gazebo, 0.3 makes Pilz refuse a plain three-point
route (`joint deceleration limit of joint_5 violated`, 2.11 against a limit of
2.25); 0.2 goes through.

Those limits live in `sim_moveit_config/config/joint_limits.yaml` and are the
arm's, not MoveIt's — see that package's README. Raising the scaling here asks
the arm to chain motions harder than it can perform, and the refusal arrives at
execution rather than at planning.

## If you are extending this

**To add a target type**: extend `MoveToPosition.action`, then handle it in
`_resolve_targets`. Everything downstream expects joint values, so resolve it
there and the rest works unchanged.

**To add a motion type**: it must be one Pilz understands (`PTP`, `LIN`,
`CIRC`), set through `item.req.planner_id` in `_do_segment`.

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

**Dos: una solución de IK que mueva una junta más de 90° no es un jog.** Un
incremento pequeño tiene que resolverse cerca de donde está el brazo. Si la IK
contesta con un salto grande, lo que ha encontrado no es el incremento pedido
sino otra postura que acaba mirando igual. Se rechaza diciéndolo, en vez de
ejecutarlo.

El umbral está medido, no elegido de memoria: un jog lineal de 100 mm en Z ya
cuesta 43° de J3 y es trabajo normal, mientras que la reconfiguración que hay
que parar eran 154°. Es una vara de medir tosca — no distingue una
reconfiguración de un movimiento legítimo que simplemente sale caro cerca de una
singularidad — y se queda tosca a propósito: un solo paso de jog que mueve una
junta más de un cuarto de vuelta es algo que el operador tiene que saber, venga
de donde venga.

### Lo que esto significa al operar

Desde reposo, girar sobre **X** funciona y es barato: una junta, el ángulo
pedido, 360° de recorrido. Girar sobre **Y** pasa por la IK y sale normal.

Girar sobre **Z** también pasa por la IK, y ahí se nota la singularidad: 5° de
punta cuestan unos 44° de muñeca, repartidos entre J4 y J6 en sentidos
contrarios. No es un fallo, es la amplificación que define una singularidad —
cerca de ella, un movimiento pequeño de la punta exige uno grande de las juntas.
Está por debajo del umbral, así que se hace; pero conviene saber que ese giro es
caro ahí, y que unas pocas pulsaciones agotan el recorrido de J4.

La forma de salir de la singularidad es la de siempre: **mover J5**. Con la
muñeca doblada, J4 y J6 dejan de ser el mismo eje y los tres giros vuelven a
costar lo que deben.
