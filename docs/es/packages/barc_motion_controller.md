> English version: [../../en/packages/barc_motion_controller.md](../../en/packages/barc_motion_controller.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_motion_controller

**El único nodo que mueve el brazo.** Todo lo demás pide: `mode_manager`
autoriza, la GUI y `input_router` solicitan, `routine_manager` almacena. El
movimiento ocurre aquí, y eso es lo que permite que "quién movió el brazo" se
responda con un solo nombre.

También **informa el estado en vez de pedir uno**. `mode_manager` no concede
MOVE y espera a que se use: este nodo publica en `/execution_state` lo que está
ejecutando, y el sistema informa el estado que sigue, igual que un CNC muestra
`Run` porque una línea se está ejecutando. Pedir el trabajo selecciona el
estado; terminarlo devuelve el sistema a IDLE.

Por eso también **la exclusión mutua vive aquí**. Solo este nodo conoce el
instante en que comienza un movimiento, y un permiso leído de un tópico siempre
está al menos un mensaje desactualizado: dos metas que llegan juntas verían
ambas `allow_goal` en verdadero. `_claim()` (en `activity.py`) lo resuelve bajo
un candado.

## Archivos

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_motion_controller/`, y
el módulo de Python es `barc_motion_controller/` dentro de ella. La clase del
nodo, `MotionController`, se arma a partir de clases parciales (mixins), una por
responsabilidad. Comparten el estado de un único objeto, y cada una lista en el
docstring de su módulo los atributos del nodo que lee y escribe. Cada función
está descrita en el archivo donde vive.

| Archivo | Responsabilidad |
|------|----------------|
| `motion_controller_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne las clases parciales, su cableado (`__init__`: cada parámetro, publicador, suscripción, cliente, servidor y temporizador) y `main`. |
| `readings.py` (`ReadingsMixin`) | `/system_state` y `/joint_states`; el flanco hacia un estado de detención que abandona lo que se está ejecutando. |
| `activity.py` (`ActivityMixin`) | La reclamación del brazo, la verificación de autoridad, `/execution_state` y el latido. |
| `goals.py` (`GoalsMixin`) | `MoveToPosition`: del destino a las juntas, planificar, ejecutar. |
| `approach.py` (`ApproachMixin`) | Una pose meta fuera de alcance: por qué, o qué cede. |
| `kinematics.py` (`KinematicsMixin`) | El modelo, las poses y marcos de TF, IK, FK, la singularidad de la muñeca. |
| `routines.py` (`RoutinesMixin`) | `ExecuteRoutine`: vueltas, el contador de programa, acciones de herramienta, esperas. |
| `routine_loading.py` (`RoutineLoadingMixin`) | Obtener una rutina, sus ceros de trabajo, sus puntos como juntas. |
| `logic_steps.py` (`LogicStepsMixin`) | Señales, pasos de lógica, vigilancias, guardas y `/routine_values`. |
| `runs.py` (`RunsMixin`) | Un tramo de movimientos como una sola secuencia de Pilz; empalmes; continuar tras una pausa. |
| `execution.py` (`ExecutionMixin`) | La trayectoria en el controlador, la retención, el brazo en reposo. |
| `server_waits.py` (`ServerWaitsMixin`) | Abandonar una espera cuyo servidor desapareció o está en silencio. |
| `playback.py` (`PlaybackMixin`) | Reproducir, pausar, detener y `/playback_state`. |
| `jog.py` (`JogMixin`) | El flujo de jog: un paso a la vez, su duración, sus rechazos. |
| `jog_targets.py` (`JogTargetsMixin`) | Las metas de junta de un paso de jog, y por qué se rechaza un paso. |
| `model_check.py` (`ModelCheckMixin`) | Si `move_group` planifica para la herramienta montada. |
| `logic.py` | La lógica de la rutina como una máquina de estados pura, sin ROS. |
| `resume.py` | La geometría de continuar tras una pausa, numpy puro, sin ROS. |
| `signals.py` | Las señales de una rutina: sus suscripciones y publicadores mientras se ejecuta. |
| `launch/motion_controller.launch.py` | Archivo de lanzamiento; fija los marcos y el argumento de reloj `use_sim_time`. |
| `test/` | `test_logic.py`, `test_resume.py`, `test_signals.py`, `test_jog_refusals.py` y la verificación de flake8. |

## Interfaces

### Sirve
| Acción / Servicio | Tipo | Propósito |
|------------------|------|---------|
| `move_to_position` | `barc_interfaces/MoveToPosition` | Un destino: juntas, pose o punto de ruta almacenado. |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | Reproducir una rutina almacenada, acciones incluidas. |
| `~/set_playback` | `barc_interfaces/SetPlayback` | Reproducir, pausar, detener lo que se esté ejecutando: una meta o una rutina. |

**Los dos servidores de acción se crean con nombres relativos**, sin barra
inicial, y los clientes de `input_router` coinciden con ellos. Si le pones un
espacio de nombres a este nodo, ambos lados se mueven juntos; si escribes
cualquiera de los dos en forma absoluta, se separan sin que nada lo señale, y
el síntoma son acciones que nunca responden. En el espacio de nombres
predeterminado son `/move_to_position` y `/execute_routine`, que es lo que
muestra `ros2 action list`.

### Publica
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/execution_state` | `barc_interfaces/ExecutionState` | Lo que el brazo está haciendo, cómo terminó lo último y el veredicto sobre el modelo del planificador (ver *El modelo del planificador*). Se republica cada segundo. |
| `/playback_state` | `barc_interfaces/PlaybackState` | **Latched**, y publicado una vez al arrancar, de modo que un panel de transporte abierto mientras el brazo está inactivo no quede en blanco hasta que alguien ejecute una rutina. Mientras hay una rutina cargada se republica a 5 Hz, ya que el avance de la acción en curso cambia entre eventos. |
| `/routine_values` | `barc_interfaces/RoutineValues` | **Latched.** Las señales y variables de la rutina con lógica en ejecución, cada 0.2 s mientras corre, y un mensaje vacío cuando termina. |
| `/routine_capture` | `barc_interfaces/RoutineCapture` | Dónde terminó un movimiento con guarda de una rutina. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Lo que se le informa al operador. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | De `barc_utils.heartbeat`. |

### Se suscribe a
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** Se lee antes de **cada** solicitud. |
| `/joint_states` | `sensor_msgs/JointState` | Configuración actual, y la semilla de la IK. |
| `/jog_step` | `barc_interfaces/JogStep` | Un incremento. Se descarta si ya hay uno en ejecución. |
| `/robot_description` | `std_msgs/String` | **Latched.** Los **ejes** de las juntas, para el manejo de la singularidad (ver *La singularidad de la muñeca*). |

Los ejes vienen del modelo publicado y no de un parámetro, por la misma razón
por la que los límites lo hacen así en `input_router`: un eje copiado a mano
queda obsoleto el día que alguien edita el URDF, y el síntoma sería un jog que
gira alrededor de otra cosa.

También escucha **TF**: `base_frame -> tip_frame` es la pose viva del TCP que
usan el jog y la cadena de herencia en las rutinas, y `end_efector -> tcp` es
el TCP de la herramienta montada.

### Llama a
| Destino | Tipo | Se usa para |
|--------|------|-------------|
| `/move_action` | `moveit_msgs/MoveGroup` | Metas individuales (OMPL, con detección de colisiones), solo planificadas. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | Segmentos de rutina, empalmados por Pilz, solo planificados. |
| `/compute_ik` | `moveit_msgs/GetPositionIK` | Las poses se convierten en valores de junta. |
| `/compute_fk` | `moveit_msgs/GetPositionFK` | El TCP de un punto dado en juntas, para una rutina pausada a medio camino; y, una vez por segundo, el TCP del planificador (ver *El modelo del planificador*). |
| `/move_group/get_parameters` | `rcl_interfaces/GetParameters` | El modelo de herramienta con el que arrancó `move_group` (ver *El modelo del planificador*). |
| parámetro `controller_action` | `control_msgs/FollowJointTrajectory` | Cada trayectoria planificada, los pasos de jog y la orden de paro. |
| `routine_manager/load_routine` | `barc_interfaces/LoadRoutine` | Obtener una rutina o un punto de ruta. Nombre relativo. |
| `tool_manager/command` | `barc_interfaces/ToolCommand` | Acciones de herramienta entre segmentos. Nombre relativo. |
| `mode_manager/set_zero` | `barc_interfaces/SetZero` | Los ceros de trabajo que declara una rutina. Nombre relativo. |
| `mode_manager/raise_alarm` | `barc_interfaces/RaiseAlarm` | Una rutina cuya propia lógica falló: `ALARM_ROUTINE_FAILED`, `SEVERITY_HALT` (ver *Rutinas con señales y lógica*). Nombre relativo. |

Y, **mientras se ejecuta una rutina con un encabezado `signals:`**, los tópicos
que declara: una suscripción por cada `sub`, un publicador por cada `pub`,
creados cuando comienza y eliminados cuando termina, sea como sea que termine.

**MoveIt planifica, este nodo ejecuta.** Las metas y los segmentos de rutina van
a `move_group` con `plan_only`, y la trayectoria planificada va desde aquí al
controlador. Dos cosas lo exigen. Una pausa a medio camino de una rutina tiene
que saber cuánto avanzó el brazo en el plan, cosa que solo puede decir quien
tiene el plan (ver *Paro y pausa*). Y cuando el controlador abandona una
trayectoria, su motivo viaja en el resultado (el anillo del brazo se quedó sin
datos, su estado se silenció), mientras que a través de `move_group` llegaría
como un escueto "control failed".

### El modelo del planificador

`move_group` planifica para el enlace `tcp` de su propio modelo, construido al
arrancar con el TCP de la herramienta montada en ese momento. Una herramienta
cambiada después está en TF de inmediato pero no en el planificador, y una meta
planificada entretanto pondría el punto de trabajo de la herramienta anterior
donde se pidió el de la nueva. Por eso, una vez por segundo (`_check_model`, en
`model_check.py`) este nodo le pide a `/compute_fk` `flange_frame` y
`tip_frame` en `base_frame`, en la misma postura, y compara el TCP del
planificador con `end_efector -> tcp` de TF (0.5 mm, 0.002 rad). También
compara el identificador del modelo 3D de la herramienta con el que arrancó
`move_group` (un parámetro propio) contra el de la herramienta montada. La
respuesta sale en `/execution_state`: `model` (UNKNOWN, OK o STALE),
`model_detail` con ambos TCP cuando difieren, y `model_tcp`, el del
planificador. STALE es el veredicto con el que `link_manager` relanza
`move_group`.

## Parámetros

Declarados en `__init__` de `motion_controller_node.py`; el archivo de
lanzamiento fija `group_name`, `base_frame`, `tip_frame` y `use_sim_time`.

| Nombre | Valor por defecto | Notas |
|------|---------|-------|
| `group_name` | `arm` | Grupo de planificación del SRDF; el mismo grupo sobre el que se consulta la IK. |
| `base_frame` | `base_link` | El marco en el que se expresa cada pose absoluta y cada jog. |
| `tip_frame` | `tcp` | El marco cuya pose fija una meta y mueve un jog: el punto de trabajo de la herramienta montada, el enlace donde termina la cadena de MoveIt. |
| `flange_frame` | `end_efector` | Donde se atornilla la herramienta. El TCP del planificador se mide desde él, para compararlo con el de la herramienta (ver *El modelo del planificador*). |
| `work_frame_prefix` | `work_` | Cómo nombra `mode_manager` en TF los espacios de trabajo relativos (`work_1` .. `work_N`). Un marco con este prefijo es un cero de trabajo, y se usa solo mientras `/system_state` indique que ese espacio está marcado. |
| `controller_action` | `/arm_controller/follow_joint_trajectory` | La acción de trayectoria del driver. El nombre pertenece a la configuración del controlador de la pila: el controlador de Gazebo la sirve en el simulador, `arm_control` con el brazo real. |
| `planning_time` | 5.0 | s. Cuánto tiempo puede planificar MoveIt antes de que una meta se informe como sin plan. |
| `planning_attempts` | 5 | Cuántas veces puede intentar MoveIt. |
| `default_velocity_scaling` | 0.2 | Fracción. Ver *Por qué el escalado por defecto es 0.2*. |
| `default_acceleration_scaling` | 0.2 | Fracción. |
| `jog_max_joint_speed` | 0.5 | rad/s. Junto con la aceleración, decide cuánto dura un paso de jog. |
| `jog_max_joint_accel` | 1.5 | rad/s^2. Por junta, el menor entre este valor y `jog_accel_fraction` del límite de esa junta en `joint_limits.yaml`: un jog ocurre con alguien parado junto al brazo, y nunca alcanza, ni iguala, los límites estudiados para él. Una junta limitada a 1.0 hace jog a 0.9. |
| `jog_accel_fraction` | 0.9 | Fracción del límite de aceleración estudiado de cada junta. |
| `jog_accel_fallback` | 0.5 | rad/s^2. Para una junta que el archivo de límites no limita, o sin archivo. |
| `joint_limits_file` | `""` | Vacío es `barc_moveit_config/config/joint_limits.yaml`. |
| `jog_min_duration` | 0.005 | s. Un piso de validez, no de modelado: un ciclo del controlador a 200 Hz. |
| `jog_idle_timeout` | 0.3 | s. Cuánto sobrevive el estado JOG al último incremento. También lo que distingue un stick sostenido contra el mismo rechazo de una pulsación nueva. |
| `jog_axis_tol_deg` | 2.0 | deg. Qué tan cerca del eje de una junta debe estar una rotación para contar como de esa junta. |
| `jog_axis_dist` | 0.005 | m. Qué tan cerca del TCP debe pasar ese eje. |
| `jog_max_joint_jump` | 0.35 | rad (unos 20 deg). El piso de la cota por paso de cuánto puede mover un jog una junta. En una singularidad de la muñeca es toda la cota para las dos juntas paralelas de la muñeca. |
| `jog_max_joint_jump_per_m` | 10.0 | rad por metro de recorrido del TCP, sumado a la cota. |
| `jog_max_joint_jump_per_rad` | 2.0 | rad por radián de rotación del TCP, sumado a la cota. |
| `jog_free_yaw_at_singularity` | `true` | Con la muñeca recta, una traslación cartesiana conserva el cabeceo y el alabeo y deja que la herramienta gire en guiñada con J1, avisándolo en `/ui/event_log`. En falso, rechaza esa traslación. Se lee al arrancar. |
| `jog_wrist_near_straight_deg` | 10.0 | deg. Con la muñeca doblada menos que esto y más que `jog_axis_tol_deg`: un paso rechazado por la cota dice que la muñeca está casi recta. Solo cambia la frase. |
| `joint_names` | `joint_1` .. `joint_6` | Las juntas del brazo, en el orden que usa aquí cada vector de juntas; coincide con la lista del controlador. |

Las dos tolerancias `jog_axis_*` no pueden ser cero: el brazo nunca está
exactamente donde cree estar, y en el simulador el error de asentamiento por sí
solo es de un par de milímetros.

## Dos relojes, y el nodo mantiene ambos

`launch_barc.sh` arranca el nodo con el reloj de pared; `link_manager` lo
reinicia con `use_sim_time:=true` cuando se abre el puerto del simulador, y de
nuevo con el reloj de pared cuando el puerto se cierra (`restart_clock_nodes.sh`,
con la lista de nodos en `clock_restart.py` de `link_manager`). Es uno de solo
**dos nodos de aplicación** que siguen el reloj del puerto. El otro es
`tool_manager`, por razones propias, descritas en [su página](barc_tool_manager.md).

La regla es que **un nodo que no trata directamente con el simulador no
necesita su reloj**, y no es un ajuste gratuito: cada suscriptor de `/clock`
lo paga, haga o no algo con el tiempo. La lista de qué nodo lleva qué reloj
está en [`architecture.md`](../barc/architecture.md) bajo *Los dos relojes*.

Aquí se justifica. Todo lo que este nodo entrega a Gazebo o espera de él corre
en tiempo de simulación: las metas `FollowJointTrajectory`, los planes de
MoveIt, el `execution_time` que informa una meta terminada, las marcas de
tiempo de `/execution_state` y `/playback_state`, todo tomado de
`self.get_clock()`.

**Y todo lo que mide a una persona, o un tiempo límite, corre con
`time.monotonic()`**: el plazo de inactividad del jog, el intervalo que
distingue un stick sostenido contra un rechazo de una pulsación nueva, el freno
de dos segundos a un aviso de jog repetido (`JOG_NOTICE_INTERVAL`), los márgenes
de las esperas de servidor y los bucles que consultan un futuro en lugar de
girar sobre él. Esos miden cuánto hace que una mano soltó un stick, o cuánto
tiempo ha tenido el controlador para responder, y ninguno tiene que ver con el
tiempo de simulación. Con el reloj del nodo, un Gazebo en pausa congelaría
todos ellos, y el sistema informaría JOG mientras durara la pausa.

Cuál de los dos relojes usa una línea es la pregunta que hay que hacerle a
cualquier temporizador nuevo que se añada aquí.

## Dos caminos, a propósito

```
goal  ->  IK if it came as a pose  ->  MoveGroup (OMPL, collisions, plan only)  ->  controller
jog   ->  IK  ->  one-point trajectory  ->  controller          (no planner at all)
```

Medio milímetro de jog no necesita evitar obstáculos, y gastar decenas de
milisegundos planificando en cada tic del stick haría que el jog se sintiera
como caminar en el agua. Las metas sí pasan por MoveIt, donde se gana su lugar.

**Todo destino se convierte en valores de junta antes de planificar**, las
poses incluidas. Eso mantiene un solo camino de ejecución, y hace que una pose
inalcanzable informe `IK_FAILED` en lugar del genérico sin plan que devolvería
una restricción de pose.

Una pose meta que la IK no alcanza pasa a `_approach` (`approach.py`), que dice
por qué o cede lo que no se pidió, en orden: primero la orientación, luego las
posiciones retenidas. Siempre dice a qué renunció y en cuánto.

El primer HOME tras habilitar los drives es la única meta que no se planifica
(`_move_unplanned`, `goals.py`): con sus drives apagados el brazo real queda en
reposo donde lo detienen sus eslabones, a menudo más allá de un límite de
software, y MoveIt se niega a planificar desde un inicio fuera de los límites.
Va como va un jog, un punto, en el tiempo que dan los límites del jog por
`HOMING_SLOWER` (2.0), y solo mientras `SystemState.homed` es falso.

<a id="routines-with-signals-and-logic"></a>
## Rutinas con señales y lógica

Una rutina puede declarar tópicos de ROS 2 que lee y escribe y contener pasos
de lógica (el formato está en la [página](barc_routine_manager.md#signals-and-logic)
de `barc_routine_manager`, "Señales y lógica"; el lenguaje de expresiones y la
máquina de estados están en [`barc_routine_logic`](barc_routine_logic.md)).
`routine_manager` la compila en la lista plana que sirve `load_routine`, con los
bloques ya convertidos en saltos; este nodo ejecuta esa lista.

**Un contador de programa recorre los pasos** (`_run_once`). Desde cada paso, la
acción que comienza ahí (`_segment_at`): un tramo de movimientos hasta el
siguiente paso que no es un movimiento, una acción de herramienta o un **paso
de lógica** (`_do_logic`). Un paso de lógica corta la secuencia de Pilz
exactamente como lo hace una acción de herramienta, de modo que toda decisión
se toma **con el brazo quieto**, entre movimientos. Un salto (un `wait_until`
agotado hacia su `on_timeout`, el fin del bloque sobre él) mueve el contador;
la siguiente ejecución se planifica desde donde está el brazo, como siempre.

| Paso | Aquí |
|---|---|
| `wait` | `_dwell`: el tiempo en pausa no cuenta |
| `wait_until` | `_wait_until`: la condición cada 20 ms; el tiempo en pausa no cuenta para el tiempo límite; agotado, va a `on_timeout`, o la rutina falla |
| `set`, `publish`, `read_pose` | `logic.py` |
| `end` | termina la rutina con éxito, **toda ella**: una rutina cíclica no inicia otra vuelta |
| `fail` | la rutina falla con ese motivo |
| `pause` | pausa la rutina como lo hace el botón Pausa; Play la reanuda |
| `if` (`OP_BRANCH`) | a `jump_to` cuando la condición no es verdadera (un valor desconocido se lee como falso) |
| `while` (`OP_LOOP`) | cuenta sus pasadas en la llamada en que corre; sale a `jump_to` cuando la condición es falsa, o en `max_passes` (se dice en el registro, **no** es un fallo). Un salto de vuelta a su cabeza (`_loop_again`) es la siguiente pasada; llegar a ella de otro modo reinicia la cuenta. Una pasada que no movió ni esperó (`_moves_and_waits` no cambió) toma al menos 10 ms (`MIN_PASS`, en `logic.py`) |
| `call`, `return` | `logic.py`: un marco por llamada con los parámetros de la subrutina (los argumentos, calculados con los nombres del llamador, o sus valores por defecto) y los locales, a dónde volver, la variable del resultado. Un nombre se busca primero en el marco, luego en la rutina |
| `move_by` | `_move_by`: desde la pose actual del TCP (TF), a lo largo de los ejes de `base_link` o los de la herramienta, un movimiento resuelto y ejecutado como un segmento propio (pausa y play funcionan como en cualquier tramo) |

**Los puntos calculados se resuelven cuando comienza su segmento.** Una rutina
con un punto calculado o un `move_by` es *dinámica* (`_dynamic`): antes de cada
tramo de movimientos `_live_segment` completa los números calculados con los
valores de ese momento (`_computed_step`) y resuelve cada punto del tramo
**desde donde está el brazo**, como lo hace la pasada previa para toda la
rutina. Los puntos que son solo números se siguen resolviendo antes del primer
movimiento, de modo que uno inalcanzable rechaza la rutina antes de que se
mueva. Un número calculado con una señal desconocida, fuera de su rango, un
punto calculado sin IK o un tramo que no se puede planificar **hacen fallar la
rutina** (la alarma de más abajo). Un `dwell_time` calculado termina su tramo,
como lo hace uno literal.

**Durante un movimiento**, `_logic_tick` revisa el movimiento con guarda en
curso y las vigilancias en cada mensaje de las señales de la rutina
(`on_message` de `SignalManager`) y en cada `LOGIC_TICK` (20 ms). Solo marca e
interrumpe, desde el callback; la corrutina de la rutina hace el resto:

| Qué se disparó | Aquí |
|---|---|
| una guarda (`stop_when`) | `_cut = ("guard", i)`, las juntas en ese instante (`_joints_at`, a partir de un historial corto de `/joint_states`), `_interrupt()` (la retención que envía el botón Stop). `_do_segment` devuelve `"cut"`; `_capture` calcula la pose (`/compute_fk`), la guarda en la variable y en `/routine_capture`; la rutina continúa con el siguiente paso. Un movimiento con guarda es un segmento propio (`_segment_at`) |
| una vigilancia, `pause` | el botón Pausa (`_srv_playback`); su `resume_when`, en su flanco de subida, es el botón Play |
| una vigilancia, `stop` | el botón Stop |
| una vigilancia, pasos | `_watch_pending`, `_cut = ("watch", k)`, `_interrupt()` si se está moviendo. El movimiento se detiene, `_do_segment` dice en qué movimiento se cortó (`_cut_at`, tal como lo calcula una pausa), y al comienzo del siguiente paso `_enter_watch` ejecuta los pasos de la vigilancia como una llamada (`Logic.enter_watch`) que vuelve al paso posterior al cortado, o al cortado con `then: resume`. Un `wait`/`wait_until` se corta del mismo modo; un paso de herramienta no |

**Una vuelta no puede comenzar dentro de una subrutina**: `start_index` sobre un
paso de una se rechaza, ya que no hay una llamada a la que volver.

**Sus señales viven mientras se ejecuta** (`signals.py`). `_start_logic`, lo
último antes del primer movimiento, las contrasta con el grafo y rechaza la
rutina, antes de que nada se mueva, cuando un tópico `pub` ya se publica con
otro tipo o lo lee uno de los nodos propios de BARC (`BARC_NODES`): ninguna
señal arma, libera un paro ni cambia un modo. Dice en el registro, sin
rechazar, un `pub` que inyecta en un tópico que otros publican y un `sub` cuyos
publicadores son `best_effort` frente a una suscripción `reliable`. Luego se
suscribe y publica; el `finally` de `_execute_routine` las elimina sea lo que
sea que haya terminado la rutina. Cada valor se guarda con el momento en que
llegó, tomado de `time.monotonic()`, de modo que una señal `stale` se lee como
desconocida; mientras un `wait_until` espera, las señales que eran desconocidas
se informan una vez cada una.

**Las variables comienzan de nuevo en cada vuelta** (`Logic.reset`). `time()`
cuenta desde el inicio de la rutina.

**Un fallo de la propia lógica de la rutina es una alarma**: un `fail:`, un
`wait_until` agotado sin `on_timeout`, una expresión que no puede dar un valor
(una división por cero, una señal desconocida donde se necesita un valor), una
pose que no se puede leer, un punto calculado o un `move_by` que no se puede
alcanzar ni planificar, una subrutina que termina sin valor cuando su llamador
espera uno. `_raise_routine_alarm` le pide a `mode_manager` `ALARM_ROUTINE_FAILED`
con `SEVERITY_HALT` (el brazo se detiene, se mantiene la potencia) y el detalle
`routine '<name>', step '<step>': <why>`. Una rutina que se detiene por
cualquier otro motivo (Stop, un paro de emergencia, un plan que falló) termina
como cualquier rutina.

**`/playback_state` dice qué espera**: `waiting_for` contiene la condición de un
`wait_until` o los segundos de un `wait`, y la acción es `ACTION_LOGIC`. Una
vigilancia que pausó la rutina pone ahí su `resume_when` mientras dura la
pausa.

**`/routine_values` dice qué ve**: cada señal del encabezado en el orden
declarado (una entrada con su último valor, una salida con el último valor que
publicó la rutina), luego cada variable, cada una como texto
(`barc_routine_logic.show`: `true`, `3`, `0.25`, `"text"`, una pose como su `x`,
`y`, `z`, `roll`, `pitch` y `yaw`). Una entrada nunca recibida o que quedó
obsoleta, o una salida aún no publicada, es `known: false` y vacía: la pantalla
muestra `?`. Es latched y se publica cada 0.2 s mientras la rutina corre, de
modo que un panel abierto a mitad la ve de inmediato; cuando la rutina termina,
un mensaje vacío la borra. Es para observar, nada la lee para decidir.

**No es una función de seguridad.** Una señal es un tópico: tardía, perdida o
errónea. La lógica corre dentro de AUTO, por debajo del paro; Stop, Pausa y el
paro de emergencia actúan sobre una rutina con lógica exactamente igual que
sobre una sin ella.

<a id="routines-are-cut-by-their-tool-actions"></a>
## Las rutinas se cortan en sus acciones de herramienta

```
[P1 -blend- P2 -blend- P3]  [close]  [P4 -blend- P5]  [open]
 one MotionSequenceRequest   action   another sequence
```

Cada tramo de movimientos consecutivos va a Pilz como **una** secuencia, que
empalma las esquinas para que el brazo no se detenga en cada punto. La acción
ocurre entonces con el brazo ya quieto, como tiene que estar para cerrar una
pinza sobre algo. La detención entre segmentos es un requisito, no una
deficiencia.

Enviar cada tramo completo es también la razón por la que aquí **no hay
maquinaria de anticipación**: MoveIt planifica el tramo en conjunto, así que no
hay nada que solapar a mano.

**Toda la rutina se resuelve antes del primer movimiento.** Una rutina que no
se puede ejecutar lo dice desde el principio con cada punto malo nombrado, en
lugar de descubrirlo con un fallo por tramo. La herencia se resuelve en esa
misma pasada: un punto que omite su posición u orientación la toma del
anterior, empezando desde donde está el brazo.

**Qué tan ancho es un empalme se decide aquí** (`_blend_radii`, en `runs.py`).
Pilz redondea una esquina dentro de una esfera alrededor del punto, y las
esferas de dos esquinas vecinas no pueden tocarse: un poco menos de la mitad
del camino hasta el vecino más cercano (`BLEND_ROOM`, que es
`RoutineStep.BLEND_MAX_PERCENT / 100`, 0.45) es lo más ancho que siempre cabe.
Ese espacio solo se conoce aquí, donde los puntos son posiciones y no valores
de junta. `blend_percent` es un porcentaje del camino hasta el vecino más
cercano, y ese espacio es su máximo, 45 % (`RoutineStep.BLEND_MAX_PERCENT`):
cualquier valor hasta él es válido, y uno mayor, en una rutina escrita a mano,
se ejecuta como 45 y se avisa. `blend_radius` se toma tal como está escrito y
**se recorta al espacio disponible** si lo excede, con una línea en el registro,
una vez por punto: pedido completo, Pilz rechaza la secuencia entera, y una
rutina que no arranca por un solo radio es una mala respuesta a "redondea esta
esquina". Un radio menor a un milímetro no es un empalme en absoluto.

**Un punto con espera también termina su tramo.** `dwell_time` son los segundos
que el brazo permanece SOBRE el punto, y un movimiento empalmado con el
siguiente nunca se detiene en ningún lado: por eso el tramo se corta después de
ese punto, lo que lo vuelve el último elemento (alcanzado exactamente, empalme
cero) y la espera se hace una vez que el brazo ha llegado, como parte de la
misma acción. Se puede pausar, y el tiempo en pausa no cuenta; un stop la
termina. Una espera y un empalme en el mismo punto no son, por tanto, dos
ajustes que combinar: gana la espera.

**El último elemento de toda secuencia se fuerza a radio de empalme cero.** No
hay movimiento siguiente en el que empalmar, y Pilz rechaza de otro modo toda la
secuencia.

**Una rutina se ejecuta como acciones**, y `/playback_state` la informa así:
cada tramo de movimientos consecutivos (una secuencia de Pilz, una trayectoria)
es una acción, y cada acción de herramienta otra. Dice qué acción está en
curso, los pasos que abarca y cuánto lleva. Para un tramo, por tiempo de
trayectoria: el tiempo desde que comenzó la ejecución sobre la duración del
plan, porque el controlador sigue los tiempos del plan. Una pausa replanifica el
resto como una nueva trayectoria, de modo que lo hecho antes se conserva y el
nuevo plan llena lo que falta. Una acción de herramienta informa solo cuando
termina, así que su avance es -1 y solo se da su tiempo. El tiempo de una
acción es cuánto lleva trabajando: el tiempo que pasa en pausa se deja fuera,
de modo que la cifra traza lo que hizo el brazo.

**La velocidad de cada movimiento** es el escalado propio del punto si fija
uno, y si no una sola velocidad para toda la rutina, elegida cuando comienza:
la de la meta de `ExecuteRoutine`, luego la propia de la rutina (las claves al
inicio de su archivo, que llegan en el `summary` de `LoadRoutine`), luego
`default_velocity_scaling` y `default_acceleration_scaling`. El mismo orden para
la aceleración. La tabla está en la [página](barc_routine_manager.md#what-sets-the-speed)
de `barc_routine_manager`, "Qué fija la velocidad".

**Una rutina puede comenzar a medio camino**, en `start_index`: un índice en los
pasos tal como los devuelve `load_routine`, 0 para el primero, que es también la
fila que muestra una interfaz. Solo la primera vuelta comienza ahí; las
siguientes vueltas de una rutina cíclica comienzan en el paso 0. Aun así toda la
rutina se resuelve primero, de modo que un punto malo anterior al inicio la
rechaza igual: la siguiente vuelta lo alcanzaría.

El primer movimiento de una vuelta así **se ejecuta como PTP**, diga lo que diga
la rutina. Un movimiento recto o un arco se define por el punto anterior, y el
brazo no está allí sino donde se lo dejó, de modo que ejecutado como está
escrito una línea comenzaría en un lugar por el que la rutina nunca pasa y un
arco se curvaría por su punto auxiliar sobre un círculo que nadie pidió. Un
movimiento libre al punto es la aproximación; cada movimiento posterior se
ejecuta como está escrito. Una pausa antes de que llegue la aproximación la
mantiene como movimiento libre, ya que un movimiento libre no tiene trayectoria
que conservar. `/playback_state` cuenta los movimientos anteriores al inicio
como superados, de modo que su índice sigue numerando los puntos de la rutina y
no los de la vuelta.

## Jog

Los pasos que llegan mientras hay uno en ejecución se **descartan, nunca se
encolan**. Una cola mantendría el brazo moviéndose después de soltar el stick,
que es exactamente la falla que el jog incremental existe para evitar.

**El marco del mensaje decide qué significa el incremento**, y TF hace el
trabajo (`_jog_targets`, en `jog_targets.py`):

| `header.frame_id` | El delta es |
|-------------------|--------------|
| vacío, o `base_frame` | absoluto: alineado con el mundo, sumado a la posición del TCP tal como está |
| `tip_frame` | relativo a la herramienta: llevado primero a través de la orientación actual del TCP |
| cualquier otro (un espacio de trabajo, o cualquier marco fijo que TF tenga) | a lo largo de **los ejes propios de ese marco**, y las rotaciones giran alrededor de esos ejes pasando por el TCP (`_frame_in_base`). Un cero marcado con la orientación del TCP se mueve en jog a lo largo de la pieza |

`header.frame_id` elige el marco en que se expresa el delta; la orientación
meta siempre se calcula a partir de la pose de `tip_frame`, que `_tcp_pose` lee
como `base_frame -> tip_frame` y nada más. Hacer jog a lo largo de los ejes de
la herramienta es lo que realmente quiere un operador al alinear una pieza, y
ningún código aquí sabe nada de herramientas para proporcionarlo:
`tool_manager` publica `end_efector ->
tcp` con el desfase de la herramienta
montada (ninguno con una brida desnuda), y TF hace el resto. Los marcos que
pueden llegar son los del parámetro `available_frames` de `mode_manager`
(`base_link` y `tcp` por defecto) y los espacios de trabajo; un marco de trabajo
se rechaza cuando su número está más allá del último espacio
(`there is no work space ...`) o TF no tiene transformación para él.

**Un paso termina cuando el brazo lo ha terminado**, no cuando el controlador
lo acepta. `send_goal_async` se completa en cuanto la trayectoria es admitida,
lo que es casi inmediato; liberar ahí dejaría al sistema informando IDLE con el
brazo aún en movimiento. Es invisible con un milímetro, ya que el movimiento
termina antes de que lo haga la permanencia, y obvio con cien. Todavía hay un
techo: si el resultado nunca llega, el paso se libera de todos modos tras su
propia duración calculada más dos segundos, porque un jog atascado bloquea a
todos los que le siguen.

**La duración de un paso viene de los límites**, no de un tiempo fijo
(`_jog_duration`). Para cada junta, el tiempo más corto que respeta tanto
`jog_max_joint_speed` como la aceleración de esa junta (ver
`jog_max_joint_accel`), partiendo y terminando en reposo: `2 * sqrt(d / a)`
mientras el movimiento nunca alcanza el límite de velocidad, `d / v + v / a` en
caso contrario. El paso toma el mayor de los seis, y nunca menos que
`jog_min_duration`. Es un tiempo, no un perfil: dar forma al movimiento dentro
de él le corresponde al driver.

## Congelado: coordenadas curvilíneas, y el arco de meta única

Ambos **rechazan en lugar de aproximar**:

| Pedido como | Dónde se rechaza | Qué ve quien llama |
|--------------|--------------------|----------------------|
| un paso de jog en `SPACE_CYLINDRICAL` / `SPACE_SPHERICAL` | `_jog_targets` | `could not work out the jog (curvilinear coordinates are frozen)` en `/ui/event_log`, una vez por gesto |
| una meta en `COORD_CYLINDRICAL` / `COORD_SPHERICAL` | `_pose_in_cartesian` devuelve `None` | la meta se rechaza como `unknown coordinate system <n>` |
| un punto de rutina almacenado en cualquiera de los dos | `_point_position` devuelve `None` | el punto se nombra en la verificación previa como `'<name>': unknown coordinate system`, y **toda la rutina se rechaza** antes de que se mueva |
| `PATH_CIRC` en una meta de `move_to_position` dada como pose | `_resolve_targets` | `the arc is frozen; use ptp or lin` |

Los sistemas curvilíneos están congelados porque tres sistemas de coordenadas
en cada capa triplican el costo de cada cambio, y un `d_rho` leído como un `dx`
mandaría el brazo a un lugar que nadie pidió. El arco de meta única está
congelado porque desde la postura de reposo la muñeca es singular y ningún arco
sale de ella. Un paso de rutina de tipo `MOTION_CIRC` no se ve afectado:
`_plan_run` sigue dándole `planner_id = "CIRC"` y su punto intermedio mediante
`_arc_constraint`.

## Autoridad

**Sin `SystemState`, toda solicitud se rechaza.** La ausencia de `mode_manager`
significa que nadie está autorizando, no que todo esté permitido: lo que se hace
por defecto ante una falla es no mover.

La autoridad también se vuelve a verificar **entre los segmentos de una
rutina**, de modo que un paro de emergencia o una alarma levantada a mitad de
rutina la detiene en el siguiente límite y no al final.

**Una detención actúa sobre el flanco, no en el límite.** Un segmento puede
durar segundos y una meta más, y un paro que espera a que termine el movimiento
actual no es un paro. Por eso `_on_state` (`readings.py`) vigila la transición
hacia un estado de detención y emite la orden de paro de inmediato. Un estado es
de detención cuando el paro de emergencia está enclavado (`estop_latched`), o
cuando el modo es ALARM con severidad `SEVERITY_HALT` o `SEVERITY_DEENERGISE`.
Una alarma de menor severidad (BLOCK) rechaza trabajo nuevo y deja terminar el
segmento actual: `mode_manager` ha retirado el permiso de cualquier modo, así
que la rutina termina en su siguiente límite de todos modos. Sin el flanco, un
paro de emergencia por software a mitad de una meta no haría nada hasta que la
meta se completara por sí sola.

En un paro de emergencia **físico** el brazo ya se detuvo cuando llega el
estado: el botón se resuelve en el firmware, sin ROS, para que el paro no
dependa de la salud del software al que detiene (ver
[`barc_mode_manager`](barc_mode_manager.md) para el protocolo). Emitir la orden
de todos modos es inofensivo y mantiene un solo camino para ambos casos. Lo que
importa aquí es que lo que se estuviera ejecutando queda **abandonado en lugar
de reanudado** cuando el brazo regresa.

Un movimiento terminado por un paro de emergencia informa `ERROR_ESTOP`, no un
fallo de ejecución genérico (`_blame` para una meta, `_execute_routine` para una
rutina), de modo que nadie que depure una rutina detenida vaya a buscar en el
planificador.

## El jog es un flujo, así que el estado persiste

Un jog no tiene un final natural que informar: el stick emite continuamente y
cada incremento termina en una décima de segundo. Publicar `NONE` tras cada uno
haría parpadear el estado informado al ritmo del gesto.

Así que la actividad JOG se mantiene durante `jog_idle_timeout` después de que
el último incremento **se completa**, y se descarta cuando el stick se
silencia (`_expire_jog`, un temporizador de 0.1 s). Una ráfaga de incrementos
produce una transición en cada sentido, `IDLE -> JOG -> IDLE`, no una por paso.

El temporizador corre con `time.monotonic()`, deliberadamente, no con el reloj
de este nodo (ver *Dos relojes*). Mide cuánto hace que una mano soltó un stick,
lo que no tiene nada que ver con el tiempo de simulación.

Y el temporizador se arma desde el **final** del incremento, no desde su
comienzo: el operador no ha soltado hasta que el brazo ha terminado el paso que
pidió.

## Paro y pausa

Ambos actúan sobre **lo que se esté ejecutando**, una meta o una rutina. Una
sola meta puede tardar tanto en cruzar el espacio de trabajo como una rutina
corta, y un operador que ve al brazo dirigirse a donde no pretendía no debería
tener que saber cuál de las dos inició para detenerlo.

**El paro surte efecto ahora**, a mitad de trayectoria, y devuelve el sistema a
IDLE por sí solo: la actividad termina, así que el estado informado la sigue.
Un operador que presiona stop no quiere decir "detente en el siguiente punto
conveniente".

**La pausa retiene donde está el brazo, en todo puerto, y `play` replanifica el
resto.** Una meta replanifica desde allí hasta el mismo destino. Una rutina
replanifica el resto del tramo de movimientos en que estaba, por la misma
trayectoria. Una pausa pedida mientras se hace un plan o corre una acción de
herramienta retiene cuando eso termina, antes del siguiente movimiento:
interrumpirlos solo cortaría un trabajo que habría que rehacer.

### Una rutina pausada a mitad de un tramo

Pilz planifica un tramo de movimientos empalmados como **una** trayectoria e
informa nada sobre el avance dentro de ella. Tener el plan es lo que responde la
única pregunta que deja abierta una pausa, cuáles de los puntos del tramo ya
quedaron atrás del brazo; por eso este nodo ejecuta lo que planifica MoveIt.
Las decisiones están en `resume.py`, numpy puro con sus propias pruebas
(`test/test_resume.py`):

1. **Retener, luego esperar el reposo** (`_wait_still`, en `execution.py`). La
   orden de retención va al controlador, y el brazo cuenta como quieto cuando
   ninguna junta se mueve más de 0.5 mrad (`SETTLE_TOL`) en 0.2 s
   (`SETTLE_WINDOW`), esperado como máximo 3 s (`SETTLE_TIMEOUT`). El brazo real
   frena a lo largo de su trayectoria un rato después de la orden, y un plan
   hecho mientras aún se mueve partiría del lugar equivocado.
2. **Dónde se detuvo a lo largo del plan**: la muestra de la trayectoria
   planificada en la que reposa el brazo, el primer mínimo local de la distancia
   en el espacio de juntas, buscado desde 1 s (`PAUSE_LOOKBACK`) antes de que se
   pidiera la pausa, porque un tramo puede pasar dos veces por el mismo lugar.
3. **Qué movimientos quedaron atrás**: dónde pasa el plan por el destino de cada
   movimiento, buscado en el espacio de juntas y, si el plan nunca se acerca a
   uno, por dónde está la herramienta (dentro del radio de empalme de ese
   movimiento más 5 mm, `TCP_NEAR`, mediante `/compute_fk`), porque el plan
   puede llegar a un punto en otra postura de la muñeca distinta de aquella en
   que se escribieron sus valores de junta. El primer destino por delante de la
   detención es el punto hacia el que se viaja, y `/playback_state` lo dice;
   uno a menos de 1 mrad de donde reposa el brazo cuenta como superado, porque
   ir hacia él sería un movimiento de nada.
4. **En `play`, el resto del tramo se planifica desde donde está el brazo**:
   ese movimiento con su propio tipo hacia su propio destino, y los siguientes
   empalmados tal como se planificaron. Un movimiento recto conserva su línea
   yendo desde un punto de ella hasta el mismo extremo; un movimiento libre
   simplemente va allí; un arco se pide por el centro de su círculo original,
   calculado a partir de su inicio, su `aux_position` y su final, mientras
   queden menos de 170 grados (`MAX_BY_CENTRE`), y por el punto a medio camino
   de lo que queda más allá de eso (por su centro un arco es ambiguo a media
   vuelta). El empalme del primer movimiento se mantiene por debajo de la mitad
   de lo que le queda. Pausar de nuevo hace lo mismo sobre el nuevo plan.

La IK de cada punto de la rutina parte de las juntas del movimiento anterior,
la del primero desde donde está el brazo. La misma pose se alcanza con la
muñeca de un modo o del otro, y un movimiento recto o un arco conserva la
postura en que comienza; resuelto desde cualquier otro lugar, un punto puede
salir en la otra postura, y una pausa no podría saber si quedó atrás.

Medido con una rutina de un movimiento libre, un movimiento recto de 148 mm, un
arco de 150 grados y 70 mm de radio y un movimiento libre dado en juntas,
pausada a cerca de la mitad del movimiento recto, del arco y del último
movimiento libre, y reanudada cada vez:

| | simulador | USB, firmware de prueba |
|---|---|---|
| recorrido tras la orden | 0.00 mm sobre la línea y sobre el arco; 5.9 a 7.1 mm en el movimiento libre | 14, 8.5 y 24 mm en unos 0.65 s, a lo largo de la trayectoria |
| dónde reposa | 0.022 mm fuera de la línea, 0.041 mm dentro del círculo | 0.005 a 0.031 mm fuera de la línea, 0.003 a 0.094 mm fuera del radio, 0.000 mm fuera del plano |
| toda la rutina, antes y después de las pausas | línea dentro de 0.042 mm, radio dentro de 0.093 mm, plano 0.000 mm | línea dentro de 0.041 mm, radio dentro de 0.115 mm, plano 0.000 mm |
| de `play` al movimiento | 0.17 a 0.26 s | 0.22 a 0.36 s |
| el final de la rutina | 0.000 mm de su último punto | 0.000 mm |

El costo de reanudar es el nuevo plan, unas décimas de segundo, en todo puerto.
Lo que cambia entre puertos es solo cómo frena el brazo (más abajo).

## Detener emite una orden, no da forma al movimiento

Llevar el brazo al reposo es trabajo del **driver**. En el brazo real eso es el
firmware, que pausa escalando su propio reloj de reproducción de uno a cero y
así mantiene exactamente la trayectoria programada. Este nodo solo dice *stop*.

Eso significa que **el brazo simulado se detiene bruscamente**, y es
deliberado. Una rampa de desaceleración construida aquí sería código que solo
podría correr en simulación, en el nodo cuyo propósito entero es ser igual en
el banco. Y una rampa calculada aquí extrapola las velocidades de junta
actuales y por tanto abandona la trayectoria: un brazo en pausa quedaría en
reposo fuera de la línea o del círculo en que iba, y el resto no podría
ejecutarse desde allí. La rampa del firmware ralentiza su reloj de reproducción
sobre las muestras que ya tiene, de modo que el brazo real frena sobre su
trayectoria, y la pausa descrita arriba funciona igual en ambos. Un nodo, un
comportamiento.

**La orden de paro es "retén donde estás"** (`_send_hold`): un solo punto de
trayectoria en la posición actual, con velocidad cero, a 0.05 s del inicio. Sin
perfil, sin límites, nada sobre cómo llega el brazo al reposo.

Dos cosas sobre cómo se envía importan:

**Tiene que ir como una meta de acción.** El JTC ignora su interfaz de tópico
mientras una meta de acción está activa, así que la trayectoria vacía que
normalmente significa "detente" se descarta a mitad de movimiento. Solo una meta
nueva desplaza a la que corre.

**La retención va primero, sin importar quién puso en marcha la trayectoria.**
Cancelar un planificador no siempre detiene lo que envió: una ejecución
cancelada de `/sequence_move_group` contra Gazebo siguió durante seis segundos,
acelerando, hasta que se le acabaron los puntos. La retención detiene el brazo
sea lo que sea que lo puso en movimiento. La cancelación de la meta de
trayectoria que envió este nodo viene después, y es lo que permite que la
acción informe que fue detenida: en el brazo real, `arm_control` la termina
CANCELED una vez que el firmware retiene. Ambas están en `_interrupt`
(`execution.py`), que es toda la diferencia entre detener aquí y detener a
través de otro driver con su propia orden de paro.

**Un aborto causado por una retención nuestra es una pausa, no una falla**
(`hold_preempted`). El JTC termina la trayectoria en curso como ABORTED,
"preempted by new incoming action", cuando llega la retención. Una pausa
levantada de nuevo en decenas de milisegundos (un hombre muerto que oscila, el
`resume_when` de una vigilancia justo después de su `when`) no deja nada que diga
"en pausa" cuando vuelve ese resultado, y una retención enviada de forma
asíncrona puede incluso llegar al JTC después de la trayectoria de la
reanudación y desplazar a esa. Por eso `_execute` lee un aborto como "preempted"
cuando una retención de este nodo salió desde `HOLD_LOOKBACK` (1 s) antes de que
lo hiciera la trayectoria; `_do_segment` entonces replanifica el resto desde
donde está el brazo, como tras cualquier pausa.

## Lo que no hace: juzgar a sus servidores. Lo que hace: no colgarse

**No juzga a sus servidores.** Un `move_group` ausente no se informa aquí como
`degraded`: sin ningún puerto abierto es lo esperado, y una alarma sobre el
estado esperado enseña que las alarmas son ruido. Quien sabe si la pila debería
estar ahí es `link_manager`, que la vigila y relanza lo que muere:
`motion_controller` es el único cliente de `move_group`, y `link_manager`
vigila la pila sin hablarle nunca.

**Pero no espera para siempre.** Si un servidor muere con una respuesta
pendiente (`move_group` mientras planifica una meta o un segmento de rutina, la
acción del controlador (la de Gazebo, o `arm_control`) con una trayectoria en
curso, o `tool_manager` con una acción de herramienta) el resultado nunca llega:
el cliente de rclpy no ve que el servidor se va. Esperarlo dejaría la meta "en
curso", `motion_active` en verdadero, el modo en MOVE o AUTO y Close rechazado
hasta que alguien reiniciara este nodo a mano, incluso con `link_manager` habiendo
relanzado la pieza muerta y el enlace de vuelta en CONNECTED.

`move_group` solo planifica, así que si muere mientras se ejecuta una
trayectoria no se lleva nada consigo: el controlador tiene la trayectoria, y la
meta llega.

Así que toda espera a un servidor (enviar la meta, su resultado, la respuesta de
`tool_manager`) está a la vista del latido de 1 Hz (`_await_server`,
`_watch_wait`, en `server_waits.py`). Si su servidor ha estado fuera del grafo
durante **2 s** (`SERVER_TIMEOUT`; `server_is_ready()` o `service_is_ready()`
falso), la espera se abandona como fallida:

- la orden de paro va al controlador, como en cualquier paro;
- una línea de error va a `/ui/event_log` ("move_group disappeared with the
  answer pending...", o "arm_controller disappeared ...");
- la meta termina como `ENDED_FAILED`, "move_group disappeared", el brazo se
  libera y el modo vuelve a su base.

Un **Stop** con el servidor ya ausente no espera el margen: nadie responderá la
cancelación, así que la espera se abandona de inmediato.

**Y un servidor que está ahí pero no responde a un paro tampoco retiene el
brazo.** Un `SIGTERM` a `move_group` con un segmento de Pilz en curso lo deja
colgado al salir, con el proceso vivo y su acción en el grafo, sin responder ni
el resultado ni la cancelación. Ni `link_manager` (que mira el proceso) ni el
grafo lo ven morir. Así que si 2 s después de pedir el paro el resultado no ha
llegado, la espera se abandona de todos modos ("move_group did not answer the
stop"). La orden al controlador ya salió con el paro, así que el brazo está
quieto.

Los 2 s son de tiempo de pared, no del reloj del nodo, por la misma razón que
cualquier otro margen en este nodo, y bastan para que un parpadeo del
descubrimiento no derribe una meta sana.

**El servidor que cuenta es el que recibió la meta**, no cualquiera con ese
nombre. `link_manager` relanza `move_group`, y el nuevo puede servir
`/move_action` después de pasado el margen; el nuevo no sabe nada de la meta.
Con un simple `server_is_ready()` ocultaría al muerto y la meta se colgaría de
nuevo. Por eso los GID de los publicadores de `<action>/_action/status` se
anotan cuando se envía la meta, y la espera se mantiene mientras quede alguno
de ellos (`_same_server`). `tool_manager` es un servicio y rclpy no da los GID
de un servidor de servicio; ahí lo que cuenta es `service_is_ready()`.

Un proceso terminado con `SIGKILL` no se despide: su rastro permanece en el
grafo hasta que DDS lo declara muerto, y la meta termina tanto más tarde.
Termina de todos modos.

Esto no es un veredicto sobre el servidor: es solo el final de una solicitud, y
la siguiente encuentra lo que `link_manager` haya devuelto.

## Cuando el controlador abandona

El motivo del controlador llega al operador. Una trayectoria que el controlador
termina ABORTED termina la meta como `ERROR_EXECUTION_FAILED` con su
`error_string` dentro (`_controller_failure`), en las líneas que este nodo
escribe en `/ui/event_log` y que el nodo traductor (`barc_translator`) traduce
mediante su catálogo:

| Dónde | La línea |
|---|---|
| una meta | `goal failed: arm_controller aborted the trajectory: <the controller's reason>` |
| una rutina | `routine '<name>' failed: arm_controller aborted the trajectory: <the controller's reason>` |
| un paso de jog | `jog step failed: arm_controller aborted the trajectory: <the controller's reason>` |
| sin motivo dado | `arm_controller aborted the trajectory (<error_code>)` en lugar del motivo |
| la acción no está, o la meta fue rechazada | `arm_controller not available`, `arm_controller refused the trajectory` |

En el brazo real los motivos son los de `arm_control` (ver [su página](barc_arm_control.md)).
Una trayectoria terminada por una retención de este nodo (un paro, una pausa o
un paro de emergencia) no es una falla y aquí no dice nada; un paso de jog
terminado así tampoco.

## Por qué el escalado por defecto es 0.2

Los movimientos individuales manejan 0.3 con comodidad. **El empalme no.**
Cortar una esquina suma desaceleración encima del movimiento, y J5 tiene el
menor margen de cualquier junta de este brazo. Contra Gazebo, 0.3 hace que Pilz
rechace una rutina simple de tres puntos (`joint deceleration limit of joint_5 violated`, 2.11 contra un límite de 2.0); 0.2 pasa.

Esos límites viven en `barc_moveit_config/config/joint_limits.yaml` y son los
del brazo, no los de MoveIt: `max_acceleration` de `joint_5` es allí 2.0
rad/s^2, la cifra de diseño del estudio de dimensionamiento en MATLAB (ver el
[README](barc_moveit_config.md) de ese paquete).
Subir aquí el escalado le pide al brazo encadenar movimientos con más fuerza de
la que puede realizar, y el rechazo llega en la ejecución y no en la
planificación.

## Si vas a extender esto

**Para agregar un tipo de destino**: extiende `MoveToPosition.action`, y luego
manéjalo en `_resolve_targets` (`goals.py`). Todo lo que sigue espera valores
de junta, así que resuélvelo ahí y el resto funciona sin cambios.

**Para agregar un tipo de movimiento**: debe ser uno que Pilz entienda (`PTP`,
`LIN`, `CIRC`), y hay que fijarlo en **ambos** lugares: `item.req.planner_id` en
`_plan_run` (`runs.py`) para un segmento de rutina, y `goal.request.planner_id`
en `_plan_and_move` (`goals.py`) para una meta individual. Los dos difieren: un
segmento de rutina siempre pasa por `pipeline_id = "pilz_industrial_motion_planner"`,
mientras que una meta individual solo cambia de pipeline para `LIN` y `CIRC` y
deja `PTP` con el planificador por defecto. Fijar un lado y no el otro hace que
"recto" planifique silenciosamente una trayectoria libre, con el registro
diciendo otra cosa.

**Para manejar un brazo distinto**: cambia `controller_action`, `group_name` y
los marcos. Nada más aquí es específico de este robot: el brazo real cambia el
controlador, no este nodo.

**Para detener a través de un driver que tiene su propia orden de paro**:
reemplaza la meta de retención en `_interrupt` por esa orden. Ese único método
es toda la diferencia entre detener aquí y detener a través de otro driver. El
brazo real no necesita ninguna: `arm_control` toma la retención como el STOP del
firmware.

**No llames a `rclpy.spin_until_future_complete()` desde un hilo de trabajo
aquí.** Agrega este nodo al ejecutor *global* mientras el `MultiThreadedExecutor`
de `main()` ya lo posee, y dos ejecutores que compiten por los callbacks de un
nodo lo bloquean. Un solo paso de jog muy espaciado lo sobrevive; una ráfaga
real del stick traba el nodo por completo. Consulta el futuro en su lugar: el
hilo del ejecutor lo completa de todos modos.

**No** publiques trayectorias desde otro nodo. Si necesitas una nueva forma de
mover el brazo, agrégala como una solicitud servida aquí; esa invariante es lo
que hace al sistema diagnosticable.

## El piso no existe para el brazo

Baja el brazo lo suficiente y en Gazebo choca con el piso. El controlador no lo
impide, y **eso no es un descuido**: es la demostración más directa de un
límite del diseño.

Este brazo **no siente nada**. Ningún sensor ve el piso, la mesa, la pieza ni
una mano. Todo lo que sabe son sus propios límites de junta y su propia
geometría. Que Gazebo tenga un piso es correcto, pues ese es su trabajo, pero
que el controlador no lo refleje no es una falla del controlador: es lo que se
puede saber con lo que el robot lleva. Este nodo no pone ningún objeto de
colisión del piso en la escena de `move_group`; sus solicitudes de IK sí llevan
`avoid_collisions`, así que se respeta lo que haya en la escena.

Una protección que nunca se ha visto actuar es peor que ninguna: invita a
confiar en algo que no se lo ha ganado. La forma razonable de tal protección no
es una placa sino **una altura mínima, ingresada a mano**: es directamente
verificable, y no depende de que la geometría del entorno esté modelada.

El brazo hará exactamente lo que se le pida mientras sus juntas lo permitan,
incluso poner la herramienta donde no cabe. La vista 3D y el simulador están
para verlo venir; el controlador no lo impedirá.

## La singularidad de la muñeca, y por qué el jog no siempre pasa por la IK

En la postura de reposo, y en cualquier otra con **J5 en cero**, los ejes de J4
y J6 se alinean: ambos giran alrededor de la misma línea. Es la clásica
singularidad de muñeca. Con los ejes del modelo (`joint_4` y `joint_6` sobre
`1 0 0`, `joint_5` sobre `0 -1 0`) esa línea es el X de la base, y pasa por el
TCP. El nodo la encuentra a partir del modelo y de TF (`_wrist_singular`, en
`kinematics.py`) como dos juntas separadas por una cuyos ejes son paralelos
(dentro de `jog_axis_tol_deg`) y ambos pasan por el TCP, y no como "J5 en
cero": lo que hace la singularidad es el paralelismo, así que la verificación
sigue siendo cierta si el modelo cambia.

Eso deja **infinitas soluciones** para el mismo giro: cualquier par `J4 + J6`
que sume lo pedido es válido. La cinemática inversa de KDL, el solucionador de
`barc_moveit_config/config/kinematics.yaml`, no busca la solución más cercana a
donde está el brazo, busca cualquiera, partiendo de semillas aleatorias. Pidiendo
girar alrededor de X desde el reposo, contra este brazo:

| pedido | respuesta | J4 | J6 |
|---|---|---|---|
| RX +1° | solución | -154.3° | +155.4° |
| RX +5° | sin solución (-31) | | |
| RX +5°, con 5 s | solución | -125.7° | +130.8° |
| RX +30° | sin solución (-31) | | |
| RX +90° | solución | +112.7° | -22.6° |

Ambas son malas. Fallar deja al operador sin un movimiento que el brazo puede
hacer con facilidad. Tener éxito es peor: la suma sale bien, pero el brazo barre
150° de muñeca por una pulsación de una flecha.

### Qué hace el controlador

**Uno: un giro que cae sobre el eje de una junta se resuelve girando esa
junta.** Antes de consultar la IK, `_jog_per_axis` verifica si el giro pedido es
sobre un único eje y si ese eje es el eje de alguna junta **que además pasa por
el TCP**. Si es así, girar esa junta da exactamente la rotación pedida y deja la
punta donde estaba, así que eso se hace. Los ejes vienen del URDF publicado, no
de parámetros: copiados a mano quedarían obsoletos el día que se toque el
modelo.

La condición de que el eje **pase por el TCP** es lo que separa esto de un
atajo peligroso. J5 también gira sobre un eje limpio, pero está a 125 mm de la
punta: girarla arrastra el TCP, y eso no es "girar alrededor de Y". Ese caso se
deja a la IK, que es la que sabe coordinar varias juntas.

Se prueban de la punta hacia la base. La última junta mueve el menor brazo, y
en la singularidad es la que se espera que gire. Cuando se le acaba el
recorrido entra la siguiente que cumple la condición (aquí **J4, no J5**) y
entre las dos dan los **360°** de giro sobre X que el brazo realmente tiene:
±180° de J6 más ±180° de J4. Con ambas agotadas, dice cuál y por qué.

**Dos: una solución de IK que mueve una junta más de lo que justifica el paso
no es un jog.** Un incremento pequeño tiene que resolverse cerca de donde está
el brazo. Si la IK responde con un gran salto, lo que ha encontrado no es el
incremento pedido sino otra postura que termina viéndose igual, o el precio de
estar junto a una singularidad. Se rechaza, diciéndolo, en lugar de ejecutarse.

La cota es **por paso**, no una para todos:

    bound = jog_max_joint_jump                          20°
          + jog_max_joint_jump_per_m   · |translation|   10 rad/m
          + jog_max_joint_jump_per_rad · |rotation|       2 rad/rad

Una sola cota no puede servir a un paso de 1 mm y a uno de 100 mm: o deja pasar
un barrido de muñeca en el pequeño o rechaza el trabajo normal del grande.
Ningún incremento de botón o de stick necesita el piso de 20°; la parte
proporcional deja pasar lo que se midió como trabajo normal, los 43° de J3 de un
jog de 100 mm en Z (cota de ese paso: 77°).

**Tres: con la muñeca singular, el par de la muñeca no recibe la parte
proporcional.** Antes de enviar un paso cartesiano que pasó por la IK se
consulta `_wrist_singular()`, y si dice que la muñeca ha perdido un eje, las
dos juntas paralelas (aquí J4 y J6) se quedan solo con el piso. Allí, todo paso
que pide cambiar la orientación en el plano perdido, por pequeño que sea, solo
sale girando ese par cerca de un cuarto de vuelta; lo que no la toca, como un +x
desde el reposo, queda muy por debajo. Con el punto cuatro una traslación no
pide ese giro al par, pero esta verificación queda como red de seguridad. Su
rechazo llega a `/ui/event_log`:

    jog refused: near a singularity the wrist would turn 90 degrees
    (joint_4, joint_6; the limit is 20). joint_5 is at zero: move it off zero
    with a joint jog and try again

y el de un gran salto lejos de la singularidad, como
`jog refused: the IK moves <joint> N degrees and this step allows M ...`.

Con la muñeca **casi** recta (doblada más que `jog_axis_tol_deg` y menos que
`jog_wrist_near_straight_deg`) la orientación se mantiene completa, y un paso
lateral lo paga en la muñeca: con 5° de J5 un paso de 15 mm en Y le pide a J6
38°, por encima de los 29° que permite ese paso, mientras que 1 mm pasa. Ni la
tolerancia ni la cota se mueven por ello. La frase sí, y dice por qué y las dos
salidas:

    jog refused: the wrist is nearly straight (joint_5 at 5 degrees) and a
    step of 15 mm would turn joint_6 38 degrees, where this step allows 29;
    try a shorter step, or move joint_5 further from zero with a joint jog first

`_wrist_bend()` (`jog_targets.py`) encuentra la muñeca como lo hace
`_wrist_singular()`, a partir del modelo y de TF: las dos juntas separadas por
una cuyos ejes se cortan, la exterior pasando por el TCP. Si la IK no tiene
respuesta alguna desde una muñeca recta, la frase es la de
`_straight_wrist_no_ik`: dobla la muñeca con un jog de la junta intermedia, o
ve a HOME.

**Todo rechazo de jog llega a `/ui/event_log`, cada vez que se pide.** Un freno
por tiempo se comería el rechazo de una pulsación que sigue a otra dentro de él,
y esa pulsación parecería llegar a un sistema muerto. Lo que se colapsa es un
gesto (`_jog_refuse`): la misma frase, salvo los números, pedida de nuevo menos
de `jog_idle_timeout` después del último rechazo, que es un stick sostenido
contra la misma pared, pidiendo a 25 Hz. Dos pulsaciones de un botón son dos
líneas.

La respuesta de la puerta (`/input_router/ui_action`) no puede dar estos: el
jog viaja por un tópico y `input_router` responde cuando lo publica, antes de
que la IK se resuelva aquí. Lo que la puerta puede verificar por sí misma (el
modo, el puerto, el enlace) lo rechaza allí, con el motivo en su respuesta.

**Cuatro: orientación completa si la muñeca puede; si no, el plano.** Esa es la
regla del jog cartesiano, y la geometría que la explica cabe en dos frases. En
reposo el brazo está extendido a lo largo de X, la herramienta apunta a lo largo
de X, J4 y J6 giran sobre X y J5 es el cabeceo sobre Y, de modo que con J5 en
cero la muñeca no tiene ningún eje vertical y no puede girar en guiñada. Mover
la punta en Y necesita que J1 gire, y J1 gira la herramienta con ella en
`atan(dy / reach)`, unos 2.5° por 15 mm desde el reposo: mantener toda la
orientación desde ahí solo sale con J4 en +90°, J5 haciendo la guiñada y J6 en
-90°, el barrido que nadie quiere.

Así que, según dónde esté la muñeca (`_jog_straight_wrist`):

- **Lejos de la singularidad** (J5 fuera de la tolerancia de
  `_wrist_singular()`): orientación completa, como siempre.
- **En la singularidad, una traslación** conserva el cabeceo y el alabeo y
  libera solo la guiñada. La orientación meta es la actual girada alrededor del
  eje de J1 en lo que J1 va a girar: la diferencia de azimut del plano del brazo
  entre el punto meta y el actual (`atan2` en planta, menos `asin(offset / radius)` si el plano no pasa por el eje de J1; en este modelo el desfase es
  cero). Así J4 y J6 no se mueven y J5 solo recoge el cabeceo mínimo que
  introducen J2 y J3. La IK se siembra desde la postura actual y la cota del
  punto dos sigue detrás. Cada paso así deja una línea de aviso, a lo más una
  cada dos segundos:

      jog with free yaw: the wrist is straight; the tool turns +2.5 degrees
      with the base

  Un paso cuya guiñada se redondea a cero (un +x o un +z desde el reposo) no da
  aviso: su orientación es la completa.
- **En la singularidad, un giro que pide guiñada** (un +rz desde el reposo) se
  rechaza: no tiene más respuesta que el barrido.

      jog refused: with the wrist straight, a yaw turn takes a quarter turn of
      J4 and J6; bend the wrist with a jog of J5 and try again

  RX y RY no cambian: son J6 (por el punto uno) y J5 (por la IK).

`jog_free_yaw_at_singularity` (verdadero por defecto) activa la segunda rama; en
falso, la traslación conserva la orientación completa y el punto tres la
rechaza. Se lee cuando el nodo arranca.

El jog de juntas no pasa por nada de esto: es la salida de la singularidad.

### Qué significa esto al operar

Desde el reposo, girar alrededor de **X** funciona y es barato: una junta, el
ángulo pedido, 360° de recorrido. Girar alrededor de **Y** pasa por la IK y sale
con normalidad, igual que mover la punta en X o Z, con la orientación completa.

Mover la punta en **Y** sale en línea recta sobre la base, y la herramienta gira
en guiñada con J1: el plano, no la orientación completa, y un aviso lo dice.
Girar alrededor de **Z** le pide a la muñeca recta el giro que ha perdido, y se
rechaza. Medido en el simulador a través de la puerta, desde todas las juntas
en cero salvo donde se indica, con el mayor salto de junta de cada caso:

| desde | pedido | resultado | mayor salto |
|---|---|---|---|
| juntas en cero | +y 15 mm | hecho, aviso de guiñada +2.5°; Y +15.00, X y Z sin cambio, cabeceo y alabeo sin cambio, guiñada +2.50° | J1 2.5°, J2/J3 0.1°, J4/J5/J6 0.00° |
| juntas en cero | -y 15 mm | simétrico, guiñada -2.50° | J1 -2.5° |
| juntas en cero | +y 15 mm cinco veces | Y +75.00, X y Z sin cambio; guiñada acumulada 12.30° = J1 | J1 2.4° por paso, J5 0.05° en total |
| juntas en cero | +x 15 mm | hecho, orientación completa, sin aviso | J3 4.7° |
| juntas en cero | +z 10 mm | hecho, orientación completa, sin aviso | J3 3.1°, J5 2.7° |
| juntas en cero | +z 100 mm | hecho, cota del paso 77° | J3 42.5° |
| juntas en cero | +rz 5° | rechazado, muñeca recta | 0° |
| juntas en cero | +rx 5° / +ry 5° | hecho | J6 5.0° / J5 7.9° |
| postura de reposo (`home`) | +x 15 mm | hecho, orientación completa salvo 0.004° de guiñada | J3 4.7° |
| J5 a 30° | +y 15 mm | hecho, orientación completa, sin aviso | J6 7.8°, J4 6.7° |
| J5 a 5° | +y 15 mm | rechazado, cota del paso 29°, con la frase de casi recta | 0° (pidió 38° de J6) |
| J5 a 5° | +y 1 mm | hecho, orientación completa | J4/J6 3.0° |

La fila `home` es la acción de la puerta, que deja J5 una décima de grado fuera
y la punta a medio milímetro de Y = 0: sigue siendo la muñeca recta, y un +x
allí mueve J1 unas milésimas de grado. Con la orientación completa esa mínima
guiñada tendría que salir de la muñeca casi singular, y la IK no converge
(`-31`); con la guiñada libre, J1 la da.

Las dos últimas son el borde: a 5° de J5 la muñeca no cuenta como singular para
`_wrist_singular()` (su tolerancia es `jog_axis_tol_deg`), así que el paso lleva
la orientación completa, y el grande lo detiene la cota proporcional; el de un
milímetro pasa, y con el stick eso es la muñeca girando unos pocos grados a la
vez, a velocidad de jog y a la vista.

La salida de la singularidad es la habitual: **mueve J5**. Con la muñeca
doblada, J4 y J6 dejan de ser el mismo eje y los tres giros vuelven a costar lo
que deben.
