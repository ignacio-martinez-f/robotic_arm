> English version: [../../en/packages/barc_interfaces.md](../../en/packages/barc_interfaces.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_interfaces

Las definiciones de mensajes, servicios y acciones con las que se hablan entre sí
los nodos de aplicación de BARC. El paquete contiene solo definiciones: ningún
nodo, ninguna lógica. Todos los nodos de aplicación dependen de él, así que
comparten un solo vocabulario y pueden escribirse y probarse por separado. El
firmware no lo habla; el firmware habla `arm_interfaces` (véase
[arm_interfaces](arm_interfaces.md)).

Esta página es el índice del lector de ese vocabulario: quién publica y quién lee
cada tópico, quién sirve y quién llama a cada servicio y acción, y qué mensaje
está dentro de cuál. Las rutas son relativas a `projects/barc/ros2_ws/src/`, con
`file:line` de la llamada que crea el publicador, la suscripción, el servidor o el
cliente. Solo se listan los tópicos, servicios y acciones que llevan un tipo de
`barc_interfaces`; los estándar (`/joint_states`, `/tf_static`,
`/robot_description`, `/link_ok`, `/estop_button`, los servicios `std_srvs/Trigger`
y similares) no. Los nombres de tópicos y servicios sin barra inicial se resuelven
contra el espacio de nombres del nodo; en el espacio de nombres por defecto
`mode_manager/estop` es `/mode_manager/estop`.

Contenido: [Tópicos](#topics), [Servicios](#services), [Acciones](#actions),
[Mensajes que viven dentro de otras definiciones](#messages-that-live-inside-other-definitions),
[Interfaces sin usuario](#interfaces-with-no-user), y luego las reglas del
vocabulario: [canales](#the-channels), [estado](#the-state-is-reported-not-granted),
[salud](#health-travels-two-ways), [el lado del brazo real](#the-real-arms-side),
[jog](#why-jog-is-a-topic-of-increments), [marcos](#absolute-and-relative-are-the-same-field),
[modos](#modes-and-the-two-ways-to-stop), [el paro](#estop_latched-is-a-state),
[authorised_source](#authorised_source-says-less-than-its-name-suggests),
[constantes congeladas](#constants-that-are-defined-and-not-used),
[espacios de trabajo](#the-two-work-space-numbers-that-have-to-agree),
[el enlace](#the-link), [autoridad](#authority), [localización](#localisation).

<a id="topics"></a>
## Tópicos

QoS: "latched" es `KEEP_LAST 1`, `RELIABLE`, `TRANSIENT_LOCAL` en ambos extremos
(`barc_utils/barc_utils/qos.py`; `barc_arm_control` construye el mismo perfil
a mano en `arm_control_node.py`; `barc_gui` en `barc_gui/src/bridge.cpp`).
"depth N" es el perfil volátil por defecto de esa profundidad. Un lector tardío
recibe la última muestra de un tópico latched y nada de uno volátil. Los archivos
nombrados solo por su último componente están en el paquete del nodo que
describen; por ejemplo `mode_manager_node.py` es
`barc_mode_manager/barc_mode_manager/mode_manager_node.py`.

| Tópico | Mensaje | QoS | Publicador | Suscriptores |
|---|---|---|---|---|
| `/system_state` | `SystemState` | latched | `mode_manager_node.py`; `barc_tool_sdk/barc_tool_sdk/check.py` (la herramienta de verificación del SDK, para alimentar una herramienta) | `gamepad_driver_node.py`, `input_router_node.py`, `link_manager_node.py`, `motion_controller_node.py`, `system_watchdog_node.py`, `tool_manager_node.py`, `barc_tool_sdk/barc_tool_sdk/barc_tool.py`, `barc_tool_sdk/src/barc_tool.cpp`, `barc_gui/src/bridge.cpp` |
| `/execution_state` | `ExecutionState` | depth 10 | `motion_controller_node.py` | `mode_manager_node.py`, `link_manager_node.py` |
| `/jog_step` | `JogStep` | depth 10 | `input_router_node.py` | `motion_controller_node.py` |
| `/gamepad_driver/jog` (parámetro `jog_topic`) | `JogStep` | depth 10 | `gamepad_driver_node.py` | `input_router_node.py` (una suscripción por cada entrada de su `jog_sources`) |
| `~/ui_jog` de `input_router` (la otra entrada por defecto de `jog_sources`) | `JogStep` | depth 10 | ninguno en este espacio de trabajo | `input_router_node.py` |
| `/link_state` | `LinkState` | latched | `link_manager_node.py` | `input_router_node.py`, `mode_manager_node.py`, `system_watchdog_node.py`, `tool_manager_node.py`, `barc_gui/src/bridge.cpp` |
| `/active_alarms` | `ActiveAlarms` | latched | `system_watchdog_node.py` | `mode_manager_node.py`, `barc_gui/src/bridge.cpp` |
| `/arm_readiness` | `ArmReadiness` | latched | `arm_control_node.py` | `mode_manager_node.py`, `barc_gui/src/bridge.cpp` |
| `/arm_position` | `ArmPosition` | depth 10 | `mode_manager_node.py` | `barc_gui/src/bridge.cpp` |
| `/node_heartbeat` | `Heartbeat` | depth 10 | `barc_utils/barc_utils/heartbeat.py`, a través del auxiliar `Heartbeat` que crean diez nodos: `arm_control_node.py`, `gamepad_driver_node.py`, `input_router_node.py`, `link_manager_node.py`, `mode_manager_node.py`, `motion_controller_node.py`, `routine_manager_node.py`, `system_watchdog_node.py`, `tool_manager_node.py`, `translator_node.py` | `system_watchdog_node.py` (depth 20), `link_manager_node.py` (depth 50), `barc_gui/src/bridge.cpp` (depth 20) |
| `/ui/event_log` | `EventLog` | depth 20 | `barc_utils/barc_utils/eventlog.py`, a través del auxiliar `EventLogger` que crean diez nodos: `arm_control_node.py`, `gamepad_driver_node.py`, `input_router_node.py`, `link_manager_node.py`, `mode_manager_node.py`, `motion_controller_node.py`, `routine_manager_node.py`, `system_watchdog_node.py`, `tool_manager_node.py`, `translator_node.py` | `barc_gui/src/bridge.cpp` (depth 50) |
| `/playback_state` | `PlaybackState` | latched | `motion_controller_node.py` | `barc_gui/src/bridge.cpp` |
| `/routine_values` | `RoutineValues` | latched | `motion_controller_node.py` | `barc_gui/src/bridge.cpp` |
| `/routine_capture` | `RoutineCapture` | depth 10 | `motion_controller_node.py` | ninguno en este espacio de trabajo |
| `/routine_catalogue` | `RoutineCatalogue` | latched | `routine_manager_node.py` | `barc_gui/src/bridge.cpp` |
| `/teach_state` | `TeachState` | latched | `routine_manager_node.py` | `input_router_node.py`, `barc_gui/src/bridge.cpp` |
| `/tool_state` | `ToolState` | latched | `tool_manager_node.py` | `mode_manager_node.py`, `link_manager_node.py`, `routine_manager_node.py`, `barc_gui/src/bridge.cpp` |
| `/tool_library` | `ToolLibrary` | latched | `tool_manager_node.py` | `routine_manager_node.py`, `barc_gui/src/bridge.cpp` |
| `/controller_bindings` | `ControllerBindings` | latched | `gamepad_driver_node.py` | `barc_gui/src/bridge.cpp` |
| `<tool node>/state` (`~/state` en la herramienta) | `ExternalToolState` | latched | `barc_tool_sdk/barc_tool_sdk/barc_tool.py`, `barc_tool_sdk/src/barc_tool.cpp` | `barc_tool_manager/barc_tool_manager/external.py`, `barc_tool_sdk/barc_tool_sdk/check.py` |

19 filas. Notas sobre la tabla:

- `/link_ok` (Bool) deliberadamente no es latched: el watchdog lo republica en
  cada ciclo desde un publicador volátil, y un lector latched sería
  incompatible con él (`mode_manager_node.py`, `link_manager_node.py`).
  `/estop_button` (Bool) es latched por la razón opuesta (`mode_manager_node.py`).
- `/node_heartbeat` y `/ui/event_log` son tópicos compartidos, uno por sistema y
  no uno por nodo, de modo que un nodo añadido después se ve sin que nadie lo
  liste.
- Los tópicos de señal propios de una rutina (`SignalDecl`, `barc_motion_controller/barc_motion_controller/signals.py`)
  y los botones de señal del mando (`gamepad_driver_node.py`) se crean a partir
  de nombres del archivo de la rutina o del perfil del mando y llevan tipos
  estándar, así que no forman parte de este vocabulario.

<a id="services"></a>
## Servicios

El nombre de un servicio a continuación es `node/name`, como lo escriben quienes
llaman. Todos los servidores están en Python salvo que se nombre otro archivo.

| Servicio | Tipo | Servidor | Quienes llaman |
|---|---|---|---|
| `mode_manager/set_mode` | `SetMode` | `mode_manager_node.py` | `input_router_node.py` |
| `mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager_node.py` | `input_router_node.py` |
| `mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager_node.py` | `input_router_node.py` |
| `mode_manager/set_zero` | `SetZero` | `mode_manager_node.py` | `input_router_node.py`, `motion_controller_node.py` |
| `mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager_node.py` | `motion_controller_node.py`, `system_watchdog_node.py` |
| `mode_manager/set_driver` | `SetDriver` | `mode_manager_node.py` | `input_router_node.py` |
| `motion_controller/set_playback` | `SetPlayback` | `motion_controller_node.py` | `input_router_node.py` |
| `routine_manager/save_waypoint` | `SaveWaypoint` | `routine_manager_node.py` | `input_router_node.py` |
| `routine_manager/load_routine` | `LoadRoutine` | `routine_manager_node.py` | `motion_controller_node.py`, `barc_gui/src/bridge.cpp` |
| `routine_manager/list_routines` | `ListRoutines` | `routine_manager_node.py` | `input_router_node.py` |
| `routine_manager/edit_routine` | `EditRoutine` | `routine_manager_node.py` | `input_router_node.py` |
| `routine_manager/set_library_path` | `SetLibraryPath` | `routine_manager_node.py` | `input_router_node.py` |
| `routine_manager/teach` | `TeachCommand` | `routine_manager_node.py` | `input_router_node.py` |
| `tool_manager/command` | `ToolCommand` | `tool_manager_node.py` | `input_router_node.py`, `motion_controller_node.py` |
| `tool_manager/set_tool` | `SetTool` | `tool_manager_node.py` | `input_router_node.py` |
| `tool_manager/edit_tool` | `EditTool` | `tool_manager_node.py` | `input_router_node.py` |
| `input_router/ui_action` (parámetro `action_service` en la GUI y en el driver del mando) | `TriggerAction` | `input_router_node.py` | `gamepad_driver_node.py`, `barc_gui/src/bridge.cpp` |
| `system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog_node.py`, solo mientras se simulan las fallas del brazo | ninguno en este espacio de trabajo |
| `arm_control/set_drives` | `SetDrives` | `arm_control_node.py` | `system_watchdog_node.py` |
| `arm_control/zero_joint` | `ZeroJoint` | `arm_control_node.py` | `input_router_node.py` |
| `arm_control/set_control_mode` | `SetControlMode` | `arm_control_node.py` | `input_router_node.py` |
| `barc_translator/translate` (parámetro `translate_service` en la GUI) | `Translate` | `translator_node.py` | `barc_gui/src/bridge.cpp` |
| `link_manager/set_port` y `link_manager/rescan` | `SetPort` | `link_manager_node.py` (`set_port`), `link_manager_node.py` (`rescan`) | `input_router_node.py` (`set_port`), `input_router_node.py` (`rescan`) |

23 filas, una por archivo `.srv`. `mode_manager/estop`, `rearm`, `enable`,
`disable`, `homed`, `clear_alarm`, `clear_zero`, `link_manager/disconnect` y
`reset_world` son servicios `std_srvs/Trigger` y no forman parte de este paquete.

Todo lo que pide una pantalla o el mando pasa por una sola puerta,
`input_router/ui_action` (`TriggerAction`: un nombre de acción y un argumento
opcional). `input_router` es el único que llama a la mayoría de los servicios de
arriba, lo que permite responder "quién mandó al brazo" con un solo nodo.

<a id="actions"></a>
## Acciones

| Acción | Tipo | Servidor | Clientes |
|---|---|---|---|
| `move_to_position` | `MoveToPosition` | `motion_controller_node.py` | `input_router_node.py` |
| `execute_routine` | `ExecuteRoutine` | `motion_controller_node.py` | `input_router_node.py` |
| `<tool node>/execute` (`~/execute` en la herramienta) | `ToolAction` | `barc_tool_sdk/barc_tool_sdk/barc_tool.py`, `barc_tool_sdk/src/barc_tool.cpp` | `barc_tool_manager/barc_tool_manager/external.py`, `barc_tool_sdk/barc_tool_sdk/check.py` |

3 filas, una por archivo `.action`.

<a id="messages-that-live-inside-other-definitions"></a>
## Mensajes que viven dentro de otras definiciones

Estos no tienen un tópico propio. La columna de la derecha es donde cada uno es un
campo.

| Mensaje | Contenido en |
|---|---|
| `Alarm` | `ActiveAlarms` |
| `ControllerBinding` | `ControllerBindings` |
| `LinkOption` | `LinkPort` |
| `LinkPort` | `LinkState` (`ports`, tres entradas) |
| `NamedValue` | `ExternalToolState`, `ToolState` (`last_values`, `values`), respuesta de `ToolCommand.srv`, resultado de `ToolAction.action` |
| `RoutineStep` | `TeachState`, respuesta de `LoadRoutine.srv`, petición de `EditRoutine.srv`, petición de `TeachCommand.srv` |
| `RoutineSummary` | `RoutineCatalogue`, `ListRoutines.srv`, `LoadRoutine.srv`, `EditRoutine.srv` (respuestas) |
| `RoutineValue` | `RoutineValues` |
| `SignalDecl`, `VariableDecl`, `WatchDecl` | respuesta de `LoadRoutine.srv` |
| `ToolArg` | `ToolEntry`, `ToolState` (`action_args`) |
| `ToolChannel` | `ToolState` (`channels`) |
| `ToolEntry` | `ToolLibrary` |
| `Waypoint` | `RoutineStep` (`point`), respuesta de `SaveWaypoint.srv` |
| `WorkZero` | respuesta de `LoadRoutine.srv` |

Unos pocos mensajes que tienen tópico también son campos en otra parte:
`PlaybackState` en el feedback de `ExecuteRoutine.action`, y `ToolState` en la
respuesta de `SetTool.srv`.

<a id="interfaces-with-no-user"></a>
## Interfaces sin usuario

Cada uno de los 34 mensajes, 23 servicios y 3 acciones tiene un publicador,
suscriptor, servidor, cliente o contenedor arriba. Tres cabos sueltos, ninguno de
ellos un archivo entero sin uso:

- `RoutineCapture` se publica y nada en este espacio de trabajo se suscribe a él.
- `SimulateFault` se sirve y nada en este espacio de trabajo lo llama; está
  pensado para una persona en una terminal.
- `~/ui_jog` es una de las `jog_sources` por defecto de `input_router`, y nada en
  este espacio de trabajo lo publica.

<a id="the-channels"></a>
## Los canales

El movimiento llega al brazo por canales separados, porque un destino y un
incremento no son el mismo tipo de petición.

| Canal | Portador | Se usa para |
|---------|---------|----------|
| Metas | acción `MoveToPosition` | un destino: juntas, pose o un waypoint guardado |
| Jog | tópico `JogStep` | pequeños incrementos mientras un operador mantiene una dirección |
| Rutinas | acción `ExecuteRoutine`, servicio `SetPlayback` | reproducir una rutina guardada, con controles de transporte |
| Comandos | servicios | modo, marco de referencia, espacio de trabajo, enseñado, rutinas, herramientas |
| Estado | `SystemState`, `ExecutionState`, `PlaybackState`, `ToolState`, `EventLog` | qué está permitido, qué está ocurriendo |
| Salud | `Heartbeat`, `Alarm`, `ActiveAlarms`; el `ArmFault` del brazo está en `arm_interfaces` | quién está vivo, y qué dice el brazo que anda mal |
| El brazo real | `ArmReadiness`, `SetDrives`, `SetDriver`, `ZeroJoint`, `SetControlMode` | si puede armarse, sus drivers, el cero de un encoder, el modo de control de cada junta |
| Entrada | `ControllerBindings` | qué hace ahora cada control de un periférico |
| Herramientas externas | acción `ToolAction`, tópico `ExternalToolState` | BARC pidiéndole una acción al nodo propio de una herramienta, y el nodo diciendo cómo está (véase `config/tools/README.md`, "External tools") |

Una meta se planifica, se ejecuta y se informa de ella. Un jog es desechable: sin
plan, sin resultado, y perder uno es invisible. Fundirlos daría a ambos una
política de cancelación y un presupuesto de latencia que no sirve a ninguno.

<a id="the-state-is-reported-not-granted"></a>
## El estado se informa, no se concede

`SystemState.mode` es lo que el brazo está haciendo, no un permiso entregado por
adelantado: `Idle`, `Run` y `Jog` en un CNC, no un modo que elige un operador.
`ExecutionState` es cómo llega allí: `motion_controller` publica lo que está
ejecutando, porque es el único nodo que puede saberlo, y el estado informado lo
sigue.

`base_mode` es a lo que vuelve el sistema cuando eso termina. Lee ese, no
`mode`, para decidir qué mostrar: hacer jog dentro de una sesión de enseñado
informa `JOG` mientras el brazo se mueve, y una interfaz basada en `mode` desarmaría
su panel de enseñado con cada toque de la palanca.

<a id="health-travels-two-ways"></a>
## La salud viaja de dos maneras

`Heartbeat` trata del software: es la única forma de distinguir un nodo inactivo
de uno colgado, ya que ambos están vivos en `ps`. También es el canal por el que
los nodos informan síntomas: ellos informan, `system_watchdog` juzga,
`mode_manager` es avisado.

`arm_interfaces/ArmFault` trata de la máquina, y lleva el nombre de una falla en
lugar de la medición que hay detrás. Los umbrales son política del firmware: el
firmware tiene el sensor y debe actuar tanto si ROS escucha como si no, así que
un límite de inclinación en un parámetro de ROS sería una segunda opinión que
está equivocada justo cuando importa. `ArmFault` tiene tamaños fijos (un número
de falla y un número de junta, sin encabezado ni cadenas) porque el firmware
compila `arm_interfaces` y nada más; `system_watchdog` escribe las palabras.

<a id="the-real-arms-side"></a>
## El lado del brazo real

El firmware habla solo `arm_interfaces`. Lo que los nodos propios de BARC se
dicen entre sí sobre el brazo está en este paquete, de modo que un servicio nuevo
para la GUI nunca signifique volver a grabar.

| Definición | Entre | Qué lleva |
|---|---|---|
| `ArmReadiness` | `arm_control` hacia `mode_manager` y la GUI, `/arm_readiness`, latched | si el brazo real puede armarse y por qué no: quién es el firmware, la versión de su contrato frente a la de este BARC, las verificaciones fallidas de la lista de armado por nombre, los drivers energizados |
| `SetDrives` | `system_watchdog` hacia `~/set_drives` de `arm_control` | qué drivers están encendidos, una máscara (63 todos, 0 ninguno) |
| `SetDriver` | `input_router` (el `set_driver` de la puerta) hacia `~/set_driver` de `mode_manager` | un driver encendido o apagado a mano, armado o desarmado; `joint` 0 es todos los drivers |
| `ZeroJoint` | `input_router` (el `zero_joint` de la puerta) hacia `~/zero_joint` de `arm_control` | el cero de un encoder, con el brazo desarmado; se responde con el resultado del firmware |
| `SetControlMode` | `input_router` (el `control_mode` de la puerta) hacia `~/set_control_mode` de `arm_control` | cada junta en lazo abierto o cerrado, una máscara (bit j activo: junta j+1 cerrada; versión de contrato 3), guardada en la flash de la placa; se responde con el resultado del firmware |

`SystemState` también lleva los drivers: `drives`, la máscara ordenada encendida
(63 armado, 0 desarmado, otra después de que se cambió uno a mano);
`drivers_by_hand`, verdadero desde un `SetDriver` hasta el siguiente armado; y
`rearm_due`, verdadero cuando se liberó un paro en un brazo que estaba armado.
Liberado, el brazo queda en DISABLED y su siguiente armado se llama el rearme en
pantalla. `SimulateFault.joint` es un número (1 a 6, 0 para ninguna), como lo
lleva `ArmFault`.

<a id="why-jog-is-a-topic-of-increments"></a>
## Por qué el jog es un tópico de incrementos

Un comando de velocidad hay que mantenerlo vivo: si el enlace cae, el brazo sigue
moviéndose hasta que un watchdog se da cuenta. Un incremento no lleva estado que
mantener vivo: si el siguiente mensaje nunca llega, el brazo se detiene donde
está. Enviada con suficiente rapidez, una serie de pasos pequeños se lee como
movimiento continuo.

`motion_controller` descarta los pasos que llegan mientras uno todavía se está
ejecutando (`barc_motion_controller/barc_motion_controller/jog.py`, `:84`).
Encolarlos mantendría el brazo en movimiento después de soltar la palanca.

<a id="absolute-and-relative-are-the-same-field"></a>
## Absoluto y relativo son el mismo campo

`JogStep.header.frame_id` y `MoveToPosition.pose.header.frame_id` seleccionan el
marco de referencia:

- `base_link`: absoluto, alineado con el mundo.
- `tcp`: relativo, a lo largo de los ejes de la herramienta que esté montada (los
  de la brida, `end_efector`, cuando no hay ninguna). Los nombres vienen de los
  parámetros `tip_frame` y `flange_frame` de `motion_controller`
  (`motion_controller_node.py`, `:184`).

TF hace la conversión, así que montar una herramienta distinta cambia cómo se
comportan las palancas sin tocar un nodo. `SetReferenceFrame` es como un operador
lo elige.

<a id="modes-and-the-two-ways-to-stop"></a>
## Modos, y las dos maneras de detenerse

```
IDLE         the base state: holding position, all three kinds of work on offer
JOG          incremental steps, bounded by the operator's gesture
MOVE         single destinations, the arm travels on its own
AUTO         a stored routine is running
TEACH        the one session state: asked for, and left, deliberately

ARRIVED      the last goal got there       a short hold, then IDLE
UNREACHABLE  the last goal did not         a short hold, then IDLE

ESTOP        a stop somebody ASKED for     -> rearm
ALARM        a fault the system DETECTED   -> clear_alarm

NO_PORT      nobody chose a port           -> choose one and open it
DISCONNECTED the chosen port does not answer
TOOL_CHANGE  the planner does not have the fitted tool's TCP yet  -> wait
DISABLED     the arm is not armed (drives_enabled false)
```

IDLE autoriza todo; es el estado desde el que parte el trabajo, no un estado en
que nada puede ocurrir. Lo que rechaza trabajo es un paro, una alarma bloqueante,
un enlace muerto, un cambio de herramienta, un brazo desarmado, o una de las dos
esperas.

`TOOL_CHANGE` dura desde el momento en que el TCP de la herramienta montada
difiere del que planifica el planificador hasta que `ExecutionState.model` vuelve
`MODEL_OK` con `model_tcp` igual al nuevo
(`barc_mode_manager/barc_mode_manager/tool_change.py`), unos pocos segundos
mientras se vuelve a lanzar `move_group`. No autoriza nada, porque una meta
planificada mientras tanto pondría el punto de trabajo de la herramienta anterior
donde se pidió el de la nueva.

JOG y MOVE son distintos porque su riesgo difiere: en jog el brazo se mueve solo
mientras se mantiene el gesto, así que el recorrido está acotado por la mano del
operador; en move se le da un destino y va allí por sí mismo.

`ARRIVED` y `UNREACHABLE` son el final de una meta, mantenidos durante
`arrival_hold` y `unreachable_hold` (1.5 s cada uno por defecto,
`mode_manager_node.py`, `:209`) para que pueda leerse. No autorizan nada mientras
duran, que es lo que hace que la señal sea verdadera y no decorativa.
`UNREACHABLE` es una advertencia y no una falla: `alarm_cause` queda en
`ALARM_NONE`, y `ExecutionState.last_end` es lo que distingue los dos finales.

`ESTOP` y `ALARM` difieren en quién los llamó. Un paro fue solicitado, así que
rearmar es decisión del operador. Una alarma significa que algo anda mal, y
borrarla sin arreglar la causa taparía la falla, así que lo que la detectó la
levanta de nuevo en la siguiente verificación. Mientras una alarma bloqueante
persiste, `rearm` se rechaza y apunta a `clear_alarm`, con una excepción: una
discrepancia de encoder, que viene del propio paro y se borra con la liberación
del paro (`barc_mode_manager/barc_mode_manager/estop.py`). Un `NOTICE` no cuenta
como bloqueante (`alarms.py`).

El STOP de `SetPlayback` no es un estop. Es una decisión de operación: terminar
esta rutina, desacelerar con normalidad, volver a idle. Pasar el paro cotidiano
por la vía de emergencia haría que el operador rearmara varias veces al día, y un
rearme que ocurre por rutina deja de significar algo.

<a id="estop_latched-is-a-state"></a>
## estop_latched es un estado

`SystemState` lleva tres booleanos sobre el paro. El primero no se deriva de los
otros dos.

| campo | qué es | qué lo borra |
|---|---|---|
| `estop_latched` | el paro mismo | la liberación del botón, cuando el botón lo mantiene; `rearm` para un paro virtual, rechazado mientras `estop_hw` sea verdadero |
| `estop_hw` | el botón físico, reflejado desde el brazo | soltar el botón, que también libera el paro. ROS nunca lo escribe |
| `estop_sw` | pedido desde una pantalla o la botonera; se ignora mientras el botón está pulsado | `rearm`, incluso un `rearm` que luego se rechaza; pulsar el botón (toma el mando) |

Cada paro se libera por su propio medio: el botón soltándolo, el paro virtual con
`rearm` (el "Liberar paro" de la franja). Pulsado mientras un paro virtual
mantiene, el botón toma el mando, y un paro virtual pedido mientras el botón está
pulsado se ignora. Liberado, el brazo queda en DISABLED (J2, J3 y J5 lo sostienen):
nada se reinicia, y armarlo de nuevo (el rearme: la verificación, todos los drivers
encendidos, el primer HOME) es un acto deliberado del operador, que es lo que
ISO 13850 pide del reset.

`rearm` con el botón todavía pulsado se rechaza y borra `estop_sw` al salir, y
luego dice "the physical stop is still engaged: release the emergency button on
the arm" (`estop.py`). Una pantalla que pudiera borrar un enclavamiento físico
informaría una máquina lista con el hongo pulsado. Lee `estop_latched`: es el que
responde a "puede moverse el brazo".

<a id="authorised_source-says-less-than-its-name-suggests"></a>
## authorised_source dice menos de lo que su nombre sugiere

Lleva el tipo de fuente que implica el estado actual, buscado en
`SOURCE_FOR_MODE` (`barc_mode_manager/barc_mode_manager/system_state.py`). JOG,
MOVE y TEACH se asignan a `SOURCE_GUI`, AUTO a `SOURCE_ROUTINE`, y todos los
demás estados a `SOURCE_NONE`. Un jog hecho con la botonera viaja por lo
tanto como `SOURCE_GUI`, y `SOURCE_JOY` no lo emite nadie en este espacio de
trabajo.

El arbitraje entre la botonera y la pantalla es real y vive en
`input_router._claim` (`barc_input_router/barc_input_router/jog.py`): gana la
última fuente activa, y retiene el brazo durante `owner_hold` (0.5 s por defecto,
`input_router_node.py`) después de su último paso. Se aplica solo al jog y nunca
sale de ese nodo. `TriggerAction` no tiene campo de origen, así que cada acción
que llega por `~/ui_action` es un solo reclamante, incluidos los botones de la
botonera.

Nada lee `authorised_source`. Trátalo como reservado: hacerlo verdadero significa
dar un origen a las peticiones y hacer que `input_router` publique quién tiene el
brazo.

<a id="constants-that-are-defined-and-not-used"></a>
## Constantes que están definidas y no se usan

Una constante congelada conserva su número, de modo que nada recicla el valor.

| Congelada | Qué ocurre con ella |
|---|---|
| `JogStep.SPACE_CYLINDRICAL`, `SPACE_SPHERICAL` | `motion_controller` rechaza el paso (`jog_targets.py`); el `space_next` del mando solo cicla cartesiano y de juntas (`barc_gamepad_driver/barc_gamepad_driver/settings.py`) |
| `Waypoint.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | una rutina que contiene uno se rechaza al cargarla (`barc_motion_controller/barc_motion_controller/routine_loading.py`, `:199-207`) |
| `MoveToPosition.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | `motion_controller` rechaza la meta como sistema de coordenadas desconocido (`goals.py`) |
| `MoveToPosition.PATH_CIRC` | deshabilitada en `barc_gui` (`barc_gui/src/motion_tab_goals.cpp`), rechazada por `input_router` (`goals.py`) y por `motion_controller` (`goals.py`) en metas individuales; los arcos de una rutina sí se vuelan (`runs.py`) |

Los sistemas curvilíneos están congelados porque tres sistemas de coordenadas en
cada capa triplican el costo de cada cambio; el arco de meta individual porque
desde la postura de reposo la muñeca es singular y ningún arco sale de ella.

<a id="the-two-work-space-numbers-that-have-to-agree"></a>
## Los dos números de espacio de trabajo que tienen que coincidir

`SystemState.WORK_SPACES` es 3, y el último campo del mismo archivo es
`bool[3] work_space_set`. El 3 está escrito dos veces, porque el tamaño de un
arreglo de `.msg` no puede tomar una constante, y nada lo comprueba en la
compilación ni en ejecución. Subir uno solo da un espacio que puede seleccionarse
y cuyo "¿está marcado?" no cabe en el arreglo, y una pantalla que lo lea se pasa
del final. Se mueven juntos o no se mueven.

<a id="the-link"></a>
## El enlace

El programa llega al brazo por uno de tres puertos: el simulador, USB y WiFi.
Cuál está en vigor se decide en ejecución, desde el selector de puerto, no por
cuál repositorio o lanzador se usó. `link_manager` es el nodo que inicia y detiene
la pila de un puerto (Gazebo, o el agente micro-ROS).

| Definición | Qué es |
|---|---|
| `LinkState` | el puerto en vigor, hasta dónde ha llegado la conexión, y qué sesión (conexión) es esta. Publicado por `link_manager` en `/link_state`, latched |
| `LinkPort` | lo que ofrece un puerto en esta máquina: si puede abrirse siquiera, su lista de opciones, la opción por defecto, una línea de ayuda y, para el simulador, la carpeta de mundos |
| `LinkOption` | una entrada de esa lista: `value` para devolver, `text` para mostrar, si está disponible y por qué no, y `signal_dbm` (0 = no se conoce) |
| `SetPort` | `~/set_port` (abre `port` con `option`; vacío = la opción por defecto) y `~/rescan` (la misma forma, `option` vacío). Responde `success` y `message` como todos los demás servicios de aquí |

Cerrar no es `SetPort` con `PORT_NONE`: es `link_manager/disconnect`, un `Trigger`
aparte, por la misma razón por la que estop y rearm son dos servicios y no un
interruptor: un reintento de red nunca debe cerrar el puerto que quería abrir.

El selector tiene dos niveles: por dónde (el puerto) y hacia qué (la opción: un
archivo de mundo, un dispositivo serie, la red en la que está este PC). El segundo
nivel se llena con lo que `link_manager` encontró en esta máquina y viaja como
datos, de modo que la pantalla dibuja la lista que se le da y devuelve `value`,
nunca `text`. No se escribe nada: ni ruta, ni IP, ni velocidad en baudios.

| `port` | Valor | Índice en `ports` |
|---|---|---|
| `PORT_NONE` | 0 | ninguno |
| `SIM` | 1 | 0 |
| `USB` | 2 | 1 |
| `WIFI` | 3 | 2 |

| `phase` | Valor | Significado |
|---|---|---|
| `PHASE_NO_PORT` | 0 | nadie eligió un puerto. No es una falla |
| `PHASE_CONNECTING` | 1 | la pila del puerto está subiendo, o esperando al brazo; o un inicio que no subió se está levantando de nuevo (`attempt`) |
| `PHASE_CONNECTED` | 2 | pila arriba y `/link_ok` verdadero |
| `PHASE_LINK_LOST` | 3 | estaba conectado, lo perdió, reintentando por el mismo puerto (`attempt`) |
| `PHASE_DISCONNECTING` | 4 | cerrando; `port` ya es `PORT_NONE` y `detail` nombra el puerto |
| `PHASE_FAILED` | 5 | el intento activo se rindió; la pila se deja arriba, así que una sesión tardía aún cuenta |

`max_attempts` es el parámetro del mismo nombre de `link_manager`
(`link_manager_node.py`), de modo que "intento N de M" en `LINK_LOST`, y en un
inicio levantado de nuevo, lleva la M real. `active_option` es la opción ya
resuelta: un puerto abierto con la opción por defecto dice cuál, no una cadena
vacía. Está vacío solo sin puerto, y para una pila adoptada al nacer, cuya opción
nadie le dijo a `link_manager`.

`port` es `PORT_NONE` durante `DISCONNECTING` a propósito: la decisión de dejar el
puerto se toma al pulsar Cerrar, así que cerrar se lee como "sin puerto, cerrando
X", no como desconectado.

Una conexión es una sesión. `session` es 0 hasta la primera conexión y
`link_manager` suma 1 cada vez que la fase llega a `CONNECTED`
(`barc_link_manager/barc_link_manager/reporting.py`). Los nodos que no se
reinician con el puerto conservan estado derivado del tiempo entre conexiones (un
buffer tf, las últimas juntas vistas), y un puerto nuevo es un reloj nuevo debajo
de ellos. Un nodo que ve cambiar `session` vacía lo que depende del tiempo y
conserva lo que es una decisión: el enclavamiento del paro, el modo base, los
ceros de trabajo, la herramienta, la biblioteca de rutinas (`mode_manager` lo hace
en `barc_mode_manager/barc_mode_manager/link.py`). Compara por cambio, no por
crecimiento: un `link_manager` que se reinicia vuelve a contar desde 0.

### Por qué SystemState tiene dos modos de enlace

```
NO_PORT       nobody chose a port             -> choose one and open it
DISCONNECTED  the chosen port does not answer -> wait, fix the cable, or
                                                 close it and try another
```

Hay dos situaciones sin brazo, y son dos modos y no uno con dos textos por la
misma razón por la que `ESTOP` y `ALARM` son dos: lo que las distingue es quién la
causó y cuál es la salida. `mode_manager` los deriva de `/link_state`
(`barc_mode_manager/barc_mode_manager/link.py`); nadie los selecciona. Sin
`/link_state` recibido aún, o con `port` ninguno, es `NO_PORT`; un puerto fijado
con cualquier fase distinta de `CONNECTED` es `DISCONNECTED`. Tienen prioridad
sobre todo, `ALARM` y `ESTOP` incluidos: sin enlace no se sabe nada del brazo. El
enclavamiento y la alarma sobreviven debajo y reaparecen al reconectar;
`status_message` lo dice mientras tanto. `/link_ok` queda como red de seguridad
debajo, independiente de `link_manager`.

<a id="authority"></a>
## Autoridad

`SystemState` lo publica `mode_manager` y es la única fuente de verdad de lo que
el sistema acepta ahora mismo. `mode_manager` autoriza pero nunca manda:
`motion_controller` es el único nodo que convierte una petición permitida en
movimiento, y `routine_manager` solo guarda y sirve.

<a id="localisation"></a>
## Localización

Todo campo de texto (`message`, `detail`, `status_message`, `alarm_detail`,
`alarm_action`, `EventLog.text`) viaja en inglés, exactamente como lo escribió el
nodo emisor. Una interfaz que muestra otro idioma le pregunta a `barc_translator`
(`Translate`), que busca ese texto; en este espacio de trabajo quien llama es la
GUI. Los campos numéricos `error_code` siguen siendo legibles por máquina para que
quien llama pueda ramificar según la falla sin interpretar texto.

## Archivos

Cada definición está listada en `CMakeLists.txt`; una definición que no se genera
no existe, y la falla es un import ausente en ejecución y no un error de
compilación.

| Carpeta | Cantidad | Definiciones |
|---|---|---|
| `msg/` | 34 | ActiveAlarms, Alarm, ArmPosition, ArmReadiness, ControllerBinding, ControllerBindings, EventLog, ExecutionState, ExternalToolState, Heartbeat, JogStep, LinkOption, LinkPort, LinkState, NamedValue, PlaybackState, RoutineCapture, RoutineCatalogue, RoutineStep, RoutineSummary, RoutineValue, RoutineValues, SignalDecl, SystemState, TeachState, ToolArg, ToolChannel, ToolEntry, ToolLibrary, ToolState, VariableDecl, WatchDecl, Waypoint, WorkZero |
| `srv/` | 23 | EditRoutine, EditTool, ListRoutines, LoadRoutine, RaiseAlarm, SaveWaypoint, SetControlMode, SetDriver, SetDrives, SetLibraryPath, SetMode, SetPlayback, SetPort, SetReferenceFrame, SetTool, SetWorkSpace, SetZero, SimulateFault, TeachCommand, ToolCommand, Translate, TriggerAction, ZeroJoint |
| `action/` | 3 | ExecuteRoutine, MoveToPosition, ToolAction |
