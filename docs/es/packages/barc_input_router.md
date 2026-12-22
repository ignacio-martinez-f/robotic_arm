> English version: [../../en/packages/barc_input_router.md](../../en/packages/barc_input_router.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_input_router

**La puerta por la que pasa todo comando del operador.** Es el único lugar donde
una solicitud se convierte en una acción del sistema, sea quien sea el que pide.
Una GUI, un mando, un panel táctil, un script: todos piden aquí, y nada aguas
abajo se entera de cuál fue.

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_input_router/`, y el
módulo Python es `barc_input_router/` dentro de ella. La clase del nodo
`InputRouter` se reúne a partir de clases parciales (mixins), una por
responsabilidad. Comparten el estado de un solo objeto, y cada una enumera en la
docstring de su módulo los atributos del nodo que lee y escribe. El cableado
(`__init__`) permanece en el archivo del nodo.

| Archivo | Responsabilidad |
|------|----------------|
| `input_router_node.py` | El mapa del nodo: encabezado, imports, la clase `InputRouter` que reúne los mixins, su cableado (`__init__`: cada parámetro, publicador, suscripción, servicio, cliente y cliente de acción) y `main`. |
| `arguments.py` | Puro, sin nodo ROS. Lee las cadenas de argumento del operador: la constante de grados a radianes `DEG`, los números de junta (`jN`), la máscara de modo de control (`closed:...`) y la solicitud de herramienta (`action[:value]`). |
| `readings.py` (`ReadingsMixin`) | Lo que se guarda de los tópicos del sistema: `/system_state`, `/link_state`, `/joint_states` y los límites de junta leídos de `/robot_description`. |
| `door.py` (`DoorMixin`) | La puerta misma: `~/ui_action`, el despacho por nombre, el rechazo antes de un movimiento y la llamada de servicio que se envía y se informa. Contiene `SELF_LOGGING_CLIENTS`, `REFUSED_IN_MODE` y `REFUSED_IN_PHASE`. |
| `jog.py` (`JogMixin`) | El jog: los tópicos de jog de los periféricos, quién tiene el brazo, las pulsaciones discretas, el marco del jog y el tamaño del paso. |
| `estop.py` (`EstopMixin`) | El paro y las alarmas: activar, liberar, el botón simulado, borrar alarma. |
| `work_spaces.py` (`WorkSpacesMixin`) | Espacios de trabajo, ceros y marcos de referencia. |
| `routines.py` (`RoutinesMixin`) | Enseñanza desde el mando (el interruptor TEACH y los puntos numerados) y ejecución de rutinas almacenadas, incluida la reproducción. |
| `goals.py` (`GoalsMixin`) | Metas: una junta, HOME, un punto enseñado, un punto escrito como números, y el auxiliar de metas de junta `_send_joints`. |
| `drives.py` (`DrivesMixin`) | Los drivers: el protocolo de encendido, drivers a mano, el cero del encoder, el modo de control y DISABLE. Contiene `ENABLE_STATE_WAIT` y `ENABLE_STATE_POLL`. |
| `teach_session.py` (`TeachSessionMixin`) | La sesión de enseñanza sobre el borrador de `routine_manager`. |
| `tool.py` (`ToolMixin`) | La herramienta a mano y la biblioteca de herramientas. |
| `port.py` (`PortMixin`) | El puerto: abrir, cerrar, volver a escanear y reiniciar el mundo. Contiene `PORT_BY_WORD`. |
| `commands.py` | Carga, verifica y da formato al catálogo de comandos para una terminal. También se ejecuta como script mediante `barc_cmd.sh`, así que su ruta es un límite. |
| `config/commands.yaml` | El catálogo de comandos que lee la ayuda de toda consola. |
| `launch/input_router.launch.py` | Archivo de lanzamiento solo para el router; toma `teach_routine`. |
| `test/` | Pruebas de los argumentos (`test_arguments.py`), del catálogo (`test_commands.py`), de DISABLE (`test_disable.py`), de los rechazos en la puerta (`test_door_refusals.py`), del rearme a mano (`test_rearm_by_hand.py`), y la verificación flake8 (`test_flake8.py`). |

Qué módulo contiene cada acción está en *El vocabulario* más abajo.

## Por qué una sola puerta

Dos interfaces que pudieran mover cada una el brazo son **dos manos sobre él**, y
el arbitraje entre ellas tiene que vivir en algún lugar. Aquí se puede decidir;
repartido entre los periféricos no.

También es lo que mantiene reemplazable la capa de entrada. Este nodo sabe pedirle
cosas a `mode_manager`, `motion_controller`, `routine_manager`, `tool_manager` y
`link_manager`; **ningún periférico lo sabe**. Agregar uno es escribir algo que
llame a `~/ui_action`.

El mando es un nodo aparte, `gamepad_driver`, que no forma parte de este, de modo
que el mando es un par sin ningún privilegio que una GUI no tenga también. Por
dentro, sería un residente y una pantalla un visitante, y el siguiente periférico
tendría que elegir a cuál de los dos imitar. Esa separación es lo que hace de esto
una puerta y no una casa con una entrada lateral.

## Comandos por la puerta, datos por tópicos

**Aquí solo pasan comandos.** Leer no puede poner dos manos sobre el brazo, y hacer
de intermediario en cada lectura convertiría esto en un cuello de botella acoplado
a cada forma de dato del sistema.

```
COMMANDS   ~/ui_action  and the jog topics
DATA       /system_state, /routine_catalogue, /tool_state,
           /playback_state, /controller_bindings, /ui/event_log
```

Una interfaz se suscribe a esos directamente y se mantiene al día, en lugar de
consultar periódicamente y ir un poco atrasada.

## Interfaces

### Publica
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/jog_step` | `barc_interfaces/JogStep` | El único canal desde el que `motion_controller` hace jog, sea cual sea la fuente del incremento. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Donde una acción rechazada dice por qué. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Desde `barc_utils.heartbeat`. |

### Se suscribe a
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Con latch.** Regula qué puede pedirse. |
| `/link_state` | `barc_interfaces/LinkState` | **Con latch.** Si hay un puerto, y un brazo respondiendo a través de él, antes de enviar nada que se mueva. |
| `/teach_state` | `barc_interfaces/TeachState` | **Con latch.** La sesión de enseñanza que mantiene `routine_manager`; se lee solo para saber en qué paso está el cursor y si hay un borrador abierto. |
| `/joint_states` | `sensor_msgs/JointState` | Dónde están las juntas, para que `joint` mueva una y deje las demás en paz. |
| `/robot_description` | `std_msgs/String` | **Con latch.** Los límites de junta, leídos del mismo modelo que usa el planificador. |
| cada tópico de `jog_sources` | `barc_interfaces/JogStep` | Uno por periférico que pide un incremento. |

Leer no es un agujero en la regla de la puerta única. Dos comandos podrían poner
dos manos sobre el brazo; dos suscripciones no, y los límites que **validan** una
solicitud antes de enviarla tienen que venir de algún lugar. Vienen del URDF y no
de un parámetro porque una copia queda obsoleta el día que alguien edita el
modelo, y el síntoma sería un movimiento aceptado aquí y rechazado más abajo.

### Sirve
| Servicio | Tipo | Propósito |
|---------|------|---------|
| `~/ui_action` | `barc_interfaces/TriggerAction` | Cualquier periférico que ejecute una de las acciones por nombre. |

### Llama a

Estas son las 28 entradas de `self._cli`, más los dos clientes de acción. La
etiqueta es la clave en `self._cli`; es bajo la que se registra un rechazo.

| Etiqueta | Servicio | Tipo |
|-------|---------|------|
| `estop` | `mode_manager/estop` | `std_srvs/Trigger` |
| `rearm` | `mode_manager/rearm` | `std_srvs/Trigger` |
| `enable` | `mode_manager/enable` | `std_srvs/Trigger` |
| `disable` | `mode_manager/disable` | `std_srvs/Trigger` |
| `homed` | `mode_manager/homed` | `std_srvs/Trigger` |
| `set_driver` | `mode_manager/set_driver` | `barc_interfaces/SetDriver` |
| `clear_alarm` | `mode_manager/clear_alarm` | `std_srvs/Trigger` |
| `set_work_space` | `mode_manager/set_work_space` | `barc_interfaces/SetWorkSpace` |
| `set_zero` | `mode_manager/set_zero` | `barc_interfaces/SetZero` |
| `clear_zero` | `mode_manager/clear_zero` | `std_srvs/Trigger` |
| `set_mode` | `mode_manager/set_mode` | `barc_interfaces/SetMode` |
| `set_frame` | `mode_manager/set_reference_frame` | `barc_interfaces/SetReferenceFrame` |
| `zero_joint` | `arm_control/zero_joint` | `barc_interfaces/ZeroJoint` |
| `control_mode` | `arm_control/set_control_mode` | `barc_interfaces/SetControlMode` |
| `playback` | `motion_controller/set_playback` | `barc_interfaces/SetPlayback` |
| `save` | `routine_manager/save_waypoint` | `barc_interfaces/SaveWaypoint` |
| `list` | `routine_manager/list_routines` | `barc_interfaces/ListRoutines` |
| `edit` | `routine_manager/edit_routine` | `barc_interfaces/EditRoutine` |
| `library` | `routine_manager/set_library_path` | `barc_interfaces/SetLibraryPath` |
| `teach` | `routine_manager/teach` | `barc_interfaces/TeachCommand` |
| `tool` | `tool_manager/command` | `barc_interfaces/ToolCommand` |
| `set_tool` | `tool_manager/set_tool` | `barc_interfaces/SetTool` |
| `tool_edit` | `tool_manager/edit_tool` | `barc_interfaces/EditTool` |
| `sim_button` | `system_watchdog/simulate_estop_button` | `std_srvs/SetBool` |
| `link_set_port` | `link_manager/set_port` | `barc_interfaces/SetPort` |
| `link_disconnect` | `link_manager/disconnect` | `std_srvs/Trigger` |
| `link_rescan` | `link_manager/rescan` | `barc_interfaces/SetPort` |
| `link_reset_world` | `link_manager/reset_world` | `std_srvs/Trigger` |

| Acción | Tipo | Servidor |
|--------|------|--------|
| `move_to_position` | `barc_interfaces/MoveToPosition` | `motion_controller` |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | `motion_controller` |

### Todo cliente se pide por nombre relativo

`move_to_position` y `execute_routine` son las dos cosas de larga duración que
hace el brazo, así que son acciones y no servicios. Ambos clientes se crean **sin
barra inicial**, porque `motion_controller` también crea ambos servidores con
nombres relativos: un nombre relativo se resuelve contra el espacio de nombres del
propio nodo, de modo que los dos lados viajan juntos el día que la capa de
aplicación se lance dentro de uno para manejar dos brazos. Con nombres absolutos,
los servidores se moverían bajo el espacio de nombres y estos clientes seguirían
apuntando a la raíz: nada lanza error, y el síntoma son acciones que nunca
responden. En el espacio de nombres por defecto son `/move_to_position` y
`/execute_routine`.

**Los clientes de servicio de `self._cli` también son relativos**:
`mode_manager/estop`, no `/mode_manager/estop`, de modo que toda la capa se mueve
junta bajo un espacio de nombres. Los servidores coinciden: `mode_manager`, por
ejemplo, declara cada uno de estos con un nombre **privado** (`~/estop` y los
demás), que bajo un espacio de nombres `/arm1` se convierte por sí solo en
`/arm1/mode_manager/estop`.

**`set_zero` marca dónde ESTÁ el TCP**, como regla: el cero cae sobre la misma
cadena de transformaciones que usa el planificador. Su argumento lleva *qué ejes*
(`x`, `y`, `z` o cualquier combinación, vacío para los tres), de modo que una
pieza real puede ponerse a cero una cara a la vez; `rot` toma la orientación del
TCP como los ejes del cero, y `space:N` marca un espacio distinto del activo. La
única forma de dar un cero como números es `at:`, en BPos (mm en `base_link`,
`rpy:` en grados), para un cero que viene de un plano. Quién lee la punta, y quién
publica el resultado para todos, es `mode_manager`.

**Las metas y el jog van en el marco TF del espacio activo** (`machine_zero` o
`work_N`, de `SystemState.work_frame`), no como sumas hechas aquí: un `move` se
envía con ese marco en su encabezado y `motion_controller` lo resuelve, ejes
incluidos. Con el marco de la herramienta elegido, las metas y los jogs son
relativos al TCP y no interviene ningún espacio de trabajo.

## El vocabulario

El despacho es por nombre de método: `_run` busca `goto` como `_act_goto`. Así que
las acciones de abajo **son** el código, los dos no pueden desincronizarse, y una
acción desconocida falla por nombre en lugar de no hacer nada. Lo que no es una
acción es algo que un periférico no puede hacer, y que por tanto tendría que
rodear a este nodo para hacer, que es lo único que no debe ocurrir. Cuando falta
algo, la solución es una acción nueva aquí, no un cliente en otra parte.

Cómo se escribe cada una y un resumen de una línea, en inglés y en español, están
en `config/commands.yaml`, el **catálogo de comandos** que lee la ayuda de toda
consola (`barc_cmd.sh help`, el `/help` de la interfaz); `commands.py` lo carga,
verifica y da formato para una terminal. Describe el vocabulario y no lo define.
`test_commands.py` falla si un método `_act_*` no tiene entrada en la sección
`door`, si una entrada no tiene método, y si `docs/en/barc/terminal.md` no tiene
una fila para alguno.

Hay **56** acciones (56 métodos `_act_*`, 56 entradas `door`). El argumento es
siempre una cadena, porque eso es lo que lleva `TriggerAction` y lo que puede
contener un binding YAML en un perfil de mando; de ahí las formas separadas por
`:` de abajo en lugar de campos tipados. La columna de módulo dice dónde vive cada
grupo.

| Área | Acciones | Módulo |
|------|---------|--------|
| Paro y alarmas | `estop`, `estop_button`, `clear_alarm` | `estop.py` |
| Drivers | `enable`, `disable`, `set_driver`, `zero_joint`, `control_mode` | `drives.py` |
| Espacios de trabajo y marcos | `set_work_space`, `work_space_next`, `work_space_prev`, `set_zero`, `clear_zero`, `set_frame`, `frame_next` | `work_spaces.py` |
| Jog | `jog`, `set_jog_step` | `jog.py` |
| Metas | `joint`, `move`, `goto`, `home` | `goals.py` |
| Rutinas y enseñanza con el mando | `teach_toggle`, `save_point`, `run_routine`, `routine_edit`, `set_library`, `play`, `pause`, `stop` | `routines.py` |
| La sesión de enseñanza | `teach_start`, `teach_resume`, `teach_finish`, `teach_discard`, `teach_save`, `teach_reteach`, `teach_delete`, `teach_move`, `teach_cursor`, `teach_cursor_next`, `teach_cursor_prev`, `teach_update`, `teach_blend`, `teach_step_next`, `teach_step_prev`, `teach_goto`, `teach_tool` | `teach_session.py` |
| La herramienta | `tool`, `tool_set`, `tool_save`, `tool_delete`, `tool_save_action`, `set_tool` | `tool.py` |
| El puerto | `connect`, `disconnect`, `rescan`, `reset_world` | `port.py` |

`stop` es el paro de la reproducción, en `routines.py`; el paro de emergencia es
`estop`.

### Paro y drivers
| Acción | Argumento | Pide |
|--------|----------|----------|
| `estop` | ninguno | Activar el paro, o liberarlo si ya hay algo retenido (`mode_manager/rearm`). Liberado, el brazo queda desarmado; `enable` lo vuelve a armar. Con el botón físico presionado se rechaza y lo dice. |
| `estop_button` | `0`/`1`, o vacío para alternar | Presionar o soltar el hongo físico **simulado**, a través de `system_watchdog`. |
| `clear_alarm` | ninguno | `mode_manager/clear_alarm`. |
| `enable` | ninguno | El armado, y el rearme tras un paro o tras drivers fijados a mano (un solo protocolo): `mode_manager/enable`, luego, apenas `/system_state` dice que los drivers están encendidos, el primer HOME: `home_position` enviado sin planificar (`MoveToPosition.unplanned`), cuyo final llama a `mode_manager/homed`. `home` hace lo mismo mientras `homed` es falso. Responde "already enabled" cuando los drivers están encendidos y ninguno se fijó a mano. |
| `disable` | ninguno | Solo desde IDLE: una meta de junta a `rest_position`, y al final de ella `mode_manager/disable`. Antes del primer HOME la meta va sin planificar, porque los límites de software aún no rigen. Si la meta no termina, los drivers quedan encendidos. La interfaz pide confirmación antes. |
| `set_driver` | `jN:on` o `jN:off` (N 1..6), o `all:on` / `all:off` | Un driver a mano, o los seis (`all` es la junta 0 en `SetDriver`): `mode_manager/set_driver`. Todos encendidos a mano no es el armado: el brazo sigue DISABLED. Las reglas de permiso son de `mode_manager`. |
| `zero_joint` | `jN` (N 1..6) | `arm_control/zero_joint`: la posición actual de la junta N pasa a ser el cero de su encoder. `arm_control` lo envía al firmware, que lo rechaza mientras el brazo esté armado, y `arm_control` registra la respuesta. |
| `control_mode` | `closed:jN[,jN...]`, `closed:all` o `closed:none` | El modo de control de cada junta, el conjunto entero de una vez: las juntas nombradas en lazo cerrado, el resto en lazo abierto. `arm_control/set_control_mode` con la máscara (el bit j = junta j+1 en lazo cerrado). Una junta fuera de 1..6, una lista vacía u otra palabra se rechaza aquí: "control_mode takes closed:jN[,jN...], closed:all or closed:none, N from 1 to 6". |

### Desde dónde se miden los números
| Acción | Argumento | Pide |
|--------|----------|----------|
| `set_work_space` | `abs`, `mpos`, `bpos`, o `1`..`3` | Qué espacio de trabajo está activo. Elegir no es marcar. |
| `work_space_next` / `work_space_prev` | ninguno | Recorrer los espacios de trabajo dando la vuelta a toda la lista. |
| `set_zero` | `x`, `y`, `z` (cualquiera, vacío = todos), `;rot`, `;space:N`; o `at:x,y,z;rpy:r,p,y;space:N` | Marcar el cero de un espacio **donde está el TCP** (con su orientación si `rot`), o a partir de números BPos. Solo los espacios 1..3 admiten un cero. |
| `clear_zero` | ninguno | Quitarlo. |
| `set_frame` | nombre del marco | El marco de referencia, dicho por nombre; lo que quiere un menú desplegable. |
| `frame_next` | ninguno | Alternar `base_link` y `tcp`. El mismo control con forma para un pulgar. |

### Mover
| Acción | Argumento | Pide |
|--------|----------|----------|
| `jog` | `+x`, `-z:5`, `+rx`, `+j3`, `+x+y` | Un incremento. mm para `x y z`, grados para `rx ry rz` y `j1`..`j6`; `:n` reemplaza el paso para esta pulsación. |
| `set_jog_step` | mm, o `deg:<degrees>` | Cuánto vale una pulsación de ahora en adelante. Debe ser positivo. |
| `joint` | `j3:45` | Una junta **hasta** un ángulo en grados, como meta de junta. Las demás juntas se quedan donde dice `/joint_states`. Los límites del URDF se verifican aquí y se informan. |
| `move` | `cart:100,200,300`, `;rpy:0,90,0`, `;lin`, `;ptp` | Un destino escrito como números, en mm y grados. |
| `goto` | `routine/point` | Un destino que alguien enseñó y nombró. |
| `home` | ninguno | De vuelta al origen desde el que se está trabajando. |

`+x+y` viaja como **un** `JogStep` (el mensaje lleva un `Vector3`), porque en dos
solicitudes `motion_controller` descarta la segunda mientras la primera se
ejecuta, y el brazo se movería en un solo eje sin que nada lo avisara. Combina
solo ejes lineales cartesianos: una junta y un eje no comparten espacio ni
unidad, y no hay dónde poner ambos en un mensaje.

Un **espacio vacío en `move` no es un error**: `cart:150,,` dice dónde tiene que
terminar X y no dice nada sobre los otros dos. Mientras más espacios se llenan más
restringido queda el movimiento, y `motion_controller` llena el resto con donde el
brazo ya está. Sin `rpy:` la herramienta se deja como está. `ptp` y `rapid` son la
misma trayectoria; `lin` es una línea recta. Con el marco de la herramienta
elegido los números son relativos al TCP; si no, se escriben en el espacio de
trabajo activo, y un espacio sin cero fijado se rechaza. Con MPos activo los
números ubican la brida (`flange_frame`), sea cual sea la herramienta montada.

`home` significa *de vuelta al origen desde el que estoy midiendo*, y los casos
son movimientos distintos. Mientras los drivers están encendidos y `homed` es
falso es el primer HOME: `home_position` en juntas, sin planificar, sea cual sea
el espacio de trabajo. Con un espacio fijo activo (el origen del TCP, MPos, BPos)
es una **postura** (`home_position`, enviada como meta de junta, sin IK y sin
ambigüedad); con WPos1..3 activo es un **punto** (el cero de ese espacio, enviado
como meta cartesiana en el marco del espacio, con la orientación intacta).

### Enseñanza y rutinas
| Acción | Argumento | Pide |
|--------|----------|----------|
| `teach_toggle` | nombre de rutina opcional | Entrar o salir de TEACH. El nombre es cómo una pantalla elige la rutina que un mando no puede nombrar. |
| `save_point` | `[routine][:point]`, o vacío | Agregar el siguiente `pN`, o reenseñar un punto por nombre. Solo en TEACH. |
| `routine_edit` | `op:routine[:point[:extra]]` | Siete operaciones: `delete`, `move`, `rename`, `clear`, `delete_routine`, `rename_routine`, `declare_tool`. |
| `set_library` | un directorio | Apuntar `routine_manager` a otra biblioteca de rutinas; se crea si falta. |
| `run_routine` | `routine[:loop[:from[:speed[:acceleration]]]]` | **Iniciar** una rutina almacenada. `loop` es `1`, `true`, `yes` o `loop`; `from` es un índice de inicio; velocidad y aceleración son factores de scaling. |
| `play`, `pause`, `stop` | ninguno | Actuar sobre lo que se esté ejecutando, una meta o una rutina. |

`run_routine` y `play` no son el mismo botón: uno inicia una rutina, el otro
reanuda una ya cargada. Sin `run_routine` no habría forma de iniciar una a través
de este nodo, y una GUI tendría que pasar por encima de él hasta el servidor de
acciones.

`routine_edit` expone siete de las nueve operaciones de `EditRoutine`. Las dos que
quedan fuera, `OP_UPDATE_POINT` y `OP_INSERT_TOOL`, llevan un `RoutineStep`, y un
`RoutineStep` no cabe en un argumento de cadena.

`save_point` agrega `p1`, `p2`... a `teach_routine`. El contador se **siembra a
partir de la rutina al entrar en TEACH**, porque `routine_manager` hace coincidir
los puntos por nombre: empezar otra vez en `p1` en una segunda sesión reemplazaría
en silencio los puntos de la primera sesión en lugar de continuar la rutina. Esa
misma coincidencia por nombre es lo que hace funcionar **reenseñar un punto**:
`save_point pick:p3` sobrescribe `p3` de `pick` y deja en paz el resto de la
rutina. Una pantalla pasa un nombre de rutina por `TriggerAction.argument`; un
mando no puede, ya que no tiene teclado, y por eso existe ese campo.

### La sesión de enseñanza

**Una sesión, un borrador y un cursor**, todos mantenidos por `routine_manager`
(`TeachState.msg`); este nodo decide *si* y lo transmite.

| Acción | Argumento | Pide |
|--------|----------|----------|
| `teach_start` | rutina opcional, o una ruta a un `.yaml` | Abrir una sesión sobre una rutina nueva, o sobre una copia de esa rutina de la biblioteca o de ese archivo; luego TEACH. |
| `teach_resume` | ninguno | Continuar con la sesión: tras un paro, o sobre un borrador dejado en disco; luego TEACH. |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | El borrador se convierte en esa rutina, en la biblioteca salvo que se dé una carpeta; luego IDLE. |
| `teach_discard` | ninguno | Borrar el borrador; luego IDLE. |
| `teach_save` | nombre de punto opcional | Donde está el brazo, como un punto nuevo después del cursor. Solo en TEACH. |
| `teach_reteach` | ninguno | Donde está el brazo, en el punto bajo el cursor. Solo en TEACH. |
| `teach_tool` | acción opcional | Accionar la herramienta y, si lo hizo, escribir el paso después del cursor. Solo en TEACH. |
| `teach_delete`, `teach_move` | ninguno, `up`/`down` | El paso bajo el cursor. |
| `teach_cursor`, `teach_cursor_next`, `teach_cursor_prev` | número de paso desde 1, ninguno, ninguno | Mover el cursor. |
| `teach_goto` | ninguno | Enviar el brazo al punto bajo el cursor. |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text` | Qué es el punto bajo el cursor. `motion` es PTP o LIN: el routine manager rechaza CIRC mientras se enseña. Cada parte es opcional y lo que se omite se queda; `desc` va al final y toma el resto de la línea. |
| `teach_blend` | `first:last:percent` | Unir los puntos del paso `first` al paso `last` (contados desde 1) en un movimiento: los dos extremos alcanzados exactamente, las esquinas intermedias redondeadas con un radio de ese porcentaje del camino hasta el punto más cercano. `0` los separa. Este nodo transmite el valor; `routine_manager` lo limita a `RoutineStep.BLEND_MAX_PERCENT` (45). Un porcentaje y no milímetros, porque que un radio quepa depende de qué tan separados estén los puntos. |
| `teach_step_next`, `teach_step_prev` | ninguno | Ensayar: mover el cursor un paso, dando la vuelta en los extremos del borrador, y ejecutarlo. Hacia adelante va al punto o acciona la herramienta según diga el paso; hacia atrás va al punto y solo pasa de largo un paso de herramienta. |

El modo sigue a la sesión, en ese orden: se abre la sesión y LUEGO se pide TEACH,
de modo que un inicio rechazado (se dejó un borrador) no cambia ningún modo. Un
paro saca al sistema de TEACH con la sesión aún abierta; guardar se rechaza hasta
que `teach_resume` lo devuelve.

`teach_tool` escribe el paso solo si la herramienta hizo la acción, y con la
acción que **se ejecutó**: sin ninguna nombrada, `tool_manager` elige (una pinza
alterna), y `ToolCommand` responde cuál.

Los nombres se piden al final, por una pantalla: un mando no tiene teclado, y por
eso iniciar, terminar y descartar pertenecen al menú, mientras que el perfil de
enseñanza del mando solo guarda, recorre el cursor, va y acciona la herramienta.

### La herramienta montada
| Acción | Argumento | Pide |
|--------|----------|----------|
| `tool` | una acción que la herramienta declara, opcionalmente `action:value` | Accionar la herramienta a mano, esperando a que termine. Sin nombre, la acción propia de la herramienta. |
| `tool_set` | `channel=value` | Un canal de la herramienta a mano; una salida va a ese valor, y con un driver simulado una entrada se fuerza a esa lectura. |
| `tool_save` | `name` o `name\|previous`, luego una nueva línea y el YAML de la ficha | Guardar una ficha de la biblioteca de herramientas; `tool_manager` la verifica antes de escribir. |
| `tool_delete` | un nombre de herramienta | Borrar una ficha de la biblioteca de herramientas. |
| `tool_save_action` | un nombre de acción | Agregar una acción a la herramienta montada: sus salidas tal como están ahora. |
| `set_tool` | un nombre de herramienta, vacío para quitar | Montar o quitar una herramienta. |

Accionar la herramienta a mano (`tool`, `tool_set`) se rechaza mientras una rutina
se ejecuta y durante TOOL_CHANGE. Con el paro retenido se permite: el paro detiene
la herramienta (el `on_estop` de cada salida) pero no la bloquea, de modo que la
pinza puede abrirse desde BARC. Cambiar la herramienta (`set_tool`) se permite con
el brazo en IDLE o DISABLED, sean cuales sean los drivers encendidos a mano, y se
rechaza mientras el brazo se mueve, en AUTO, en TOOL_CHANGE, con el paro aún
retenido ("the stop is latched: release it first, then change the tool"), y
mientras una sesión de enseñanza tiene puntos o hay un borrador pendiente.

El vocabulario de la herramienta pertenece a la **herramienta**: `open` y `close`
son cadenas que declara la biblioteca, y una sonda que solo lee no declara
ninguna. Este nodo pasa la cadena y deja que `tool_manager` responda con la lista
de lo que la herramienta montada sí hace. Accionar la herramienta a mano es lo que
hace posible enseñar: un operador tiene que poder abrir las mordazas, colocar la
pieza y cerrarlas antes de guardar el punto.

### El puerto
| Acción | Argumento | Pide |
|--------|----------|----------|
| `connect` | `sim`, `usb` o `wifi`, luego opcionalmente la opción: `sim cube_stacking.sdf` | `link_manager/set_port`. Opción vacía = el valor por defecto del puerto, que `link_manager` anuncia en `LinkPort.help`. |
| `disconnect` | ninguno | `link_manager/disconnect`: cerrar el puerto que esté abierto. |
| `rescan` | `sim` (por defecto), `usb` o `wifi` | `link_manager/rescan`: volver a mirar lo que ofrece ese puerto. |
| `reset_world` | ninguno | `link_manager/reset_world`: devolver los objetos sueltos del simulador adonde los tiene su archivo de mundo. |

**Ninguna mira un permiso**, como el paro: abrir o cerrar un puerto no mueve nada,
y quien rechaza es `link_manager`. Él mismo escribe ese rechazo en
`/ui/event_log`, una sola vez, así que este nodo no lo repite
(`SELF_LOGGING_CLIENTS`, que también enumera `tool`, `set_tool`, `tool_edit`,
`zero_joint` y `control_mode`, cuyos servidores registran sus propios resultados).
La respuesta igual vuelve a quien preguntó, y una llamada sin ninguna respuesta
igual se registra aquí. Una palabra que no es un puerto se rechaza aquí, antes de
preguntarle a nadie: `unknown port: lpt1`.

Este nodo convierte la palabra en un número a través de una sola tabla,
`PORT_BY_WORD`, y no sabe nada más de puertos. Lo que cada puerto necesita es
asunto de `link_manager`.

## Congelado

| Se escribió | Respuesta |
|-------|--------|
| `jog +rho`, `+phi`, `+r`, `+theta` | No es un eje: los sistemas curvilíneos están congelados, porque tres sistemas de coordenadas en cada capa triplican el costo de cada cambio. |
| `move cyl:...`, `sph:...` | `'cyl' is not a coordinate system; only cart is supported`, por la misma razón. |
| `move cart:...;circ:90,0` | `the arc is frozen; use ptp or lin`: desde la postura de reposo la muñeca es singular y ningún arco sale de ella. |

`_act_move` lleva una tabla `ANGULAR` cuya única entrada está vacía. La rama de
grados que alimenta nunca se ejecuta; es el andamiaje para un sistema curvilíneo,
que necesita una entrada en `SYSTEMS` y sus índices angulares.

## Parámetros

| Nombre | Valor por defecto | Unidad y notas |
|------|---------|----------------|
| `jog_sources` | `~/ui_jog`, `/gamepad_driver/jog` | Tópicos. Uno por periférico. Ver *Un tópico de jog por periférico*. |
| `owner_hold` | 0.5 | s. Cuánto tiempo conserva el brazo la última fuente que hizo jog. |
| `teach_routine` | `taught` | Rutina en la que un periférico sin teclado enseña con `save_point`. |
| `home_position` | `[0, 0, -0.13962634, 0, 0.13962634, 0]` | rad, seis juntas: los ceros de junta con `joint_3` a -8 grados y `joint_5` a +8 grados. Adónde va `home` con un espacio fijo activo, y adónde va siempre el primer HOME tras armar. |
| `rest_position` | `[0, 0.38223, -0.78365, 0, -1.16937, 0]` | rad, seis juntas (J2 +21.9, J3 -44.9, J5 -67.0 grados). Adónde lleva `disable` al brazo antes de que se apaguen sus drivers. |
| `jog_step_mm` | 1.0 | mm. Cuánto vale una pulsación de `jog` lineal. |
| `jog_step_deg` | 1.0 | grados. Lo mismo, para rotaciones y juntas. |
| `jog_step_warn_mm` | 20.0 | mm. Pasado esto, un jog lineal discreto genera una advertencia, no un rechazo. |
| `base_frame` | `base_link` | Marco TF. Adónde envía `home` un cero de espacio de trabajo, y el marco desde el que se reescribe un jog. No se deduce del estado: `active_frame` dice qué marco está *montado*, no cuál es la base de la máquina. |
| `flange_frame` | `end_efector` | Marco TF. La brida: lo que ubica una meta escrita en MPos. |

`home_position` son los **ceros de junta con el antebrazo 8 grados hacia abajo y la
muñeca doblada 8 grados hacia atrás** (`joint_3` a -8 y `joint_5` a +8: ambas
giran en torno a -y, así que se cancelan y la herramienta queda nivelada,
orientación 0 0 0, la más fácil para escribir programas). Con todas las juntas en
cero, `joint_4` y `joint_6` comparten un eje, una singularidad de muñeca donde la
IK puede salir con la muñeca girada media vuelta y el jog se detiene.
`motion_controller` cuenta la muñeca como recta bajo su `jog_axis_tol_deg` (2
grados por defecto). **Solo cambia la postura**: los orígenes de los sistemas de
coordenadas (cero de máquina, origen del TCP) permanecen en los ceros de junta, de
modo que en HOME MPos y el origen del TCP leen unos pocos mm, no 0. Es un
parámetro y no un punto enseñado porque un punto enseñado pertenece a una rutina y
puede borrarse, mientras que esto tiene que existir en una máquina a la que nunca
se le ha enseñado nada.

`rest_position` reclina el brazo hacia atrás sobre su propio hombro, con el codo
hacia abajo, y la herramienta colgando a plomo (J2, J3 y J5 giran en el mismo
sentido, de modo que el cabeceo de la herramienta es su suma: a plomo es J5 = -90
- (J2 + J3)). Queda justo dentro de los límites de junta, porque sobre un límite la
meta de junta se rechaza. El ciclo de encendido es DISABLE (a la postura de
reposo), luego ENABLE, luego HOME.

Nada aquí describe un dispositivo. Los índices de ejes, la disposición de botones,
el armado y los perfiles pertenecen al periférico: ver `gamepad_driver`.

## Cómo se inicia

`projects/barc/scripts/launch_barc.sh` lo ejecuta con un simple `ros2 run
barc_input_router input_router`: todos los parámetros por defecto, y **sin
`use_sim_time`**. Este nodo nunca toca Gazebo (valida, arbitra y reenvía), así que
no tiene motivo para llevar el reloj del simulador, y un nodo que lo lleva paga
`/clock` a la tasa a la que Gazebo lo publica.

`launch/input_router.launch.py` es para el router **solo**: probar un cambio
contra un sistema que ya está arriba, o volver a ponerlo después de que `stop.sh`
lo derribó, sin tener que recordar los parámetros a mano. Toma un argumento,
`teach_routine` (por defecto `taught`).

**Ese archivo no inicia `joy_node`, y no inicia el mando.** Ambos pertenecen a
`gamepad_driver.launch.py`. Dos archivos de lanzamiento que inicien cada uno un
`joy_node` dejarían a dos de ellos publicando en `/joy`, lo que falla sin un
error: solo mensajes duplicados y un mando que parece pegarse.

El nodo corre sobre un `MultiThreadedExecutor`, y todo callback está en un solo
`ReentrantCallbackGroup`.

## Dos tipos de jog, porque hay dos tipos de gesto

```
stick    continuous    hold to move; the distance comes from how far you push
button   incremental   press to move exactly the distance you asked for
```

**Aquí solo se hace el incremental.** El continuo pertenece a lo que tenga un
stick: `gamepad_driver` construye sus propios incrementos y los publica en su
propio tópico de jog. Este nodo ofrece el otro modelo a todo lo que tenga
botones, y una junta por nombre (`+j3:2`) para la postura donde la cartesiana no
tiene solución alguna.

Una pantalla tiene botones de flecha, y un botón es una **distancia**, no una
velocidad: pide un milímetro y el brazo se mueve un milímetro. Un stick no tiene
tal número. Ninguno reemplaza al otro.

**Ambos viajan como el mismo `JogStep`**, y `motion_controller` no puede
distinguirlos: recibe un delta y lo resuelve. Lo único que difiere es quién decide
la distancia.

**Un jog incremental es un movimiento corto, y *corto* es esencial.** Va por la vía
no planificada: un punto directo al controlador, sin verificación de colisiones, e
interpolado en el espacio de JUNTAS. A un milímetro eso es indistinguible de una
línea recta; a cien visiblemente no lo es. Pasado `jog_step_warn_mm` lo dice y
igual lo hace, porque el operador está mirando y rechazar sería decidir por él. Si
la herramienta tiene que viajar en línea recta, eso es una rutina con un segmento
`LIN`, no un jog.

Un jog de junta se verifica contra los límites del URDF antes de enviarse, porque
una posición que el controlador acepta y nunca alcanza termina en un fallo de
ejecución. Sin límites (el URDF no ha llegado) el paso se envía igual.

Un jog del tópico de un periférico se reescribe al marco del espacio de trabajo
activo cuando su marco está vacío o es `base_frame`, en el único lugar por el que
pasa todo jog, de modo que la pantalla, la terminal y cualquier mando se mueven
por los mismos ejes.

## Arbitraje: gana la última fuente activa

Quien hizo jog más recientemente conserva el brazo durante `owner_hold` después de
que deja de hacerlo.

**Se aplica solo al jog.** Las acciones nunca se arbitran: un paro presionado en un
periférico mientras alguien hace jog desde otro tiene que funcionar, y quién "es
dueño" del brazo no es una pregunta que un paro de emergencia deba hacerse.

### Un tópico de jog por periférico

La regla de la última fuente activa **no es decidible si dos periféricos llegan por
el mismo canal**: la fuente es el tópico por el que llegó un mensaje. Así que cada
uno tiene su propio nombre en `jog_sources`, y agregar un periférico es agregar un
nombre a esa lista. Un jog de un tópico que la puerta rechaza se descarta sin una
palabra: el stick emite continuamente, y la pantalla ya dice por qué nada se
mueve.

## El botón de paro es un interruptor; el servicio no

Un botón, dos significados, decididos por el estado: activar cuando nada está
retenido, liberar cuando algo lo está (`rearm`, que deja el brazo desarmado;
volver a armarlo es `enable`). Pero el *servicio* sigue siendo `estop` y `rearm`
por separado, porque **un servicio que alterna liberaría el paro ante una llamada
repetida o reintentada**, lo cual es corriente en una red.

Con el botón físico presionado, `estop` rechaza y lo dice en lugar de llamar a
`rearm` para que lo rechace allá: el operador recibe la respuesta en el botón que
presionó. Ver el README de `barc_mode_manager` para el protocolo ISO 13850 detrás
de eso.

## Lo que no hace

**Nunca mueve el brazo y nunca decide si una solicitud está permitida.** Lee
`/system_state` como todos los demás y pregunta. `motion_controller` ejecuta,
`mode_manager` autoriza.

**Pero responde que no cuando lo que ya tiene dice que no.** Una solicitud de
movimiento (`jog`, `joint`, `home`, `goto`, `move`, `run_routine`, y `disable`,
que envía una meta) se rechaza en la puerta, con `success` falso y el motivo en
`message`, cuando no hay puerto abierto, cuando el puerto está abierto y el brazo
no responde a través de él, o cuando la bandera `allow_jog`, `allow_goal` o
`allow_routine` de su tipo está baja. Las banderas son la política, y son de
`mode_manager`; el modo solo elige las palabras (`_motion_refused`, en
`door.py`):

| Situación | Respuesta |
|---|---|
| aún no hay `/system_state` | `no system state yet` |
| no hay `/link_state`, o no hay puerto | `no port is open: choose one and open it first` |
| puerto elegido, aún conectando | `the arm is not connected yet: wait for CONNECTED` |
| enlace perdido | `the link to the arm is lost: wait for it to come back, or close the port` |
| conexión abandonada | `the connection gave up: close the port and open it again` |
| cualquier otra fase que no sea CONNECTED | `the arm is not connected` |
| ALARM | `alarm active: <detail>` |
| TEACH, para una rutina | `routines do not run in TEACH: leave TEACH first` |
| drivers encendidos, sin HOME, sin moverse | `HOME first: the soft limits hold only after it` |
| ESTOP | `the stop is latched: rearm first` |
| ARRIVED | `the arm has just arrived: wait until it is IDLE again` |
| UNREACHABLE | `the last goal could not be reached: wait until it is IDLE again` |
| ocupado | `the arm is busy jogging` / `with a goal` / `with a routine` |
| TOOL_CHANGE | `the tool is being changed: wait until the planner has the new one` |
| DISABLED | `the arm is disabled: enable it first` |
| un modo no listado | `moving is not allowed right now` |

El puerto y el enlace se miran antes que la bandera aunque la bandera ya diga que
no sin ellos: el motivo sobre el que actuar es "no conectado", no el modo que se
sigue de ello, y `/link_state` puede llegar antes que el `/system_state` derivado
de él. Lo que solo sabe `motion_controller` (si la IK tiene respuesta, qué tanto
saltaría una junta) no se espera: eso acoplaría los dos nodos y pondría un viaje
de ida y vuelta dentro de cada pulsación. `motion_controller` escribe cada uno de
esos rechazos en `/ui/event_log` por sí mismo.

Un rechazo dado en la puerta vuelve a quien preguntó, y quien llama lo escribe en
el registro del operador: `barc_gui` en su panel, `gamepad_driver` en
`/ui/event_log` como `<action> refused: <reason>`. Escribirlo también aquí pondría
cada rechazo dos veces en la pantalla.

**Las llamadas de servicio se despachan, no se esperan.** Que `~/ui_action`
responda `success` significa que la solicitud pasó lo que verifica la puerta y
**salió**, no que funcionó: las llamadas detrás de ella corren dentro de ese mismo
callback, y esperar una en un viaje de ida y vuelta retendría el callback mientras
la siguiente pulsación espera detrás. Lo que realmente pasó llega donde el
operador ya está mirando: `/system_state` para el resultado, `/ui/event_log` para
el rechazo, como `<label> refused: <reason>` (o `<label>: no answer`). La etiqueta
es la clave en `self._cli`, no el nombre del nodo, de modo que un rechazo de
`system_watchdog` se lee `sim_button refused: ...` y uno de `routine_manager` se
lee `library refused: ...` o `edit refused: ...`. No esperado no es lo mismo que
no leído: sin ese callback, una acción que fue rechazada sería indistinguible de
una que llegó a un nodo muerto. Un cliente cuyo servicio no está listo responde
`<label> is not answering` de inmediato.

## Si vas a extender esto

**Para agregar una acción**: agrega un método `_act_<name>` al mixin al que
pertenece por responsabilidad. El despacho es por nombre de método, de modo que el
vocabulario y el código no pueden desincronizarse y una acción desconocida falla
por nombre en lugar de no hacer nada. Luego dale su entrada en
`config/commands.yaml` (`name`, `group`, `usage`, `summary` en `en` y `es`,
opcionalmente `keywords` y `example`) y su fila en `docs/en/barc/terminal.md`;
`test_commands.py` falla hasta que existan ambas. Una pantalla la llama entonces
por nombre; un mando la vincula en su YAML de perfil, que es el archivo de
`gamepad_driver` y no de este nodo.

**Para agregar un periférico**: dale un tópico de jog, agrega ese tópico a
`jog_sources`, y haz que llame a `~/ui_action`. Ese es todo el contrato; ver
`gamepad_driver`, que es el primero y no tiene ningún privilegio más allá de él.

**No** publiques `/jog_step` desde un periférico directamente. Pasar por su propio
tópico de jog es lo que le da un lugar donde vivir al arbitraje; un segundo
publicador es una segunda mano sobre el mismo brazo sin nada que decida entre
ellas.

**No hagas de intermediario en las lecturas por aquí.** Los comandos entran por una
puerta porque dos de ellos podrían poner dos manos sobre el brazo; leer no puede,
y hacer de intermediario en cada lectura convertiría esto en un cuello de botella
acoplado a cada forma de dato. Los datos viajan como tópicos (ver *Comandos por la
puerta, datos por tópicos*).
