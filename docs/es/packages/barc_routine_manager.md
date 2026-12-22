> English version: [../../en/packages/barc_routine_manager.md](../../en/packages/barc_routine_manager.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_routine_manager

**La biblioteca de rutinas: guarda, sirve y edita rutinas, y nunca mueve el
brazo.** No sabe si una rutina se está ejecutando. `motion_controller` carga una
rutina en memoria (`load_routine`) antes de reproducirla, de modo que editar una
rutina durante la reproducción cambia la ejecución siguiente y no puede corromper
la que está en curso, y "quién movió el brazo" conserva una sola respuesta. El
nodo no tiene cliente de servicio ni cliente de acción.

Para aprender a escribir rutinas, desde un primer archivo hasta la lógica, lee la
[guía de rutinas](../barc/routines_guide.md). Esta página contiene las reglas
exactas. El lenguaje de la lógica (expresiones, compilación) vive en
[`barc_routine_logic`](barc_routine_logic.md) y la reproducción de una rutina en
[`barc_motion_controller`](barc_motion_controller.md#routines-with-signals-and-logic).

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_routine_manager/` y el
módulo Python es `barc_routine_manager/` dentro de ella. La clase del nodo
`RoutineManager` se reúne a partir de clases parciales (mixins), una por
responsabilidad. Comparten el estado de un solo objeto (`self._routines`,
`self._path`, `self._draft`...), y cada una enumera en la docstring de su módulo
los atributos del nodo que lee y escribe.

| Archivo | Responsabilidad |
|------|----------------|
| `routine_manager_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne los mixins, su cableado (`__init__`: cada parámetro, publicador, suscripción, servicio y temporizador) y `main`. |
| `routine.py` | Una rutina en memoria y en disco, sin ningún nodo ROS: la regla de nombres (`SAFE_NAME`), el nombre del borrador, la lectura del archivo (`_read_routine`), el bloque `work_zeros:` (`_read_work_zeros`) y la clase `Routine`. |
| `library.py` (`LibraryMixin`) | La carpeta de la biblioteca: dónde está, el escaneo, los archivos rotos, el catálogo, la recarga de un archivo que cambió, la escritura atómica, `~/list_routines` y `~/set_library_path`. |
| `joints.py` (`JointsMixin`) | `/joint_states` y la lectura fresca desde la que se enseña un punto. |
| `validation.py` (`ValidationMixin`) | Si un paso de una rutina va a funcionar: límites de las juntas, coordenadas, pasos de herramienta (`_check_step`, `_value_problem`). |
| `loading.py` (`LoadingMixin`) | `~/load_routine`: la rutina tal como se ejecuta, con la lógica compilada incluida. |
| `editing.py` (`EditingMixin`) | Cambios a las rutinas almacenadas: `~/save_waypoint` y `~/edit_routine`. |
| `teaching.py` (`TeachingMixin`) | La sesión de enseñanza, su borrador y su cursor, `~/teach` y `/teach_state`. |
| `conversions.py` (`ConversionsMixin`) | Una entrada YAML a un `RoutineStep`, `WorkZero` y `RoutineSummary`. |
| `routine_tool.py` (`RoutineToolMixin`) | La herramienta para la que es una rutina: `/tool_library`, `/tool_state`, los rechazos, `OP_DECLARE_TOOL`. |
| `tool_ref.py` | Qué herramienta dice una rutina que es la suya, y el traslado de sus poses programadas desde la brida al TCP de esa herramienta. Puro. |
| `launch/routine_manager.launch.py` | Levanta el nodo con `library_path`. |

Las pruebas están en `test/`; se enumeran en el
[README del paquete](../../../projects/barc/ros2_ws/src/barc_routine_manager/README.md).

## Interfaces

### Servicios

Todos están en un mismo grupo de callbacks (ver
[Un callback a la vez sobre la biblioteca](#one-callback-at-a-time-on-the-library)).

| Servicio | Tipo | Propósito |
|---------|------|---------|
| `~/save_waypoint` | `barc_interfaces/srv/SaveWaypoint` | Enseñar: guardar dónde está el brazo ahora como un punto con nombre de una rutina, que se crea si no existe. |
| `~/load_routine` | `barc_interfaces/srv/LoadRoutine` | Obtener los pasos de una rutina, validados. Una rutina con lógica llega compilada. `_draft` es el borrador de enseñanza. |
| `~/list_routines` | `barc_interfaces/srv/ListRoutines` | El catálogo, solo resúmenes; `name_filter` es una subcadena del nombre, sin distinguir mayúsculas. |
| `~/edit_routine` | `barc_interfaces/srv/EditRoutine` | Borrar, mover, renombrar o actualizar un punto; insertar un paso de herramienta; borrar, renombrar o vaciar una rutina; declarar la herramienta de una rutina. |
| `~/set_library_path` | `barc_interfaces/srv/SetLibraryPath` | Apuntar a otra carpeta de biblioteca. |
| `~/teach` | `barc_interfaces/srv/TeachCommand` | Una operación sobre la sesión de enseñanza: iniciar, reanudar, guardar un punto, reenseñar, paso de herramienta, borrar, mover, cursor, terminar, descartar, actualizar, blend. Ver [Enseñanza](#teaching-a-session-works-on-a-draft). |

### Se suscribe a

| Tópico | Tipo | Notas |
|-------|------|-------|
| `/joint_states` | `sensor_msgs/JointState` | Se lee para enseñar. Grupo de callbacks propio, de modo que un punto enseñado justo después de un movimiento lee dónde está el brazo ahora. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | Con latch. Las herramientas para las que puede ser una rutina, y sus acciones. |
| `/tool_state` | `barc_interfaces/ToolState` | Con latch. La herramienta montada, para la que tiene que ser una rutina. |

### Publica

| Tópico | Tipo | Notas |
|-------|------|-------|
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | **Con latch**, y solo cuando la lista cambia: aparece o desaparece una rutina, o cambian su número de puntos, su `problem` o sus campos de herramienta. Resúmenes más la ruta de la biblioteca en uso. También una vez al inicio. |
| `/teach_state` | `barc_interfaces/TeachState` | **Con latch**. Después de cada llamada a `~/teach`, rechazada o no, y una vez al inicio. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Desde `barc_utils.heartbeat`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | A través de `barc_utils.eventlog`. |

## Parámetros

| Nombre | Valor por defecto | Notas |
|------|---------|-------|
| `library_path` | `""` | Vacío se resuelve con `$BARC_ROUTINES_DIR` y luego con la carpeta de datos. El archivo de lanzamiento lo llena (abajo). |
| `joint_names` | `joint_1` .. `joint_6` | Las juntas que guarda un punto enseñado. Es el orden de `joint_positions` en disco. |
| `joint_state_timeout` | `2.0` | [s] Una lectura de `/joint_states` más antigua que esto rechaza la enseñanza. |
| `joint_limits_lower` | `[-3.054326, -1.658063, -0.785398, -3.141593, -1.745329, -3.141593]` | [rad] Contra qué verifica `load_routine` los valores de las juntas. Una copia de los límites del URDF guardada en el nodo, que no tiene modelo propio: cámbialos junto con el URDF. El archivo de lanzamiento no los fija. |
| `joint_limits_upper` | `[3.054326, 0.383972, 0.785398, 3.141593, 1.745329, 3.141593]` | [rad] |
| `home_position` | `[0, 0, -0.13962634, 0, 0.13962634, 0]` | [rad] A dónde va el paso `home` de una rutina. Los mismos valores que `home_position` de `input_router`, que es lo que envía el botón HOME: cámbialos juntos. |
| `draft_file` | `""` | El borrador de enseñanza. Vacío es `teach_draft.yaml` en la carpeta que contiene la carpeta por defecto de la biblioteca. |

## Dónde vive la biblioteca

Las rutinas son **datos de ejecución, no código**, así que la biblioteca vive en
la carpeta de datos del proyecto, fuera de git, y no junto al código fuente. El
archivo de lanzamiento declara el argumento `library_path` con el valor por
defecto `data_path("routines")`, y `barc_utils.paths` es el único lugar que decide
qué significa eso: la carpeta de datos es `$BARC_DATA_DIR` si está definida; si
no, `$XDG_DATA_HOME/barc`, o `~/.local/share/barc` cuando `XDG_DATA_HOME` no está
definida. El script `projects/barc/scripts/bootstrap.sh` crea ese árbol.

Ejecutado a secas (`ros2 run`, sin parámetro), el nodo resuelve la ruta con
`barc_utils.paths.resolve()`: el parámetro, luego `$BARC_ROUTINES_DIR`, luego
`data_path("routines")`. Los dos primeros se expanden (`~`) y se vuelven
absolutos. Una respuesta equivocada cuesta más que una lista vacía: la primera
rutina enseñada crea la carpeta, así que las rutinas se guardarían en un árbol que
nadie lee.

Cuando la carpeta por defecto se llama `routines`, no existe y junto a ella hay
una carpeta `routes`, el nodo copia `routes` a `routines` al iniciar y deja la
antigua como estaba.

**Una carpeta ausente o vacía no es un error.** La biblioteca se escanea al
iniciar y el conteo va al registro:

```
routine_manager ready; library /home/…/.local/share/barc/routines: 6 routine(s)
```

Lee esa línea antes de creer que se perdieron rutinas: `0 routine(s)` junto a una
ruta que no es la que esperabas es todo el diagnóstico. Solo cuentan los archivos
que terminan en `.yaml`, directamente en la carpeta.

## Corre con el reloj de pared

**Este nodo no define `use_sim_time`**, y el archivo de lanzamiento lo dice. Un
nodo que no trata directamente con el simulador no tiene motivo para compartir su
reloj. Lo que este nodo sella con su reloj es el encabezado de un `EventLog`, de
un `RoutineCatalogue` y de un `TeachState`. Las fechas que escribe en disco
(`recorded_at`, `taught_at`) son fechas de calendario de `datetime.now()`;
`dwell_time` es una duración. Una fecha que volviera a cero cada vez que se
reinicia el simulador no fecharía nada. Seguir `/clock` también cuesta CPU sin
motivo para algo que este nodo no necesita; el razonamiento y la medición están en
[`architecture.md`](../barc/architecture.md#the-two-clocks).

## Almacenamiento

**Un archivo YAML por rutina**, `<name>.yaml`. Una rutina es una unidad que un
operador copia, renombra y tira, así que un archivo cada una convierte esas
operaciones en operaciones de archivo corrientes, evita que una escritura
corrupta se lleve la biblioteca entera y deja cada rutina legible y reparable en
un editor de texto. El nombre de la rutina es la clave `name:` del archivo, o el
nombre del archivo sin `.yaml` cuando falta la clave.

**Las escrituras pasan por un archivo temporal y un renombrado.** La rutina se
escribe en un archivo `.tmp` de la misma carpeta, se vacía y se sincroniza a
disco, y luego se renombra sobre el destino, de modo que el archivo en disco es
siempre una rutina completa. Enseñar una rutina cuesta tiempo real y el brazo
funciona con energía conmutada.

**El archivo es la verdad; la caché es una copia.** Las rutinas están pensadas
para escribirse a mano además de enseñarse. `load_routine` vuelve a leer un
archivo cuya hora de modificación es más reciente que la de la copia en caché, y
`list_routines`, igual que el barrido que corre cada 2 s, vuelve a escanear la
carpeta cuando aparecen o desaparecen archivos. Un archivo editado hasta quedar
ilegible se lista como roto (ver [Validación](#validation)).

**Una reescritura conserva solo lo que el nodo conoce.** Una rutina se escribe de
nuevo (una sesión de enseñanza terminada, una edición, un renombrado, una
declaración de herramienta) con las claves de [El formato](#the-format) de abajo y
sus puntos tal como están. Los comentarios de un archivo escrito a mano y
cualquier otra clave de primer nivel se pierden. Declarar una herramienta
conserva el archivo anterior como `.bak` por esa razón.

<a id="the-format"></a>
## El formato

```yaml
name: pick                     # the file is <name>.yaml
description: picking the part
tool: gripper                  # the sheet of the tool it is for; none = no tool
velocity_scaling: 0.2          # for the points that set none; see
acceleration_scaling: 0.2      # "What sets the speed"
recorded_at: '2026-01-15T09:30:00'
points:
  - name: approach             # a MOVE step, programmed
    motion: PTP                # PTP | LIN | CIRC
    coordinates: CARTESIAN     # the only one that flies; see below
    position: {x: 0.37, y: 0.11, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 54, yaw: 17}
    blend_radius: 0.02         # [m] 0 stops on the point
    dwell_time: 0.0            # [s] pause on arrival
  - name: descent
    motion: PTP
    position: {x: 0.35, y: 0.11, z: 0.14}
    # no orientation: INHERITED from the previous point
  - name: P1                   # a MOVE step, taught
    joint_positions: [-0.004, 0.297, 0.202, 0.003, -0.400, -0.0001]
    taught_at: '2026-01-15T09:31:44'
  - action: close              # a TOOL step
    value: 0.0
    wait: true
```

Las claves del archivo, en el orden en que se escriben: `name`, `description`,
`tool` (ver [La herramienta para la que es una rutina](#the-tool-a-routine-is-for)),
`velocity_scaling`, `acceleration_scaling`, `recorded_at`, `work_zeros`, el
encabezado de lógica (`signals`, `variables`, `watch`, `subroutines`) y `points`.
Un scaling ausente vale 0.

**Nombres.** El nombre de una rutina se convierte en nombre de archivo, así que se
rechaza salvo que cumpla `^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$`: primero una letra o
dígito, y luego hasta 63 letras, dígitos, espacios, `_`, `.` o `-`. Un punto
nombrado al enseñar o al editar sigue la misma regla. El nombre `_draft` no puede
ser el de una rutina: es el nombre bajo el que `load_routine` sirve el borrador de
enseñanza.

**`coordinates` es `CARTESIAN` y nada más: los sistemas curvilíneos están
congelados.** `CYLINDRICAL` (`rho`, `phi`, `z`) y `SPHERICAL` (`r`, `theta`,
`phi`) conservan sus números en `Waypoint.msg` y este nodo los convierte, pero
`motion_controller` no convierte ninguno. `load_routine` marca un punto
programado escrito así como un paso que no va a funcionar (`'approach':
CYLINDRICAL coordinates are not supported`), y `motion_controller` rechaza una
rutina que tenga algún paso así antes de moverse. Escribe los puntos programados
en cartesianas.

**Los ángulos son grados en disco y radianes en el cable.** Eso vale para
`orientation_rpy`, y también para `phi` bajo `CYLINDRICAL` y `theta` y `phi` bajo
`SPHERICAL`: nadie razona en radianes mientras escribe una rutina, y todo en ROS
trabaja en radianes, así que la conversión ocurre al leer el archivo.
**`joint_positions` es lo único que va en radianes en disco**: la enseñanza los
escribe y los límites de las juntas se verifican contra ellos; nunca se escriben a
mano.

**La orientación es roll-pitch-yaw, no un cuaternión**: nadie escribe ni revisa un
cuaternión a mano.

**Un paso con `joint_positions` es un punto enseñado**; uno con `position` u
`orientation_rpy` es programado. Ambos tienen el mismo formato: enseñar y
programar solo difieren en qué campos terminan llenos.

**Cualquiera de las dos mitades de una pose puede omitirse** y se toma del punto
anterior cuando `motion_controller` resuelve la rutina a juntas, de modo que el
mismo archivo vuela igual dos veces. Un punto que no dice ni a dónde ir ni cómo
girar se marca como un paso que no va a funcionar.

**Claves que el ejemplo omite.** En un paso de movimiento: `description` es texto
libre; `work_frame` nombra el marco TF contra el que se lee la pose, y vacío
significa `base_link`; `aux_position: {x, y, z}` es el punto por el que pasa un
arco `CIRC`, y un arco no tiene por dónde pasar sin él; `blend_percent` es un
blend como porcentaje (ver [Enseñanza](#teaching-a-session-works-on-a-draft)), que
se toma en lugar de `blend_radius` cuando se dan ambos; `velocity_scaling` y
`acceleration_scaling` fijan la velocidad de ese punto solo, y qué es lo que
vencen está en [Qué fija la velocidad](#what-sets-the-speed). En un paso de
herramienta, `value` es opcional y `wait` es `true` cuando falta. Las demás claves
ausentes toman valores por defecto, así que una rutina escrita a mano puede ser
tan corta como un nombre, un movimiento y una posición. Un movimiento que no es
`PTP`, `LIN` ni `CIRC` se lee como `PTP`.

**`work_zeros:`** declara los ceros de trabajo que la rutina fija cuando se
ejecuta:

```yaml
work_zeros:
  1: {x: 0.35, y: 0.0, z: 0.10}                  # m, in base_link
  2: {x: 0.30, y: -0.15, z: 0.05, yaw: 90}       # angles in degrees
```

El espacio es un número de 1 a `SystemState.WORK_SPACES` (3). `x`, `y` y `z` son
obligatorios; `roll`, `pitch` y `yaw` son opcionales y por defecto toman los ejes
de `base_link`; cualquier otra clave se rechaza. El bloque se lee entero cuando se
lee el archivo, así que un error en él deja el archivo ilegible (se lista como
roto) en lugar de que se fije medio cero mientras la rutina se ejecuta.
`load_routine` devuelve los ceros en `work_zeros`.

`taught_at` lo escribe la enseñanza: está para quien abre el archivo preguntándose
qué antigüedad tiene ese punto en particular, cosa que el `recorded_at` de la
rutina no responde una vez que un punto se ha reenseñado.

**`recorded_at` es cuándo se guardó la rutina por primera vez, con el reloj de
pared**, y es la única fecha que viaja: está en cada `RoutineSummary`, que es de lo
que se componen `/routine_catalogue` y `list_routines`, de modo que una lista de
rutinas puede fecharse sin abrir un archivo. Un archivo que no lleva fecha, uno
escrito en una forma que no es una fecha ISO, o uno fuera del rango que transporta
el cable vuelve como cero y no como hoy: cero es la única forma honesta de decir
que nadie lo anotó.

<a id="signals-and-logic"></a>
### Señales y lógica

Una rutina puede leer y escribir **tópicos ROS 2 declarados en su propio
encabezado** y decidir con **palabras reservadas**. No hay una biblioteca global
de señales: cada rutina nombra dónde escucha y dónde escribe, y BARC no conoce ni
le importa qué nodo está al otro lado.

`routine_manager` lee y verifica la lógica y **compila** los bloques en una lista
plana de pasos con saltos (`if` se convierte en un salto condicional, `while` en
un salto hacia atrás, `call` en un salto con dirección de retorno y los nombres de
la subrutina en una pila). Esa lista es lo que devuelve `LoadRoutine` y lo que
indexa `/playback_state`; `motion_controller` la ejecuta con un contador de
programa y mantiene las señales.

Una rutina tiene lógica cuando su encabezado tiene alguno de `signals:`,
`variables:`, `watch:` o `subroutines:`, o cuando uno de sus pasos es una palabra
suelta, un paso de lógica, un movimiento con guarda (`stop_when`, `capture`) o un
punto calculado. Una rutina así se sirve compilada: la lista plana que se ejecuta,
cada paso de lógica con sus propias palabras en `label` y su profundidad de bloque
en `depth`, las señales en `signal_decls`, las variables en `variable_decls`, las
reacciones de `watch:` en `watch_decls`, lo que está mal en el encabezado en
`header_problems`, y `one_to_one`, que dice si `steps[i]` es el `points[i]` del
archivo.

**Una rutina con lógica se edita en su archivo.** Enseñar en ella (`save_waypoint`
o una sesión `~/teach` que parte de ella) y toda operación de `~/edit_routine`
salvo borrarla y renombrarla (pasos por índice, vaciar, insertar un paso de
herramienta, declarar su herramienta) se rechazan con `'<name>' has logic steps:
edit it in its file (the screen does not edit logic)`, porque una vez que un
bloque se aplana en saltos el índice de un paso no es su lugar en el archivo.
Renombrar y borrar funcionan, y renombrar conserva su encabezado.

```yaml
name: probe_tower
description: touch the tower's plate from several postures
velocity_scaling: 0.1

signals:                       # where this routine listens and writes
  probe:   {sub: /probe/contact, type: std_msgs/msg/Bool}           # field: data
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  front:   {sub: /lidar/front, type: sensor_msgs/msg/LaserScan, field: "ranges[0]"}
  status:  {pub: /cell/status, type: std_msgs/msg/String}
  lamp:    {pub: /cell/lamp, type: std_msgs/msg/Bool}
  fan:     {pub: /cell/fan, type: std_msgs/msg/Float32}             # a duty, 0..1

variables: {count: 0, touched: false}

watch:                         # reactions DURING moves
  - when: not deadman
    do: [pause]
    resume_when: deadman

points:                        # the steps: moves, tool steps, logic steps
  - wait_until: deadman
    timeout: 10
    on_timeout:
      - publish: {status: "nobody holds the dead-man"}
      - end
  - while: deadman and count < 5
    do:
      - name: above_tower
        position: {x: 0.30, y: 0.00, z: 0.20}
      - name: touch
        motion: LIN
        position: {x: 0.30, y: 0.00, z: 0.10}
        velocity_scaling: 0.02
        stop_when: probe       # a guarded move
        capture: hit           # the pose when it fired
      - if: probe
        then:
          - set: {touched: true}
          - publish: {status: "touched", lamp: true}
        else:
          - publish: {status: "no contact"}
      - set: {count: count + 1}
  - publish: {lamp: false}
```

> **Un hombre muerto por software no es una función de seguridad.** Es un tópico
> ROS: puede llegar tarde o no llegar, y el nodo que lo publica puede colgarse. La
> seguridad de la celda es el botón de STOP y el paro de emergencia, que actúan
> sobre una rutina con lógica exactamente igual que sobre una sin ella. El hombre
> muerto de estos ejemplos es una comodidad que programa el operador; escrito como
> arriba (`stale`, `when: not deadman`), una señal perdida se lee como "no
> sostenido" y pausa la rutina, que es lo mejor que puede hacer un tópico y aun así
> no es una garantía.

#### Qué puede y qué no puede hacer la lógica

- **La lógica corre dentro de AUTO, por debajo del paro.** Una rutina con señales
  se reproduce como cualquier otra, y Stop, Pause y el paro de emergencia actúan
  sobre ella exactamente igual que sobre una rutina sin ellas.
- **Ninguna señal arma el brazo, libera un paro ni cambia un modo.** Una rutina
  habla solo a través de los tópicos de su encabezado, además de mover el brazo y
  ejecutar las acciones de su herramienta a través de `motion_controller`; no
  tiene ningún paso que llame a un servicio. Una señal `pub` se rechaza en dos
  lugares:
  - **Al cargar** (`header_problems`), cuando su tipo empieza con
    `barc_interfaces/` o `arm_interfaces/`, cuando su tópico es uno de
    `/estop_button`, `/jog_step`, `/joint_states`, `/robot_description`,
    `/clock`, `/tf`, `/tf_static`, o cuando empieza con `/arm_`, `/ui/` o
    `/barc/` (`FORBIDDEN_PUB_*` en `barc_routine_logic/header.py`).
  - **Cuando la rutina arranca**, contra el grafo de ROS (`signals.py` en
    `motion_controller`), antes de que nada se mueva: un tópico al que se
    suscribe alguno de los nodos propios de BARC (la lista `BARC_NODES`), y un
    tópico ya publicado con otro tipo.
- **`home` es un movimiento, no un cambio de modo**: se planifica a las juntas de
  `home_position` como un punto enseñado, y se detiene por los medios habituales.
- **Un punto calculado se resuelve cuando arranca su segmento, no al cargar.** Un
  punto cuya posición proviene de una expresión, o un `move_by`, solo se conoce
  cuando la rutina llega a él. Un número calculado con una señal desconocida, un
  punto calculado sin solución de cinemática inversa, o una ejecución que no puede
  planificarse hacen fallar la rutina antes de que ese segmento se mueva,
  nombrando el paso. Los puntos que son solo números se resuelven antes del primer
  movimiento.
- **Lo que una rutina publicó permanece publicado.** Cuando termina, falla o se
  detiene, sus suscripciones y publicadores se eliminan, pero una lámpara que
  encendió sigue encendida: el último mensaje es el último mensaje. Una rutina que
  deba dejar una salida apagada la escribe antes de `end`.

#### `signals:`

Una entrada por señal; su clave es el nombre que usan las expresiones. Un nombre
son letras minúsculas, dígitos y `_`, empieza con una letra o `_`, y no es una
palabra reservada. Cualquier otra clave se rechaza.

| Clave | Obligatoria | Significado |
|---|---|---|
| `sub: <topic>` | una de las dos | la rutina **lee** ese tópico |
| `pub: <topic>` | una de las dos | la rutina **escribe** ese tópico |
| `type` | sí | el tipo ROS 2 completo, `pkg/msg/Name` (`std_msgs/msg/Bool`, `sensor_msgs/msg/Range`...): cualquier tipo de mensaje instalado en la máquina que ejecuta `routine_manager` |
| `field` | para tipos que no son `std_msgs` | la ruta al valor dentro del mensaje: nombres unidos por `.`, elementos de arreglo por `[n]` (`range`, `ranges[0]`, `pose.position.z`). Por defecto `data` para los tipos `std_msgs`. Omitido en `geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` y `sensor_msgs/msg/JointState`, la señal es una pose completa (abajo) |
| `stale` | no | segundos, no negativo. Sin mensajes durante este tiempo la señal es **desconocida**. Sin él, el último valor se mantiene para siempre. Solo para `sub`: en un `pub` se rechaza |
| `qos` | no | `reliable` (por defecto) y `best_effort`: profundidad 10. `latched`: reliable y transient-local, profundidad 1, de modo que un suscriptor tardío igual recibe el último mensaje |

El tópico es un nombre absoluto formado por letras, dígitos, `_` y `/` (`/a/b`).

**Qué debe ser el campo.** Tiene que terminar en un escalar: un `bool` se lee como
booleano; cualquier tipo entero o de punto flotante como número; `string` como
cadena. Una lista, un mensaje anidado o un `byte` crudo se rechaza al cargar.
Enteros y flotantes son un solo tipo, *número*, en las expresiones. Un elemento
más allá del final de una lista se lee como desconocido.

**Poses completas.** Una señal de tipo `Pose` o `PoseStamped` sin `field` se lee,
o se escribe, como una variable de pose: `x`, `y`, `z` y `roll`, `pitch`, `yaw`
[grados]. Una de tipo `JointState` lleva las seis juntas, por los nombres de junta
del modelo, en `j1` .. `j6`. Una variable de pose se publica completa en una señal
`pub` así (marco `base_link`, con la marca de tiempo puesta en un `PoseStamped`), o
campo por campo en señales numéricas (`publish: {height: here.z}`).

**Se rechazan al cargar, antes de que el brazo se mueva**, cada una con un motivo
que nombra la señal (`header_problems`): un tipo que no está instalado; un campo
que no existe, o que no es escalar; un tópico `pub` que es propio de BARC
(arriba); un nombre que es palabra reservada, una función, o que además es una
variable; un tópico, `stale` o `qos` mal formados; un `sub` o `pub` ausente o dado
dos veces.

**Escuchar a otros nodos.** Un `sub` puede ser cualquier tópico del sistema,
incluidos los mensajes que un nodo envía a otro (un nodo de visión que le dice a
un clasificador lo que vio): un tópico admite cualquier número de suscriptores, de
modo que la rutina escucha junto al nodo al que iba dirigido y no le quita nada.
Cuando la rutina arranca, `motion_controller` la rechaza si el tópico ya está
publicado con otro tipo, y avisa en el registro, sin rechazar, cuando un
publicador es `best_effort` y la señal no: ese flujo no se escuchará, y el registro
nombra la señal. Haz coincidir la QoS del publicador.

**Escribir en tópicos de otros nodos.** Un `pub` en un tópico que otros nodos ya
publican **inyecta en él**: se permite, con el mismo tipo exigido, y se avisa en el
registro cuando la rutina arranca, ya que esos nodos también recibirán los
mensajes de la rutina.

**Qué se publica.** Un escalar `std_msgs` lleva el valor en `data`. Para cualquier
otro tipo el mensaje se construye con sus valores por defecto y solo se fija
`field` (un `header`, cuando lo hay, recibe la marca de tiempo). Un valor escrito
en un campo entero se redondea.

**Cuándo una señal es desconocida.** Antes de su primer mensaje, y después de
`stale` segundos sin uno. `known(x)` lo pregunta explícitamente. Cómo cuenta un
valor desconocido en una condición está bajo *Valores desconocidos* más abajo.

#### `variables:`

`{name: initial value, ...}`. El valor inicial, un número, `true`/`false` o texto,
fija el tipo y `set` no puede cambiarlo. Las variables parten con esos valores
cuando la rutina arranca, y **una rutina cíclica los reinicia al comienzo de cada
vuelta**: una vuelta no depende de lo que dejó la anterior. Lo que deba sobrevivir
a una vuelta sale por una señal `pub`.

Señales, variables y subrutinas comparten **un solo espacio de nombres**: se
rechazan una señal que además es variable, una subrutina que además es cualquiera
de las dos, y un nombre de `capture` o `read_pose` que ya es una señal o una
variable de otro tipo.

#### Cuando una rutina falla

Una rutina **falla** con `fail: "<why>"`, un `wait_until` que vence sin
`on_timeout`, una expresión que no puede dar un valor (una división por cero, una
función fuera de su dominio, una señal desconocida donde se necesita un valor),
una pose que no puede leerse, un punto calculado o un `move_by` que no puede
alcanzarse ni planificarse, y una subrutina que termina sin valor cuando quien la
llamó espera uno. Un fallo es **un paro en forma de alarma**: `motion_controller`
le pide a `mode_manager` `ALARM_ROUTINE_FAILED` con `SEVERITY_HALT` (el brazo se
detiene, se mantiene la energía) y el detalle nombra la rutina, el paso y el
motivo (`routine 'probe_tower', step 'touch': fail: no contact`). Un fallo no es
un final silencioso: lo ve quien esté en la celda.

`end` no es un fallo: la rutina termina con éxito, sin alarma, y una rutina
cíclica no empieza otra vuelta.

#### Los pasos

Un paso es un **movimiento** (un punto, como arriba), un **paso de herramienta**
(`action:`, como arriba) o un **paso de lógica**. Un paso con `action` es siempre
un paso de herramienta. Un paso de lógica se reconoce por su clave reservada y
debe tener exactamente una, sin claves de pose a su lado; además de sus propias
claves puede llevar `description`. Un paso con dos claves reservadas se rechaza
(`one step does one thing`), y también uno con una clave que el paso no admite.

**Palabras sueltas.** `end`, `home`, `break`, `continue`, `return` y `pause` se
escriben como elementos de lista simples: `- end`. Estas seis son todo lo que se
acepta como palabra suelta; cualquier otro texto donde va un paso se rechaza
(`is not a step`).

| Paso | Claves | Hace |
|---|---|---|
| un punto | como arriba, más `stop_when: <expr>`, `capture: <name>` | un movimiento; un movimiento con guarda con `stop_when`. Cualquier número en él puede ser una expresión (*Puntos calculados*) |
| `move_by: {x, y, z, roll, pitch, yaw}` | `frame: base` (por defecto) / `tool`, `motion` (`LIN` por defecto, o `PTP`), `velocity_scaling`, `acceleration_scaling`, `stop_when`, `capture` | un movimiento **incremental** desde donde está el TCP ahora: las claves dadas, el resto 0 (*Movimientos incrementales*) |
| `read_pose: <name>` | | guarda dónde está el brazo ahora (TCP y juntas) en la variable de pose `<name>` |
| `action:` | `value`, `wait` | un paso de herramienta |
| `wait: <s>` | | queda quieto ese tiempo; un número o una expresión, no negativo |
| `wait_until: <expr>` | `timeout` [s], `on_timeout: [steps]` | queda quieto hasta que sea verdadera. `timeout` es mayor que 0, un número o una expresión; `on_timeout` necesita un `timeout`. Con `timeout` y sin `on_timeout`, la rutina **falla** al vencer el tiempo (*Cuando una rutina falla*) |
| `set: {var: <expr>, ...}` | | asigna variables, en el orden escrito; una señal que lee, o `tcp`, no es asignable |
| `publish: {sig: <expr>, ...}` | | un mensaje en cada señal `pub` nombrada |
| `end` | | termina la rutina, con éxito |
| `fail: "<why>"` | | la termina como fallo; el motivo no es vacío y va a la alarma |
| `home` | | se mueve a las juntas de `home_position`: un movimiento como un punto enseñado; sin cambio de modo |
| `if: <expr>` | `then: [steps]` (obligatorio), `else: [steps]` | una bifurcación. `elif` es un `if` dentro de `else` |
| `while: <expr>` | `do: [steps]` (obligatorio), `max_passes: <n>` | un bucle; la condición se verifica antes de cada pasada. `max_passes` es un número entero desde 1, o una expresión. Al llegar a `max_passes` pasadas el bucle termina como lo haría un `break` y la rutina sigue con el paso posterior, avisándolo en el registro; no es un fallo |
| `break` / `continue` | | salen del `while` más interno / pasan a su siguiente verificación. Se rechazan fuera de un `while` (y fuera del `while` de la misma subrutina) |
| `pause` | | pausa como lo hace el botón Pause; Play reanuda |
| `call: <subroutine>` | `args: {param: <expr>, ...}`, `result: <var>` | ejecuta una subrutina de la rutina (*Subrutinas*) |
| `return` / `return: <expr>` | | sale de la subrutina, con un valor si lo declara. Se rechaza fuera de una subrutina |

**`wait` no es el `wait` del paso de herramienta.** Un paso de herramienta
conserva `wait: true/false` (esperar a que termine la acción); un paso con
`wait:` y **sin** `action` es el paso de lógica y su valor son segundos.

**Los valores en `set`, `publish`, `args` de `call` y `return` siguen el tipo de lo
que escriben.** Para un destino booleano o numérico, una cadena YAML es una
**expresión** (`count + 1`, `not touched`); un número YAML o `true`/`false` es ese
valor, y uno de tipo equivocado se rechaza. Para un destino **cadena**, una cadena
YAML es **texto literal** (`status: "touched"` escribe la palabra *touched*),
porque YAML ya se comió las comillas que una expresión necesitaría; para calcular
texto escribe `{expr: <expression>}` (`status: {expr: seen}`). `fail:` toma texto
literal.

**Cuándo se evalúan las condiciones.** `if`, `while` y `wait_until` se verifican
**entre movimientos**, con el brazo quieto: un paso de lógica corta la secuencia
Pilz exactamente como lo hace un paso de herramienta (ver
[Las rutinas se cortan en sus acciones de herramienta](barc_motion_controller.md#routines-are-cut-by-their-tool-actions)),
de modo que una serie de puntos unidos por blend no puede tener un paso de lógica
en medio. Reaccionar **durante** un movimiento es para lo que sirven `stop_when` y
`watch`. Una pasada de un `while` que ni se mueve ni espera toma al menos **10
ms**, de modo que un bucle que solo calcula no puede acaparar el nodo. Es un piso,
no una temporización: una pasada que se mueve dura lo que dura su movimiento y una
pasada que espera lo que dura su espera. Para esperar algo con el brazo quieto usa
`wait_until`; para esperar algo mientras se mueve, `stop_when` o `watch`.

#### Puntos calculados

**Cualquier número de un punto puede ser una expresión** en lugar de un literal:
`x y z` de `position`, `roll pitch yaw` de `orientation_rpy`, `x y z` de
`aux_position`, `velocity_scaling`, `acceleration_scaling`, `blend_radius`,
`blend_percent`, `dwell_time`; y también `wait`, `timeout` y `max_passes`. Así el
brazo va adonde la rutina calcula, a partir de sus variables, sus señales y lo que
capturó:

```yaml
variables: {row: 0, pitch_mm: 40, x0: 0.25}
points:
  - while: row < 3
    do:
      - name: above_slot
        position: {x: "x0 + row * pitch_mm / 1000", y: 0.10, z: 0.20}
      - set: {row: row + 1}
  - name: back_to_contact
    at: hit                    # a whole pose variable (read_pose / capture)
    motion: LIN
```

- Un número YAML es un literal, una cadena YAML es una expresión (ambos tipos
  pueden mezclarse en un punto). Toda expresión aquí debe ser un número.
- **`at: <pose>`** envía el punto a una variable de pose completa (posición y
  orientación), en lugar de `position` y `orientation_rpy`; `at: hit` vuelve a
  donde tocó un movimiento con guarda. Se rechaza junto a `position`,
  `orientation_rpy`, `joint_positions`, `work_frame` o `coordinates`.
- Un punto calculado es cartesiano, y sus valores de junta nunca son expresiones.
- **Se calcula cuando arranca el segmento**, con los valores de ese momento. Un
  segmento es la serie de puntos entre dos pasos de lógica o de herramienta, así
  que sus variables no pueden cambiar mientras se planifica y se vuela.
- **Unidades como en todo el archivo**: metros y grados. `x: "5 + 7"` son doce
  **metros**; los milímetros se escriben `/ 1000` o con una variable.
- **Una señal desconocida en un número calculado hace fallar la rutina** antes de
  que ese segmento se mueva, nombrando la señal: no hay un falso al que recurrir
  para una coordenada. Protégela antes con `wait_until: known(tx)`.

#### Movimientos incrementales

`move_by` se mueve **desde donde está el TCP ahora** las cantidades dadas:

```yaml
watch:
  - when: probe
    do:
      - move_by: {z: 0.005}    # touched: go up 5 mm
      - read_pose: here
      - publish: {status: {expr: "'touched at z=' + str(here.z * 1000, 1) + ' mm'"},
                  last_touch: here}   # last_touch: a pub signal of type PoseStamped
```

| Clave | Significado |
|---|---|
| `x` `y` `z` | [m], se admiten expresiones; las omitidas son 0. Se requiere al menos una clave |
| `roll` `pitch` `yaw` | [deg], una rotación del TCP sobre su propio punto |
| `frame` | `base` (por defecto): a lo largo de los ejes de `base_link`; `tool`: a lo largo de los propios del TCP (`z: 0.01` en `tool` avanza a lo largo de la herramienta) |
| `motion` | `LIN` (por defecto: un incremento se entiende recto) o `PTP` |
| `velocity_scaling`, `acceleration_scaling` | mayor que 0 hasta 1, se admiten expresiones |
| `stop_when`, `capture` | como en un punto |

"Ahora" es donde **está** el brazo cuando arranca el paso: un `move_by` es un
segmento propio, nada se une a él por blend.

#### Leer la pose: `tcp` y `read_pose`

- **`tcp`** siempre está disponible, de solo lectura: dónde está el brazo en el
  instante en que se evalúa la expresión (`tcp.z`, `tcp.j3`): el TCP en
  `base_link` según TF, y las posiciones de las juntas. En un `watch` o un
  `stop_when` ese instante es durante el movimiento.
- **`read_pose: <name>`** congela eso en una variable, para decidir más tarde o
  para publicar. La variable es desconocida hasta que el paso se ejecuta.

Una pose (de `tcp`, `read_pose` o `capture`) tiene estos campos:

| Campo | Valor |
|---|---|
| `.x` `.y` `.z` | la posición del TCP [m], en `base_link` |
| `.roll` `.pitch` `.yaw` | la orientación del TCP [deg] |
| `.j1` ... `.j6` | las posiciones de las juntas [rad] |
| `.stamp` | cuándo se leyó [s] |
| `.hit` | solo en capturas: si la condición se disparó |

#### Subrutinas

**Funciones de la rutina**: un bloque de pasos con nombre, parámetros y, si se
quiere, un valor que devuelve. Se declaran en el encabezado y se usan con `call`:

```yaml
subroutines:
  touch_at:                    # touch the plate above (x, y), give back z
    params: {x: 0.0, y: 0.0}   # the defaults fix the type
    returns: number            # optional: number | boolean | string | pose
    steps:
      - name: above
        position: {x: x, y: y, z: 0.20}
      - move_by: {z: -0.15}
        velocity_scaling: 0.02
        stop_when: probe
        capture: hit
      - if: not hit.hit
        then: [{fail: "no contact"}]
      - move_by: {z: 0.005}
      - return: hit.z

points:
  - call: touch_at
    args: {x: 0.30, y: 0.00}
    result: z1
  - call: touch_at
    args: {x: 0.30, y: 0.05}
    result: z2
  - publish: {tilt_mm: "(z2 - z1) * 1000"}
```

Una subrutina admite las claves `params`, `locals`, `returns`, `steps`
(obligatoria) y `description`.

- **Nombres.** Dentro de una subrutina un nombre es primero un parámetro o un local
  (`locals: {name: initial}`; el valor inicial fija el tipo), luego una variable o
  señal de la rutina. Los parámetros y locales parten de cero en cada llamada;
  `set` sobre una variable de la rutina escribe la de la rutina.
- **`args`** omitidos toman el valor por defecto del parámetro; un argumento que no
  es un parámetro, o de otro tipo, se rechaza al cargar. `result:` necesita
  `returns`, y su variable debe ser una variable de la rutina de ese tipo.
- Una subrutina puede llamar a otras; **la recursión se rechaza** al cargar
  (directa o a través de otra), de modo que una llamada nunca puede anidarse sin
  fin.
- Puede contener cualquier paso: movimientos, pasos de herramienta, lógica,
  `wait_until`. `end` y `fail` terminan la rutina entera, no solo la subrutina.

#### `watch:` — reaccionar durante un movimiento

Una lista de reacciones armadas durante toda la ejecución, verificadas en cada
mensaje de las señales de la rutina y cada 20 ms (de modo que una condición sobre
`tcp`, `time()` o una variable también se dispara), desde el inicio de la rutina.
Los pasos de un watch no son cortados por los pasos de otro: se ejecuta uno a la
vez, y un watch cuyos pasos empezarían mientras corren los de otro se deja pasar
(su flanco se gasta). Un paso de herramienta no es cortado por un watch; un `wait`
o un `wait_until` sí.

| Clave | Significado |
|---|---|
| `when: <expr>` | la condición (obligatoria). Se dispara en su **flanco de subida**; al inicio el valor previo se toma como falso, de modo que una condición ya verdadera cuando la rutina arranca se dispara de inmediato |
| `do: [pause]` | pausa la rutina, como lo hace el botón Pause; Play reanuda, o `resume_when` |
| `do: [stop]` | detiene la rutina, como lo hace el botón Stop |
| `do: [steps...]` | detiene el movimiento y ejecuta esos pasos. **La meta interrumpida se descarta**: la rutina sigue con el paso posterior al interrumpido |
| `then: resume` | solo con `do: [steps...]`: después de los pasos, volver al paso interrumpido antes de seguir |
| `resume_when: <expr>` | solo con `pause`: reanuda por sí sola cuando se vuelve verdadera |
| `description` | texto libre |

El hombre muerto es el programa propio del operador: `when: not deadman`, `do:
[pause]`, `resume_when: deadman`; o `do: [stop]`; o cualquier otra cosa.

#### Movimientos con guarda y `capture`

`stop_when: <expr>` en un punto o en un `move_by` vigila la expresión **solo
durante ese movimiento**. Cuando se vuelve verdadera, el movimiento se detiene
ahora (la retención que envía el botón Stop) y la rutina sigue con el paso
siguiente. Un punto con `stop_when` es un segmento propio: nada se une a él por
blend ni sale de él.

`capture: <name>`, que necesita un `stop_when` a su lado, registra en la variable
de pose `<name>` dónde estaba el brazo cuando se disparó la condición: el instante
en que el mensaje que la disparó **llegó** a `motion_controller`, con las
posiciones de las juntas tomadas de un breve historial de `/joint_states` en ese
instante (la marca de tiempo propia de un mensaje puede venir de otro reloj), y la
pose calculada a partir de ellas. La variable tiene los campos de cualquier pose
(*Leer la pose*) más `<name>.hit`: `true` si la condición se disparó, `false` si el
punto se alcanzó sin ella (y entonces la pose es donde llegó). La captura también
se publica en `/routine_capture` (`barc_interfaces/RoutineCapture`) para las
herramientas que registran.

#### Interrumpir un movimiento con una señal

Un movimiento **en curso** puede cortarse con una señal, de tres maneras, todas
las cuales detienen el movimiento:

```yaml
points:
  # 1. stop this move when the signal comes, then decide
  - name: to_conveyor
    position: {x: 0.40, y: -0.20, z: 0.15}
    stop_when: part_ahead
    capture: where
  - if: where.hit              # stopped early: go somewhere else instead
    then:
      - name: to_reject
        position: {x: 0.20, y: 0.30, z: 0.15}

watch:
  # 2. for the whole routine: on this signal leave the current move
  #    and run these steps, then go on after the interrupted step
  - when: new_target
    do:
      - name: to_new_target
        position: {x: tx, y: ty, z: 0.20}   # tx, ty: number signals
  # 3. stop or pause the routine
  - when: door_open
    do: [stop]
```

La rutina nunca envía una meta nueva a un movimiento mientras vuela: el
movimiento se detiene, y el siguiente se planifica desde donde quedó el brazo.
Eso mantiene un cambio de meta dentro de lo que verifica el planificador.

#### Expresiones

Un pequeño lenguaje de expresiones, analizado y verificado en cuanto a tipos **al
cargar**. **No es Python** y nada de él se pasa a `eval`: una expresión puede leer
señales, variables, poses y el tiempo y calcular un valor, y nada más.

```
expr        := or_expr
or_expr     := and_expr ( "or" and_expr )*
and_expr    := not_expr ( "and" not_expr )*
not_expr    := "not" not_expr | comparison
comparison  := sum ( ( "==" | "!=" | "<" | "<=" | ">" | ">=" ) sum )?
sum         := product ( ( "+" | "-" ) product )*
product     := unary ( ( "*" | "/" | "%" ) unary )*
unary       := "-" unary | primary
primary     := NUMBER | STRING | "true" | "false" | "pi"
             | NAME ( "." NAME )?            # a signal, a variable, a pose's field
             | FUNC "(" ( expr ( "," expr )* )? ")"
             | "(" expr ")"
NUMBER      := digits [ "." [ digits ] ] [ ( "e" | "E" ) [ "+" | "-" ] digits ]
             | "." digits [ ( "e" | "E" ) [ "+" | "-" ] digits ]
STRING      := '"' chars '"' | "'" chars "'"   # \" \' \\ escape
NAME        := [a-z_][a-z0-9_]*               # not a reserved word
FUNC        := known | abs | min | max | clamp | round | floor | ceil
             | sqrt | pow | sin | cos | tan | asin | acos | atan2
             | hypot | deg | rad | str | contains | startswith | time
```

`pi` es una constante (3.14159...).

Precedencia, de menor a mayor: `or`, `and`, `not`, comparaciones, `+ -`, `* / %`,
`-` unario. Las comparaciones **no** se encadenan: `0 < x < 1` se rechaza, escribe
`0 < x and x < 1`. `and` y `or` hacen cortocircuito.

**Tipos.** Cuatro: *booleano*, *número*, *cadena* y *pose* (de `tcp`, `read_pose`
o `capture`; se lee por sus campos, nunca se compara entera). Toda expresión tiene
uno, conocido al cargar, y un desajuste se rechaza con el paso y la expresión:

| Operador / función | Toma | Da |
|---|---|---|
| `and` `or` `not` | booleanos | booleano |
| `==` `!=` | dos del mismo tipo, no poses | booleano |
| `<` `<=` `>` `>=` | dos números | booleano |
| `+` `-` `*` `/`, `-` unario | números | número |
| `%` | números | número: el resto, con el signo del divisor (`count % 3 == 0`: cada tercera pasada) |
| `+` | dos cadenas | cadena: unidas |
| `known(sig)` | el nombre de una señal `sub` | booleano |
| `abs(n)` `floor(n)` `ceil(n)` `sqrt(n)` | número | número |
| `round(n)` `round(n, d)` | número, decimales | número; las mitades se redondean alejándose de cero |
| `min(a, b, ...)` `max(a, b, ...)` | dos o más números | número |
| `clamp(n, lo, hi)` | números | número, mantenido entre `lo` y `hi` |
| `pow(a, b)` `hypot(a, b)` | números | número: `a` elevado a `b`; la raíz cuadrada de `a² + b²` |
| `sin(a)` `cos(a)` `tan(a)` | un ángulo **en grados** | número |
| `asin(n)` `acos(n)` `atan2(y, x)` | números | un ángulo **en grados** |
| `deg(r)` `rad(d)` | número | de radianes a grados / de grados a radianes (los valores de junta son radianes) |
| `str(n)` `str(n, d)` `str(b)` | número (con `d` decimales) o booleano | cadena, para mensajes |
| `contains(s, "text")` `startswith(s, "text")` | dos cadenas | booleano |
| `time()` | | número: segundos desde que arrancó la rutina (un temporizador: `set: {t0: time()}`, luego `time() - t0 > 5`) |

**Los ángulos son grados**, como en todo lugar donde una persona los escribe en
este archivo (`orientation_rpy`, `roll`/`pitch`/`yaw` de `move_by`); solo los
valores de junta (`.j1` ... `.j6`) son radianes, y `deg` y `rad` pasan de unos a
otros.

No hay veracidad implícita: un número no es una condición (`fan > 0`, no `fan`), y
`+` no mezcla tipos (`"z=" + str(z)`, no `"z=" + z`). Las condiciones (`if`,
`while`, `wait_until`, `when`, `resume_when`, `stop_when`) deben ser booleanas.
Dividir por cero hace fallar la rutina, nombrando el paso, y lo mismo una función
fuera de su dominio (`sqrt(-1)`, `asin(2)`). `==` entre números es exacto: compara
un valor medido con un margen (`abs(z - 0.1) < 0.001`).

**Valores desconocidos.** Una señal desconocida (sin mensaje todavía, o vencida)
hace **falsa la comparación o referencia booleana en la que aparece**, justo donde
aparece:

| Expresión, con `deadman` y `front` desconocidos | Valor |
|---|---|
| `deadman` | falso |
| `not deadman` | **verdadero** |
| `front < 0.5` | falso |
| `not (front < 0.5)` | verdadero |
| `known(deadman)` | falso |

Así, un hombre muerto perdido se lee como **soltado**, tanto en `if: deadman` como
en `when: not deadman`. Fíjate en la segunda línea: es la razón por la que la
regla actúa donde está el valor desconocido y no sobre la expresión completa, lo
que haría falso también a `not deadman` y nunca dispararía el watch. Quien
necesite distinguir "apagado" de "perdido" escribe `known(x)`. Un número
desconocido dentro de una aritmética sigue desconocido hasta que llega a una
comparación o a una condición, y un desconocido que llega a un valor que la
rutina necesita (para publicar, para fijar, una coordenada) hace fallar la
rutina.

**Escribir expresiones en YAML.** Una expresión es una cadena YAML. Sin comillas
está bien en la mayoría de los casos (`while: deadman and count < 5`); ponle
comillas cuando empiece con una comilla, un `-` seguido de un espacio, `[`, `{`,
`!`, `*`, `&`, `?`, `|`, `>` o `%`, o contenga `: ` o ` #` (`if: 'seen == "banana
amarilla"'` es seguro, y también la forma sin comillas, que YAML lee igual). Un
`true`, `false` o número YAML donde se espera una expresión se toma como ese
literal.

**Palabras reservadas**, que ninguna señal, variable, captura, pose o subrutina
puede llamarse: `if then else elif while do max_passes break continue wait
wait_until timeout on_timeout set publish home end fail pause call args result
return subroutines params locals returns move_by frame read_pose at tcp watch when
resume_when stop_when capture and or not true false pi expr signals variables`, y
los nombres de las funciones.

<a id="what-sets-the-speed"></a>
## Qué fija la velocidad

Cuatro lugares pueden nombrar un factor de scaling, probados en este orden:

| Dónde | Quién lo llena | Gana cuando |
|-------|--------------|-----------|
| el `velocity_scaling` / `acceleration_scaling` propio del punto | el YAML a mano, u `OP_UPDATE_POINT` | no es 0 |
| la meta de `ExecuteRoutine` | `input_router`, a partir del cuarto campo (velocidad) y el quinto (aceleración) del argumento de la rutina: nombre, bucle, índice de inicio, velocidad, aceleración | el del punto es 0 |
| el `velocity_scaling` / `acceleration_scaling` propio de la rutina, las claves en la parte superior del archivo | el YAML a mano | los dos anteriores son 0 |
| `default_velocity_scaling` / `default_acceleration_scaling` de `motion_controller`, ambos 0.2 | los parámetros propios del nodo | los otros tres son 0 |

Las claves de la rutina llegan a `motion_controller` en el `summary` de
`LoadRoutine`, el mismo `RoutineSummary` que llevan `list_routines` y
`/routine_catalogue`. La elección se hace allí en dos lugares: las tres fuentes de
alcance de toda la rutina se funden en una sola velocidad cuando la rutina arranca
(`_execute_routine`), y la propia de cada punto vence a esa cuando se planifica su
movimiento (`_plan_run`).

La enseñanza escribe cada punto con `velocity_scaling: 0.0`, y una rutina creada
por enseñanza recibe 0.0 también arriba, de modo que una rutina recién enseñada
corre a 0.2 hasta que se edita el archivo o se escribe el campo de velocidad.

<a id="validation"></a>
## Validación

**Lo que `load_routine` verifica, por paso** (lo que la aritmética y la ficha de
herramienta pueden resolver), salvo que la solicitud fije `skip_limit_check`:

- **Valores de junta** (`joint_positions`): su cantidad es la del modelo, y cada
  uno está dentro de los límites de su junta (`joint_limits_lower`,
  `joint_limits_upper`).
- **Un punto programado**: dice adónde ir o cómo girar, y una posición programada
  no está escrita en un sistema de coordenadas congelado (`CYLINDRICAL`,
  `SPHERICAL`), que `motion_controller` rechazaría cuando la rutina arranca.
- **Un paso de herramienta**, contra la ficha de la herramienta **propia** de la
  rutina, esté montada o no: una rutina para ninguna herramienta no tiene sobre qué
  ejecutar una acción; la acción debe ser una que la ficha enumere; y su `value`
  debe ser un número, debe estar ausente o ser 0 para una acción que no toma
  ninguno, debe darse para una acción con argumento y sin valor por defecto, y
  debe estar dentro del rango del argumento. Una rutina cuya herramienta no está
  declarada, o cuya herramienta no está en la biblioteca o tiene errores en su
  ficha, no recibe verificación de pasos de herramienta.

Una rutina se enseña contra el modelo del día, y cuando el modelo cambia nada en
disco lo registra: un límite de junta apretado en tres grados deja una rutina que
parece bien y se atasca a medio camino, meses después, sin motivo visible.
Verificar al cargar convierte eso en una fila marcada.

La rutina igual se carga para poder repararla: `success` es verdadero, el mensaje
es `'<name>' loaded with N step(s) that will not work`, y los pasos ofensores
están en `invalid_indices`, cada uno con un motivo que nombra el punto en
`invalid_reasons` (el ángulo y sus límites, o `'aprox': CYLINDRICAL coordinates
are not supported`). La pestaña Rutinas pinta esas filas de rojo antes de que
alguien presione play. Los motivos nombran el **punto, no un número de línea**: un
nombre sobrevive a la edición del archivo y puede buscarse, un número de línea
queda obsoleto con el primer comentario. Para una rutina con lógica, la misma
lista contiene además los pasos que el compilador rechazó, y `header_problems`
contiene lo que está mal en el encabezado.

`motion_controller` se niega a ejecutar una rutina que tenga un `tool_problem`,
una entrada en `header_problems` o un paso inválido, y dice por qué.

**Un archivo que no se lee se lista, no se descarta.** Basta un dos puntos de más
en una descripción escrita a mano para romper el YAML, y una rutina que desaparece
de la lista se lee como una rutina perdida. Así que permanece en el catálogo con
cuerpo vacío y `problem` en su `RoutineSummary`, diciendo qué está mal y en qué
línea (`mapping values are not allowed here at line 10`); `load_routine` la
rechaza con `'<name>' cannot be read: <the same words>`. Lo mismo vale para un
archivo que es YAML pero no contiene claves, o cuyo `work_zeros:` está mal.
Corrige el archivo y el siguiente barrido lo vuelve a leer.

**Qué nunca escribe sobre un archivo roto.** `save_waypoint`, toda operación de
`~/edit_routine` (borrar incluido), una sesión `~/teach` iniciada desde él,
terminar una sesión de enseñanza bajo su nombre (`overwrite` o no), y el
renombrado de otra rutina a su nombre se rechazan, porque el archivo en disco es
la única copia de lo que contenía.

**Dos cosas que deliberadamente no verifica.** Si una pose *programada* es
alcanzable necesita la cinemática, que este nodo no tiene; `motion_controller` las
resuelve antes de empezar y las informa de la misma manera. Y si la herramienta
del brazo es la herramienta de la rutina no se juzga aquí contra los pasos: es el
`tool_problem` del resumen (siguiente sección).

<a id="the-tool-a-routine-is-for"></a>
## La herramienta para la que es una rutina

Una rutina son distancias hechas para una herramienta, y con otra en el brazo esas
mismas distancias ponen a esa otra en un lugar que nadie verificó: una herramienta
más larga contra la mesa. Por eso cada rutina nombra su herramienta, y **solo se
ejecuta con esa herramienta montada**. Sus pasos de herramienta son las acciones
de esa herramienta, verificadas contra esa ficha como las llamadas de un programa
se verifican contra la biblioteca que importa.

En disco es `tool: <sheet name>`, o `tool: none` para una rutina hecha sin
herramienta en el brazo. Un archivo sin clave `tool` no dice su herramienta: está
*sin declarar*. El resumen lleva `tool`, `tool_declared` y `tool_problem`. Nada
verifica que la herramienta en el brazo sea la montada en BARC: distinguir
herramientas por hardware es un proyecto aparte, y BARC toma la palabra del
operador, dada cuando se monta la herramienta.

**`tool_problem`** está vacío cuando la rutina puede ejecutarse, y si no, dice por
qué no, en inglés:

- la herramienta está sin declarar (`declare it in the Routines tab`);
- su herramienta no está en la biblioteca de herramientas (solo una vez que se ha
  oído `/tool_library`);
- la rutina es para ninguna herramienta y hay una montada, para una herramienta y
  no hay ninguna montada, o para una herramienta y hay otra montada.

Hasta que `tool_manager` haya publicado `/tool_state`, nada se juzga contra una
herramienta que nadie ha visto. `motion_controller` rechaza una rutina cuyo
`tool_problem` no está vacío.

**Enseñar toma la herramienta montada cuando la sesión comienza.** Una rutina
nueva, y una rutina nueva de `~/save_waypoint`, son para la herramienta montada
ahora (ninguna cuando no se ha informado de ninguna herramienta). Una copia
conserva la herramienta de su rutina. Enseñar en una rutina existente se rechaza
cuando está sin declarar (`does not say its tool: declare it in the Routines tab
first`) o es para otra herramienta que la montada (`fit it to teach this
routine`).

**Declarar la herramienta de una rutina sin declarar** es `OP_DECLARE_TOOL` de
`~/edit_routine`: `new_name` es la herramienta, y vacío o `none` significa sin
herramienta. Funciona una vez: una rutina que ya dice su herramienta se rechaza
(haz una copia para usarla con otra herramienta). La herramienta debe estar en la
biblioteca con una ficha sin errores. Los puntos enseñados no necesitan nada, ya
que los valores de junta son la misma postura sea lo que sea que esté atornillado.
Toda pose programada se traslada desde la brida al TCP de la herramienta, de modo
que el brazo hace exactamente el movimiento que hacía antes: `p' = p + R t` y `R'
= R Rt` (`tool_ref.py`). Un paso que omite su orientación toma la del anterior, que
tiene que ser una pose programada; cuando es un punto enseñado, o un punto está
escrito en coordenadas esféricas, la declaración se rechaza y dice qué paso
completar. El archivo tal como estaba se conserva a su lado con `.bak` añadido a
su nombre, reemplazando un `.bak` anterior.

<a id="teaching-a-session-works-on-a-draft"></a>
## Enseñanza: una sesión trabaja sobre un borrador

Una sesión de enseñanza no escribe en una rutina. `~/teach` abre un **borrador**,
vacío o una copia de una rutina de la biblioteca, y lo que se enseña va en él. Se
convierte en una rutina cuando la sesión se **termina**, que es cuando se dan su
nombre y su carpeta (la de la biblioteca por defecto, cualquier otra si se
nombra); **descartado**, se borra, y la rutina de la que se copió queda como
estaba. Así una sesión siempre puede tirarse entera, y enseñar sobre una rutina
nunca la deja reescrita a medias.

- **El borrador es un archivo**, `teach_draft.yaml` junto a la carpeta por defecto
  de la biblioteca (`draft_file` lo mueve), escrito atómicamente en cada cambio
  como cualquier rutina. No está en la biblioteca, de modo que no está en ningún
  catálogo y no se mueve cuando la biblioteca se apunta a otro lugar. Lleva,
  además de la rutina, de dónde vino (`origin`) y dónde estaba el cursor
  (`cursor`).
- **Una sesión interrumpida lo deja ahí.** Sin sesión abierta y con un borrador en
  disco, `/teach_state` dice `pending`: `OP_START` se rechaza (`an unfinished
  draft was left: resume it or discard it`) hasta que se reanuda (`OP_RESUME`) o se
  descarta (`OP_DISCARD`).
- **Una sesión parte de una rutina o de un archivo.** `OP_START` con un nombre
  copia esa rutina de la biblioteca; con una ruta a un archivo `.yaml` (un nombre
  con separador de ruta, o que termina en `.yaml`) copia ese archivo, esté donde
  esté, y al terminar propone su carpeta: la biblioteca es donde van las rutinas
  por defecto, no el único lugar donde puede haber una. La copia lleva la
  descripción, la herramienta, los dos scalings y los pasos. **No** lleva
  `work_zeros:`, de modo que una rutina terminada a partir de una copia se escribe
  sin ellos; una rutina con lógica no puede copiarse (ver arriba).
- **El cursor es de la sesión.** Un punto o un paso de herramienta entra **después**
  de él y se convierte en el cursor; reenseñar, borrar y mover actúan sobre el paso
  que está bajo él. Una sesión nueva sobre una rutina parte con el cursor en su
  último paso. Borrar deja el cursor en el paso anterior, de modo que el siguiente
  punto enseñado cae donde estaba el borrado. El cursor se detiene en los
  extremos.
- **Enseñar un punto** (`OP_SAVE_POINT`) lee `/joint_states` y guarda el punto
  como `PTP` con valores de junta; el nombre es el dado o el siguiente `pN` libre.
  Un nombre ya presente en el borrador se rechaza. **Reenseñar** (`OP_RETEACH`)
  reemplaza dónde está el paso bajo el cursor, desde el brazo; su nombre, lugar y
  temporización permanecen, y un punto programado pasa a ser uno enseñado. Un
  **paso de herramienta** (`OP_TOOL_STEP`) es una acción con un valor opcional,
  con `wait: true`.
- **Los puntos se numeran por lugar.** `p1` es el primer punto y `pN` el último,
  sea lo que sea que se haya insertado, movido o borrado entremedio: los números
  se ponen en orden cada vez que se guarda el borrador. Solo se renumeran los
  nombres de la forma `p` y un número; un punto que alguien nombró de otro modo
  conserva su nombre y cuenta por su lugar.
- **Qué es un punto** (`OP_UPDATE`, sobre el paso bajo el cursor): su nombre,
  descripción, PTP o LIN, radio de blend, velocity scaling (mantenido entre 0 y 1)
  y espera. Dónde está no viene de ahí: eso se reenseña, desde el brazo. CIRC se
  rechaza, ya que nada aquí enseña el punto de paso del arco.
- **Empalmar es unir puntos** (`OP_BLEND`). Una serie de puntos consecutivos, tres
  o más, se convierte en un movimiento: el brazo alcanza exactamente el primero y
  el último y pasa cerca de los intermedios sin detenerse. Se escribe como un blend
  en los puntos intermedios y cero en los dos extremos, ya sea `blend_radius` en
  metros o `blend_percent`, un porcentaje del camino hasta el punto vecino más
  cercano, que `motion_controller` convierte en un radio cuando la rutina se
  ejecuta; el porcentaje gana cuando se dan ambos. **45 % es el máximo seguro**
  (`RoutineStep.BLEND_MAX_PERCENT`): si se pide más, se fija 45 y el registro lo
  dice. Se rechazan: un paso de herramienta en el rango (el brazo se detiene por
  él), menos de tres puntos, un punto que espera (una espera) en el medio. Un radio
  y un porcentaje de 0 dividen el rango, y cada punto vuelve a alcanzarse
  exactamente. A un punto unido no se le puede dar una espera con `OP_UPDATE`.
- **`load_routine` sirve el borrador** bajo el nombre `_draft`, de modo que ir a
  uno de sus puntos es ir a un punto enseñado.
- **Terminar** (`OP_FINISH`) rechaza un nombre que no es un nombre de rutina
  válido, un borrador vacío (descártalo) y un nombre que ya está en la carpeta,
  salvo que `overwrite` esté fijado o sea la rutina de la que partió la sesión, en
  la misma carpeta. Sella `recorded_at` y devuelve el archivo escrito en `path`.
  Cuando se escribe en la carpeta de la biblioteca, la biblioteca se vuelve a
  escanear y el catálogo se refresca.

`/teach_state` (`TeachState`, con latch) se publica después de cada llamada,
rechazada o no: si hay una sesión abierta, si quedó un borrador, el origen, el
cursor, la descripción del borrador y sus pasos. El mando y la pantalla actúan
sobre la misma sesión porque vive aquí y no en ninguno de los dos.

## Enseñar un punto

`~/save_waypoint` lee `/joint_states` por sí mismo y rechaza con `cannot teach:` y
el motivo cuando aún no ha llegado ninguna lectura, cuando la lectura es más
antigua que `joint_state_timeout`, o cuando falta una junta. Enseñar significa
"guardar exactamente dónde está", así que una lectura vencida es peor que ninguna:
guardaría una posición que el brazo dejó hace segundos.

Agrega el punto en `insert_index`, al final cuando eso queda más allá del final
(`0xFFFFFFFF` agrega al final); una rutina que no existe se crea, para la
herramienta montada. Reenseñar un punto que ya está **conserva su lugar en la
rutina y sus scalings y espera**: el operador está corrigiendo dónde está, no para
qué sirve. La descripción es la de la solicitud y el blend vuelve a 0.

`OP_UPDATE_POINT` de `~/edit_routine` cambia la espera, los dos scalings, el radio
de blend y el tipo de movimiento, pero nunca los valores de junta: las posiciones
se reenseñan desde el brazo en lugar de confiar en un llamador que puede tener
números vencidos.

## Editar una rutina

Todo cambio se escribe a disco antes de que salga la respuesta, así que un éxito
significa que el archivo ya lo contiene; la respuesta lleva el resumen de la
rutina después de la edición. Los puntos se direccionan por nombre, y solo los
pasos de movimiento tienen nombre, así que un paso de herramienta se direcciona
por su lugar. `new_index` se limita a los extremos de la rutina. Renombrar una
rutina escribe el archivo nuevo y luego elimina el antiguo, y se rechaza cuando el
nombre nuevo es inválido o ya es una rutina o un archivo roto. Borrar una rutina
elimina su archivo y registra una advertencia. Vaciar conserva la rutina y quita
sus puntos. Insertar un paso de herramienta no verifica la acción contra ninguna
herramienta: la verificación ocurre cuando se carga la rutina.

<a id="one-callback-at-a-time-on-the-library"></a>
## Un callback a la vez sobre la biblioteca

Todos los servicios, el barrido de 2 s de la carpeta, `/tool_library` y
`/tool_state` leen y reescriben el mismo diccionario de rutinas, y el barrido lo
vacía y lo vuelve a llenar cada vez que aparece o desaparece un archivo. En
paralelo, un servicio podría recorrer ese diccionario mientras el barrido lo
vaciaba, o responder "no routine named" para una rutina que solo se estaba
recargando. Por eso comparten **un grupo de callbacks mutuamente excluyente**,
junto con el latido, y `/joint_states` tiene uno propio, de modo que un punto
enseñado justo después de un movimiento lee dónde está el brazo ahora. El nodo
corre sobre un ejecutor multihilo.

**El latido está en el grupo de la biblioteca a propósito.** Late solo mientras se
atiende la biblioteca: una llamada que nunca terminara lo silenciaría, y
`system_watchdog`, que vigila a `routine_manager` como nodo central, levantaría
`stopped responding: routine_manager` en lugar de que la falla quedara invisible.

## Si vas a extender esto

**Para agregar un campo a un paso**: extiende `RoutineStep.msg` o `Waypoint.msg`,
luego manéjalo en `_to_msg` (YAML a mensaje, en `conversions.py`) y en lo que
escribe la enseñanza (`_srv_save` en `editing.py`, las operaciones de `~/teach` en
`teaching.py`). Los archivos antiguos siguen siendo legibles: las claves ausentes
toman valores por defecto.

**Para agregar una operación de edición**: agrega la constante a `EditRoutine.srv`
y una rama en `_srv_edit` o `_edit_point` (`editing.py`). Las operaciones a nivel
de rutina escriben y retornan; las de nivel de punto retornan y dejan que
`_srv_edit` escriba una vez.

**Para leer rutinas desde un nodo nuevo**: llama a `~/load_routine` en lugar de
leer el YAML. El servicio aplica la validación y la compilación de la lógica;
analizar tú mismo el archivo se saltaría ambas.

**No** ejecutes nada desde aquí, y no hagas que este nodo sepa qué se está
ejecutando. No poder mover el brazo es lo que hace seguro editar una rutina en
cualquier momento.
