> English version: [../../en/packages/barc_gamepad_driver.md](../../en/packages/barc_gamepad_driver.md)

# barc_gamepad_driver

**El mando, y nada más.** Qué eje es cuál, qué hace cada botón en cada estado,
cuándo está armado el mando, y cuánto tiene que empujar un pulgar antes de que
el brazo se mueva. Nada más en el sistema sabe nada de eso.

**No tiene autoridad y no puede mover el brazo.** Lee `/system_state` como todo
otro nodo y pide: sus botones van al servicio `~/ui_action` de `input_router`,
sus palancas salen como pasos de jog en un tópico propio. `mode_manager`
autoriza y `motion_controller` ejecuta. El nodo no llama a ningún otro nodo que
no sea `input_router`. Para el sistema completo ver
[`architecture.md`](../barc/architecture.md).

## Por qué es un nodo aparte

El mando es un periférico, como la GUI, y no tiene ningún privilegio que la GUI
no tenga. Ambos piden por la misma puerta: todo lo que hace este nodo lo hace
a través de `~/ui_action` de `input_router` y de un tópico de jog. Si algo de
aquí no pudiera expresarse así, sería un hueco en el vocabulario de acciones,
no una razón para saltárselo.

Es dueño **del dispositivo**: los índices, la zona muerta, el temporizador de
armado, los perfiles, y el espacio de jog y la velocidad en que trabajan las
palancas. Estas dos últimas son propiedades de cómo se está usando este mando,
no del brazo: una GUI que hace jog al mismo tiempo tiene las suyas.

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_gamepad_driver/` y el
módulo de Python es `barc_gamepad_driver/` dentro de ella. La clase del nodo
`GamepadDriver` se arma con clases parciales (mixins), una por responsabilidad,
que comparten el estado de un solo objeto. Cada una enumera en la docstring de
su módulo los atributos del nodo que lee y escribe.

| Archivo | Responsabilidad |
|---------|-----------------|
| `gamepad_driver_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne los mixins, su cableado (`__init__`: cada parámetro, publicador, suscripción, cliente y temporizador) y `main`. |
| `controls.py` | Los ejes y botones por nombre (`AXIS_*`, `BUTTONS`), tomados del orden canónico de `layouts.py`. Puro. |
| `layouts.py` | Qué mando está conectado y dónde está cada uno de sus controles en `/joy`: el orden canónico, una tabla por mando (`LAYOUTS`), leyendo `/proc/bus/input/devices`. Puro. |
| `signals.py` | Botones como señales: las reglas de los tópicos y `parse_signal_buttons`. Puro. |
| `settings.py` (`SettingsMixin`) | El espacio de jog y la velocidad propios del mando (`SPACES`, `SPEEDS`), guardados en el archivo de estado. |
| `profiles.py` (`ProfilesMixin`) | Los perfiles: dónde está el archivo, cargarlo, la guía junto a él, qué perfil sirve al estado (`PROFILE_FOR_MODE`, `DEFAULT_PROFILES`), `/controller_bindings`. |
| `pad.py` (`PadMixin`) | Leer el mando: qué mando, `/joy` en el orden canónico, ejes en vivo, señales de salida, un mando que se queda en silencio. |
| `buttons.py` (`ButtonsMixin`) | Pulsaciones: flancos, pares, antirrebote, la verificación de armado (`ALLOWED_DISARMED`), y adónde va cada acción (`GUI_ACTIONS` a la interfaz, el resto por la puerta). |
| `arming.py` (`ArmingMixin`) | Armar a mano y desarmar tras la quietud. |
| `jog.py` (`JogMixin`) | Palancas, gatillos y bumpers convertidos en pasos de jog; choques; el freno. |
| `launch/gamepad_driver.launch.py` | Levanta el nodo y el `joy_node` que lo alimenta. |
| `NEW_PAD.md`, `NEW_PAD.es.md` | La guía del operador para agregar un mando y para los perfiles, en inglés y en español. |
| `test/` | Las pruebas (sección "Pruebas"). |

## Tópicos

### Lee

| Tópico | Tipo | Para qué se usa |
|--------|------|-----------------|
| `/joy` (`joy_topic`) | `sensor_msgs/Joy` | De `joy_node`, en los índices propios del mando; se lee a través de su disposición. |
| `/system_state` (enclavado) | `barc_interfaces/SystemState` | Elige el perfil y dice si el jog está permitido (`allow_jog`). |

También lee el archivo que nombra `input_devices_file`
(`/proc/bus/input/devices`) para saber qué mando está conectado.

### Publica

| Tópico | Tipo | Notas |
|--------|------|-------|
| `jog_topic` (`/gamepad_driver/jog`) | `barc_interfaces/JogStep` | Los pasos de jog. Su propio canal (abajo). |
| `/controller_bindings` (enclavado) | `barc_interfaces/ControllerBindings` | Qué hace cada control ahora, y qué mando y disposición. |
| `/gamepad_driver/joy` (`~/joy`) | `sensor_msgs/Joy` | El mando en el orden canónico, sea cual sea el mando: lo que ilumina el mapa del mando de la GUI. |
| `/gamepad_driver/ui_request` (`~/ui_request`) | `std_msgs/String` | El nombre de una acción que la interfaz debe llevar a cabo (`GUI_ACTIONS`). |
| cada tópico de `signal_buttons` | `std_msgs/Bool` | Verdadero mientras el botón está presionado, enviado con cada `/joy`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Lo que el mando le dice al operador, incluidos los rechazos que devuelve `input_router`. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | De `barc_utils.heartbeat`. |

**Su propio tópico de jog, no uno compartido.** El arbitraje en `input_router`
es "gana la última fuente activa", y eso no se puede decidir si dos periféricos
llegan por el mismo canal. `input_router` toma la fuente del tópico por el que
llegó el mensaje, así que `jog_topic` debe ser una de sus `jog_sources` (cuyo
valor por defecto incluye `/gamepad_driver/jog`).

### Llama

`input_router/ui_action` (`action_service`), un `barc_interfaces/srv/TriggerAction`
con `action` y `argument`. Es relativo, así que se resuelve en el espacio de
nombres del nodo. La solicitud se dispara y no se espera: corre en el callback
de `/joy` al ritmo del mando, y un viaje de ida y vuelta atrasaría la siguiente
trama de entrada. El rechazo vuelve en un callback y va al registro de eventos
como `<action> refused: <message>`, así que un botón que no hizo nada dice por
qué. Si el servicio no está listo el registro dice
`input_router is not answering`.

### Temporizadores

`_tick` a `publish_rate` convierte los últimos ejes en pasos de jog, de modo
que una palanca sostenida quieta fuera del centro sigue produciendo pasos
aunque no llegue nada nuevo. Un temporizador de 1 s (`_housekeeping`) desarma un
mando inactivo y vuelve a publicar `/controller_bindings`. Todo corre en un
solo grupo de callbacks reentrante sobre un ejecutor multihilo.

## Parámetros

| Nombre | Por defecto | Unidad | Significado |
|--------|-------------|--------|-------------|
| `profiles_file` | `""` | ruta | El archivo de perfiles. Vacío: `BARC_CONTROLLER_PROFILES`, luego la carpeta de datos (sección "Dónde está el archivo de perfiles"). |
| `state_file` | `""` | ruta | Dónde se guardan la velocidad y el espacio de jog. Vacío: no se guarda nada y cada arranque es x1 y cartesiano. |
| `joy_topic` | `/joy` | | El tópico en que publica `joy_node`. |
| `publish_rate` | 25.0 | Hz | Cada cuánto se convierten las palancas en pasos de jog. |
| `deadzone` | 0.15 | fracción de la deflexión total | Recorrido de la palanca que se ignora alrededor del centro; el resto se reescala para abarcar 0..1. |
| `arm_button` | `PLAY` | nombre del control | El botón que arma y desarma el mando (la tecla "+"; Menu en un Xbox). |
| `disarm_timeout` | 30.0 | s | Segundos sin entrada antes de que el mando se desarme solo. |
| `linear_step` | 0.001 | m | Un paso de traslación cartesiana a deflexión total y x1. |
| `angular_step` | 1.0 | deg | Un paso de giro cartesiano a deflexión total y x1. |
| `joint_step` | 1.0 | deg | Un paso de junta a deflexión total y x1. |
| `button_debounce` | 0.25 | s | Un botón queda sordo este tiempo tras una pulsación. |
| `jog_topic` | `/gamepad_driver/jog` | tópico | Adónde van los pasos de jog. |
| `action_service` | `input_router/ui_action` | servicio | La puerta. |
| `pad_layout` | `auto` | nombre de disposición | Con qué disposición se lee `/joy`: `auto` la elige según el dispositivo en cada conexión, un nombre de `layouts.LAYOUTS` fuerza una. |
| `input_devices_file` | `/proc/bus/input/devices` | ruta | Dónde se busca el mando conectado. |
| `signal_buttons` | `[""]` (ninguno) | lista de `CONTROL=/topic` | Botones publicados como señales (sección "Botones como señales"). |

Un paso es un tamaño, no una frecuencia (sección "Jog"): `linear_step`,
`angular_step` y `joint_step` se multiplican por el factor de velocidad.

## Cómo se inicia

```
ros2 launch barc_gamepad_driver gamepad_driver.launch.py joy:=true
```

El archivo de lanzamiento inicia `joy_node` (paquete `joy`, con
`autorepeat_rate` 20.0 y `deadzone` 0.05) y `gamepad_driver`. Recibe tres
argumentos:

| Argumento | Por defecto | Efecto |
|-----------|-------------|--------|
| `joy` | `true` | Inicia también `joy_node`. |
| `profiles_file` | `""` | Se pasa al `profiles_file` del nodo. |
| `state_file` | `""` | Se pasa al `state_file` del nodo. |

Los dos arrancan juntos porque uno sin el otro no sirve, y porque el paquete
que hay que usar no es obvio: `joy`, nunca `joy_linux`, que no se reconecta por
Bluetooth, así que el mando muere en silencio la primera vez que se duerme. El
`joy_node` pertenece solo a este archivo de lanzamiento; el archivo de
lanzamiento propio de `input_router` no inicia ninguno, porque dos publicarían
en `/joy` a la vez. La zona muerta de `joy_node` es mucho menor que la propia
del nodo, de modo que el modelado se hace en un solo lugar. El archivo de
lanzamiento no fija `use_sim_time`: el nodo lee un joystick y le pide cosas a
`input_router`, y nunca necesita el reloj del simulador.

Los scripts ejecutan esta única línea de comando (`PAD_COMMAND` en
`projects/barc/scripts/nodes_common.sh`, con `state_file` fijado a `PAD_STATE`,
`/tmp/barc_pad_state.json`) desde `launch_barc.sh` (`--pad`, `--both`),
`gamepad.sh` y `restart_app.sh`.

Nada depende de que esto se lance: el sistema funciona sin mando.
`system_watchdog` incluye `gamepad_driver` en su `on_demand_nodes`, así que que
nunca aparezca no es una falla, un paro anunciado por
`/system_watchdog/expect_stop/gamepad_driver` no levanta nada, y un mando que
se queda en silencio sin ese aviso se informa como un `NOTICE`, que no bloquea
nada.

## El perfil sigue al estado

`/system_state` elige el perfil (`PROFILE_FOR_MODE`):

| Modo | Perfil |
|------|--------|
| `MODE_IDLE` | `idle` |
| `MODE_TEACH` | `teach` |
| `MODE_AUTO` | `auto` |
| `MODE_ESTOP` | `estop` |
| `MODE_ALARM` | `alarm` |

`MODE_JOG` y `MODE_MOVE` se pliegan a `base_mode` antes de la consulta: son
consecuencia de un trabajo que el operador ya está haciendo, así que mover una
palanca no debe cambiar los botones bajo el pulgar. Cualquier otro modo, y el
tiempo anterior al primer `/system_state`, da `idle`. Un perfil ausente del
archivo no asigna nada. Armar no afecta qué perfil está vigente.

## Armado y el mando desarmado

```
DISARMED  --arm_button-->  ARMED  --arm_button, a quiet pad, or disarm_timeout without input-->  DISARMED
```

El mando no mueve nada hasta estar armado, y se desarma solo tras
`disarm_timeout` sin entrada (se revisa una vez por segundo, `_housekeeping`).
Un mando olvidado sobre un banco no puede mover el brazo porque le cayó algo
encima, y, a diferencia de un dispositivo de habilitación sostenido, esto no se
puede burlar con cinta. **Armar no cambia lo que el brazo está haciendo**: solo
deja que el mando pida movimiento.

Qué cuenta como entrada, lo que reinicia el temporizador: conmutar el botón de
armado, una pulsación que se lleva a cabo, y que se envíe un paso de jog (una
palanca fuera del centro). Una pulsación rechazada por estar desarmado no
cuenta.

Los mensajes: `pad armed; it disarms itself after <n> s unused`, `pad
disarmed`, `pad disarmed through inactivity`.

**Armar protege el movimiento, y solo el movimiento.** Las palancas, gatillos y
bumpers lo necesitan, y también toda acción de botón que no esté en
`ALLOWED_DISARMED`. Ese conjunto es una lista de permitidos, así que una acción
que se agregue luego a un perfil necesita armado hasta que se ponga ahí a
propósito:

```
estop
point_save  point_prev  point_next
teach_save  teach_cursor_prev  teach_cursor_next
work_space_prev  work_space_next  set_zero
space_next  speed_up  speed_down
pause  stop  clear_alarm
```

En los perfiles incluidos, `tool`, `teach_tool`, `home`, `point_go`,
`teach_goto` y `play` necesitan armado. Presionada en desarmado, una tecla así
lo dice en lugar de no hacer nada en silencio, nombrando el botón de armado
como lo imprime el mando en mano: `'Home' moves the arm: arm the pad first
(Menu)` en un Xbox, `(+)` en el glap.

**El paro de emergencia funciona armado o no.** Uno que necesita armarse antes
no es un paro de emergencia.

### Un mando que se queda en silencio se fue

`joy` repite su mensaje a 20 Hz mientras el mando está ahí. Cuando no llega
ninguno por más de un segundo (`_reconnect_gap`), el mando se da por ido, y se
revisa en cada tick: se descarta el último mensaje (las palancas se leen en
reposo), se frena un jog en curso, y el mando se **desarma**, diciendo `the pad
went quiet: jog stopped and pad disarmed`. Hay que armarlo de nuevo a mano. Un
mando en silencio que estaba desarmado y sin hacer jog no dice nada.

## Perfiles

### Dónde está el archivo de perfiles

Las asignaciones son datos que edita un operador, no código. El archivo se
busca en este orden (`barc_utils.paths.resolve`):

| # | Dónde | Para |
|---|-------|------|
| 1 | el parámetro `profiles_file` | un archivo de lanzamiento que nombra uno |
| 2 | `$BARC_CONTROLLER_PROFILES` | probar un segundo mando con sus propias asignaciones sin editar un archivo de lanzamiento |
| 3 | `controller_profiles.yaml` en la carpeta de datos de BARC | el archivo que edita un operador |

Los dos primeros se expanden (`~`) y se hacen absolutos. La carpeta de datos es
`$BARC_DATA_DIR` cuando está definida, si no `$XDG_DATA_HOME/barc`, si no
`~/.local/share/barc`.

Si el archivo no está, se escribe a partir de `DEFAULT_PROFILES` (el registro
dice `starter profiles written to <path>`). Si no se puede escribir, o no se
puede leer, o no tiene bloque `profiles`, se usan los perfiles incorporados, y
el registro dice por qué en los dos primeros casos. Junto al archivo de
perfiles el nodo escribe `NEW_PAD.md` (inglés) y `NEW_PAD.es.md` (español) en
cada arranque en que la copia instalada difiere, para que coincidan con la
versión que corre; sus primeras líneas dicen que no se editen ahí.

### Los perfiles incluidos

`DEFAULT_PROFILES` es lo que contiene el archivo inicial. Cada entrada es
`CONTROL: {action, label}`:

| Control | `idle` | `teach` | `auto` | `estop` | `alarm` |
|---------|--------|---------|--------|---------|---------|
| `A` | `tool` | `teach_tool` | `pause` | | |
| `B` | `space_next` | `space_next` | `play` | | |
| `X` | `point_go` | `teach_goto` | `stop` | | |
| `Y` | `point_save` | `teach_save` | | | `clear_alarm` |
| `PAD_LEFT` | `point_prev` | `teach_cursor_prev` | | | |
| `PAD_RIGHT` | `point_next` | `teach_cursor_next` | | | |
| `PAD_UP` | `speed_up` | `speed_up` | | | |
| `PAD_DOWN` | `speed_down` | `speed_down` | | | |
| `L3` | `work_space_prev` | `work_space_prev` | | | |
| `R3` | `work_space_next` | `work_space_next` | | | |
| `L3+R3` | `set_zero` | `set_zero` | | | |
| `HOME` | `home` | `home` | | | |
| `SELECT` | `estop` | `estop` | `estop` | `estop` (etiqueta "Rearm") | `estop` |

El paro de emergencia está en `SELECT` en todos los perfiles, la misma tecla
sea cual sea el estado; en `estop` es el rearme. El mando alcanza lo que los
menús ya tienen y no agrega nada propio. `teach` repite los gestos de `idle`
sobre la rutina que se está enseñando: esas acciones pasan por la puerta (la
sesión y su cursor viven en el sistema), así que funcionan sin ninguna
interfaz abierta. TEACH en sí no se activa desde el mando.

### Tres acciones nunca salen del nodo

`space_next`, `speed_up` y `speed_down` no se envían a `input_router`:
`ButtonsMixin._press` las maneja aquí, porque el espacio de jog y la escala del
paso son propios del mando. `space_next` recorre `SPACES`, cartesiano y luego
de juntas (los dos espacios que tiene el jog de la interfaz; las juntas se
mantienen porque la salida de una muñeca estirada, donde se rechaza un giro
cartesiano de la herramienta, es un jog de J5). `speed_up` y `speed_down`
recorren `SPEEDS`, topados en ambos extremos:

```
0.25  0.5  1.0  2.0  3.0  4.0  5.0  6.0  8.0  10.0     (starts at 1.0)
```

El registro dice `jog <space>` y `speed x<n> (<mm> mm, <deg> degrees per step)`.
Cada cambio se guarda (sección siguiente) y vuelve a publicar
`/controller_bindings`.

### Acciones de la interfaz

`point_save`, `point_prev`, `point_next` y `point_go` (`GUI_ACTIONS`) son los
botones propios de la interfaz: los puntos viven en su caja Goals, para su
sesión. Se publican como el nombre de la acción en `~/ui_request`, la interfaz
hace lo que hace su botón, y lo que mueve el brazo pasa por la puerta desde
ahí. Que la interfaz esté suscrita es cómo el nodo sabe que está abierta: sin
ninguna, la tecla dice `'<label>' needs the interface, and it is not open`.

### Cualquier otra acción

Todo lo demás se envía a `input_router` como un `TriggerAction` con el
`argument` de la asignación (vacío si no hay). `input_router` despacha por
nombre de método y responde `unknown action '<name>'` ante uno que no tiene, lo
que llega al registro como un rechazo. Para agregar un botón, asígnalo a una
acción que `input_router` ya ofrezca; si la acción no existe, se agrega allí.

### Pares

Un control con un `+` son dos presionados juntos (`L3+R3`). Su pulsación es el
momento en que llega el último. Un control que además es mitad de un par actúa
cuando se **suelta**, y solo si el par no se formó mientras tanto
(`_edge_shared`): `L3` solo cambia el espacio de trabajo al subir, así que
presionar `L3+R3` para el cero no cambia primero el espacio al que está
destinado.

### Controles asignables

Los nombres que puede usar un perfil son las claves de `BUTTONS` (`A`, `B`, `X`,
`Y`, `L1`, `R1`, `L2D`, `R2D`, `SELECT`, `PLAY`, `CAPTURE`, `L3`, `R3`, `HOME`)
y los cuatro que produce la cruceta: `PAD_LEFT`, `PAD_RIGHT`, `PAD_UP`,
`PAD_DOWN` (la cruceta llega como dos ejes y se lee con un umbral de 0.5, así
que una dirección es una pulsación). `arm_button` (`PLAY`) se maneja antes de
consultar el perfil, así que asignarlo no hace nada mientras cumple ese
trabajo. Una asignación puede llevar `argument:`, y `label` recurre al nombre
de la acción. Las palancas, gatillos y bumpers no son asignables: son el jog.

### `/controller_bindings`

Se publica (enclavado) en cada cambio de estado, perfil, armado, velocidad,
espacio o mando, y por el temporizador de 1 s. Lleva `profile`, `for_mode`,
`armed`, `disarm_in` (segundos hasta que el mando se desarma, 0 cuando está
desarmado), `speed`, `space`, `pad`, `layout` y una entrada por asignación.
Después de las asignaciones vienen entradas con `action` vacío para lo que es
fijo en vez de asignado: `STICK_L` ("Y / X"), `STICK_R` ("roll / pitch"),
`L2 / R2` ("Z up / down"), `L1 / R1` ("yaw - / +") y el botón de armado
("arm / disarm the pad").

## Los ajustes sobreviven al driver, no a la sesión

Con `state_file`, la velocidad y el espacio de jog se escriben en cada cambio
como JSON (`{"speed": 4.0, "space": "joint"}`) y se leen cuando arranca el
driver (`pad settings restored: speed x4, jog joint`). Un archivo que no está es
una sesión nueva; uno que no se puede leer, o que nombra una velocidad o un
espacio que este driver no tiene, se ignora entero y se dice una vez
(`pad settings not restored (...); starting at x1, cartesian`). El archivo
pertenece a la sesión: los scripts lo nombran (`PAD_STATE`) y lo borran donde
una sesión empieza o termina (`stop.sh`, `restart_app.sh`, y `launch_barc.sh`
cuando levanta un sistema que no estaba arriba), así que solo un mando apagado
y encendido por sí solo vuelve como estaba.

## Jog

Las palancas, gatillos y bumpers están fijos para el mando y no forman parte de
los perfiles: un operador aprende una sola disposición y vale en todos los
estados.

| Control | Cartesiano | Juntas |
|---------|------------|--------|
| palanca izquierda | arriba y abajo: X; izquierda y derecha: Y (+Y hacia la izquierda, visto desde detrás del brazo mirando a lo largo de +X) | J1 (izquierda-derecha), J2 (arriba-abajo) |
| `L2` / `R2` | Z arriba / abajo (`L2` arriba) | J3 |
| palanca derecha | `RX` roll, `RY` pitch | J4 (`RX`), J5 (`RY`) |
| `L1` / `R1` | yaw - / + (`R1` es +) | J6 |

Los pasos salen solo cuando el mando está armado, ha llegado un mensaje, y el
último `/system_state` tiene `allow_jog`. No tener estado no es un estado que lo
permita. Cada `JogStep` lleva el marco `active_frame` de ese estado y el
espacio.

**Una deflexión pide un paso, no una velocidad.** La deflexión total a x1 es
`linear_step`, `angular_step` o `joint_step`, escalado por el factor de
`SPEEDS`. `motion_controller` hace un paso a la vez y descarta lo que llega
mientras está ocupado, así que la velocidad del brazo sale de qué tan grande es
cada paso y cuánto tarda el brazo en darlo, nunca de la frecuencia con que
publica el nodo.

Los **gatillos** leen +1 en reposo y -1 a fondo; el nodo usa `(1 - axis) / 2`
acotado a 0..1. Los **bumpers** son botones, así que el yaw es todo o nada: un
paso completo.

**Los giros se combinan, y las traslaciones también, pero no unos con otras**
(cartesiano). Una traslación sostenida durante un giro se omite y el registro
dice una vez `a turn and a translation at once: only the turn is made`.

**La palanca derecha se ajusta.** Una componente menor bajo `SNAP` (0.35) de la
mayor es la deriva del pulgar y se descarta, así que un giro empujado más o
menos a lo largo de un eje es solo ese giro; empujado claramente en diagonal,
gira sobre ambos. Un giro sobre un solo eje lo hace `motion_controller`
girando la junta cuyo eje pasa por la punta, lo que sigue funcionando con la
muñeca estirada, mientras que la cinemática inversa general rechaza un yaw ahí.
El espacio de juntas no tiene ajuste.

**Dos controles que tiran de un eje en ambos sentidos lo dejan fuera.** Ambos
gatillos, o ambos bumpers, son una mano que no sabe hacia dónde quiere ir, y
netearlos movería el brazo por la diferencia de dos presiones que nadie está
juzgando. El eje se deja quieto y el registro dice una vez por gesto `L2 and R2
at once ask for +Z and -Z: that axis is left out` (`L1 and R1 ... +RZ and -RZ`;
`J3` y `J6` en el espacio de juntas). Las palancas no pueden chocar.

**Un eje analógico no cuenta para nada hasta que se ha visto a mitad de
recorrido.** Un mando recién conectado informa lo que no ha medido: un gatillo
en un 0 plano (medio presionado) y una palanca en un +1 plano en los mensajes
que llevan un botón. Armado, el primer botón presionado haría jog a velocidad
máxima. Un movimiento real pasa por valores estrictamente entre 0 y 1 (en
magnitud, 0.001 a 0.99), así que un eje queda vivo la primera vez que se ve
ahí, y todo eje vuelve a estar muerto en cada reconexión (el intervalo de
silencio visto arriba).

### El freno al soltar

Un paso es un movimiento completo que empieza y termina en reposo, y el brazo
termina el que está en curso. Cuando todos los controles vuelven al reposo tras
un gesto que envió pasos, o cuando el mando se desarma o se queda en silencio
con una palanca empujada, el mando le pide a `input_router` `stop`, la acción
del botón de paro, sin registrar un rechazo (no es una pulsación). Lo hace solo
si `/system_state` dice `MODE_JOG`, de modo que una palanca soltada nunca
detiene una rutina ni una meta que inició otro. Cuando el estado deja de
permitir jog, el gesto se descarta sin un `stop`.

## Cualquier mando, un solo orden

Cada modelo numera sus ejes y botones a su manera. `/joy` se lee a través de
una **disposición**, una tabla del nombre de cada control al índice que le da
el modelo (`layouts.LAYOUTS`), hacia el orden **canónico**, y todo lo posterior
ve solo ese orden: el jog, los perfiles, el mapa del mando de la GUI. Un
control que el mando no tiene se lee en reposo (gatillos +1, todo lo demás 0).

| Disposición | Mando | Se reconoce por (bus:vendor:product) |
|-------------|-------|--------------------------------------|
| `glap` | glap.play p/1 | nada: la predeterminada, para todo mando que ninguna otra disposición reconozca |
| `xbox_bt` | Xbox Wireless Controller por Bluetooth | `0005:045e:0b13` |

El orden canónico, y dónde tiene cada mando sus controles:

| Control | Canónico | `glap` | `xbox_bt` |
|---------|----------|--------|-----------|
| `LX`, `LY` (ejes de la palanca izquierda) | 0, 1 | 0, 1 | 0, 1 |
| `RX`, `RY` (ejes de la palanca derecha) | 2, 3 | 2, 3 | 2, 3 |
| `R2`, `L2` (gatillos) | 4, 5 | 4, 5 | 4, 5 |
| `PADX`, `PADY` (ejes de la cruceta) | 6, 7 | 6, 7 | 6, 7 |
| `A`, `B`, `X`, `Y` | 0, 1, 3, 4 | 0, 1, 3, 4 | 0, 1, 3, 4 |
| `L1`, `R1` | 6, 7 | 6, 7 | 6, 7 |
| `L2D`, `R2D` | 8, 9 | 8, 9 | ninguno |
| `SELECT`, `PLAY` | 10, 11 | 10, 11 | 10, 11 |
| `CAPTURE` | 12 | ninguno | 15 |
| `L3`, `R3` | 13, 14 | 13, 14 | 13, 14 |
| `HOME` | 15 | 15 | 12 |

(Los ejes son índices en `axes`, el resto en `buttons`.) Los nombres impresos de
las teclas usados en los mensajes son `-` y `+` en el glap, y en el Xbox `View`,
`Menu`, `Xbox`, `Share`, `LB`, `RB`, `LT`, `RT`.

**Qué disposición** se decide según el dispositivo en cada conexión (el primer
mensaje de `/joy`, y el primero tras un silencio de más de un segundo): el
primer joystick de `input_devices_file`, el que abre `joy_node`, se reconoce
por bus, vendor y product. El bus es parte de la coincidencia porque el mismo
mando lo lee otro driver del kernel por USB, que puede numerar los controles de
otra manera. El registro dice de qué caso se trata:

| Caso | Registro |
|------|----------|
| conocido, o forzado | `pad '<name>', <layout> layout` |
| un joystick que ninguna disposición reconoce | `unknown pad '<name>' (<bus:vendor:product>); read with the glap layout` |
| ningún joystick en el archivo | `no pad found in <file>; read with the glap layout` |
| `pad_layout` nombra una disposición que no existe | `unknown pad_layout '<name>'; using glap (known: glap, xbox_bt)` |

**Agregar un mando** es una entrada en `LAYOUTS` en `layouts.py` y, si los
controles del modelo no siguen las convenciones canónicas (palancas positivas
hacia la izquierda y arriba, gatillos +1 en reposo y -1 presionados, una
cruceta de dos ejes), una extensión de `to_canonical`. Los pasos (cómo medir el
mando con `joy_node`, cómo escribir la entrada, la prueba que agregar, cómo
verificar el mapa del mando) están en
[`NEW_PAD.md`](../../../projects/barc/ros2_ws/src/barc_gamepad_driver/NEW_PAD.md),
que el nodo también copia junto al archivo de perfiles (`NEW_PAD.es.md` es su
versión en español). Los perfiles nombran controles, nunca índices, así que un
mismo archivo de perfiles sirve para todo mando.

## Botones como señales

`signal_buttons` convierte botones en tópicos `std_msgs/Bool` que una rutina
puede leer como señales:

```yaml
signal_buttons: ["L1=/pad/deadman", "R1=/pad/go"]
```

| Regla | Por qué |
|-------|---------|
| `CONTROL=/topic`, un control de `BUTTONS` | Los mismos nombres que los perfiles. Una entrada mala se registra como error y se omite; las demás funcionan. |
| Se publica con cada mensaje de `/joy`, verdadero mientras se sostiene, armado o no | `joy_node` repite `/joy`, así que el tópico tiene un latido que el `stale` de una rutina puede usar; leer un botón no mueve nada. |
| Un tópico absoluto que no sea uno propio de BARC: nunca `/arm_*`, `/ui/*`, `/barc/*`, `/gamepad_driver/*`, `/estop_button`, `/jog_step`, `/joint_states`, `/robot_description`, `/clock`, `/tf`, `/tf_static`, `/joy` | Una señal es la entrada de la rutina, no una vía de entrada a BARC. La lista es una copia, mantenida a mano, de `FORBIDDEN_PUB_TOPICS` y `FORBIDDEN_PUB_PREFIXES` en `header.py` de `barc_routine_logic`, más el espacio de nombres del propio mando; `test_signal_forbidden.py` falla cuando las listas de la lógica de rutinas no están contenidas en ella. |
| Un control dado dos veces se rechaza | Un tópico por botón. |
| Un botón de señal que además está asignado en un perfil genera un aviso, y hace ambas cosas | `<control> is a signal (<topic>) and is also bound in profile(s) <names>`. |

Un botón leído así es una condición de una rutina, **no una función de
seguridad**: no arma nada, no libera ningún paro y no cambia ningún modo. Ver
`barc_signal_examples/routines/deadman_example.yaml`.

## Pruebas

```
colcon test --packages-select barc_gamepad_driver
```

| Archivo | Qué cubre |
|---------|-----------|
| `test_layouts.py` | La lógica pura de las disposiciones: analizar `/proc/bus/input/devices`, elegir una disposición (el bus es parte de la coincidencia, los respaldos), el glap como identidad, el home y el share del Xbox, controles ausentes que se leen en reposo, que toda disposición esté completa, nombres de teclas. |
| `test_driver_pad.py` | El nodo real en un dominio propio con `/joy` entregado a mano: un Xbox leído con su disposición y la copia en `~/joy`, un mando en silencio que se detiene y se desarma, qué funciona desarmado, y la guía que se escribe junto a los perfiles. |
| `test_signal_buttons.py` | `parse_signal_buttons` y un botón de señal que sale con cada `/joy`. |
| `test_flake8.py` | flake8 sobre el paquete. |

## Documentación

El README del paquete es un mapa de los archivos y enlaza aquí.
