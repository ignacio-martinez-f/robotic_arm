> English version: [../../en/barc/terminal.md](../../en/barc/terminal.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# BARC desde una terminal

Todo lo que la interfaz le hace al brazo se lo pide a `input_router` por un solo
servicio, `/input_router/ui_action`. Una terminal puede pedirlo de la misma
manera, así que BARC funciona sin pantalla: por ssh, en una máquina sin monitor o
desde un script. Esta página lo reúne todo: cómo iniciar BARC, cómo detenerlo y
cada orden con su argumento y un ejemplo.

Tres scripts de `projects/barc/scripts/` lo hacen:

| Script | Para qué sirve |
|--------|----------------|
| `barc_headless.sh` | Inicia BARC sin interfaz ni mando, abre un puerto y espera CONNECTED. |
| `barc_cmd.sh` | Da órdenes a un BARC en marcha, lee su estado, abre la interfaz o enciende el mando. |
| `stop.sh` | Detiene todo BARC. |

Los ejemplos están escritos desde esa carpeta (`./barc_cmd.sh ...`). Con la ruta
completa funcionan desde cualquier lugar. Lo que hace cada script por dentro, y
cómo decide el lanzador qué iniciar, está en [scripts.md](scripts.md). La
instalación de BARC está en [getting_started.md](getting_started.md); cómo
encajan los nodos, en [architecture.md](architecture.md); el índice del manual es
[../index.md](../index.md).

## Iniciarlo

```bash
./barc_headless.sh sim                      # the simulator, world arm_world.sdf
./barc_headless.sh sim cube_stacking.sdf    # the simulator, another world
./barc_headless.sh usb                      # the real arm over USB, first device of a known chip
./barc_headless.sh usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./barc_headless.sh wifi                     # the real arm over WiFi (this machine on the arm's network)
```

Los mundos del simulador son los archivos de `barc_gazebo/worlds/` y los de la
carpeta `worlds/` dentro de la carpeta de datos del operador.

**El puerto es obligatorio.** Sin interfaz no hay panel de enlace desde donde
elegir uno más tarde, y un sistema que se queda sin puerto no puede hacer nada
hasta que alguien abra uno. Sin puerto, el script imprime cómo se invoca y sale
con código 1.

Ejecuta `launch_barc.sh --none --port <port>` desacoplado de la terminal, que es
el mismo lanzador que ejecuta el ícono del escritorio, sin periféricos. Luego
espera a que el enlace llegue a CONNECTED, imprimiendo cada nodo que inicia el
lanzador y cada paso que `link_manager` publica en `/link_state`:

```
== starting BARC with no interface or pad, port sim
   == mode_manager
   == watchdog
   == link_manager (opens sim)
   link: SIM, CONNECTING: ...
   ...
   All up; connecting via sim.
   link: SIM, CONNECTED

CONNECTED via SIM after ... s, and DISABLED:
Enable it:  .../barc_cmd.sh enable   (drives on, the first HOME, the tool's initial)
Orders:     .../barc_cmd.sh help
Stop it:    .../stop.sh
Launcher:   /tmp/barc_headless.log   (nodes: /tmp/arm_launch.log)
```

El detalle después de cada fase `link:` es lo que `link_manager` informa en ese
paso. Cuando llega CONNECTED, el brazo está DISABLED: las órdenes que lo mueven
se rechazan hasta que `barc_cmd.sh enable` enciende los drivers y lo envía a
HOME.

Códigos de salida de `barc_headless.sh`:

| Código | Significado |
|--------|-------------|
| `0` | Conectado. |
| `1` | Argumentos incorrectos, o no conectó. Se imprime la razón: un puerto que esta máquina no puede ofrecer, `link_manager` rindiéndose (fase FAILED), el lanzador terminando antes de tiempo, o ningún CONNECTED tras 180 s. |
| `2` | BARC ya estaba en marcha y no se inició nada. Para abrir un puerto en él, usa `barc_cmd.sh connect`. |

La salida del propio lanzador (su pase de lista y las líneas del watchdog) está
en `/tmp/barc_headless.log`, que se vacía en cada ejecución. Los nodos escriben en
`/tmp/arm_launch.log` como siempre.

## Detenerlo

```bash
./stop.sh
```

Es lo mismo que para cualquier otra forma de iniciar BARC: todos los nodos, y la
pila del simulador o la del brazo real, se bajan en orden y se verifican al final.
Iniciado sin interfaz, el lanzador no tiene una terminal cuyo Ctrl+C lo cierre,
así que `stop.sh` es el camino para bajarlo.

**`barc_cmd.sh stop` no es esto.** `stop` es una de las acciones de
`input_router`: detiene la rutina o la meta en curso y deja BARC en marcha.

Para ver qué está en marcha en cualquier momento, sin iniciar nada:

```bash
./launch_barc.sh --status
```

## Dar órdenes: `barc_cmd.sh`

```bash
./barc_cmd.sh <action> [argument...]
```

Todo lo que sigue a la acción es su argumento, unido con espacios. La respuesta
es la de `input_router`:

```
$ ./barc_cmd.sh run_routine stack_cubes
accepted: routine 'stack_cubes'
   log [input_router] INFO: routine 'stack_cubes' started
$ ./barc_cmd.sh jog +z
refused: <the reason>
```

- **`accepted: ...`** significa que la solicitud pasó todas las verificaciones que
  `input_router` puede hacer por sí mismo (el modo lo permite, hay un puerto
  abierto, hay un brazo que responde detrás) y se envió. Todavía no es un
  resultado. Las líneas que los nodos escriben en `/ui/event_log` durante el
  siguiente segundo y medio se imprimen bajo la respuesta con el prefijo
  `log [source] LEVEL:`, y ahí es donde aparece un rechazo de más adentro (una
  liberación rechazada, una meta sin solución).
- **`refused: <reason>`** es un rechazo del propio `input_router`, con su razón.
  Código de salida 1.
- **`input_router is not answering: ...`** significa que BARC no está en marcha.
  Código de salida 3. `input_router did not answer in 10 s` también es código de
  salida 3.

Códigos de salida: `0` aceptada o hecha, `1` rechazada, `2` argumentos
incorrectos, `3` BARC no está en marcha.

Una acción que el script nunca ha visto igual se envía: el vocabulario es el de
`input_router`, y él responde por los nombres que no conoce.

### Los comandos propios del script

| Comando | Qué hace | Ejemplo |
|---------|----------|---------|
| `help` (o ningún comando) | Lista todos los comandos: primero los del script, luego las acciones de `input_router` por tema, cada una con cómo se escribe y una línea de lo que hace. | `./barc_cmd.sh help` |
| `help <topic>` | Los comandos de un tema, cada uno con cómo se escribe y qué hace. Los temas son los grupos del catálogo: `safety`, `spaces`, `motion`, `routines`, `teaching`, `editing`, `cursor`, `tools`, `port`, y `terminal` para los del propio script. La lista completa termina nombrándolos. | `./barc_cmd.sh help motion` |
| `help <command>` | Un comando completo: cómo se escribe, su tema, qué hace y un ejemplo. | `./barc_cmd.sh help run_routine` |
| `help <word>` | Una búsqueda: todo comando cuyo nombre, palabras clave o resumen contengan todas las palabras dadas, en inglés o en español y sin acentos, con los nombres que empiezan con el texto primero. Toma un solo argumento, así que las palabras van juntas entre comillas. | `./barc_cmd.sh help pinza` |
| `help ... --es` | Cualquiera de los anteriores en español. `--en` (el valor por defecto) es inglés. La opción va antes o después del resto. Código de salida 2 cuando no se encuentra nada. | `./barc_cmd.sh help cero --es` |
| `status` | El modo (y el modo base que tiene debajo), el paro y la alarma si hay una, el puerto y su fase, la rutina en curso (acción N de M, su tipo y pasos, avance y tiempo, vuelta; con lógica, qué espera y sus señales y variables), y si la interfaz y el mando están encendidos. | `./barc_cmd.sh status` |
| `gui` (o `gui on`) | Abre la interfaz en el sistema en marcha, en la pantalla de esta máquina, con los mismos parámetros que le da el lanzador. Avisa si ya está abierta, y sale con 3 si BARC no está en marcha. | `./barc_cmd.sh gui` |
| `gui off` | Cierra la interfaz y deja el resto del sistema en marcha. Cerrar en cambio la ventana de la interfaz detiene todo el sistema. | `./barc_cmd.sh gui off` |
| `pad on` | Enciende el mando (`gamepad.sh start`). Sin mando conectado lo dice, inicia el driver de todas formas (toma el mando cuando aparece) y escribe la línea en `/tmp/arm_launch.log`. | `./barc_cmd.sh pad on` |
| `pad off` | Apaga el mando (`gamepad.sh stop`), avisándolo antes al watchdog, así que no levanta alarma. | `./barc_cmd.sh pad off` |
| `pad status` | Dice si el mando está encendido y si hay un mando conectado. | `./barc_cmd.sh pad status` |

`help` funciona con BARC caído y sin nada cargado: lee el
**catálogo de comandos** de las fuentes de este árbol (véase más abajo). Un
ejemplo de `help <command>`:

```
$ ./barc_cmd.sh help move
move  (Moving)
  usage:   move cart:x,y,z[;rpy:r,p,y][;lin|ptp]
  go to a point written in mm (and degrees), in the active frame and work space
  example: barc_cmd.sh move "cart:250,0,300;lin"
```

`status` imprime un solo bloque, en este orden. Sin rutina y sin nada anormal:

```
mode:    IDLE
port:    SIM, phase CONNECTED
routine:   none in progress
peripherals: interface off, pad off
```

Cuando hay un paro enclavado agrega `stop:    LATCHED` (con `(physical button
pressed)` si la causa es el botón del brazo), y cuando hay una alarma agrega
`alarm:   <cause>, <severity>: <detail>`. Con una rutina en ejecución, la línea de
la rutina se lee así:

```
routine:   stack_cubes, PLAYING, action 1 of 4 (move, steps 1-3), 42 %, 1.8 s, lap 1
```

Con una rutina con lógica siguen dos líneas más: lo que espera, y sus señales y
variables (de `/routine_values`; `?` es un valor que no conoce, `(out)` una
salida, `(var)` una variable):

```
waiting:   <signal>
values:    <name>=<value>, <name> (out)=<value>, <name> (var)=<value>
```

La rutina cuenta **acciones**, igual que la interfaz: una serie de movimientos
consecutivos, recorrida como una sola trayectoria, es una acción, y una acción de
herramienta es otra. El porcentaje es el de esa acción. Una acción de herramienta
no tiene porcentaje, solo su tiempo.

Una interfaz abierta con `gui` en un sistema iniciado sin interfaz no está en la
lista de nodos opcionales del watchdog (el lanzador no la pidió), así que no se
vigila: cerrarla no levanta nada, y tampoco una caída suya.

### Las acciones de `input_router`

Este es todo el vocabulario de la puerta: cada acción es un método `_act_<name>`
de `InputRouter`, en los módulos de `barc_input_router/`. Las unidades son las del
operador: mm y grados. La página del paquete es
[../packages/barc_input_router.md](../packages/barc_input_router.md).

**El catálogo de comandos.** Cómo se escribe cada comando y una línea de lo que
hace, en inglés y en español, están en un solo archivo,
`barc_input_router/config/commands.yaml`, que toda consola lee para su ayuda:
`barc_cmd.sh help` aquí, `/help` en la caja de comandos de la interfaz, y
cualquier consola que se agregue después. Tiene tres secciones:

| Sección | Qué contiene | Quién la muestra |
|---------|--------------|------------------|
| `door` | Las acciones de `input_router`, una por método `_act_<name>`. | Toda consola. |
| `gui` | Los comandos `/` propios de la interfaz (`/help`, `/status`, `/pad`, `/gui_off`, `/clear`, `/clear_point_N`). | La interfaz. |
| `terminal` | Los comandos propios de este script (`help`, `status`, `gui`, `pad`). | `barc_cmd.sh`. |

Una consola muestra solo `door` y su propia sección: cada consola responde sus
propios comandos, aunque los nombres se repitan (`/status` y `status`). Una
entrada tiene `name`, `group`, `usage` y `summary` (en todos los idiomas), y
opcionalmente `keywords` (palabras que un operador podría escribir para ella, por
idioma) y un `example`; el encabezado del archivo dice qué es cada uno. Un grupo
es también un tema de ayuda (`help <group>`), así que ningún grupo puede llamarse
como un comando, y los grupos se mantienen en un puñado de comandos para que un
tema se lea como una lista corta.

Las pruebas lo mantienen honesto. `test_commands.py` de `barc_input_router` falla
si un método `_act_*` no tiene entrada, si una entrada no tiene método, y si esta
página no tiene una fila de tabla para alguno de ellos. `test_commands` de
`barc_gui` hace lo mismo para la sección `gui` contra los comandos que responde la
ventana. Agregar una acción es: el método, su entrada en el catálogo, su fila
aquí. Las tablas de abajo son la versión larga, con todas las opciones.

La lista completa de nombres sale del código y siempre está al día:

```sh
grep -rn 'def _act_' projects/barc/ros2_ws/src/barc_input_router/barc_input_router/
```

Los argumentos con `;` necesitan comillas, o el shell toma el `;` como fin del
comando: `./barc_cmd.sh move "cart:250,0,300;lin"`. Los argumentos con `|`
necesitan comillas por la misma razón.

**Paro y alarmas** (tema `safety`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `estop` | ninguno | Enclava el paro de emergencia. Con el paro ya enclavado, la misma acción lo libera: no hay un rearme aparte. Se rechaza mientras el botón físico esté presionado. Liberado, el brazo queda desarmado, con J2, J3 y J5 todavía sosteniéndolo. Volver a armarlo es `enable`. | `./barc_cmd.sh estop` |
| `enable` | ninguno | Arma el brazo, y lo rearma después de un paro o de drivers puestos a mano (el mismo protocolo). En el brazo real espera hasta que el brazo esté listo para armarse, enciende todos los drivers (cada conexión empieza con ellos apagados) y envía el brazo a HOME de inmediato. El primer HOME va en juntas, sin planificar y sin los límites de software, desde donde el brazo haya quedado en reposo; desde su final los límites rigen. Luego se ejecuta la acción `initial` de la herramienta. | `./barc_cmd.sh enable` |
| `disable` | ninguno | Desarma el brazo, desde IDLE: lo lleva a su postura de reposo (`rest_position`) y luego apaga sus drivers. Antes del primer HOME los apaga donde está el brazo. | `./barc_cmd.sh disable` |
| `set_driver` | `jN:on` o `jN:off`; o `all:on` / `all:off`, todos los drivers. Con `all:off`, J2, J3 y J5 también se apagan, así que el brazo puede caer por su propio peso. Todos encendidos a mano no es armado: el brazo mantiene su postura y no acepta movimiento; se permiten los ceros y los cambios de modo de control. | Un driver a mano, o todos, como lo hace la sección Avanzado de la pestaña Estado: solo en el brazo real (USB o WiFi), armado o desarmado, sin paro y con el brazo quieto. Después el brazo queda desarmado con esa máscara y rechaza todo movimiento hasta `enable` (todos los drivers encendidos, HOME primero). | `./barc_cmd.sh set_driver j3:off` |
| `zero_joint` | `jN` | La posición actual de la junta N pasa a ser el cero de su encoder, guardado en la flash de la placa. Se permite siempre que el brazo esté desarmado, también con J2, J3 y J5 sosteniendo después de un paro o con drivers encendidos a mano. Se rechaza mientras está armado. La respuesta del firmware va al registro. | `./barc_cmd.sh zero_joint j2` |
| `control_mode` | `closed:jN[,jN...]` (las juntas nombradas), `closed:all` o `closed:none` (todas las juntas en lazo abierto) | El modo de control de cada junta, como lo fija la sección Avanzado de la pestaña Estado. Las juntas nombradas funcionan en lazo cerrado (un PID sobre su encoder corrige los pasos), todas las demás en lazo abierto (solo los pasos). Siempre es el conjunto completo: una junta no nombrada pasa a lazo abierto. La placa lo guarda en su flash y lo conserva tras un reinicio. Una junta configurada en lazo cerrado funciona en lazo abierto mientras su encoder no lee o no tiene cero. Solo en el brazo real con firmware de contrato 3, desarmado y quieto (J2, J3 y J5 sosteniendo tras un paro cuentan como desarmado). Se rechaza mientras está armado o en movimiento. La respuesta del firmware va al registro. | `./barc_cmd.sh control_mode closed:j1,j2,j3,j5` |
| `estop_button` | `on` u `off`; sin argumento lo alterna | Presiona o suelta el botón físico simulado, para poder mostrar la secuencia de paro sin un brazo: presionar (el paro; `estop` no puede liberarlo), botón arriba (el paro liberado, el brazo desarmado), armar de nuevo (`enable`). Solo SIM o sin puerto; por USB y WiFi se rechaza, porque el botón es el del brazo. | `./barc_cmd.sh estop_button on` |
| `clear_alarm` | ninguno | Borra la alarma. Si su causa sigue ahí, el watchdog la vuelve a levantar. | `./barc_cmd.sh clear_alarm` |

**Espacios de trabajo y marcos** (tema `spaces`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `set_zero` | Ejes: `x`, `y`, `z` o una combinación, ninguno para los tres; luego opcionalmente `;rot` (toma también la orientación del TCP) y `;space:N` (marca el espacio N, no el activo). O `at:x,y,z[;rpy:r,p,y][;space:N]`: el cero a partir de números BPos en mm y grados. | Marca el cero de un espacio de trabajo donde está la punta, solo en esos ejes, o donde dicen los números. | `./barc_cmd.sh set_zero xy` |
| `set_work_space` | `tcp` (también `abs`, `0`), `1`, `2` o `3`, `mpos`, `bpos` | Elige el espacio de trabajo en el que se leen y escriben las coordenadas: el origen del TCP, WPos1..3, MPos (las metas ubican la brida) o BPos. Elegir no marca: eso es `set_zero`. | `./barc_cmd.sh set_work_space 1` |
| `work_space_next` | ninguno | Pasa al siguiente espacio de trabajo, dando la vuelta a toda la lista. | `./barc_cmd.sh work_space_next` |
| `work_space_prev` | ninguno | Pasa al espacio de trabajo anterior. | `./barc_cmd.sh work_space_prev` |
| `clear_zero` | ninguno | Olvida el cero del espacio de trabajo activo (se rechaza en `abs`, que no tiene). | `./barc_cmd.sh clear_zero` |
| `frame_next` | ninguno | Alterna el marco de referencia entre `base_link` y `tcp`, el punto de trabajo de la herramienta montada. | `./barc_cmd.sh frame_next` |
| `set_frame` | el nombre del marco | Elige el marco de referencia por nombre. | `./barc_cmd.sh set_frame base_link` |

**Mover** (tema `motion`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `jog` | `<+\|-><axis>[:<amount>]`; ejes `x y z` (mm), `rx ry rz` (grados), `j1`..`j6` (grados de una junta); `+x+y` mueve dos ejes lineales a la vez | Un incremento. Sin cantidad, el paso de jog (`set_jog_step`). No planifica: los pasos lineales largos no son rectas, y lo advierte. | `./barc_cmd.sh jog +z:5` |
| `set_jog_step` | mm, o `deg:<degrees>` | Lo que vale un jog cuando no se da cantidad. | `./barc_cmd.sh set_jog_step deg:2` |
| `joint` | `jN:<degrees>` | Lleva una junta a un ángulo, las otras cinco donde están. Se rechaza, con el rango de la junta, si el ángulo queda fuera. | `./barc_cmd.sh joint j3:45` |
| `home` | ninguno | Con el espacio de trabajo absoluto, la pose de reposo, en el espacio de juntas. Con uno relativo, el cero de ese espacio, manteniendo la orientación de la herramienta. | `./barc_cmd.sh home` |
| `goto` | `routine/point` | Va a un punto enseñado. | `./barc_cmd.sh goto pick/p1` |
| `move` | `cart:x,y,z[;rpy:r,p,y][;lin\|ptp]` | Va a un punto escrito en mm, en el marco y el espacio de trabajo activos. Un campo vacío no se pide (`cart:150,,` mueve solo X). Sin `rpy:` la herramienta conserva su orientación. `lin` es una línea recta, `ptp` (el valor por defecto) la trayectoria libre. | `./barc_cmd.sh move "cart:250,0,300;lin"` |

**Rutinas** (tema `routines`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `run_routine` | `routine[:loop[:from[:speed[:accel]]]]` | Ejecuta una rutina guardada. `loop` (o `1`, `true`, `yes`) la repite hasta que se detenga, cualquier otra cosa la ejecuta una vez (`once` por convención). `from` es el paso en el que empieza, contado desde 0. `speed` y `accel` son escalas en (0, 1] para los puntos que no fijan ninguna; 0 u omitida conserva la de la rutina. | `./barc_cmd.sh run_routine stack_cubes:once:0:0.5:0.2` |
| `routine_edit` | `operation:routine[:point[:extra]]` | Edita una rutina guardada. Operaciones: `delete:routine:point`, `move:routine:point:index`, `rename:routine:point:new`, `clear:routine` (la conserva, quita sus puntos), `delete_routine:routine`, `rename_routine:routine:new`. | `./barc_cmd.sh routine_edit rename:pick:p3:base` |
| `set_library` | una carpeta | Apunta `routine_manager` a otra biblioteca de rutinas, creando la carpeta si no existe. | `./barc_cmd.sh set_library ~/routines_test` |
| `play` | ninguno | Reanuda la rutina o meta en pausa. | `./barc_cmd.sh play` |
| `pause` | ninguno | Pone en pausa la rutina o meta en curso. | `./barc_cmd.sh pause` |
| `stop` | ninguno | Detiene la rutina o meta en curso, ahora. Esto no detiene BARC: eso es `stop.sh`. | `./barc_cmd.sh stop` |

**Enseñar: la sesión** (tema `teaching`)

La sesión trabaja sobre un borrador: lo que se enseña va al borrador, y
`teach_finish` lo guarda como rutina. `teach_toggle` y `save_point` escriben en
cambio directamente en una rutina guardada; es preferible la sesión.

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `teach_start` | ninguno (una rutina nueva), una rutina de la biblioteca, o un `file.yaml` | Abre una sesión de enseñanza sobre una copia; lo que se enseña va a un borrador. | `./barc_cmd.sh teach_start pick` |
| `teach_resume` | ninguno | Continúa con la sesión: tras un paro, o sobre un borrador que quedó en disco. | `./barc_cmd.sh teach_resume` |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | Cierra la sesión y guarda el borrador como rutina `name`, en la biblioteca salvo que se dé una carpeta. Una rutina que ya esté ahí solo se reemplaza con `overwrite` (o `1`, `true`, `yes`), o si es aquella de la que partió la sesión. La descripción dice para qué sirve la rutina. | `./barc_cmd.sh teach_finish pick` |
| `teach_discard` | ninguno | Cierra la sesión y descarta el borrador. | `./barc_cmd.sh teach_discard` |
| `teach_toggle` | una rutina, opcional | Entra a TEACH, enseñando en esa rutina si se da, o sale. | `./barc_cmd.sh teach_toggle pick` |
| `save_point` | ninguno, `routine`, o `routine:point` | En TEACH, guarda donde está la punta como el siguiente punto (`p1`, `p2`...) de la rutina que se enseña, o de `routine`. `routine:point` vuelve a enseñar ese punto. | `./barc_cmd.sh save_point pick:p3` |

**Enseñar: editar los pasos** (tema `editing`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `teach_save` | un nombre de punto, opcional | Guarda donde está el brazo como un punto nuevo, después del cursor. | `./barc_cmd.sh teach_save p3` |
| `teach_reteach` | ninguno | Pone donde está el brazo en el punto bajo el cursor. | `./barc_cmd.sh teach_reteach` |
| `teach_tool` | `action[:value]`, opcional; ninguno: la propia de la herramienta | Acciona la herramienta y escribe el paso después del cursor, con el valor con que se ejecutó. | `./barc_cmd.sh teach_tool close` |
| `teach_delete` | ninguno | Borra el paso bajo el cursor. | `./barc_cmd.sh teach_delete` |
| `teach_move` | `up` o `down` | Mueve el paso bajo el cursor un lugar. | `./barc_cmd.sh teach_move up` |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text`, cada parte opcional | Fija cómo es el punto bajo el cursor. | `./barc_cmd.sh teach_update "motion=LIN;speed=0.5"` |
| `teach_blend` | `first:last:percent` | Une los pasos first..last en un solo movimiento: los extremos exactos, las esquinas redondeadas por ese porcentaje del camino hacia el punto más cercano (45 como máximo). `0` los separa. | `./barc_cmd.sh teach_blend 2:5:20` |

**Enseñar: el cursor y el ensayo** (tema `cursor`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `teach_cursor` | `n`, contado desde 1 | Pone el cursor en el paso n. | `./barc_cmd.sh teach_cursor 2` |
| `teach_cursor_next` | ninguno | Mueve el cursor al paso siguiente. | `./barc_cmd.sh teach_cursor_next` |
| `teach_cursor_prev` | ninguno | Mueve el cursor al paso anterior. | `./barc_cmd.sh teach_cursor_prev` |
| `teach_goto` | ninguno | Envía el brazo al punto bajo el cursor. | `./barc_cmd.sh teach_goto` |
| `teach_step_next` | ninguno | Ensaya: avanza el cursor y hace ese paso (va al punto, o acciona la herramienta). | `./barc_cmd.sh teach_step_next` |
| `teach_step_prev` | ninguno | Ensaya hacia atrás: retrocede el cursor y va a ese punto. | `./barc_cmd.sh teach_step_prev` |

**La herramienta** (tema `tools`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `tool` | `action[:value]`, opcional; ninguno: la propia de la herramienta, elegida por `tool_manager` | Acciona a mano la herramienta montada. Las acciones son las propias de la herramienta, por ejemplo `open` y `close` para la pinza, o `close_to:22` para una que toma un valor (en su unidad; sin él, su valor por defecto). | `./barc_cmd.sh tool open` |
| `set_tool` | el nombre de una herramienta; ninguno la retira | Monta una herramienta de la biblioteca, solo en IDLE. Mueve el punto de trabajo contra el cual se enseñó cada rutina. | `./barc_cmd.sh set_tool ar4_gripper` |
| `tool_set` | `channel=value`, en la unidad del canal | Un canal de la herramienta montada a mano: una salida (`true`/`false` para una digital) o, en simulación, una entrada forzada. Como `tool`, se permite con el paro enclavado: el paro detiene la herramienta (el `on_estop` de cada salida) pero no la bloquea, así que la pinza se puede abrir desde BARC. Sin BARC o sin el bus CAN solo funcionan E1+E6 (el modo seguro del nodo). Cambiar la herramienta (`set_tool`) no se permite entonces. | `./barc_cmd.sh tool_set pump=50` |
| `tool_save` | `name[\|previous]`, un salto de línea, luego el YAML de la ficha | Guarda una ficha de la biblioteca de herramientas, renombrando `previous` si se da: lo que envía el editor de la pestaña Herramienta. No está pensado para escribirse. | ninguno |
| `tool_delete` | el nombre de una ficha | Borra una ficha de la biblioteca de herramientas; no la montada. | `./barc_cmd.sh tool_delete old_gripper` |
| `tool_save_action` | el nombre de una acción | Agrega una acción a la herramienta montada: sus salidas tal como están ahora. | `./barc_cmd.sh tool_save_action half_open` |

Las fichas de herramienta y sus acciones se explican en [tools.md](tools.md).

**El puerto y el simulador** (tema `port`)

| Acción | Argumento | Qué hace | Ejemplo |
|--------|-----------|----------|---------|
| `connect` | `sim`, `usb` o `wifi`, luego opcionalmente su opción: un mundo, un dispositivo serie, la red del brazo | Abre un puerto. `link_manager` rechaza un puerto ya abierto o uno que esta máquina no puede ofrecer, y dice por qué. | `./barc_cmd.sh connect sim cube_stacking.sdf` |
| `disconnect` | ninguno | Cierra el puerto abierto. Se rechaza mientras el brazo se mueve. | `./barc_cmd.sh disconnect` |
| `rescan` | `sim`, `usb` o `wifi`; `sim` por defecto | Vuelve a mirar lo que ofrece un puerto: los mundos, los dispositivos serie, la red. | `./barc_cmd.sh rescan usb` |
| `reset_world` | ninguno | Solo simulador: deja el mundo como dice su archivo (los objetos sueltos de vuelta en su lugar y en reposo, lo agregado a mano retirado), sin reiniciar la simulación. | `./barc_cmd.sh reset_world` |

## Una sesión, de principio a fin

```bash
./barc_headless.sh sim                      # up and connected, the arm DISABLED
./barc_cmd.sh enable                        # drives on, the first HOME
./barc_cmd.sh status                        # IDLE, SIM CONNECTED
./barc_cmd.sh run_routine stack_cubes:loop  # accepted: routine 'stack_cubes'
./barc_cmd.sh status                        # AUTO, the routine in progress
./barc_cmd.sh jog +z                        # refused: the arm is busy with a routine
./barc_cmd.sh pause                         # accepted
./barc_cmd.sh play                          # accepted
./barc_cmd.sh stop                          # the routine stops, BARC stays up
./barc_cmd.sh gui                           # the interface, on the machine's screen
./barc_cmd.sh gui off                       # and closed again, the system still up
./stop.sh                                   # everything down
```

`stack_cubes` es una de las rutinas de ejemplo con las que empieza la carpeta de
datos; está escrita para el mundo `cube_stacking.sdf`, así que la sesión de arriba
está pensada para iniciarse con `./barc_headless.sh sim cube_stacking.sdf`. Los
nombres de las rutinas que existen salen de `ros2 topic echo /routine_catalogue --once`.

## Llamar a la puerta sin `barc_cmd.sh`

`barc_cmd.sh` es un cliente de la puerta. Cualquier otro cliente (un script, otro
nodo, un puente HTTP) llama al mismo servicio: `/input_router/ui_action`, de tipo
`barc_interfaces/srv/TriggerAction`, con una cadena `action` y una cadena
`argument`. El shell que llama tiene que tener ROS y el espacio de trabajo
cargados, porque `launch_barc.sh` los carga para los nodos que inicia
y no para tu terminal:

```sh
source /opt/ros/jazzy/setup.bash
source projects/barc/ros2_ws/install/setup.bash
```

Luego, con el sistema en marcha:

```sh
# Open the simulator port, with its default world.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'connect', argument: 'sim'}"

# The rest posture: the six joint zeros, in joint space.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"

# A destination written as numbers: 50 mm forward and 50 mm up from the
# machine zero.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'move', argument: 'cart:50,0,50'}"

# The same, asking for the height alone. An empty slot is "I am not asking for
# that one", and motion_controller holds it where it is.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'move', argument: 'cart:,,50'}"

# Work the fitted gripper. The words are the tool library's: ar4_gripper is what
# declares `open` and `close`.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'tool', argument: 'close'}"

# Latch the stop. The same call releases it afterwards.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'estop', argument: ''}"

# Close the port: Gazebo and MoveIt go down, the layer stays up with no port.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'disconnect', argument: ''}"
```

Los extras van después de las coordenadas, separados por `;`:
`cart:50,0,50;rpy:0,90,0` mantiene también la herramienta en una orientación, en
grados, y `;lin` pide a Pilz una línea recta en lugar de la trayectoria libre por
defecto.

Las coordenadas se cuentan desde el origen de trabajo activo, no desde
`base_link`, así que lo que se escribe es lo que mostraría la pantalla. En el
espacio de trabajo absoluto, que es donde está un sistema recién iniciado, ese
origen es el cero de la máquina: el `machine_origin` de `mode_manager`,
`[0.3441, 0.0, 0.426156]`, donde la cinemática directa ubica `end_efector` con las
seis juntas en cero, la postura a la que va `home`. Así que `cart:0,0,0` es la
posición de home. Con una herramienta montada, el TCP lee su desplazamiento ahí,
porque el origen de la máquina pertenece a la máquina y no a la herramienta.

**`success` significa despachado, no hecho.** La puerta no espera las llamadas
que hace, porque corre en el hilo que tiene que seguirle el ritmo al mando, y
bloquearse ahí costaría la siguiente trama de entrada. La respuesta dice solo que
la solicitud se entendió. Lo que realmente ocurrió llega donde la interfaz ya lo
lee:

```sh
ros2 topic echo /execution_state   # activity now, and last_end when it finishes
ros2 topic echo /ui/event_log      # the line the interface would have shown
ros2 topic echo /link_state        # the port, its phase and its detail
```

Una llamada desde una terminal se registra con la fuente `gui`. Eso no cuesta
nada: el arbitraje de la puerta es entre periféricos y se aplica solo al jog,
mientras que las demás acciones nunca se arbitran, así que un paro enviado por ssh
funciona mientras alguien hace jog desde la pantalla.

## El mismo sistema, otras formas de entrar

- **Con la interfaz desde el inicio**: `./launch_barc.sh`, que es lo que ejecuta
  el ícono del escritorio. El puerto se elige en el panel de enlace de la
  interfaz, o con `--port sim` en la línea de comandos. Opciones y detalles:
  [scripts.md](scripts.md).
- **El mando** se enciende y apaga desde el menú Utilidades de la interfaz y
  también con `barc_cmd.sh pad on|off`. Ambos ejecutan `gamepad.sh start|stop`.
