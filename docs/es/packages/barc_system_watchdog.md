> English version: [../../en/packages/barc_system_watchdog.md](../../en/packages/barc_system_watchdog.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_system_watchdog

**Vigila a los demás nodos y hace de puente con la seguridad propia del brazo.**
Es el único nodo que habla con el brazo sobre el paro de emergencia. Hace las
veces del botón del brazo mientras no hay brazo, y ordena el paro del brazo, que
`arm_control` lleva al firmware por USB y WiFi. También es el único nodo que
decide si un síntoma es una falla.

Todo lo demás informa. Este juzga. A `mode_manager` se le avisa.

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_system_watchdog/`, y el
módulo de Python es `barc_system_watchdog/` dentro de ella. La clase del nodo se
arma a partir de clases parciales (mixins), una por responsabilidad. Comparten el
estado de un solo objeto, y cada una enumera en la docstring de su módulo los
atributos del nodo que lee y escribe. Cada función está descrita en el archivo en
que vive.

| Archivo | Responsabilidad |
|------|----------------|
| `system_watchdog_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne las clases parciales, su cableado (`__init__`: cada parámetro, publicador, suscripción, cliente, servicio y temporizador) y `main`. |
| `alarm_rules.py` | Lógica pura, sin nodo ROS. Convierte lo que ve el watchdog en una tupla de alarma `(cause, severity, detail, action)` o `None`: `arm_fault_alarm`, `joint_limit_alarm`, `nodes_alarm`. |
| `seams.py` (`SeamsMixin`) | Quién maneja `/estop_button` y `/arm_fault`: el botón y las fallas simulados, y entregárselos al firmware por USB y WiFi. |
| `readings.py` (`ReadingsMixin`) | Lo que se guarda de los nodos y del brazo (latidos, posiciones de las juntas, la falla del brazo), y olvidar las lecturas del brazo cuando termina su sesión. |
| `arm_bridge.py` (`ArmBridgeMixin`) | Las órdenes al brazo: el paro de emergencia, los drivers, la liberación del corte de energía, el reintento de un paro no confirmado. Contiene `ARM_ESTOP_TIMEOUT` y `ALL_DRIVERS`. |
| `judging.py` (`JudgingMixin`) | La revisión periódica: qué está mal, qué se lista, qué se levanta; `/link_ok`. Contiene `_check` y los tres métodos `_check_*` delgados que llaman a `alarm_rules`. |
| `notices.py` (`NoticesMixin`) | Ausencias anunciadas: la ventana de reinicio y los paros bajo demanda. Contiene `BACK_FRESH`. |
| `alarms.py` (`AlarmsMixin`) | La salida: `/active_alarms`, y levantar alarmas hacia `mode_manager` con el único corte de energía automático. Contiene `RERAISE_EVERY`. |
| `launch/system_watchdog.launch.py` | Archivo de lanzamiento; expone `startup_grace` y `simulated_estop_button`. |
| `test/` | Pruebas del nodo, de las reglas puras en `test_alarm_rules.py`, y la verificación de flake8. |

## Por qué el juicio está aquí

Un nodo que levantara sus propias alarmas estaría fijando política desde dentro de
lo que se vigila, y una sola lectura mala detendría el brazo. Los síntomas llegan
por `/node_heartbeat`, se filtran contra un conteo, y solo entonces se convierten
en alarma.

**Una falsa alarma no es una elección conservadora inofensiva.** Deja al operador
con una máquina que no se mueve y ninguna falla que encontrar.

## Por qué se vigilan los latidos

No hay otra forma de distinguir un nodo **inactivo** de uno **colgado**. Ambos
están vivos en `ps`, ambos mantienen abiertos sus tópicos, y un nodo que ha dejado
de atender cualquier cosa se ve exactamente igual que un nodo sin nada que hacer.

Un nodo puede hacer justamente eso (vivo, quemando un núcleo, sin responder nada),
y un llamador que dispara y olvida lee el silencio como éxito. Cuando el executor
de un nodo deja de girar, el temporizador detrás de su latido también se detiene, y
**el silencio es la señal**.

## Interfaces

### Publica
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **Retenido.** Todo lo que está mal ahora mismo, no solo lo peor. Se republica en cada revisión, lista vacía incluida. |
| `/link_ok` | `std_msgs/Bool` | **Volátil**, y republicado en cada revisión. Si el brazo es alcanzable. |
| `/estop_button` | `std_msgs/Bool` | **Retenido.** El botón físico. Solo al cambiar. Solo mientras simula el botón: con USB o WiFi abiertos el publicador se destruye y el firmware del brazo publica el tópico. |
| `/ui/event_log` | `barc_interfaces/EventLog` | |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | El propio. No está exento. |
| `/arm_fault` | `arm_interfaces/ArmFault` | Solo mientras `simulated_arm_faults` es verdadero y se inyecta una falla con SIM o sin puerto, haciendo las veces del firmware. El nodo recibe entonces su propio mensaje por su suscripción, de modo que el camino es idéntico al real. |

### Se suscribe a
| Tópico | Tipo | Para qué se usa |
|-------|------|----------|
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Vida y síntomas informados. |
| `/joint_states` | `sensor_msgs/JointState` | Salud del enlace, y recorrido de las juntas. |
| `/system_state` | `barc_interfaces/SystemState` | **Retenido.** Ordenar el paro virtual (`estop_sw`) y los drivers del brazo (`drives`, una máscara). |
| `/arm_fault` | `arm_interfaces/ArmFault` | Lo que el brazo dice que anda mal consigo mismo: la falla y la junta (1..6, 0 para ninguna), sin texto. Se conserva hasta que el brazo diga otra cosa **o la fase salga de CONNECTED**. |
| `/link_state` | `barc_interfaces/LinkState` | **Retenido**, como en `mode_manager`. Para dos cosas: el puerto, que decide quién maneja el botón y las fallas (véase *El puerto decide quién los maneja*), y la fase que sale de CONNECTED, para olvidar la última falla y las posiciones de las juntas del brazo (véase *Lo que dijo el brazo pertenece a su sesión*). |

### Servicios
| Servicio | Tipo | Propósito |
|---------|------|---------|
| `~/expect_restart` | `std_srvs/Trigger` | "Voy a matar nodos a propósito." Véase *Un reinicio deliberado se anuncia*. |
| `~/expect_stop/<node>` | `std_srvs/Trigger` | Uno por cada nodo bajo demanda: "Voy a detener este a propósito." Véase *Nodos bajo demanda*. |
| `~/simulate_estop_button` | `std_srvs/SetBool` | Presionar o soltar el botón a mano. Existe solo mientras `simulated_estop_button` es verdadero. **Solo SIM o sin puerto**: se rechaza, diciendo por qué, mientras USB o WiFi está abierto. |
| `~/simulate_arm_fault` | `barc_interfaces/SimulateFault` | Hacer que el brazo informe una falla. Existe solo mientras `simulated_arm_faults` es verdadero. **Solo SIM o sin puerto**, igual que el botón. |

### Llama a
| Servicio | Tipo | Propósito |
|---------|------|---------|
| `mode_manager/raise_alarm` | `barc_interfaces/RaiseAlarm` | La alarma que juzgó. |
| `arm_control/estop` | `std_srvs/SetBool` | El paro de emergencia del brazo por USB y WiFi: `true` lo acciona, `false` lo libera. Véase *El paro de emergencia, en ambos sentidos*. |
| `arm_control/set_drives` | `barc_interfaces/SetDrives` | Los drivers del brazo por USB y WiFi, una máscara (bit j = `joint_(j+1)`) desde `SystemState.drives`. Véase *Los drivers, de la misma manera*. |

## Parámetros

| Nombre | Por defecto | Notas |
|------|---------|-------|
| `core_nodes` | `mode_manager`, `link_manager`, `motion_controller`, `input_router` | Deben estar. Que falte es una alarma. `input_router` es núcleo porque es la única puerta: sin él no entra el comando de nadie. `link_manager` es núcleo porque sin él no se abre ni se cierra ningún puerto. |
| `optional_nodes` | `routine_manager`, `tool_manager` | Puede que simplemente no se hayan lanzado. **El lanzador lo sobrescribe**, véase abajo. |
| `on_demand_nodes` | `gamepad_driver` | Se encienden y apagan mientras el resto corre. Véase *Nodos bajo demanda*. Un nodo listado aquí y en `optional_nodes` es bajo demanda; uno en `core_nodes` nunca lo es. |
| `restart_hint` | `""` | Se añade al remedio de un nodo núcleo, si la instalación tiene uno. |
| `check_rate` | 2.0 | Hz. |
| `restart_grace` | 35.0 | s. El límite de paciencia de `expect_restart` y `expect_stop`, no su duración. Pasado ese límite, la ventana expira. |
| `heartbeat_timeout` | 3.0 | s. Silencio antes de que un nodo cuente como ausente. |
| `joint_state_timeout` | 1.0 | s. Silencio antes de que el enlace cuente como caído. |
| `startup_grace` | 20.0 | s. Véase abajo. |
| `alarm_debounce` | 3 | Revisiones malas consecutivas antes de levantar. |
| `joint_names` | `joint_1`..`joint_6` | Las juntas cuyo recorrido se verifica, en el orden de los límites. |
| `joint_limits_lower` | del URDF | rad. Contra qué se verifica el recorrido. |
| `joint_limits_upper` | del URDF | rad. |
| `joint_limit_margin` | 0.02 | rad. Una junta estacionada sobre su tope no es una falla. |
| `simulated_estop_button` | true | **La costura**: si esta instalación puede simular el botón. Cuando puede, el puerto decide cuándo: nunca por USB ni WiFi. |
| `simulated_arm_faults` | true | La misma costura para `/arm_fault`. |

**`startup_grace` no es cortesía.** `launch_barc.sh` levanta los nodos con varios
segundos de separación, y alarmar por uno que aún no se ha lanzado volvería
inutilizable el sistema justo cuando se está arrancando. No se juzga nada mientras
dura: la revisión regresa temprano e informa `busy`, de modo que tampoco se
publica `/active_alarms`. `/link_ok` se publica todo el tiempo.

### Cómo lo arranca el lanzador

`launch_barc.sh` ejecuta este nodo **en segundo lugar**, justo después de
`mode_manager` y antes de `link_manager`, y a mano en lugar de mediante
`launch/system_watchdog.launch.py`:

```
ros2 run barc_system_watchdog system_watchdog --ros-args -p core_nodes:="[...]" -p optional_nodes:="[...]" -p on_demand_nodes:="[...]"
```

En segundo lugar porque es el único publicador de `/link_ok` y el que responde a
`expect_restart`, y `link_manager` no pasa al reinicio de relojes sin `/link_ok`.
No juzgar un sistema a medio arrancar es tarea de `startup_grace`: los nodos
núcleo posteriores se lanzan en los siguientes 12 s y laten antes de que termine.
`launch/system_watchdog.launch.py` expone solo `startup_grace` y
`simulated_estop_button`, y las dos listas son exactamente lo que el lanzador debe
calcular, por lo cual no se usa ese camino.

`core_nodes` sale de la misma lista que informa `launch_barc.sh --status`:
`mode_manager link_manager motion_controller input_router`. La lista opcional no
puede salir de **mirar qué está corriendo**, porque aún no corre nada: es lo que
pide este lanzamiento, más lo que ya estuviera en marcha. Los candidatos del
lanzador son más amplios que el valor por defecto de este paquete: `routine_manager
tool_manager barc_gui barc_translator`, de modo que la interfaz normalmente
termina también en la lista vigilada. El mando nunca está entre ellos: el lanzador
siempre lo pasa como bajo demanda, se haya pedido o no, porque puede encenderse más
tarde desde la interfaz o un terminal (véase *Nodos bajo demanda*). Un nodo
opcional pedido que no logra arrancar no levanta nada, porque de un nodo opcional
solo se habla una vez que ha latido y se ha quedado callado
(`alarm_rules.nodes_alarm`), y el conteo final del lanzador lo nombra.

**De esos, `barc_gui` solo escucha.** Se suscribe a `/node_heartbeat` para dibujar
el panel (`barc_gui/src/bridge.cpp`); `barc_translator` construye un
`barc_utils.heartbeat.Heartbeat`. Un nodo de la lista opcional que nunca ha hablado
se ignora en silencio, que es lo que compra el que la verificación de nunca
apareció sea solo para núcleo, de modo que nombrar a `barc_gui` ahí es inofensivo.
También significa que un `barc_gui` que muere o se cuelga no se ve aquí, porque no
envía latido.

Si ya hay un watchdog en marcha, el lanzador lo deja en paz ("already up, left
alone: watchdog"). El que está corriendo conserva las listas con que se arrancó.

## `/link_ok`

Dice si el brazo está hablando: `/joint_states` está llegando, más fresco que
`joint_state_timeout`. En simulación el sustituto del brazo es el simulador; por
USB y WiFi las muestras son las del firmware, a través del agente micro-ROS. La
misma prueba sirve para los tres puertos.

`mode_manager` condiciona todo movimiento a esto, mediante su parámetro
`require_link_for_motion` (por defecto true).

Deliberadamente **no** se filtra contra un conteo: a 200 Hz, un segundo de
silencio ya son doscientos mensajes ausentes, y esperar más para admitir que el
brazo se fue no es prudencia.

**Se republica en cada revisión, no solo cuando cambia**, y con el perfil por
defecto (volátil). Ambas mitades importan, y son lo contrario de la elección hecha
para `/estop_button` una sección más abajo. `mode_manager` le da una fecha de
vencimiento al informe (el silencio deja de autorizar movimiento), de modo que un
tópico que solo hablara al cambiar se vería exactamente como un watchdog muerto. Y
como este publicador es volátil, un lector que pidiera `TRANSIENT_LOCAL` sería
incompatible en QoS y nunca se conectaría.
[`test_estop_qos.py`](../../../projects/barc/ros2_ws/src/barc_mode_manager/test/test_estop_qos.py)
en `barc_mode_manager` fija ambos lados de esa asimetría.

## El paro de emergencia, en ambos sentidos

La tarea en el brazo es idéntica sin importar cómo empiece (desenergizar y
detener), y solo la propagación difiere. El protocolo completo está en el
[README de `barc_mode_manager`](barc_mode_manager.md#the-estop-follows-iso-13850).
Este nodo es la mitad que toca el brazo.

```
physical  button --> firmware (no ROS) --> /estop_button --> mode_manager: latches
                     (HERE instead, simulated, with SIM or no port)
virtual   mode_manager latches --> HERE --> arm_control ~/estop --> firmware
                                   firmware --> ExecStatus.stop --> arm_control
                                   (with SIM or no port: logged, no more)
```

**Entrante**: `/estop_button` lleva el botón físico: el firmware lo publica por USB
y WiFi, y este nodo con el simulador o sin puerto. Se publica **al cambiar, nunca
con un temporizador**: un nodo que repitiera "no presionado" dos veces por segundo
estaría afirmando algo que no puede saber, y pelearía con cualquier otra cosa que
maneje el tópico. Es retenido, de modo que un `mode_manager` que arranque más tarde
se entera de que el botón está abajo en lugar de creer que el brazo es seguro de
mover.

**Publicarlo retenido solo funciona si el otro extremo lo lee retenido**, y esa es
la mitad que vive en el otro paquete: `mode_manager` se suscribe a este tópico con
`TRANSIENT_LOCAL` y a `/link_ok` con el perfil volátil por defecto. Leído de una
sola manera es incoherente; son los dos publicadores de aquí los que lo hacen
correcto, y `test_estop_qos.py` es lo que impide que alguien los ordene hasta
hacerlos coincidir. El síntoma de equivocarse con `/estop_button` es específico y
grave: reinicia la capa de aplicación con el botón presionado y `mode_manager`
regresa informando IDLE con los tres permisos verdaderos.

**Saliente**: un paro virtual se ordena **observando `estop_sw`** en
`/system_state`, no con una llamada de servicio (`ArmBridgeMixin._on_state`). Pasar
por el tópico de estado es lo que impide que el hardware y el estado informado
discrepen: si la GUI pudiera desenergizar el brazo sin que `mode_manager` lo
supiera, los dos se separarían en la única situación en que no deben.

**La orden dice STOP.** No dice qué juntas desenergizar: eso es política del
firmware y nunca debe viajar como un mensaje de ROS. J2, J3 y J5 sostienen el
brazo contra la gravedad, y una configuración obsoleta que las omitiera
convertiría un paro de seguridad en una caída.

**Por USB y WiFi la orden pasa por `arm_control`**, el único nodo que habla con el
firmware. `_command_arm_estop` (en `arm_bridge.py`) llama a su `~/estop`
(`std_srvs/SetBool`) con `estop_sw`: `true` cuando el paro está enclavado y
`false` en el rearmado. `arm_control` lo publica como `arm_interfaces/Estop` y lo
repite cada `estop_repeat` segundos (0.5 por defecto) mientras se mantiene. Del
lado del firmware el paro frena cada junta a su desaceleración máxima (no a lo
largo de la trayectoria), vacía su anillo, corta los drivers salvo J2, J3 y J5, y
permanece detenido hasta que se libera. La llamada nunca bloquea este nodo: sale
con `call_async`, y una línea dice cómo le fue:

| Qué ocurrió | La línea en `/ui/event_log` |
|---|---|
| `arm_control` tomó el paro | WARN "STOP sent to the arm over USB" (o WiFi) |
| `arm_control` tomó la liberación | INFO "stop release sent to the arm over USB" |
| `arm_control` lo rechazó | WARN "STOP not sent to the arm over USB: `<why>`" (igual para una liberación) |
| `arm_control` no está, o no respondió dentro de `ARM_ESTOP_TIMEOUT` (1 s) | WARN "STOP not sent to the arm over USB: arm_control did not answer; the motion is held through motion_controller" |
| lo mismo para una liberación | WARN "stop release not sent to the arm over USB: arm_control did not answer; the arm stays stopped: stop and rearm again" |
| con el simulador o sin puerto | WARN "[sim] would be sent to the arm: STOP (no firmware connected)" |

Un paro que no se confirmó se vuelve a enviar, sin ruido, en cuanto el servicio de
`arm_control` está disponible (`_retry_arm_estop`, llamado en cada revisión),
mientras el paro siga en pie: un `arm_control` que arranca o se reinicia no guarda
ningún paro propio. Mientras tanto el movimiento se mantiene retenido de todos
modos: `motion_controller` sostiene el brazo en el flanco del paro y
`mode_manager` rechaza todo movimiento hasta el rearmado.

**El rearmado sigue siendo de `mode_manager`.** Una liberación desde aquí limpia
solo el paro del host en el firmware; con el botón físico abajo, `rearm` se
rechaza y el firmware mantiene `STOP_BUTTON` hasta que se suelta el botón.

### Los drivers, de la misma manera

Los drivers se ordenan igual que el paro: **observando `drives`** en
`/system_state`, la máscara de los drivers que `mode_manager` ordena encendidos.
Es 63 cuando el brazo está armado y 0 cuando está desarmado (también en un paro,
cuyo propio corte no necesita orden, pero la máscara se envía de todos modos para
que el firmware los mantenga apagados tras la liberación), y otra máscara después
de que se cambió un driver a mano. Cada cambio de la máscara va al `~/set_drives`
de `arm_control` (`barc_interfaces/SetDrives`), que envía `arm_interfaces/Drives`,
con `armed` = `drives_enabled`: si la orden es el armado de BARC. Energizado no es
armado: los seis encendidos a mano salen como 63 con `armed` en falso, y un cambio
de `armed` solo también se envía. El firmware recibe solo la máscara;
`arm_control` conserva `armed` para la regla propia de BARC (ni cero ni cambio de
modo de control mientras esté armado). Un solo booleano no podría decir "solo J2,
J3 y J5" ni "todos los drivers menos uno", y por eso la orden es una máscara.

| Qué ocurrió | La línea en `/ui/event_log` |
|---|---|
| `arm_control` tomó la orden | INFO "drives on sent to the arm over USB" (el armado), "every driver on by hand ...", "drives off ...", o "drivers J1, J2, J3, J5, J6 on, the rest off ..." |
| `arm_control` la rechazó | WARN "drives on not sent to the arm over USB: `<why>`" |
| `arm_control` no está | WARN "drives on not sent to the arm over USB: arm_control is not answering" |
| con el simulador o sin puerto | INFO "[sim] would be sent to the arm: drives on (no firmware connected)" |

No se reintenta: con los drivers apagados el brazo no sigue el HOME que viene
después, la meta de `motion_controller` falla diciéndolo, y el operador desarma y
vuelve a armar. Si el firmware obedeció no es asunto de este nodo juzgarlo:
responde en `ExecStatus.drives`, y `arm_control` lo publica en `/arm_readiness`.

### El puerto decide quién los maneja

Con el simulador, o sin puerto, nadie más puede manejar `/estop_button` ni
`/arm_fault`, así que este nodo lo hace: el botón mediante `~/simulate_estop_button`,
que es lo que permite demostrar toda la secuencia de la ISO 13850 sin un hongo que
girar (presionar, ver cómo se rechaza `rearm`, soltar, rearmar), y las fallas
mediante `~/simulate_arm_fault`. Este es el bloque `seams.py`.

**Simular un accionamiento es inofensivo; simular una liberación no lo es.**
Liberar un enclavamiento físico desde software es exactamente lo que el protocolo
existe para impedir. Así que en el momento en que `/link_state` dice USB o WiFi, el
botón y las fallas son del propio brazo, informados por su firmware a través del
agente micro-ROS, y este nodo los suelta:

- su publicador de `/estop_button` se **destruye**, no solo se silencia, para que su
  última muestra retenida no se entregue a un lector que se una después; una
  segunda voz en ese tópico sería software capaz de contradecir al hongo;
- ambos servicios siguen existiendo y **rechazan**, diciendo por qué: "the stop
  button is the arm's own over USB: its firmware reports it, and it is not
  simulated";
- una línea INFO en `/ui/event_log` lo dice ("over USB the stop button and the arm
  faults come from the arm's firmware: not simulated").

De vuelta en el simulador o sin puerto, el publicador se crea de nuevo y el botón
simulado se republica en la posición en que se dejó, con una línea que lo dice.
`simulated_estop_button` y `simulated_arm_faults` dicen si una instalación tiene
las costuras; el puerto dice cuándo aplican, y nadie cambia un parámetro para pasar
al brazo real.

El `/estop_button` del firmware tiene que ser lo que era el de este nodo:
`std_msgs/Bool`, RELIABLE y TRANSIENT_LOCAL, para que la suscripción retenida de
`mode_manager` lo reciba, incluida la muestra ya publicada cuando se une.

## Qué deduce, y qué se le informa

Dos cosas distintas, y mantenerlas separadas es la clave.

**Deducido desde ROS**, porque eso es lo que este nodo puede ver (`nodes_alarm` y
`joint_limit_alarm` en `alarm_rules.py`):

| Condición | Alarma | Severidad |
|-----------|-------|----------|
| Una junta fuera de su recorrido | `ALARM_JOINT_LIMIT` | `HALT` |
| `motion_controller` dejó de latir | `ALARM_OTHER`, nombrándolo | `HALT` |
| Otro nodo **núcleo** dejó de latir | `ALARM_OTHER`, nombrándolo | `BLOCK` |
| Solo nodos **opcionales** (o bajo demanda) dejaron de latir | `ALARM_OTHER`, nombrándolos | `NOTICE` |
| Un nodo **núcleo** que nunca apareció | `ALARM_OTHER`, nombrándolo | `BLOCK` |
| Un nodo que se informa degradado | `ALARM_OTHER`, sus propias palabras | `BLOCK` |
| Solo **`link_manager`** informándose degradado | `ALARM_OTHER`, sus propias palabras | `NOTICE` |

**Que un nodo se calle son tres respuestas distintas, no una.** Con el nodo que
mueve el brazo ausente, detener es discutible, pero decir `HALT` mantiene honesto
el estado informado. Otro nodo núcleo es `BLOCK`: nada del brazo ha cambiado y su
posición sigue siendo confiable, así que basta con rechazar trabajo nuevo.

**Perder un nodo opcional solo advierte.** No tiene ningún privilegio sobre el
brazo: una pantalla o una botonera que se va no se lleva nada consigo, y
cerrar la ventana de la interfaz no detiene nada. Hacerlo `BLOCK` dejaría al brazo
rechazando todo comando porque alguien cerró la GUI, lo cual es a la vez una
mentira sobre el peligro y la forma más rápida de enseñar a un operador que las
alarmas son ruido. De todos modos se informa, con el mismo detalle, de modo que la
desaparición nunca es silenciosa. Y la línea del remedio sigue la severidad: los
nodos núcleo reciben *"restart the application layer, and check its log"*, uno
opcional recibe *"it blocks nothing; launch it again whenever you like"*.

**Nunca aparecer se verifica solo para los nodos núcleo.** Un nodo opcional que
nunca se lanzó no produce nada en absoluto, ni siquiera un aviso.

Solo una de estas llega a ser la alarma **levantada**. La revisión de nodos
devuelve la primera de silencioso / nunca apareció / degradado que encuentra, y
entre las tres revisiones la prioridad es falla del brazo, luego recorrido de las
juntas, luego nodos. De todos modos se informa todo lo encontrado; esa distinción
tiene su propia sección más abajo.

**Informado por el brazo** en `/arm_fault`, y aquí solo traducido
(`arm_fault_alarm` en `alarm_rules.py`):

| Falla | Alarma | Severidad |
|-------|-------|----------|
| `FAULT_TILT_WARN` | `ALARM_TILT` | `HALT` |
| `FAULT_TILT_CRITICAL` | `ALARM_TILT` | **`DEENERGISE`** |
| `FAULT_ENCODER_LOST` | `ALARM_ENCODER_LOST` | `HALT` |
| `FAULT_ENCODER_BUS` | `ALARM_ENCODER_BUS` | `HALT` |
| `FAULT_DRIVER` | `ALARM_DRIVER_FAULT` | `HALT` |
| `FAULT_FOLLOWING` | `ALARM_ENCODER_MISMATCH` | `HALT` |

**Las palabras son de este nodo.** `ArmFault` vive en `arm_interfaces`, con
tamaños fijos para el firmware: un número de falla y un número de `joint` (1..6, 0
cuando la falla no es de ninguna junta), sin encabezado ni texto. El detalle y la
acción de cada falla se escriben aquí, con la junta mostrada como "(joint_N)": "no
encoder reading (joint_3)", "driver de-energised for no reason (joint_5)", "a joint
does not follow its order (joint_2)". Un número de falla que este nodo no conoce
es "the arm reports an unknown fault (N)", `ALARM_OTHER`, `HALT`.

**Los umbrales no están aquí, y no deben estarlo.** El firmware tiene el sensor y
tiene que actuar sobre él esté ROS escuchando o no, de modo que un límite de
inclinación que viviera en un parámetro de ROS sería una segunda opinión que se
equivoca justo cuando importa. El brazo nombra la falla; este nodo la mapea. Ese
mapeo es una tabla, no un juicio: la decisión ya se tomó donde está el sensor.

### Núcleo y opcional

Un nodo **opcional** puede que simplemente no se haya lanzado, y alarmar por uno
que nadie pidió enseña a un operador que el estado de alarma no significa nada.

Pero ser opcional compra silencio sobre **no aparecer**, no sobre **morir**: un
nodo que estaba corriendo y se quedó callado sigue siendo una caída, y se informa
igual sin importar en qué lista esté. Esa es toda la distinción: ausente frente a
ido. Lo que ser opcional cambia es la severidad, `NOTICE` en lugar de `BLOCK`, de
modo que el brazo sigue funcionando mientras el operador lo lee.

Un nodo opcional que nunca existió no levanta nada; el mismo nodo matado mientras
corría levanta tras `heartbeat_timeout` más `alarm_debounce` revisiones,
nombrándolo.

### Nodos bajo demanda

Un nodo **bajo demanda** se enciende y se apaga mientras el resto corre: el mando,
desde el menú Utilidades de la interfaz o `barc_cmd.sh pad on|off`, ambos mediante
[`projects/barc/scripts/gamepad.sh`](../../../projects/barc/scripts/gamepad.sh).
Para él, irse tampoco es una falla en sí, y este nodo no puede distinguir un paro
que se pidió de una caída: ambos son un latido que se detiene. Por eso quien lo
detiene lo avisa primero, mediante `~/expect_stop/<node>`, como un reinicio lo
hace mediante `~/expect_restart`:

| Qué ocurre | Qué hace este nodo |
|--------------|---------------------|
| Nunca se encendió | Nada: no falta, como un nodo opcional |
| Detenido tras su aviso | Olvidado en cuanto lleva callado `BACK_FRESH` (1.5 s), antes de que el tiempo de espera del latido pudiera llamarlo silencioso: nada listado, nada levantado, y una línea `<node> stopped on request; watched again when it beats` en `/ui/event_log`. Vigilado de nuevo desde su primer latido cuando se vuelve a encender |
| Callado sin aviso | Murió por sí solo: listado y levantado como lo es un nodo opcional, `NOTICE`, que no bloquea nada |
| Aviso, y aún latiendo tras `restart_grace` | El aviso se descarta y se vigila como siempre |

Un aviso para un nodo que ya está callado también lo olvida: apagar un mando que
murió es el operador diciendo que no se quiere, y su `NOTICE` se va.
`test/test_on_demand.py` fija las cuatro filas. El bloque vive en `notices.py`.

### El remedio para un nodo núcleo es siempre "reiniciar la capa"

Nunca "lanzar ese nodo". Un nodo colgado en lugar de muerto sigue teniendo sus
tópicos, y lanzar otro encima da dos instancias peleando por ellos. Una sola
instrucción cubre ambos casos y no puede producir eso.

Un nodo **opcional** es la excepción, y solo porque el peligro que crea es nulo:
no se bloquea nada, de modo que el remedio lo dice: *"it blocks nothing; launch it
again whenever you like"*. Reiniciar toda la capa para recuperar una botonera sería una cura más pesada que la enfermedad.

`restart_hint` se añade al remedio núcleo (`restart the application layer:
<hint>`), para instalaciones donde "reiniciar la capa" necesita un comando o una
ubicación para ser accionable. Está vacío por defecto, y `launch_barc.sh` no lo
fija.

## Informa toda condición, y levanta una

Se ejecutan todas las verificaciones: un cortocircuito escondería cada falla tras
la primera. Con el brazo fuera de su recorrido, nadie preguntaría si un nodo
también se calló, y una interfaz que preguntara "cuántas alarmas hay" solo podría
inventar la respuesta.

Toda condición encontrada se publica en **`/active_alarms`**
(`barc_interfaces/ActiveAlarms`, retenido). Lo que se **levanta** mediante
`mode_manager/raise_alarm` es una sola, la primera en orden de prioridad: falla
del brazo, luego recorrido de las juntas, luego nodos.

Hay **tres verificaciones, así que como máximo tres entradas**, no una por nodo: la
verificación de nodos produce una sola `Alarm` cuyo detalle nombra a todos los que
encontró, como en `stopped responding: motion_controller, input_router`. La lista
es una lista de *condiciones*, no de nodos.

```
/active_alarms      everything wrong, for reporting
raise_alarm         the first in priority, for deciding
```

Mantenerlas separadas es la clave. Una lista es para que un humano lea una
pantalla; una decisión necesita una sola respuesta, y el orden que la produce se
eligió por una razón: que el brazo esté fuera de su recorrido tiene prioridad
sobre que un nodo esté callado, porque lo uno es de la máquina y lo otro del
software que la vigila. El orden se fija en `JudgingMixin._check` (`judging.py`).

El tópico es **retenido**, de modo que una interfaz que se abra más tarde igual
se entera de lo que está mal, y una lista vacía se publica como una respuesta
real y no callando.

**Los códigos no se redefinen en `Alarm.msg`.** `cause` y `severity` toman los
`ALARM_*` y `SEVERITY_*` de `SystemState`, que es donde los lee la máquina de
estados. Dos listas que tienen que coincidir para siempre terminan por no
hacerlo, y un código renumerado seguiría compilando mientras significa otra cosa
en silencio.

## Un reinicio deliberado se anuncia, porque no se puede distinguir

Este nodo no puede ver la diferencia entre un nodo que se cayó y uno que alguien
mató a propósito. Ambos se ven idénticos: el latido se detiene.

Eso convertiría el remedio en la enfermedad. "Reiniciar la capa de aplicación" es
lo que casi toda alarma de nodo le dice al operador que haga, y hacerlo mata los
nodos, este nodo los echa en falta, y levantaría un **HALT** que bloquea el brazo
inmediatamente después de haberlo arreglado:

```
ALARM halt (fault): stopped responding:
    motion_controller, input_router, routine_manager
```

Así que quien está por matar nodos lo dice primero, mediante **`~/expect_restart`**.
`restart_app.sh`, `restart_clock_nodes.sh` y `link_manager` lo llaman antes de
matar nada. `link_manager` lo llama antes del reinicio de relojes que ejecuta
sobre el reloj del puerto (`restart_clock_nodes.sh sim` o `real`), que reinicia
`motion_controller` y `tool_manager`, y los dos se callan los segundos que eso
toma.

**No apaga la vigilancia.** Las condiciones se siguen evaluando y se siguen
publicando en `/active_alarms`. Lo que se detiene es que un nodo ausente se
convierta en una *alarma* mientras dura la ventana, y los nodos que se reinician
tampoco se listan: un nodo que dejó de latir dentro de la ventana, y uno visto
saliendo de ella (un latido y medio sin latido) que ha vuelto y aún se está
asentando. El `motion_controller` relanzado, por ejemplo, dice "no /system_state"
hasta que el estado retenido le llega. Aún no son hechos, y listarlos pondría
"stopped responding" en cada pantalla durante los segundos entre la muerte y el
primer latido. Si uno no regresa, o no se asienta, la ventana expira y se lista, y
se levanta, como siempre.

**Solo se callan los nodos.** Una falla del brazo o una junta fuera de su
recorrido siguen alarmando durante un reinicio, y ese es el sentido de hacerlo por
verificación en lugar de con un silenciamiento general: alguien que reinicia
software no explica que el brazo se desplome.

**La ventana se cierra cuando la capa regresa, no cuando se agota el
temporizador.** `restart_grace` es un límite de paciencia, no una duración: dejar
que se agote por completo convertiría cada reinicio en media minuto en que un nodo
podría morir de verdad sin que nadie lo dijera.

Solo se cierra después de haber **visto** a alguien salir. El anuncio llega *antes*
de la muerte, de modo que durante los primeros segundos todo sigue vivo; sin esa
condición la ventana se cerraría antes de que empezara lo que existe para cubrir.
Salir es callarse: un nodo que se informa degradado sigue ahí, y tomarlo por una
salida cerraría la ventana en cuanto se recuperara, antes de que nadie fuera
matado.

Y **de vuelta significa que todo nodo late dentro de un latido y medio**
(`BACK_FRESH`, 1.5 s), no dentro del tiempo de espera del latido. Los nodos de un
reinicio se matan juntos y regresan uno por uno; juzgado por el tiempo de espera,
el primero en volver cerraría la ventana mientras el último latido del que aún
arranca es más joven que 3 s, y ese se leería como "stopped responding" un momento
después, con la ventana ya cerrada.

**Y cuando nadie se va, el temporizador la cierra.** Tras `restart_grace` segundos
la ventana expira pase lo que pase, y un nodo núcleo ausente vuelve a ser una
alarma. Es la red de seguridad para quien anuncia y luego no mata a nadie, o mata
y nunca relanza.

Ambos extremos usan `time.monotonic()`: con el reloj de ROS, un nodo con
`use_sim_time` haría que la ventana durara lo que diga Gazebo, y un nodo podría
morir dentro de ella sin que se informara. En un arranque desde el ícono del
escritorio el anuncio llega durante el periodo de gracia del arranque, antes de que
este nodo esté juzgando algo, de modo que nunca se ve a nadie irse y volver, y es
la expiración lo que termina la ventana. `test/test_restart_window.py` anuncia un
reinicio, no mata a nadie, y verifica que `not running: motion_controller` se
levanta una vez que la ventana se agota. El bloque vive en `notices.py`.

## Un enlace perdido no es una alarma aquí

`link_manager` se informa **degradado** solo en `LINK_LOST`, mientras relanza una
pieza del puerto abierto que murió, y dice cuál en su detalle. Eso llega aquí como
cualquier otro latido degradado, pero un `BLOCK` no bloquearía nada nuevo: con
`/link_state` fuera de `CONNECTED`, `mode_manager` ya está `DISCONNECTED` y ya ha
retirado todos los permisos.

Lo que haría un `BLOCK` es **enclavarse**. Este nodo nunca llama a `clear_alarm`,
así que una vez que el enlace regresara el encabezado pasaría de `DISCONNECTED`
directo a `ALARM "link_manager: ..."`, con `/active_alarms` ya vacío: un paro sin
causa que encontrar, que es exactamente lo que este nodo existe para no producir.
Un `link_manager` degradado es NOTICE, no BLOCK: la pérdida de enlace ya bloquea
mediante `DISCONNECTED`.

Así que cuando **todo** latido degradado viene de `link_manager`, la alarma es
`NOTICE`: aún levantada, aún en `/active_alarms` y en el registro de eventos con
las palabras del propio nodo, y sin bloquear nada. `mode_manager` muestra un
`NOTICE` en lugar de entrar en `ALARM`, de modo que al reconectar el modo vuelve a
`IDLE`. Si otro nodo está degradado en la misma revisión se queda en `BLOCK`: ese
síntoma no es uno que `DISCONNECTED` cubra. `mode_manager` retira el `NOTICE` por
sí solo una vez que este nodo deja de listar su causa en `/active_alarms` (véase
*Las alarmas dicen qué HACEN* en el
[README de `barc_mode_manager`](barc_mode_manager.md#alarms-say-what-they-do)).

## Lo que dijo el brazo pertenece a su sesión

Una falla de `/arm_fault` se conserva mientras dura el puerto: la última recibida
permanece en `/active_alarms`, y se vuelve a levantar cada veinte revisiones
(`RERAISE_EVERY`), hasta que el brazo diga `FAULT_NONE`. Tras un Close nada dice
eso, porque el puerto ya no está, así que una falla se olvida al salir de
CONNECTED.

Por eso este nodo lee `/link_state` (retenido, el mismo perfil que `mode_manager`)
y, **al salir de CONNECTED** (hacia `LINK_LOST`, `DISCONNECTING`, lo que sea) olvida
la última `/arm_fault` y las últimas posiciones de las juntas, con una línea en el
registro (`forgetting the arm fault of the session that ends (...)`). Una
conexión es una sesión; un brazo real que sigue con la falla la informa de nuevo
cuando regresa, y ese informe es el que cuenta. Las posiciones de las juntas se
van por la misma razón: una junta que quedó fuera de su recorrido seguiría
levantando `JOINT_LIMIT` en NO_PORT a partir de la última muestra de la sesión
vieja. El bloque vive en `readings.py` (`_on_link_state`).

**Solo al salir de CONNECTED**, no en cualquier otra fase: `link_manager` republica
CONNECTING a medida que avanza su detalle, y un puente que informa una falla
mientras el enlace aún se está haciendo no debe verla borrada por el paso
siguiente. Y **este nodo sigue sin limpiar nunca una alarma** en `mode_manager`: si
la alarma enclavada sobrevive al Close se decide allá, donde se conservan el paro
y las alarmas de seguridad.

`test/test_session_fault.py` lo fija: una falla informada en CONNECTED desaparece
tras CONNECTED -> DISCONNECTING, y una informada durante CONNECTING sobrevive al
siguiente CONNECTING.

## Severidad: lo que HACE una alarma

Las categorías son las de la IEC 60204-1, y la que **falta** es la que más
importa.

```
NOTICE       shown and logged; nothing blocked
BLOCK        start nothing new; what is running may finish
HALT         controlled stop NOW, power kept          (cat. 2)
DEENERGISE   power removed, rearm required           (cat. 0)
```

**Nada se desenergiza salvo que el brazo realmente se esté volcando.**
Desenergizar una junta cargada por la gravedad para proteger a alguien puede crear
el peligro que quería evitar: el brazo cae. Un encoder perdido es grave para la
máquina y peligroso para nadie, así que detiene el brazo y lo deja sosteniéndose.

`FAULT_TILT_CRITICAL` es la única excepción, y se la gana. Pasado el punto de
vuelco, el conjunto se está volcando por gravedad; sostener la posición es una
ficción, los motores están siendo arrastrados, y seguir energizado los daña sin
ayudar a nadie. Es también el único peligro que el sistema puede ver y una persona
no, que es exactamente lo que cubre el botón de paro en sentido contrario.

**Si estás añadiendo una alarma y buscas `DEENERGISE`, la respuesta es casi
seguro `HALT`.**

Obsérvese también que un nodo que muere es `BLOCK` o `NOTICE`, nunca `HALT`, con
la única excepción de `motion_controller`, en la tabla de arriba. Nada del brazo
ha cambiado, su posición sigue siendo confiable, y trabarlo entre dos puntos
enseñados porque murió el gestor de la pinza es el tipo de reacción exagerada que
enseña a los operadores a ignorar las alarmas.

**`DEENERGISE` es la única alarma sobre la que este nodo actúa por sí mismo.**
Todo lo demás se informa a `mode_manager` y se deja allí; levantar un `DEENERGISE`
también llama a `_command_arm_estop(True)` en el acto (`AlarmsMixin._raise`,
`alarms.py`). Sale así y no mediante `estop_sw` porque es una falla que el sistema
detectó, no un paro que alguien pidió: el brazo termina igualmente desenergizado,
y el estado informado sigue diciendo ALARM y no ESTOP, que es la descripción
honesta. El corte de energía se libera cuando `mode_manager` deja de mostrar la
alarma (`_follow_power_cut`, `arm_bridge.py`).

**Levantar nunca bloquea.** La alarma sale con `call_async` y no se espera, y si
`mode_manager/raise_alarm` no está listo la condición se escribe en el registro. Un
watchdog que pudiera ser detenido por el nodo al que informa se quedaría callado en
el momento exacto en que importa. La misma causa se vuelve a levantar cada veinte
revisiones consecutivas en lugar de dos veces por segundo, lo que mantiene
verdadera la alarma mientras la condición persiste sin enterrar el registro.

**Nunca llama a `clear_alarm`.** Que la condición desaparezca no equivale a que el
operador la haya visto. Es él quien la limpia, y si aún está ahí este nodo la
vuelve a levantar en la siguiente revisión: el ciclo autocorrector alrededor del
cual está construido `mode_manager`.

## Ocupado no es degradado

`Heartbeat.busy()` significa trabajando y posiblemente lento para responder;
`degraded()` significa que algo anda mal. Mantenerlos separados es lo que permite
que una rutina en curso siga siendo ordinaria. Un watchdog que no pudiera
distinguirlos alarmaría en cada movimiento o aprendería a ignorar las alarmas que
importan.

## En qué reloj corre este nodo

**Reloj de pared.** No se lanza con `use_sim_time`, y no necesita estarlo: nunca
habla con el simulador, y todo lo que mide (cuánto hace desde un latido, cuánto
desde `/joint_states`) es tiempo real transcurrido, tomado con
`time.monotonic()`.

Hay una segunda razón, particular de este nodo: **un watchdog sobre un reloj que
Gazebo puede pausar es un watchdog que deja de vigilar.** Pausar el simulador para
mirar algo es exactamente cuando las edades que lleva deben seguir avanzando, y
con `use_sim_time` todas se congelarían mientras el brazo queda ahí sin vigilancia.

El mismo razonamiento alcanza a los nodos que vigila. Su temporizador de latido
(`barc_utils.heartbeat`) corre sobre el reloj estable del sistema incluso en un
nodo lanzado con `use_sim_time`, de modo que un latido dice si el executor de ese
nodo está girando, no si `/clock` avanza. **Un simulador en pausa no levanta un
HALT**: con el reloj del nodo, una pausa de Gazebo silenciaría los latidos de
`motion_controller` y `tool_manager`, y este nodo los declararía muertos tras
`heartbeat_timeout`. Sus otros temporizadores sí siguen a `/clock`; solo el latido
corre sobre el reloj estable.

La regla general, lo que cuesta `/clock` por suscriptor, y qué nodos lo llevan
están en [`architecture.md`](../barc/architecture.md#the-two-clocks) bajo *Los dos
relojes*.

Gira sobre un `MultiThreadedExecutor` con cada callback en un único
`ReentrantCallbackGroup`, de modo que la revisión periódica nunca queda bloqueada
tras un latido entrante o la llamada de servicio que ella misma hace.

## Si lo vas a extender

**Para vigilar un nodo nuevo**: añádelo a `core_nodes`, `optional_nodes` o
`on_demand_nodes`. Solo necesita construir un `Heartbeat`; no se le exige nada más.
Si es opcional o bajo demanda, `launch_barc.sh` también tiene que conocerlo
(`OPTIONAL_NODES`, `ON_DEMAND_NODES`): la lista que pasa se construye allí, y el
valor por defecto del parámetro nunca llega al sistema real. Un nodo núcleo nuevo
va en su `APP_NODES`.

**Para añadir una falla detectable**: añade una función pura a `alarm_rules.py`
que devuelva `(cause, severity, detail, action)` o `None`, añade un método
`_check_*` delgado en `judging.py` que la llame, y llámalo en `_check` junto a los
demás, ubicándolo en la lista por orden de severidad: el orden de la lista decide
cuál se *levanta*, y todo lo que hay en ella se *informa*. Dale una `action` que un
operador pueda realmente ejecutar: una alarma sin salida es una máquina que se ha
detenido por razones propias. Añade sus casos a `test/test_alarm_rules.py`.

**Para conectar hardware real**: no hay nada que configurar. Con USB o WiFi
abiertos el firmware maneja `/estop_button` y `/arm_fault` y este nodo deja de
simularlos (*El puerto decide quién los maneja*), y la orden saliente va al
firmware mediante el `~/estop` de `arm_control` (*El paro de emergencia, en ambos
sentidos*), y la de los drivers mediante su `~/set_drives`. Un firmware que
respete `arm_interfaces`, `Estop` y `Drives` incluidos, es todo lo que el brazo
necesita de su lado; `_command_arm_estop` y `_command_arm_drives` (en
`arm_bridge.py`) son los dos puntos de aquí que saben cómo viajan las órdenes.
Cómo las reenvía `arm_control` está en su
[página](barc_arm_control.md).

**No** llames a `mode_manager/raise_alarm` desde ningún otro lugar. Los nodos
informan síntomas mediante su latido; el filtrado por rebote que impide que una
sola lectura mala detenga el brazo solo funciona si todo pasa por aquí.
