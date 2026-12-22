> English version: [../../en/packages/arm_interfaces.md](../../en/packages/arm_interfaces.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# arm_interfaces

El contrato entre el host y el firmware del brazo: ejecutar una trayectoria en el
brazo real, detenerlo, armarlo, y todo lo demás que el firmware y BARC se dicen
por los puertos USB y WiFi. Catorce mensajes y nada más: sin nodos, sin lógica. La
carpeta del paquete es `projects/barc/ros2_ws/src/arm_interfaces/`.

Esta página es el índice del lector de ese contrato: por qué tópico viaja cada
mensaje, con qué QoS y a qué tasa, quién lo publica y quién lo lee, del lado del
firmware y del lado del host. Cada entrada cita el código de donde se leyó. Lo que
el código no dice no se afirma aquí. Los campos y sus constantes están en los
archivos `.msg`, que son la definición.

## Versión del contrato

`FirmwareInfo.CONTRACT_VERSION` es 3
([`FirmwareInfo.msg`](../../../projects/barc/ros2_ws/src/arm_interfaces/msg/FirmwareInfo.msg)).
El firmware compila con el mismo número (`CONTRACT_VERSION` en
`projects/barc/firmware/central/main/contract.h`, comprobado contra la cabecera
generada por `contract_check.c`) y lo informa en `FirmwareInfo` cuando se abre su
sesión (`uros_v2.c`). El host lo compara con el suyo y se niega a armar un
firmware que difiere, diciendo por qué
(`barc_arm_control/readiness.py`). El agente micro-ROS empareja los tópicos
solo por el nombre del tipo, así que un firmware compilado con otra disposición se
conecta y lee mal los mensajes; la versión es lo que hace visible eso. Se sube
con cada cambio de `test/test_contract.py`.

## Por dónde viajan los mensajes

`~` es el nodo del firmware. Su nombre es `barc_link_mock` en ambas variantes del
firmware (`firmware/central/main/uros.c`, `uros_v2.c`), y el nodo del host
`arm_control` lo lee de su parámetro `firmware_node`, por defecto
`/barc_link_mock` (`barc_arm_control/arm_control_node.py`). Las suscripciones del
firmware son RELIABLE, KEEP_LAST.

| Mensaje | Tópico | Dirección | Tasa | Lado del firmware | Lado del host |
|---|---|---|---|---|---|
| `TrajectoryChunk` | `~/trajectory_chunk` | del host al firmware | un trozo cada vez que el anillo tiene lugar para uno completo | se suscribe, profundidad 16 (`uros.c,670-671`) | `arm_control` publica, RELIABLE profundidad 32 (`arm_control_node.py`) |
| `ExecStatus` | `~/exec_status` | del firmware al host | 20 Hz con un calendario fijo, y en cada cambio del reproductor (`uros.c,727-785`) | publica, creado con `rclc_publisher_init_default` (`uros.c`) | `arm_control` se suscribe, RELIABLE profundidad 10 (`arm_control_node.py`); ningún otro paquete lo importa |
| `ExecCommand` | `~/exec_command` | del host al firmware | cuando el host ordena; `arm_control` envía solo STOP | se suscribe, profundidad 10 (`uros.c,673-674`) | `arm_control` publica, RELIABLE profundidad 10 (`arm_control_node.py`) |
| `Estop` | `~/estop` | del host al firmware | al activar y al liberar, y de nuevo cada `estop_repeat` (0.5 s) mientras se mantiene | se suscribe, profundidad 10 (`uros.c`) | `arm_control` publica, RELIABLE profundidad 10 (`arm_control_node.py`, `estop_drives.py`) |
| `Drives` | `~/drives` | del host al firmware | en cada orden, y de nuevo cada `estop_repeat` (0.5 s) mientras la máscara ordenada o los drivers informados por el brazo no sean 0 (`estop_drives.py`) | se suscribe, profundidad 10 (`uros_v2.c`) | `arm_control` publica, RELIABLE profundidad 10 (`arm_control_node.py`) |
| `FirmwareInfo` | `~/firmware_info` | del firmware al host | una vez al abrirse cada sesión | publica, RELIABLE y TRANSIENT_LOCAL, profundidad 1 (`uros_v2.c,334-342`) | `arm_control` se suscribe con el mismo perfil (`arm_control_node.py`) |
| `ArmFault` | `/arm_fault` (nombre absoluto) | del firmware al host | al cambiar, y una vez al abrirse la sesión (`uros_v2.c,498-503`) | publica, RELIABLE profundidad 10 (`uros_v2.c`) | `system_watchdog` se suscribe, profundidad 10 (`system_watchdog_node.py`); la GUI se suscribe, profundidad 10 (`barc_gui/src/bridge.cpp`) |
| `EncoderState` | `~/encoders` | del firmware al host | 5 Hz (`uros_v2.c`), y de inmediato cuando un cero o un resultado de modo está listo (`uros_v2.c,571`) | publica (`uros_v2.c`) | `arm_control` se suscribe y lo retransmite completo a `/arm_encoders` (`arm_control_node.py`, `zero_and_mode.py`); la GUI lee `/arm_encoders`, RELIABLE profundidad 10 (`bridge.cpp`) |
| `ZeroJoint` | `~/zero_joint` | del host al firmware | cuando el operador confirma un cero | se suscribe (`uros_v2.c`) | `arm_control` publica, RELIABLE profundidad 10 (`arm_control_node.py`), desde su servicio `~/zero_joint` (`:393`) |
| `ControlMode` | `~/control_mode` | del host al firmware | uno por cada petición de `~/set_control_mode` que no se rechaza | se suscribe (`uros_v2.c`); el manejador es `console_port_control_mode` (`uros_v2.c`) | `arm_control` publica, RELIABLE profundidad 10 (`arm_control_node.py`), desde su servicio `~/set_control_mode` (`:395`) |
| `ToolConfig` | `~/tool_config` | del host al firmware | cuando se monta una herramienta; `arm_control` conserva la última y la envía de nuevo a cada sesión nueva | se suscribe (`uros_v2.c`) | `barc_tool_manager` publica `/arm_tool_config`, latched (`tool_manager_node.py`); `arm_control` se suscribe a él, latched, y publica `~/tool_config`, RELIABLE profundidad 10 (`arm_control_node.py,363`) |
| `ToolOutputs` | `~/tool_outputs` | del host al firmware | un mensaje por cada `set` de una acción de herramienta | se suscribe (`uros_v2.c`) | `barc_tool_manager` publica `/arm_tool_outputs`, RELIABLE profundidad 10 (`tool_manager_node.py`); `arm_control` lo reenvía a `~/tool_outputs` (`arm_control_node.py,364-365`) |
| `ToolStatus` | `~/tool_status` | del firmware al host | 10 Hz (`uros_v2.c,521-527`) | publica (`uros_v2.c`) | `arm_control` lo retransmite a `/arm_tool_status` (`arm_control_node.py`); `barc_tool_manager` se suscribe a ese, RELIABLE profundidad 10 (`tool_manager_node.py`) |
| `ConsoleLine` | `~/console_in` (del host al firmware), `~/console_out` (del firmware al host) | ambas | no indicado en el código: una línea por comando y por respuesta | se suscribe a `console_in` (`uros_v2.c`), publica `console_out` (`uros_v2.c`) | `arm_control` convierte `/arm_console_in` (`std_msgs/String`) en `~/console_in` y `~/console_out` en `/arm_console_out` (`std_msgs/String`) (`arm_control_node.py`, `firmware_session.py`) |

Además de estos, el firmware publica dos mensajes estándar que son parte de la
misma sesión: `/joint_states` (`sensor_msgs/JointState`, 25 Hz,
`uros.c,628-629`), que `arm_control` lee como la posición del brazo
(`arm_control_node.py`), y `/estop_button` (`std_msgs/Bool`,
RELIABLE, TRANSIENT_LOCAL, profundidad 1, `uros.c`), repetido cada 500 ms
(`uros.c,807`).

Del lado del host `arm_control` es el único nodo que habla con el firmware por
estos tópicos. Retransmite los encoders, la herramienta y la consola en tópicos
fijos del host (`/arm_encoders`, `/arm_tool_config`, `/arm_tool_outputs`,
`/arm_tool_status`, `/arm_console_in`, `/arm_console_out`) sea cual sea el nombre
del nodo del firmware (`arm_control_node.py`). `/arm_fault` no se
retransmite: el firmware lo publica él mismo. Con el simulador,
`system_watchdog` publica `/arm_fault` cuando se inyecta una falla por su
servicio `~/simulate_arm_fault` (`system_watchdog_node.py`,
`seams.py`); el mismo nodo la rechaza en un puerto real.

El lado del host de la trayectoria es el nodo `arm_control` de
[barc_arm_control](barc_arm_control.md), que sirve
`/arm_controller/follow_joint_trajectory` para los dos puertos reales, el papel
que el controlador de Gazebo cumple con el simulador.

## El flujo

1. El host remuestrea la trayectoria planificada a un período fijo, con posición
   y velocidad por junta, de modo que el firmware solo avance un índice con su
   propio reloj e interpole linealmente entre dos muestras vecinas. El período es
   el parámetro `period_ms` de `arm_control`, 10 ms por defecto
   (`arm_control_node.py`).
2. Envía las muestras en trozos de 32 (`TrajectoryChunk.SAMPLES_PER_CHUNK`), y
   envía uno solo cuando `ExecStatus.free_slots` tiene lugar para uno completo
   (`trajectory.py`). Además de enviar de nuevo desde `loaded_index` cuando un
   trozo se pierde claramente (`trajectory.py,336`, tras `resend_after`, 0.5 s
   por defecto), no hay retransmisión propia: los tópicos reliable
   reenvían mientras la sesión vive, y una sesión muerta vacía el anillo, lo que
   termina la meta como cualquier otra falla.
3. El último trozo lleva la marca de fin (`last`). También inicia la reproducción
   de una trayectoria demasiado corta para alcanzar el llenado de arranque
   (`PLAYER_START_FILL`, 50 muestras, `player.h`; `player.c`), y le dice al
   firmware que un anillo vacío después es el final y no un vaciado indebido.
4. Toda manera de cortar una trayectoria (un STOP, una pausa, un anillo vacío, una
   sesión perdida, un trozo que rompe el contrato) es la misma en el firmware: el
   reloj de reproducción se frena a lo largo de las muestras que ya están en el
   anillo, de modo que el brazo frena a lo largo de su camino, tan rápido como lo
   permite la aceleración de frenado de cada junta; luego el anillo se vacía y se
   mantiene la posición (`player.c`). La aceleración de frenado es el 90 % de la
   tabla por junta del firmware `ARM_JOINT_MAX_ACCEL`
   (`firmware/central/config/arm_default.h`; su comentario dice que sigue a
   `joint_limits.yaml`, cuyos valores difieren, véase la página de
   `barc_moveit_config`), de modo que el paro dura lo que el movimiento
   necesita y no un tiempo fijo. El paro de emergencia es la única excepción
   (sección siguiente).

Lo que el host hace después de un paro es asunto suyo y no está en el contrato:
una meta o rutina en pausa se reanuda como una trayectoria nueva planificada desde
donde está el brazo (`ExecCommand.msg`).

El anillo del firmware contiene `PLAYER_RING_CAPACITY` muestras, 400
(`player.h`), informadas al host en `ExecStatus.ring_capacity`; a 10 ms eso son
4 s de movimiento, algo más de doce trozos.

## El paro de emergencia

`ExecCommand` STOP y `Estop` vacían ambos el anillo. Solo el paro de emergencia
además desenergiza los motores, y después de él el brazo tiene que armarse de
nuevo. Son dos mensajes en dos tópicos por tres razones.

- **Prioridad.** `Estop` viaja por un tópico propio y nunca queda detrás de los
  comandos de una trayectoria. La sesión del firmware atiende la suscripción del
  paro antes que los trozos en la misma pasada (`uros.c`), y el reproductor aplica
  la bandera de paro en cada tick antes de avanzar la cabeza de lectura
  (`player.c`), de modo que el paro actúa en un período sin importar cuántos
  trozos esperen.
- **No a lo largo del camino.** Cada junta frena por su cuenta a su desaceleración
  de emergencia, `ARM_ESTOP_ACCEL`, 100 % de `ARM_JOINT_MAX_ACCEL` por defecto
  (`arm_default.h`), y luego se cortan los drivers. Cuáles drivers se cortan es
  política del firmware y nunca viaja en el mensaje: todos menos J2, J3 y J5, que
  quedan energizados sosteniendo (`firmware/central/main/drives.h`,
  `drives.c`).
- **Enclavado.** Se mantiene hasta que se libera, y mientras se mantiene cada
  trozo se descarta (`player.c`). `ExecStatus.stop` dice quién lo mantiene, como
  bits: `STOP_BUTTON` (el botón físico), `STOP_HOST` (`Estop`), `STOP_BOTH`,
  `STOP_HOST_SILENT` (el host no oyó nada durante 3 s mientras un driver está
  encendido, `drives.h`), `STOP_CAN_SILENT` (el bus CAN hacia el nodo de los
  encoders callado) y `STOP_FOLLOWING` (una junta no sigue su orden). Cada fuente
  se libera solo por sí misma: un `Estop` con `engage` falso nunca borra el botón,
  y un silencio se borra cuando su enlace vuelve a hablar. Un paro por silencio
  frena de la misma manera y no corta ningún driver (`drives.h`).

Cuando todas las fuentes se han ido el brazo queda en `IDLE` con sus drivers como
los dejó el paro (`drives.h`). Nada los reenergiza hasta que el host envía una
nueva orden `Drives`: `DRIVES_ALL` es el armado, que solo energiza, y
`DRIVES_NONE` en reposo es el desarmado, la única orden que los corta todos.
Mientras un paro se mantiene, ninguna orden `Drives` cambia nada.

| | STOP de `ExecCommand` | `Estop` |
|---|---|---|
| Trata de | la trayectoria mantenida | el brazo |
| Tópico | `~/exec_command`, en orden con los otros comandos | `~/estop`, propio |
| El brazo | frena a lo largo de su camino | cada junta frena por su cuenta, luego se cortan los drivers |
| El anillo | vaciado | vaciado, y cada trozo descartado mientras se mantiene |
| El estado | `HOLDING` con `ERROR_STOPPED` | `HOLDING` con `ERROR_ESTOP`, y `stop` dice quién |
| Reenviado | mientras la trayectoria aún se reproduce (`stop_repeat`, 0.2 s) | cada `estop_repeat` (0.5 s) mientras se mantiene |
| En el host | `arm_control`, para un paro, una pausa, un mantener, y una meta sobre otra en marcha | `arm_control`, cuando `system_watchdog` llama a su `~/estop` |

El botón físico es el mismo paro que `Estop` dentro del firmware, con
`STOP_BUTTON` como su fuente, y solo el botón lo libera. Los dos viajan en
sentidos opuestos: el botón actúa primero en el firmware y se informa hacia arriba
(`/estop_button`, y `ExecStatus`); el paro del host se decide en ROS y se envía
hacia abajo.

`seq` crece con cada orden nueva, y el firmware ignora un `Estop` cuyo `seq` es
menor que el último que obedeció (`uros.c`), de modo que una liberación retrasada
en el camino no puede deshacer un paro enviado después. `Drives` sigue la misma
regla (`drives.h`). El host repite ambos mientras se mantienen porque una
suscripción micro-ROS no conserva nada a través de una sesión que se reconstruye
(`estop_drives.py`).

## Disposición de un trozo

`position` y `velocity` son arreglos planos, con las muestras como índice mayor,
las juntas `joint_1` a `joint_6` en ese orden y siempre las seis:

```
position[s * 6 + j]      sample s = 0..count-1, joint j = 0..5   (rad, rad/s)
```

Están fijos en 192 (`SAMPLES_PER_CHUNK` 32 por `JOINT_COUNT` 6) porque
micro-ROS asigna memoria de forma estática: un arreglo fijo es un búfer que el
firmware reserva una vez al arrancar, sin longitud que comprobar. Un último trozo
corto igualmente viaja completo y la cola sin usar se ignora. Los dos arreglos
solos son 1536 bytes (2 x 192 x 4). A 10 ms por muestra un trozo son 0.32 s de
movimiento.

## Los índices son conteos

`executed_index` y `loaded_index` cuentan muestras de `trajectory_id`: el primero
es el índice de la siguiente muestra por reproducir, el segundo el `first_index`
que debe llevar el siguiente trozo. Parten de 0, así que no necesitan un valor de
"todavía nada". Un trozo que no es el siguiente esperado se descarta sin quejas
(`player.c`), y el host envía de nuevo desde `loaded_index`: un trozo perdido
cuesta un período de estado. Una meta está terminada cuando `executed_index`
alcanza la longitud de la trayectoria y el estado ha vuelto a `HOLDING` con
`ERROR_NONE`.

## Por qué un paquete propio

El firmware compila estos mensajes dentro de su compilación de micro-ROS, así que
todo cambio aquí significa recompilar esa compilación y volver a grabar el brazo.
`barc_interfaces` cambia cada vez que cambia la aplicación, y si el firmware
dependiera de él, cada servicio nuevo para la GUI significaría volver a grabar.
Así que este paquete es pequeño, pensado para quedarse quieto, y no depende de
ningún otro paquete de mensajes: de lo que dependiera, el firmware también tendría
que compilarlo (`CMakeLists.txt`, `package.xml`, comprobado por
`test/test_package_xml.py`). Todo mensaje que el firmware publica o lee está aquí,
aparte de los estándar `/joint_states` y `/estop_button`. `ArmFault` tiene tamaños
fijos (sin encabezado, sin cadenas) por la misma razón que el resto: micro-ROS
asigna memoria de forma estática.

`test/test_contract.py` fija los campos, su orden, sus tipos y los valores de las
constantes, porque una disposición que difiere en un lado igualmente se conecta y
se lee mal.

## En el firmware

El firmware (`projects/barc/firmware`) compila este paquete dentro de su
biblioteca micro-ROS como un paquete extra, a partir de una copia de esta carpeta,
y nada más de BARC. `firmware/central/CMakeLists.txt` ejecuta
`firmware/tools/sync_arm_interfaces.sh` en cada configuración, que copia el
paquete y hace que se recompile la biblioteca cuando cambió; la configuración
corre de nuevo cada vez que cambia un archivo del paquete.
`firmware/tools/check_arm_interfaces.sh` verifica tras la compilación que la
biblioteca lleva el paquete tal como está aquí.
`firmware/central/main/contract_check.c` comprueba en tiempo de compilación,
contra las cabeceras generadas, cada constante que usa la lógica propia del
firmware (`contract.h`).

## Pruebas

`test/` contiene `test_contract.py` (orden de campos, tipos y constantes de cada
mensaje), `test_package_xml.py` (el manifiesto se analiza y no depende de ningún
otro paquete de mensajes) y `test_flake8.py` (solo defectos, selección `F,E9`).
