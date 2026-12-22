> English version: [../../en/packages/barc_arm_control.md](../../en/packages/barc_arm_control.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_arm_control

El servidor de trayectorias del brazo real. Sirve
`/arm_controller/follow_joint_trajectory` en los puertos USB y WiFi y convierte
cada meta en lo que reproduce el firmware del brazo: muestras a un período fijo,
enviadas en trozos a su anillo a medida que el anillo se vacía. Es el papel que el
controlador de trayectorias de juntas de `gz_ros2_control` cumple con el
simulador: código solo de los puertos reales, así como ese controlador es código
solo del simulador. `motion_controller` es el mismo en los tres puertos y no
cambia.

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_arm_control/`, y el
módulo de Python es `barc_arm_control/` dentro de ella.

## Archivos

La clase de nodo `ArmControl` se divide en clases parciales (mixins), una por
responsabilidad. Comparten el estado de un solo objeto, y cada una lista en el
docstring de su módulo los atributos del nodo que lee y escribe. `ArmControl` las
reúne en `arm_control_node.py`, que conserva la cabecera, el cableado (`__init__`:
cada parámetro, publicador, suscripción, servicio y temporizador), el callback de
estado del firmware y `main`.

| Archivo | Responsabilidad |
|------|----------------|
| [`arm_control_node.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/arm_control_node.py) | El mapa del nodo: cabecera, imports, la clase que reúne las clases parciales, su cableado y `main`. |
| [`contract.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/contract.py) | Constantes del contrato del firmware que comparten varios bloques: `SPC` (muestras por trozo), `BUSY` (los estados en que el brazo está ocupado con una trayectoria), `ID_MAX`. Puro, sin nodo. |
| [`trajectory.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/trajectory.py) (`TrajectoryMixin`, `Run`) | Ejecutar una meta en el anillo del firmware: aceptar, desplazar, alimentar trozos, informar el final. |
| [`estop_drives.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/estop_drives.py) (`EstopDrivesMixin`) | El paro de emergencia del host y la orden de drivers en su camino al firmware, su repetición, y las líneas cuando cambian el paro o los drivers del brazo. |
| [`firmware_session.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/firmware_session.py) (`FirmwareSessionMixin`) | Quién es el firmware, la disponibilidad del brazo, y los relés de la herramienta y de la consola. |
| [`zero_and_mode.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/zero_and_mode.py) (`ZeroModeMixin`, `mode_words`) | Las dos peticiones que el firmware responde en `EncoderState`, el cero de un encoder y el modo de control, y el relé de `EncoderState` que lleva las respuestas. |
| [`readiness.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/readiness.py) | Funciones puras sobre los mensajes del contrato: si el brazo puede armarse, y las fuentes de paro, los drivers y las verificaciones en palabras. |
| [`resample.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/resample.py) | Aritmética pura: los puntos de una meta verificados y remuestreados al período fijo del firmware. |

Las pruebas están en
[`test/`](../../../projects/barc/ros2_ws/src/barc_arm_control/test/):
`test_resample.py` (la aritmética), `test_estop.py` (el paro y los drivers),
`test_contract_v2.py` y `test_contract_v3.py` (la sesión, la disponibilidad, los
relés y el modo de control), `test_service_waits.py` (las peticiones de cero y de
modo de control que esperan una respuesta) y `test_flake8.py`.

## Por qué

`motion_controller` ejecuta todo a través de
`/arm_controller/follow_joint_trajectory`: las trayectorias que MoveIt le
planifica, sus pasos de jog y su orden de mantener. Es también la acción que
nombra
[`moveit_controllers.yaml`](../../../projects/barc/ros2_ws/src/barc_moveit_config/config/moveit_controllers.yaml),
así que `move_group` también ejecutaría a través de él. Servir esa acción en los
puertos reales es lo que permite que todos funcionen sin saber qué brazo hay en el
otro extremo.

Ni el cable USB ni WiFi pueden llevar un lazo de control a la tasa de los motores,
así que al brazo no se le envían consignas. Su firmware mantiene un anillo de
muestras y las reproduce con su propio reloj, interpolando entre dos muestras
vecinas; no calcula nada sobre la trayectoria. El contrato es
[`arm_interfaces`](../../../projects/barc/ros2_ws/src/arm_interfaces/msg/). Este
nodo es el lado del host de ese contrato.

## Qué posee

- **La trayectoria en el brazo**: como máximo una ejecutándose, y como máximo una
  meta esperando a que esa se detenga. Una meta nueva **desplaza** a la que se
  ejecuta: STOP, esperar a que el firmware mantenga, luego ejecutar la nueva. La
  meta desplazada termina CANCELED si su cliente había pedido cancelarla (lo que
  hace `motion_controller` justo después de su orden de mantener, para detener o
  pausar) y ABORTED en caso contrario.
- **Los ids de trayectoria**: crecientes, nunca 0, y siempre por encima del que
  informa el firmware, de modo que un id que este aún conserva nunca se reutiliza
  (el firmware toma los trozos de un id mantenido como repeticiones).
- **Lo que está en vuelo**: un trozo sale solo cuando el último estado deja lugar
  para uno completo después de lo que se envió y aún no se cargó.
- **El paro de emergencia del host en su camino al brazo**: este es el único nodo
  que habla con el firmware, así que el paro que ordena `system_watchdog` sale
  desde aquí (*El paro de emergencia*, más abajo).
- **La orden de drivers en su camino al brazo**, de la misma manera: la máscara
  que `system_watchdog` reenvía desde `SystemState.drives`, con su `seq`
  (*Los drivers*, más abajo).
- **Si el brazo puede armarse** (`/arm_readiness`), los relés entre el host y el
  firmware, y el modo de control de cada junta (*La sesión del firmware,
  disponibilidad y relés*, más abajo).

## Lee

| Tópico | Tipo | Para qué |
|---|---|---|
| `<firmware_node>/exec_status` | `arm_interfaces/ExecStatus` | RELIABLE, profundidad 10. Control de flujo, avance y el final. Un silencio más largo que `status_timeout` termina la meta. `stop`: el paro de emergencia del brazo (sus fuentes como bits); `drives`: los drivers energizados (una máscara); `checks_failed`: la lista de verificación de armado |
| `<firmware_node>/firmware_info` | `arm_interfaces/FirmwareInfo` | RELIABLE, TRANSIENT_LOCAL profundidad 1 (latched): quién es el firmware y su versión de contrato, una vez por sesión. Una nueva es una sesión nueva: la configuración de la herramienta se envía de nuevo |
| `<firmware_node>/encoders`, `tool_status`, `console_out` | `arm_interfaces/EncoderState`, `ToolStatus`, `ConsoleLine` | RELIABLE, profundidad 10. Se retransmiten (*La sesión del firmware, disponibilidad y relés*); un `EncoderState` también responde a un `~/zero_joint` o `~/set_control_mode` en espera |
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | LATCHED: la configuración de los puertos de la herramienta de `tool_manager`, retransmitida y conservada |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | las salidas de `tool_manager`, retransmitidas |
| `/arm_console_in` | `std_msgs/String` | un comando de consola, retransmitido como un `ConsoleLine` |
| `/joint_states` | `sensor_msgs/JointState` | QoS de datos de sensor. Dónde está el brazo: el inicio de una trayectoria cuyo primer punto no está en t = 0, y el `actual` del feedback |

## Sirve

`/arm_controller/follow_joint_trajectory`, `control_msgs/FollowJointTrajectory`.

| Resultado | Cuándo |
|---|---|
| SUCCESSFUL | el firmware reprodujo la última muestra y mantiene, sin error |
| ABORTED, con `error_string` | el brazo está detenido (su botón físico, el paro del host, o ambos), el anillo se vació, un trozo fue rechazado, el estado se quedó callado, la meta fue desplazada, o la meta no pudo ejecutarse |
| CANCELED | tras una cancelación, una vez que el firmware mantiene |

Una meta cuyas juntas no son las seis del brazo, que no tiene puntos, cuyos puntos
llevan un número equivocado de posiciones o velocidades, cuyos tiempos no crecen o
que contiene un valor que no es un número, se rechaza antes de que pueda desplazar
nada, y lo mismo toda meta mientras el brazo está detenido ("the arm is stopped:
rearm first"). El feedback, una vez por estado, lleva la muestra que se reproduce
(`desired`), los últimos `/joint_states` (`actual`) y su diferencia.

| Servicio | Tipo | Qué hace |
|---|---|---|
| `~/estop` | `std_srvs/SetBool` | `true` activa el paro del host, `false` lo libera. Lo llama `system_watchdog`; responde de inmediato, una vez que la orden salió |
| `~/set_drives` | `barc_interfaces/SetDrives` | qué drivers están encendidos, una máscara (63 armado, 0 desarmado, otra tras un cambio a mano, también 63), y `armed`: si es el armado de BARC (energizado no es armado; se conserva aquí para el rechazo del modo de control, nunca se envía al firmware). `system_watchdog` lo llama desde `SystemState.drives`; responde de inmediato, y lo que hizo el brazo vuelve en `ExecStatus.drives` y `/arm_readiness` |
| `~/zero_joint` | `barc_interfaces/ZeroJoint` | fijar el cero de un encoder (`joint` 1..6). La GUI lo llama tras "¿estás seguro?"; envía `arm_interfaces/ZeroJoint` con un `seq` nuevo y responde con el resultado del firmware (`EncoderState.zero_result`: fijado y guardado, o rechazado porque el brazo se mueve, el encoder no lee, el bus CAN está caído, o no existe esa junta), o a los 3 s con "the arm did not answer". Se hace en reposo, armado o no: el brazo mantiene la postura a la que se llevó con jog. Se rechaza primero aquí mientras el brazo se mueve: "J2 zero refused: the arm is moving, wait until it is still" |
| `~/set_control_mode` | `barc_interfaces/SetControlMode` | cada junta en lazo abierto o cerrado, `closed_mask` (bit j = junta j+1 cerrada). La pestaña Estado de la GUI, sección Avanzado, lo pide a través de la puerta (`control_mode`). Se rechaza aquí, sin enviar nada, mientras el brazo está armado (el armado de BARC, `SetDrives.armed`; los drivers a mano, los seis incluidos, no cuentan como armado) o en movimiento (una meta aquí, o el brazo reproduciendo o deteniéndose), y antes de que el firmware haya dicho quién es, con el contrato de este BARC, y haya informado sus encoders. En otro caso envía `arm_interfaces/ControlMode` con un `seq` nuevo y responde con el resultado del firmware (`EncoderState.mode_result`: guardado y en marcha, o rechazado porque el brazo se mueve o no se pudo escribir la flash), o a los 3 s con "the arm did not answer" (*El modo de control*, más abajo) |

`~/zero_joint` y `~/set_control_mode` esperan la respuesta del firmware en un
grupo de callbacks reentrante propio, de modo que la espera no detiene al resto
del nodo (la respuesta, las trayectorias, el paro, los relés).

## Publica

| Tópico | Tipo | Notas |
|---|---|---|
| `<firmware_node>/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | RELIABLE, profundidad 32 (lugar para todos los trozos que el anillo puede tomar de una vez, y el reenvío); solo mientras se ejecuta una meta |
| `<firmware_node>/exec_command` | `arm_interfaces/ExecCommand` | RELIABLE, profundidad 10; solo STOP |
| `<firmware_node>/estop` | `arm_interfaces/Estop` | RELIABLE; en cada orden de `~/estop`, y cada `estop_repeat` mientras el paro se mantiene |
| `<firmware_node>/drives` | `arm_interfaces/Drives` | RELIABLE; en cada llamada de `~/set_drives`, y cada `estop_repeat` mientras algún driver esté ordenado encendido o el brazo informe un driver encendido (*Los drivers*) |
| `<firmware_node>/zero_joint` | `arm_interfaces/ZeroJoint` | RELIABLE; uno por cada llamada de `~/zero_joint` no rechazada aquí |
| `<firmware_node>/control_mode` | `arm_interfaces/ControlMode` | RELIABLE; uno por cada llamada de `~/set_control_mode` no rechazada aquí |
| `<firmware_node>/tool_config`, `tool_outputs`, `console_in` | `arm_interfaces/ToolConfig`, `ToolOutputs`, `ConsoleLine` | RELIABLE; retransmitidos |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | LATCHED; en cada cambio de lo que dice, verificado cada 0.5 s para que también se vea un estado que se quedó callado |
| `/arm_encoders`, `/arm_tool_status` | `arm_interfaces/EncoderState`, `ToolStatus` | RELIABLE; retransmitidos desde el firmware |
| `/arm_console_out` | `std_msgs/String` | RELIABLE; cada línea de la consola del firmware. Una línea con `seq` 0 que nadie pidió es del propio firmware (los eventos del nodo, el enlace CAN, los paros que hizo): también va a `/ui/event_log`, tal como está escrita (una advertencia cuando dice refused, lost, silent, ...: `FIRMWARE_WARN_WORDS` en `firmware_session.py`) |
| `/ui/event_log` | `barc_interfaces/EventLog` | el inicio, cada resultado que no es SUCCESSFUL, con su motivo, cada cambio del paro o de los drivers del brazo, como los informa el brazo, quién es el firmware cuando se abre una sesión (un ERROR cuando su versión de contrato no es la de este BARC: "it will not be armed"), el resultado de cada cero, y el resultado o rechazo de cada modo de control |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | ocupado mientras se ejecuta una trayectoria; degradado mientras el brazo está detenido ("the arm is stopped (host stop)") o algún driver está apagado, nombrándolos ("the arm's drives are de-energised" cuando todos lo están, "the arm's drivers J1, J4, J5, J6 are de-energised" cuando son esos) |

## Los drivers

La orden es una máscara, un bit por driver (bit j = `joint_(j+1)`).
`system_watchdog` reenvía `SystemState.drives` a `~/set_drives`; este nodo envía
`Drives`, con un `seq` nuevo cuando la máscara cambió y el mismo cuando no.

Envía de nuevo la última orden cada `estop_repeat` (`_repeat_estop` en
`estop_drives.py`) mientras **o bien** algún driver esté ordenado encendido **o
bien** el brazo informe un driver encendido en su estado (`ExecStatus.drives` no
cero). El primer caso da de nuevo la orden a un firmware que se reinició, que
arranca con todos los drivers apagados y aún no ha tomado ningún `seq`. El
segundo cubre los drivers que el brazo mantiene encendidos por sí mismo tras un
paro (J2, J3 y J5 sostienen el brazo), con la orden del host en ninguno: el
firmware encuentra al host callado tras 3 s, y se detendría de nuevo, si no
oyera una orden. El mismo `seq` de nuevo solo lo confirma el firmware, nada
cambia.

Un `seq` nuevo nunca es menor que el reloj de pared en segundos, igual que el
del paro. El `seq` con que arranca este nodo es 0, sin embargo, con la máscara
en ninguno (`arm_control_node.py`), y solo cambia cuando cambia la máscara. Así,
una primera orden de ninguno (drivers apagados) tras arrancar este nodo sale con
`seq` 0, y también cada repetición de ella; un firmware que siguió corriendo la
ignora (*Límites conocidos*).

El firmware la obedece solo según sus propias reglas
(`arm_interfaces/msg/Drives.msg`): un `seq` menor que el último que tomó se
ignora; en reposo; encendido solo con la lista de verificación de armado
cumplida y sin paro enclavado; mientras un paro se mantiene nunca corta J2, J3 y
J5. Una orden que no obedece no es un error del tópico: `ExecStatus.drives`
sigue diciendo qué son los drivers y, cuando rechazó la orden, `checks_failed`
dice por qué, y ambos llegan al operador a través de `/arm_readiness`. Igual que
con el paro, este nodo no decide nada sobre los drivers.

## La sesión del firmware, disponibilidad y relés

La interfaz que se habla es la versión 3 del contrato de `arm_interfaces`
(`FirmwareInfo.CONTRACT_VERSION`). El código está en `firmware_session.py` y
`readiness.py`.

**`/arm_readiness`** (`barc_interfaces/ArmReadiness`, latched) dice si el brazo
real puede armarse, a partir de `barc_arm_control/readiness.py`, funciones puras
sobre los mensajes del contrato:

| No está listo cuando | `reason` |
|---|---|
| el firmware no ha dicho quién es en esta sesión (sin `FirmwareInfo`) | "the arm's firmware has not said who it is (no FirmwareInfo)" |
| su `contract_version` no es `FirmwareInfo.CONTRACT_VERSION` | "the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware" |
| sin estado, o uno más viejo que `status_timeout` | "no status from the arm" |
| falla una verificación de `ExecStatus.checks_failed` | "arming checklist: " y lo que significa cada verificación fallida, unidas con "; " (el bus CAN, el protocolo CAN del nodo, un encoder, los drivers, la inclinación, la configuración, un paro enclavado); un bit que este BARC no conoce es "check N" |

También lleva el firmware en una línea ("PCB-Central 0.1.0 mock, USB,
contract 3"), ambas versiones de contrato, las verificaciones fallidas por nombre,
los drivers energizados y las fuentes de paro (ambos solo a partir de un estado
reciente). `mode_manager` lo lee y rechaza el armado con su `reason` mientras no
esté listo; la pestaña Estado de la GUI lo muestra.

**Los relés.** Este es el único nodo que habla con el firmware, así que lo que los
otros nodos le dicen, o leen de él, pasa por aquí en tópicos fijos del host que no
dependen de `firmware_node`:

| Tópico del host | Sentido | Tópico del firmware | Tipo |
|---|---|---|---|
| `/arm_encoders` | <- | `<firmware_node>/encoders` | `EncoderState` |
| `/arm_tool_config` | -> | `<firmware_node>/tool_config` | `ToolConfig`; latched del lado del host, conservado, y enviado de nuevo a cada sesión nueva (un `FirmwareInfo` nuevo): un firmware que se reinició no sabe nada de la herramienta |
| `/arm_tool_outputs` | -> | `<firmware_node>/tool_outputs` | `ToolOutputs` |
| `/arm_tool_status` | <- | `<firmware_node>/tool_status` | `ToolStatus` |
| `/arm_console_in` | -> | `<firmware_node>/console_in` | `std_msgs/String` -> `ConsoleLine` (ASCII, cortado a `ConsoleLine.MAX_LENGTH` bytes, un `seq` creciente) |
| `/arm_console_out` | <- | `<firmware_node>/console_out` | `ConsoleLine` -> `std_msgs/String` |

`/arm_fault` (`arm_interfaces/ArmFault`) no se retransmite: el firmware lo publica
él mismo, como hace con `/joint_states`.

`/arm_encoders` es el `EncoderState` completo, de modo que los modos de control
llegan a la GUI con los ángulos: `closed_loop` (el modo configurado de cada junta)
y `closed_active` (las juntas que corren en lazo cerrado ahora: configuradas
cerradas, con su encoder leyendo y su cero guardado), con `mode_seq` y
`mode_result`.

### El modo de control

Cada junta corre en lazo abierto (solo los pasos) o en lazo cerrado (un PID sobre
su encoder corrige los pasos). La placa lo posee: se guarda en su flash (la clave
`closed_loop` de la consola) y corre desde entonces, también tras un reinicio. Una
junta configurada cerrada corre en lazo abierto mientras su encoder no lee o no
tiene cero guardado; `EncoderState.closed_active` dice cuáles corren cerradas
ahora.

`~/set_control_mode` (`barc_interfaces/SetControlMode`, el `control_mode` de la
puerta) toma la máscara completa. Qué hace:

| Cuándo | Responde |
|---|---|
| sin `FirmwareInfo` en esta sesión | "control mode refused: the arm's firmware has not said who it is (no FirmwareInfo)", sin enviar nada |
| un firmware de otra versión de contrato | "control mode refused: the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware", sin enviar nada |
| aún sin `EncoderState` | "control mode refused: the arm has not reported its encoders yet", sin enviar nada |
| el brazo armado: el último `~/set_drives` fue el armado de BARC (`armed` verdadero; los seis encendidos a mano no es armado) | "control mode refused: the arm is armed, disarm it first", sin enviar nada. J2, J3 y J5 sosteniendo tras un paro, o drivers a mano, no son armado: el firmware lo acepta entonces |
| una meta ejecutándose o en espera aquí, o el brazo en FILLING, PLAYING o STOPPING | "control mode refused: the arm is moving: wait until it is still", sin enviar nada |
| en otro caso | `ControlMode` sale con un `seq` nuevo (por encima del último, nunca por debajo del reloj de pared en segundos al inicio del nodo: el firmware ignora un seq que no esté por encima del último que atendió), y la respuesta espera al `EncoderState` cuyo `mode_seq` es ese seq |
| `MODE_DONE` | éxito, "control mode saved: closed loop J1, J2, J3, J5; open loop J4, J6" ("every joint open loop", "every joint closed loop") |
| `MODE_REFUSED_ARMED` | "control mode refused: the arm is moving" (la placa rechaza solo cuando no está en reposo) |
| `MODE_REFUSED_FLASH` | "control mode refused: the board could not write its flash" |
| sin respuesta en 3 s (`MODE_TIMEOUT`) | "control mode: the arm did not answer in 3 s" |

Toda respuesta también va a `/ui/event_log` (INFO si tiene éxito, WARN en otro
caso), en inglés; `barc_translator` tiene el español. El firmware tiene la última
palabra: los rechazos de aquí solo ahorran una orden que seguro será rechazada.

## En qué se convierte una meta

1. **Verificada**: las seis juntas, en cualquier orden (reordenadas a
   `joint_names`), una posición para cada una en cada punto, tiempos que crecen.
2. **Remuestreada** a `period_ms` con interpolación lineal de posición y velocidad
   sobre `time_from_start`, como el firmware une las muestras. Una trayectoria sin
   velocidades las tiene derivadas de las posiciones remuestreadas. Un primer
   punto posterior a t = 0 se alcanza desde donde está el brazo, como un
   controlador de trayectorias de juntas parte de su estado actual; un primer
   punto en t = 0 es el inicio, y debe estar a menos de `start_tolerance` del
   brazo.
3. **Enviada** en trozos de 32 muestras (`TrajectoryChunk.SAMPLES_PER_CHUNK`), el
   último marcado `last`. Hasta que el firmware informa el id nuevo, solo sale el
   primer trozo: un trozo posterior de un id nuevo que llegara primero sería
   rechazado.
4. **Seguida** en el estado: feedback mientras se reproduce, el resultado cuando
   el firmware mantiene.

Un trozo perdido en el camino se ve como `loaded_index` quieto detrás de lo que
salió; tras `resend_after` todo desde `loaded_index` sale de nuevo, y el
firmware, que descarta los trozos fuera de orden, continúa. Ese es el único
reenvío: los tópicos reliable ya reenvían mientras la sesión vive, y una sesión
que cae vacía el anillo, lo que termina la meta como cualquier otra falla.

**La orden de mantener.** `motion_controller` detiene el brazo con una meta de un
punto en la posición que leyó, todas las velocidades en cero. Cuando esa meta
desplaza a una trayectoria, el firmware ya ha llevado el brazo al reposo a lo
largo de su camino con su rampa de paro, un poco más allá de donde se calculó la
orden; llevarlo de vuelta ahí desharía el frenado. Así que una orden de mantener
que desplaza una trayectoria termina SUCCESSFUL en cuanto el brazo mantiene, y no
envía nada. Una orden de mantener con el brazo quieto se ejecuta como cualquier
otra meta: mantiene donde está.

**Una trayectoria sin dueño**, una cuyo primer trozo llegó después de que su meta
había terminado o que fue dejada reproduciéndose por una ejecución anterior de
este nodo, se detiene. Nada aquí la terminaría jamás.

**Lo que lee el operador.** Cada resultado que no es SUCCESSFUL va a
`/ui/event_log` como "trajectory aborted: <reason>" o "trajectory cancelled
at sample N of M", y viaja en `error_string` al cliente. `motion_controller` lo
pone en su propia línea ("arm_controller aborted the
trajectory: the arm's ring ran dry at sample 125 of 248: the chunks did not
arrive in time"), de modo que una meta o una rutina que falla en el brazo real
dice por qué con las palabras del brazo, no como una falla de ejecución sin más.

## El paro de emergencia

El firmware tiene dos maneras de detenerse, y ambas vacían el anillo. `ExecCommand`
STOP trata de una trayectoria: el brazo frena a lo largo de su camino y sigue
energizado. `Estop` trata del brazo: el firmware lo lee en un tick de su
reproducción (2 ms) y mantiene la reproducción donde está; cada junta frena
entonces por su cuenta, no a lo largo del camino, a su desaceleración de
emergencia (la `estop_accel` de la placa, por omisión toda la tabla de
aceleraciones); cuando todas las juntas están quietas corta los drivers salvo
J2, J3 y J5, que siguen encendidos sosteniendo el brazo, y queda detenido hasta
que se libera el paro (`arm_interfaces`, *El paro de emergencia*;
[el firmware de la central](../firmware/central.md), *Paros y qué sostiene el
brazo*). El paro del host se decide en
`mode_manager` (`estop_sw`) y `system_watchdog` lo convierte en una llamada a
`~/estop`; este nodo solo lo transporta.

- **Activar.** Un `Estop` con `engage` verdadero sale de inmediato y de nuevo cada
  `estop_repeat` mientras se mantiene: una suscripción micro-ROS no conserva nada
  a través de una sesión que se reconstruye, y un firmware que vuelve se entera de
  que está detenido por el siguiente.
- **Liberar.** Un `Estop` con `engage` falso. Se envía también cuando este nodo no
  mantiene ningún paro, de modo que un paro dejado en el firmware por una
  ejecución anterior de este nodo se va con el siguiente rearme. El botón físico
  nunca se libera desde aquí: el firmware borra `STOP_BUTTON` solo cuando se
  suelta el botón.
- **`seq`** crece con cada orden nueva y nunca cae por debajo del reloj de pared
  en segundos, de modo que un nodo reiniciado parte por encima de lo que envió el
  anterior y el firmware no toma sus órdenes por viejas.
- **Mientras el brazo está detenido**, por la orden de este mismo nodo o por
  `stop` en un estado reciente, la meta en ejecución y la que espera terminan
  ABORTED, "trajectory
  aborted: the arm is stopped (physical button)", "(host stop)" o
  "(physical button and host stop)", y las metas nuevas se rechazan. Los paros del
  propio firmware dicen "(host silent 3 s)", "(CAN bus silent 3 s)" y
  "(a joint does not follow)". El latido dice lo mismo, degradado, hasta que se
  libera el paro, y luego nombra los drivers que están apagados mientras el brazo
  informe alguno apagado sin un paro.

Nunca activa ni libera un paro por su cuenta: parte sin paro propio, y un
reinicio suyo no libera uno que el firmware mantiene. `motion_controller` sigue
enviando su orden de mantener en el flanco del estop; con el paro puesto se
rechaza o se aborta como cualquier otra meta, y el brazo ya está quieto.

**Lo que lee el operador en un paro.** El paro desde la puerta aparece en el
registro de eventos desde cuatro nodos. `mode_manager` lo enclava ("ESTOP: emergency stop
requested"); `motion_controller` abandona lo que corría ("emergency stop:
whatever was running is abandoned", luego "goal failed: stopped"); este
nodo termina la meta que ejecutaba ("trajectory aborted: the arm is
stopped (host stop)") y rechaza la orden de mantener que sigue ("trajectory
refused: the arm is stopped: rearm first"); y `system_watchdog` dice que la
orden salió ("STOP sent to the arm over USB", o WiFi). Luego el propio informe
del brazo, como lo lee este nodo en el estado: "the arm is stopped (host
stop)" y "the arm's drivers energised: J2, J3, J5 only" (el firmware
mantiene esos tres sosteniendo el brazo). El botón pulsado encima da
"the arm is stopped (physical button and host stop)", y soltado, "(host
stop)" de nuevo: solo el rearme borra el paro del host. El rearme libera el
paro y deja el brazo DISABLED: se lee "stop released, DISABLED: rearm to work"
(`mode_manager`; "stop released, DISABLED" cuando el brazo no estaba armado en
el paro), "stop release sent to the arm over USB" (`system_watchdog`), y aquí
"the arm's stop is released". J2, J3 y J5 siguen encendidos. Armar de nuevo el
brazo (el Rearmar de la ventana, `enable`) enciende todos los drivers, y este
nodo lee entonces "the arm's drives are energised".

## Parámetros

Declarados en `arm_control_node.py`.

| Nombre | Valor por defecto | Por qué |
|---|---|---|
| `action_name` | `/arm_controller/follow_joint_trajectory` | el nombre que da la configuración del controlador de MoveIt, el mismo que el del simulador |
| `firmware_node` | `/barc_link_mock` | el nodo del firmware; sus tópicos son privados de él |
| `joint_names` | `joint_1` .. `joint_6` | el orden en que un trozo las lleva |
| `period_ms` | 10 | cercano a las curvas de MoveIt entre segmentos rectos; un trozo son entonces 0.32 s de movimiento, unos pocos trozos por segundo |
| `status_timeout` | 1.0 s | el estado llega a 20 Hz: un segundo es el enlace, no un mensaje lento |
| `resend_after` | 0.5 s | por encima del tiempo que tarda una ráfaga de trozos por la línea serie, por debajo de los segundos que el anillo tiene por delante |
| `stop_timeout` | 4.0 s | un STOP toma el frenado del firmware más el enlace en ambos sentidos; el frenado es \|v\|/a por junta, hasta unos 2.3 s para J2 a su velocidad máxima; pasado esto la meta que espera detrás se aborta |
| `stop_repeat` | 0.2 s | un STOP que adelantó al primer trozo lo ignora el firmware, así que se repite mientras la trayectoria aún se reproduce |
| `start_tolerance` | 0.05 rad | la primera muestra de una trayectoria en t = 0 se reproduce en un período: más lejos que esto, sería un salto |
| `estop_repeat` | 0.5 s | cada cuánto vuelven a salir el paro del host y la orden de drivers: bien dentro de los segundos que tarda una sesión en volver |

Además de estos, el nodo corre tres temporizadores: el flujo de trozos (`_pump`,
cada 20 ms), la verificación de disponibilidad (cada 0.5 s) y la repetición del
paro y de los drivers (cada `estop_repeat`).

## Dónde corre

[`projects/barc/scripts/arm_stack.sh`](../../../projects/barc/scripts/arm_stack.sh)
`up` lo inicia con `robot_state_publisher` y `move_group`, desde el
[`real_stack.launch.py`](../../../projects/barc/ros2_ws/src/barc_link_manager/launch/real_stack.launch.py)
de `link_manager`, con el reloj de pared. `link_manager` lo cuenta como una pieza
más de la pila del brazo real: si muere, `arm_stack.sh up` lo relanza solo.
`arm_stack.sh down` y `stop.sh` lo bajan junto con el resto de esa pila. Con el
simulador no hay `arm_control`: el controlador de Gazebo sirve la acción. Su
salida va a `/tmp/arm_launch.log` con la de los otros nodos.

`firmware_node` nombra el nodo del firmware, cuyos tópicos son privados de él. Su
valor por defecto es el nodo del firmware de prueba de la placa controladora; un
firmware de otro nombre es una entrada más en los `parameters` del nodo en
`real_stack.launch.py`, y nada más cambia.

## Medido

Un registro de mediciones, no una especificación del código actual. Con el
firmware de prueba en la placa controladora (un ESP32-P4 sin motores, que
reproduce las muestras y las informa como sus estados de juntas), a través de la
puerta, con la GUI arriba. Una compilación del firmware de prueba por transporte,
en la versión 1 del contrato del brazo; las versiones 2 y 3 del contrato y la
variante `mock` de la central no se midieron en la placa. El camino de la
trayectoria (remuestreo, trozos, control de flujo) es lo que describen estas
filas.

| | USB (921600 baud) | WiFi |
|---|---|---|
| una meta (`goto demo/P1`) | alcanzada, 3.6 s | alcanzada, 3.0 s |
| la rutina `demo` | terminada, 5.8 s | terminada, 5.8 s |
| cada muestra de `/joint_states` mientras se reproduce, contra la poligonal de las muestras enviadas | 0.00000° como máximo, 348 muestras | 0.00000° como máximo |
| jog `+x`, `-x`, `+j1`, `-j1` | de vuelta al mismo TCP, 0.00 mm | |
| anillo vaciado por el firmware 0.3 s después de iniciar una meta | ABORTED, "the arm's ring ran dry at sample 125 of 248: the chunks did not arrive in time"; la meta siguiente se alcanzó | |

Las mediciones de frenado (un paro, una rutina en pausa, el paro de emergencia y
su rearme) se tomaron con una rampa fija de 300 ms en el firmware y un solo
booleano para los drivers, con el cual este código no habla, así que no se
indican aquí. El frenado es el del firmware más el enlace: la orden de mantener
sale cuando se pide el paro, y el brazo llega al reposo más adelante en su
camino, frenando cada junta hasta el 90 % de su límite de aceleración; más
fuerte solo donde el camino mismo frena más fuerte, o donde las muestras
cargadas terminan antes de que el brazo pueda detenerse
([el firmware de la central](../firmware/central.md),
*Paros y qué sostiene el brazo*). No hay un tiempo fijo: un movimiento lento se
detiene en décimas de segundo, uno rápido tarda más.

## Lo que no hace

**No decide.** No sabe nada de modos, jog, rutinas ni IK, y nunca mueve el brazo
por su cuenta: sin meta no envía ninguna trayectoria. El paro de emergencia es de
`mode_manager` y de `system_watchdog`; este nodo lo transporta y no lo activa ni
lo libera por sí mismo.

**No construye una rampa.** Detenerse es cosa del firmware, a lo largo de las
muestras que ya tiene; el paro de emergencia también es del firmware, cada junta
frenada por su cuenta a su desaceleración de emergencia (la `estop_accel` de la
placa). El host no puede frenar sin la
latencia del enlace.

**No vuelve a planificar.** Una meta que falla, falla; lo que sigue
(replanificar desde donde está el brazo, reanudar una rutina en pausa) es de
`motion_controller`.

## Límites conocidos

- **Un primer "drives off" tras volver a arrancar este nodo lo ignora un
  firmware que siguió corriendo.** Este nodo arranca con la máscara en ninguno
  y `seq` 0, y da un `seq` nuevo solo cuando la máscara cambia (`_srv_set_drives`
  en `estop_drives.py`). La placa olvida el último `seq` que tomó solo cuando se
  reinicia, no cuando la sesión se reconstruye. Así, cuando `arm_control` se
  arranca de nuevo mientras la placa sigue corriendo con los drivers encendidos,
  y la primera orden que reenvía es "drives off" (BARC pasando a DISABLED), esa
  orden y cada repetición de ella salen con `seq` 0, menor que el último de la
  placa: el firmware las ignora (`DRIVES_IGNORED_SEQ` en `drives.c`) y aun así
  cuenta al host como oído. Los drivers siguen encendidos. El registro de
  eventos dice que la orden se envió (este nodo y `system_watchdog`, que no la
  reintenta), ninguna línea dice que los drivers del brazo se apagaron, y
  `/arm_readiness` sigue mostrando los drivers encendidos mientras BARC dice
  DISABLED. ENABLE y luego DISABLE lo despejan: ambos cambian la máscara, así
  que ambos salen con un `seq` nuevo. La numeración se deja como está: otra
  podría soltar juntas que sostienen el brazo, y eso se decide con el brazo
  real.
