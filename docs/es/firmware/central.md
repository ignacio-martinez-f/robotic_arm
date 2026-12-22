> English version: [../../en/firmware/central.md](../../en/firmware/central.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Firmware de la PCB-Central (ESP32-P4)

## Qué es la placa

La central es la placa controladora del brazo. Mantiene el enlace con BARC (el lado del PC) mediante micro-ROS, maneja los seis drivers de motores paso a paso, lee el botón de PARO y habla con la PCB-Nodo por CAN con el protocolo de [`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h) (`CAN_PROTOCOL_VERSION` 1; trazas en [`can_protocol.md`](can_protocol.md)). El contrato con BARC es el paquete `arm_interfaces`, `CONTRACT_VERSION` 3 (`main/contract.h`).

Una misma base de código compila dos variantes. `main/Kconfig.projbuild` tiene la opción `BARC_VARIANT`, fijada por `sdkconfig.hw` o `sdkconfig.mock`; `build.sh` pasa una de ellas.

| Variante | Qué es |
|---|---|
| `hw` | Maneja el brazo: los habilitadores 74HC595, el generador de pasos, el botón de PARO, el bus CAN hacia el nodo, la tarea de control. |
| `mock` | Sin drivers ni CAN. Reproduce el anillo de trayectoria e informa la posición reproducida como los estados de las juntas, de modo que el lado de BARC se puede probar sin el brazo. |

Ambas comparten la sesión micro-ROS (`uros.c`, `uros_v2.c`), los transportes (`link*.c`), el reproductor (`player.c`), la consola y la configuración almacenada. `FirmwareInfo.variant` le dice a BARC con cuál habla.

El código está en [`projects/barc/firmware/central/`](../../../projects/barc/firmware/central/). Los módulos puros (sin encabezado de placa) también los compilan las pruebas del host (ver "Pruebas del host").

## Tareas, prioridades y núcleos

| Tarea | Archivo | Prioridad | Pila [bytes] | Núcleo | Ejecuta |
|---|---|---|---|---|---|
| `arm` (tarea de control, hw) | `arm_hw.c`, `control_task` | `configMAX_PRIORITIES - 2` (`CONTROL_PRIO`) | 6144 (`CONTROL_STACK`) | 1 (`CONTROL_CORE`) | un `control_tick` por despertar, cada `PLAYER_TICK_US` (2000 us = 2 ms) |
| `arm_store` (hw) | `arm_hw.c`, `store_task` | 2 | 3072 | 0 | cuando la tarea de control encola una cuenta de encoder para la flash |
| `uros` | `main.c` (`UROS_TASK_*`), cuerpo en `uros.c` | 5 | 12288 | 0 | el bucle de la sesión, una pasada cada `LOOP_MS` (10 ms) |
| `console` (solo modo WiFi) | `console_port.c`, `serial_task` | 3 (`SERIAL_PRIO`) | 4096 (`SERIAL_STACK`) | 0 | lee UART0 con un tiempo de espera de 20 ms |
| `reset_listener` (solo modo WiFi) | `reset_listener.c` | 5 (`TASK_PRIO`) | 4096 (`TASK_STACK`) | sin fijar | se bloquea en un socket UDP |

Dos `esp_timer` periódicos, ambos despachados desde la tarea `esp_timer` de ESP-IDF (`ESP_TIMER_TASK`) con período `PLAYER_TICK_US`:

| Temporizador | Archivo | Qué hace |
|---|---|---|
| `arm_tick` (hw) | `arm_hw.c`, `arm_hw_boot` | despierta la tarea de control |
| `player` (mock) | `player_port_esp.c`, `player_start` | llama a `player_tick` |

El código del enlace (`link.c`, `link_uart.c`, `link_udp.c`, `link_softap.c`) no crea ninguna tarea propia: `link_marry` corre dentro de la tarea `uros`, y la pila WiFi corre en las tareas de ESP-IDF. En la variante hw el tick del reproductor no es un temporizador: la tarea de control llama a `player_tick` lo primero en cada `control_tick`, haya o no una sesión micro-ROS activa, de modo que los paros y el freno no esperan a BARC.

`app_main` (`main.c`) inicia primero el brazo en hw (`arm_hw_boot`: el 74HC595 se carga con "todo deshabilitado" antes que cualquier otra cosa, porque arranca con salidas aleatorias), o la configuración y el reproductor en mock. Luego inicia el cerrojo de la consola (`console_port_init`) y la tarea `uros`.

## El flujo de una trayectoria

1. BARC corta una trayectoria planificada en mensajes `TrajectoryChunk` (`CONTRACT_SAMPLES_PER_CHUNK`, 32 muestras cada uno) y los publica en `~/trajectory_chunk`.
2. `uros.c`, `on_chunk` entrega el fragmento a `player_offer_chunk` (`player.c`) como un `player_chunk_t` que apunta al mensaje recibido. El reproductor lo agrega solo cuando su `first_index` es la siguiente muestra esperada; un fragmento repetido o fuera de orden se descarta sin una palabra, ya que BARC vuelve a enviar desde `loaded_index`. Un fragmento de otro `trajectory_id` se acepta solo mientras el estado es IDLE o HOLDING y debe empezar en la muestra 0. Mientras un paro se mantiene, todo fragmento se descarta.
3. El anillo contiene `PLAYER_RING_CAPACITY` (400) muestras. La reproducción empieza cuando hay `PLAYER_START_FILL` (50) muestras, o en el fragmento marcado `last` si la trayectoria es más corta.
4. En cada tick, `player_tick` avanza un cabezal según el tiempo transcurrido sobre el `period_ms` de la trayectoria e interpola linealmente entre las dos muestras que lo rodean. El estado es uno de IDLE, FILLING, PLAYING, STOPPING, HOLDING (`CONTRACT_STATE_*`).
5. mock: `joints_fill` en `uros.c` toma `player_output` como la posición y velocidad de `/joint_states`. Antes de que se haya reproducido alguna trayectoria informa una senoide lenta de 0.3 rad (`WAVE_AMPLITUDE_RAD`), período 20 s (`WAVE_PERIOD_S`), cada junta con su propia fase.
6. hw: en `control_tick` el modo `MODE_FOLLOW` toma `player_output` como el objetivo de cada junta y `follow_targets` convierte los objetivos en velocidades de pasos con `step_follow_tick_corrected` (`step_follow.c`). La velocidad de una junta es la que alcanza la cuenta de pasos del objetivo para el siguiente tick desde la cuenta ya emitida; está limitada a `follow_vel_margin` veces el `max_vel` de la junta y su cambio por tick a `follow_accel_factor` veces `max_accel`, y nunca por encima de la velocidad desde la cual la junta aún puede detenerse en el objetivo. Las velocidades van a `hw_stepper_set_rate` (`hw_stepper.c`), que cuenta cada pulso.
7. El brazo entra en `MODE_FOLLOW` solo cuando está armado (todo driver ordenado encendido) y el reproductor empieza a PLAYING una trayectoria cuyo id difiere del que tenía cuando se armó el brazo. La primera trayectoria tras armar es el HOME de BARC.
8. `ExecStatus` vuelve a BARC a 20 Hz (`EXEC_STATUS_HZ`) y de inmediato en cada cambio de estado, error, trayectoria o paro (`player_changes`). Lleva `executed_index`, `loaded_index`, `free_slots`, `state`, `error`, `stop`, `drives` y `checks_failed`. Es el control de flujo de BARC y su latido para la placa.

**Control de flujo.** `free_slots` es `PLAYER_RING_CAPACITY - (loaded - executed)` (`free_slots` en `player.c`). BARC envía solo tantos fragmentos como caben. Un fragmento que no cabe, o cuyo `period_ms` difiere del de la trayectoria, hace que el reproductor detenga la trayectoria con el error `REJECTED`. Si el anillo se vacía antes de que haya llegado un fragmento marcado `last`, el reproductor frena con el error `UNDERRUN`.

**Lazo abierto y cerrado, por junta.** Con la clave `closed_loop` en 0 (el valor por defecto) los pasos apuntan al setpoint desplazado por la holgura de la junta según el sentido en que se mueve (`backlash_up`, `backlash_down`; `closed_loop.c`). Con 1, y mientras el encoder de la junta lee y su cero está guardado, un PID sobre el encoder (`pid_kp`, `pid_ki`, `pid_kd`) agrega una corrección de velocidad en cada nueva lectura de ángulo, hasta `pid_max_correction` veces `max_vel`. `EncoderState` informa `closed_loop` (configurado) y `closed_active` (corriendo ahora en lazo cerrado). El mensaje `ControlMode` de BARC fija los modos: la placa los guarda como lo harían `set closed_loop` más `save`, rechazado solo mientras el brazo se mueve, y responde en `EncoderState.mode_seq` y `mode_result` (`console_port_control_mode`).

**Los encoders.** `/joint_states` lleva los ángulos de los encoders donde leen, y los ángulos que representan los pasos en los demás casos, con la velocidad a la que corren los pasos. Por defecto J1, J2, J3 y J5 tienen el encoder en la junta, y J4 y J6 en el motor (`encoder_on_motor`, `ARM_ENCODER_ON_MOTOR`). Para un encoder del lado del motor la central cuenta las vueltas (`joint_unwrap.c`) y guarda la cuenta en flash: la tarea de control la encola a `store_task` cuando el brazo está quieto y la cuenta se ha movido más de `SAVE_DRIFT` (1024 cuentas, un cuarto de `CAN_ANGLE_COUNTS` 4096) respecto de la guardada. Al arrancar, `unwrap_restore` toma la primera lectura como la más cercana a la cuenta guardada, lo cual es correcto dentro de media vuelta. `~/encoders` es el ángulo propio de cada encoder dentro de una vuelta.

**Cero y herramienta.** `~/zero_joint` (`arm_hw_zero`) se rechaza cuando la junta está fuera de 1..6 (`ZERO_REFUSED_JOINT`), mientras el brazo se mueve (`ZERO_REFUSED_ARMED`, que significa "moviéndose"), con el enlace CAN caído (`ZERO_REFUSED_CAN`) o con el encoder de la junta sin leer (`ZERO_REFUSED_ENCODER`). En otro caso va al nodo como `CMD_ZERO` y la respuesta es el evento del nodo; sin respuesta dentro de `ZERO_TIMEOUT_MS` (1000) da `ZERO_REFUSED_CAN`. Cuando el nodo informa `ZERO_DONE`, las cuentas de pasos pasan a los encoders una vez que el brazo está en reposo y cada junta puesta a cero vuelve a leer, de modo que nada se mueve. `~/tool_config` va al nodo puerto por puerto y se confirma allí; `~/tool_outputs` va como tramas de tres valores y una confirmación. Cuando el nodo informa `TOOL_REFUSED` la central envía de nuevo la configuración o las salidas, y envía de nuevo la configuración cada vez que el enlace CAN vuelve.

## Paros y qué sostiene el brazo

BARC es el maestro: decide, y la placa obedece e informa. El firmware no tiene ninguna regla de BARC, como "armado, así que no hay cero". Rechaza solo lo que físicamente no puede hacer (un cero o una escritura en flash mientras el brazo se mueve, drivers encendidos con una verificación fallando o un paro enclavado, un cero con el bus CAN caído o el encoder sin leer) y dice por qué. "Armado" es el estado de BARC (su HOME y el movimiento aceptado); el estado propio de la placa es qué drivers están encendidos.

**Fuentes.** El reproductor enclava por separado las fuentes de paro (`player_set_stop_source`). `ExecStatus.stop` lleva sus bits:

| Fuente | Bit | Fijado por | Tipo |
|---|---|---|---|
| El botón físico | `CONTRACT_STOP_BUTTON` | `control_tick`, desde `hw_stop_button_pressed` (mock: perilla de prueba 3) | de corte |
| El `Estop` de BARC | `CONTRACT_STOP_HOST` | `on_host_stop` en `uros.c` | de corte |
| El host en silencio | `CONTRACT_STOP_HOST_SILENT` | `drives_host_silent`: con un driver encendido, nada oído durante `DRIVES_HOST_SILENCE_US` (3 s) | silencioso |
| El enlace CAN en silencio | `CONTRACT_STOP_CAN_SILENT` | `control_tick`: el enlace con el nodo está caído mientras hay un driver encendido (el enlace necesita `CAN_LINK_TIMEOUT_MS`, 3 s, de silencio para caer) | silencioso |
| Una junta que no sigue | `CONTRACT_STOP_FOLLOWING` | `following_tick`, ver abajo | silencioso |

Un paro **de corte** frena el brazo y luego corta los drivers. Un paro **silencioso** lo frena y no corta nada: una pérdida de información no es un riesgo físico, así que el brazo queda sostenido donde lo dejó el freno. El host cuenta como oído con cualquier `Estop`, cualquier orden `Drives` y al iniciar la sesión; BARC repite su `Estop` mientras se mantiene (su parámetro `estop_repeat`, 0.5 s), de modo que una placa que se reinició lo vuelve a saber.

**Frenado.** Existen dos frenos, según el tipo de paro.

- El paro de emergencia (cualquier fuente de la tabla). El reproductor mantiene su posición de inmediato, sin rampa, vacía el anillo e informa HOLDING con el error `ESTOP` (`stop_apply` en `player.c`). En hw la tarea de control pasa a `MODE_BRAKING` y `step_follow_brake` lleva cada junta por su cuenta, no a lo largo de la trayectoria, a velocidad 0 con el `estop_accel` de la configuración (por defecto `ARM_ESTOP_ACCEL`, 100 % de `ARM_JOINT_MAX_ACCEL`, `ARM_ESTOP_ACCEL_FRACTION`).
- Un paro de trayectoria: el STOP de `ExecCommand` de BARC (o CLEAR en un brazo en movimiento), un fragmento rechazado, o el anillo que se vacía. El reproductor frena su reloj a lo largo de las muestras ya cargadas, de modo que el brazo frena sobre su trayectoria, con cada junta limitada a `stop_accel` (por defecto `ARM_STOP_ACCEL`, 90 % de la tabla de aceleraciones, `ARM_STOP_ACCEL_FRACTION`), luego vacía el anillo y se mantiene (`brake_rate` en `player.c`). No hay una rampa fija. En cada tick el reloj se frena tan rápido como lo permite cada junta dentro de `stop_accel`, contando la aceleración propia de la trayectoria: donde la trayectoria ya frena más fuerte, el brazo simplemente la sigue. Dos casos frenan más fuerte que `stop_accel`. Cuando las muestras cargadas terminan antes de que el brazo se haya detenido (sin marca `last` en el anillo), el reloj aun así se detiene en la última muestra que tiene; el aviso de anillo vaciándose se da con suficiente anticipación (`BRAKE_MARGIN`) como para que esto sea raro, y sin nada por delante el reloj se detiene de inmediato. Un paro mientras el anillo aún se llena, antes de que algo se moviera, se mantiene de inmediato.

**Qué sostiene el brazo.** Cuando toda junta está quieta tras el freno de un paro de corte, `drives_on_stop` apaga todos los drivers salvo los de `DRIVES_HOLD_MASK` (`drives.h`): J2, J3 y J5. J2 y J3 cargan el peso del brazo y J5 el de la muñeca, que caerían y golpearían lo que esté cerca. Un paro silencioso no llama a `drives_on_stop`. Tras un paro el modo es `MODE_HOLD` (velocidades 0) y el brazo no sigue trayectorias hasta que se arme de nuevo. Mientras un paro se mantiene, ninguna orden `Drives` cambia los drivers (`DRIVES_REFUSED_STOP`); una orden se acepta en la medida en que reduce la máscara ordenada (un desarme), de modo que un rearme tras la liberación sea un armado real.

**El botón de PARO.** Un LA38-11ZS cableado por su contacto normalmente cerrado: en reposo mantiene GPIO27 a GND; al pulsarlo abre el contacto y el pull-up sube el pin (`STOP_PRESSED_LEVEL` 1 en `hw_stop_button.c`). Un cable roto, un conector suelto o un botón dañado también se leen como pulsado, así que el brazo se detiene (a prueba de fallos). La lectura es pulsado tras `STOP_PRESS_MS` (4 ms) estable y liberado tras `STOP_RELEASE_MS` (50 ms). La placa arranca con el botón leído como pulsado, así que parte en un paro de botón (`CONTRACT_STOP_BUTTON`) que se libera solo tras 50 ms de lecturas liberadas; su línea de arranque dice "stop button PRESSED" y la tarea de control dice luego "STOP button released". La placa no puede armar mientras el botón lee pulsado (`CHECK_STOP`).

**El monitor de seguimiento** (`following.c`). Corre solo mientras todo driver está ordenado encendido y el brazo no está frenando. Una junta se vigila mientras su driver está encendido y su encoder lee, y solo cuando el nodo informa un cero guardado en flash para cada junta (`CAN_NS_ZEROS_SAVED` en `can_protocol.h`): con una junta sin cero guardado, no se vigila ninguna. Una junta vigilada cuyo ángulo se aparta de su orden en más de `following_limit` grados (por defecto `ARM_FOLLOWING_LIMIT_DEG`, 5) durante `following_time_ms` (por defecto `ARM_FOLLOWING_TIME_MS`, 200 ms) fija `CONTRACT_STOP_FOLLOWING` y la falla `FOLLOWING` con el número de la junta. La "orden" es el setpoint en `MODE_FOLLOW` y `MODE_CAL`, y donde están los pasos en los demás casos.

**La liberación.**

| Fuente | Se libera cuando |
|---|---|
| Botón | el botón lee liberado |
| `Estop` del host | BARC publica `Estop` con `engage` falso |
| Host en silencio | el host vuelve a oírse, o no hay ningún driver encendido |
| CAN en silencio | las dos placas se vuelven a aceptar, o no hay ningún driver encendido |
| Seguimiento | BARC libera su `Estop` (`arm_hw_host_released`) |

Una liberación no vuelve a energizar nada. Con toda fuente ausente el reproductor vuelve a IDLE, los drivers quedan como los dejó el paro, y el brazo está desarmado para la placa una vez aceptado el desarme de BARC: solo una nueva orden `Drives` los cambia (el rearme). Liberar el `Estop` del host también olvida la falla de seguimiento: en el siguiente tick en reposo la tarea de control registra "following fault forgotten" si había una, lleva cada cuenta de pasos a su encoder (`sync_counts_to_encoders`: las cuentas, los setpoints, el monitor de seguimiento, la holgura y los estados del PID), de modo que la brecha obsoleta del movimiento detenido no vuelva a disparar el monitor. La misma sincronización de cuentas ocurre al armar.

**Armado.** Una orden `Drives` se pesa en este orden (`drives_order`): un `seq` menor que el último tomado se ignora (`DRIVES_IGNORED_SEQ`) y el mismo `seq` de nuevo solo confirma (`DRIVES_REPEATED`); mientras un paro está enclavado la orden no cambia ningún driver (`DRIVES_REFUSED_STOP`, véase *Qué sostiene el brazo*); con el brazo que no está en reposo se rechaza (`DRIVES_REFUSED_MOVING`); una orden que enciende algún driver que está apagado se rechaza mientras falle una verificación (`DRIVES_REFUSED_CHECKS`). Así, apagar drivers necesita el brazo en reposo y ningún paro enclavado, y encender alguno necesita además la lista de verificación aprobada. Cuando la máscara ordenada pasa a ser `CONTRACT_DRIVES_ALL` la tarea de control sincroniza las cuentas con los encoders y se mantiene allí hasta la siguiente trayectoria de BARC.

**La lista de verificación** (`arm_checks.c`, `ExecStatus.checks_failed`):

| Verificación | Falla cuando |
|---|---|
| `CONTRACT_CHECK_CAN` | el enlace con el nodo no está activo (`central_link_up`) |
| `CONTRACT_CHECK_NODE` | el nodo no se oyó en esta versión del protocolo CAN |
| `CONTRACT_CHECK_ENCODERS` | un encoder no lee, o no llegaron ángulos durante `ANGLES_STALE_MS` (200 ms) |
| `CONTRACT_CHECK_DRIVERS` | el 74HC595 no mantiene la máscara ordenada (su última escritura falló, o la máscara enclavada difiere de `drives_actual`) |
| `CONTRACT_CHECK_TILT` | la inclinación es desconocida (MPU sin leer, o sin inclinación durante `TILT_STALE_MS`, 1000 ms) o supera `tilt_warn` |
| `CONTRACT_CHECK_CONFIG` | el bloque de flash era malo o de otro formato, hasta que se guarde una configuración |
| `CONTRACT_CHECK_STOP` | hay un paro enclavado |

**Fallas** (`/arm_fault`, la peor primero, `arm_hw_fault`): `TILT_CRITICAL`, `FOLLOWING` (con la junta), `ENCODER_BUS` (sin ángulos frescos), `ENCODER_LOST` (con la primera junta sin leer), `DRIVER` (la escritura del 595 falló), `TILT_WARN`. Se publica al iniciar la sesión y en cada cambio.

**El mock** no tiene CAN, ni encoders, ni pasos; `drives.c` tiene las mismas reglas. Las máscaras de los drivers solo se informan. El botón es la perilla de prueba 3 (`~/test_knob`), un paro de corte llama a `drives_on_stop` cuando se activa, un paro silencioso (el host en silencio durante 3 s) no corta nada y se borra cuando el host vuelve a oírse. `STOP_CAN_SILENT` y `STOP_FOLLOWING` nunca aparecen. La lista de verificación falla solo en `CHECK_STOP` y `CHECK_CONFIG`. Los encoders informan la posición reproducida menos los ceros fijados desde el arranque (guardados en RAM). Un cero se rechaza mientras el reproductor está en PLAYING o STOPPING (`ZERO_REFUSED_ARMED`). La herramienta conserva la configuración, aplica las salidas limitadas a los límites de los puertos donde el modo es una salida, y aplica el `on_estop` de cada puerto cuando se activa cualquier paro; las entradas leen 0. La consola es la misma que la de hw, salvo que `cal` se rechaza y `save` solo aplica el frenado de paro.

## La conexión

Un firmware lleva ambos transportes; la elección se hace una vez, al arrancar, en `link_marry` (`link.c`):

1. UART0 (el CH343) se instala como transporte personalizado de micro-ROS a `CONFIG_BARC_USB_BAUD` (por defecto 921600; debe coincidir con el agente de BARC, la línea CH343 de `SERIAL_CHIPS` en `projects/barc/config/link.env`). La placa hace ping al agente durante `CONFIG_BARC_USB_WINDOW_MS` (por defecto 10000, rango 1000..60000): cada intento es un ping con un tiempo de espera de 500 ms (`AGENT_PING_TIMEOUT_MS`), con 100 ms entre intentos (`AGENT_RETRY_MS`).
2. Una respuesta casa la sesión con USB. No se levanta ningún punto de acceso.
3. Sin respuesta: la placa levanta su punto de acceso WiFi (`link_softap.c`, mediante el ESP32-C6 con `esp_hosted` y `esp_wifi_remote`) y la sesión va por UDP a la dirección del agente (`link_udp.c`). `reset_listener_start` inicia el oyente de reinicio UDP.
4. El casamiento se mantiene hasta que la placa se reinicia. Una sesión perdida se busca de nuevo solo en el mismo transporte (`uros_task` repite `agent_wait`, `entities_create`, `session_run`).
5. Si el punto de acceso o el transporte UDP no pueden iniciar, la placa se queda en USB, buscando allí al agente.

La sesión se considera perdida cuando el flujo de salida no ha tomado ninguna muestra de `/joint_states` durante `LINK_LOSS_MS` (1500 ms). Un agente que se reinició responde a los ping pero no conoce la sesión, así que solo lo delatan los acuses de recibo. Las entidades se destruyen y `uros_task` vuelve a empezar en la espera del agente. Cada sesión de un mismo arranque usa la misma clave de cliente XRCE, tomada de la MAC, de modo que el agente reemplaza al cliente anterior en lugar de conservar dos. La sesión pide al agente su hora al abrir y cada `CLOCK_SYNC_EVERY_MS` (30 s) y estampa `/joint_states` con ella.

**La dirección del agente.** La red del brazo y la dirección del agente salen de un archivo que lee `CMakeLists.txt` en cada configuración: `config/network.local` (no está en git) si existe, si no `config/network.defaults` (valores genéricos, públicos). La compilación los escribe como `barc_network.h` en la carpeta de compilación; una edición surte efecto en la siguiente compilación, sin tocar el `sdkconfig`. Un valor incorrecto hace fallar la compilación nombrando la clave; la compilación avisa mientras la contraseña sea la genérica.

| Clave | Por defecto | Regla | Lado de BARC (`projects/barc/config/link.env`) |
|---|---|---|---|
| `ARM_NETWORK` | `ArmNet` | de 1 a 32 caracteres | `ARM_NETWORK` debe coincidir |
| `ARM_NETWORK_PASSWORD` | genérica | de 8 a 63 caracteres, o vacía para una red abierta | ninguna: solo la configuración de red del PC |
| `ARM_NETWORK_CHANNEL` | 11 | de 1 a 13 | ninguna |
| `AGENT_ADDRESS` | `192.168.4.2` | IPv4 | `AGENT_ADDRESS` debe coincidir |
| `AGENT_UDP_PORT` | 8888 | número | `AGENT_UDP_PORT` debe coincidir |

La placa es 192.168.4.1 y asigna desde .2, de modo que la primera máquina que se une es el agente. Tras cambiar el archivo: recompila, graba, y únete a la nueva red desde la configuración de red del PC.

**El oyente de reinicio UDP** (`reset_listener.c`). Un socket UDP enlazado al puerto 9999 (`RESET_PORT`) en todas las interfaces, en su propia tarea, independiente de micro-ROS. Un datagrama que empieza con `RESET_NEMA_P4` (`RESET_MAGIC`) reinicia el chip tras 200 ms (`RESET_DELAY_MS`). `scripts/reset_p4.sh wifi` de BARC lo envía; `reset_p4.sh usb` en cambio pulsa DTR y RTS del CH343.

Lo que ve BARC en cada caso:

| Situación | Qué pasa |
|---|---|
| USB conectado y el puerto de BARC abierto antes de que la placa arranque, o dentro de sus primeros 10 s | casada con USB; BARC llega a `CONNECTED` |
| BARC en WiFi, el PC en la red del brazo, nadie en USB | tras la ventana sube el punto de acceso, el PC se une a él, la sesión abre por UDP |
| La placa está casada con WiFi y BARC abre USB | nada responde en USB: reinicia la placa con el puerto USB de BARC abierto, para que el siguiente arranque encuentre al agente dentro de su ventana |
| La placa está casada con USB y BARC abre WiFi | no hay punto de acceso: reinicia la placa sin que nada responda en USB |
| Una sesión perdida en el mismo puerto | la placa vuelve a encontrar al agente por sí sola; el `link_manager` de BARC relanza un agente muerto |

El `link.env` de BARC da a la línea del CH343 `-hupcl`, de modo que detener el agente no reinicia la placa.

## Los tópicos micro-ROS

El nodo es `/barc_link_mock` en ambas variantes (`NODE_NAME` en `uros.c`, `NODE_PREFIX` en `uros_v2.c`). Conserva ese nombre porque es el valor por defecto del parámetro `firmware_node` del `arm_control` de BARC, y el nombre de un nodo es una frontera: BARC encuentra el firmware por él. `~` abajo es ese nodo. La sesión tiene 8 publicadores y 10 suscripciones; `micro_ros/colcon.meta` fija `RMW_UXRCE_MAX_PUBLISHERS` y `RMW_UXRCE_MAX_SUBSCRIPTIONS` en 10 cada uno (las suscripciones usan todo), `RMW_UXRCE_MAX_SERVICES` en 6 (ninguno usado), y el historial de los flujos en 16 (`RMW_UXRCE_STREAM_HISTORY_INPUT` y `_OUTPUT`). Todo publicador y suscripción es confiable. Nada espera a que el agente confirme una publicación (`PUBLISH_CONFIRM_MS` 0).

Publicadores (de la placa a BARC):

| Tópico | Tipo | Frecuencia | QoS además de confiable | Archivo |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState`, `joint_1`..`joint_6` | 25 Hz (`JOINT_STATES_HZ`) | profundidad por defecto | `uros.c` |
| `/estop_button` | `std_msgs/Bool` | 2 Hz (`ESTOP_PERIOD_MS` 500) y de inmediato en un cambio | transient local, profundidad 1 | `uros.c` |
| `~/exec_status` | `arm_interfaces/ExecStatus` | 20 Hz (`EXEC_STATUS_HZ`) y de inmediato en un cambio | profundidad por defecto | `uros.c` |
| `~/firmware_info` | `arm_interfaces/FirmwareInfo` | una vez al iniciar la sesión | transient local, profundidad 1 | `uros_v2.c` |
| `/arm_fault` | `arm_interfaces/ArmFault` | al iniciar la sesión; hw: y en cada cambio | profundidad 10 (`QUEUE_DEPTH`) | `uros_v2.c` |
| `~/encoders` | `arm_interfaces/EncoderState` | 5 Hz (`ENCODERS_HZ`) y cuando se atiende un cero o un modo | profundidad 10 | `uros_v2.c` |
| `~/tool_status` | `arm_interfaces/ToolStatus` | 10 Hz (`TOOL_STATUS_HZ`); hw: una vez que ha llegado el estado del nodo | profundidad 10 | `uros_v2.c` |
| `~/console_out` | `arm_interfaces/ConsoleLine` | por respuesta, y las líneas no solicitadas de la variante hw | profundidad 10 | `uros_v2.c` |

Suscripciones (de BARC a la placa):

| Tópico | Tipo | Profundidad | Qué |
|---|---|---|---|
| `~/estop` | `arm_interfaces/Estop` | 10 | el paro de emergencia del host; un `seq` menor que el último obedecido se ignora, el mismo `seq` de nuevo es una repetición |
| `~/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | 16 (`CHUNK_QUEUE_DEPTH`) | hacia el anillo |
| `~/exec_command` | `arm_interfaces/ExecCommand` | 10 | STOP o CLEAR para la trayectoria retenida |
| `~/test_knob` | `std_msgs/UInt8` | 10 | escenarios de prueba: 1 descartar el siguiente fragmento, 2 vaciar el anillo ahora, 3 pulsar o soltar el paro físico (solo mock), 4 no publicar `exec_status` durante 3 s (`STATUS_MUTE_MS`) |
| `~/drives` | `arm_interfaces/Drives` | 10 | la máscara de los drivers |
| `~/zero_joint` | `arm_interfaces/ZeroJoint` | 10 | cero de una junta |
| `~/tool_config` | `arm_interfaces/ToolConfig` | 10 | los puertos de la herramienta |
| `~/tool_outputs` | `arm_interfaces/ToolOutputs` | 10 | las salidas de la herramienta |
| `~/control_mode` | `arm_interfaces/ControlMode` | 10 | cada junta en lazo abierto o cerrado |
| `~/console_in` | `arm_interfaces/ConsoleLine` | 10 | la consola |

El ejecutor corre los manejadores en el orden en que se agregaron: `~/estop` primero, de modo que un paro viene antes que cualquier fragmento tomado en la misma pasada. Una pasada toma como máximo una trama del enlace, y un fragmento de trayectoria son varias tramas, así que un bucle de sesión hace `DRAIN_PASSES` (16) pasadas.

## La consola

Un solo conjunto de comandos, dos vías de entrada: micro-ROS (`~/console_in` y `~/console_out`, `ConsoleLine`, ambos modos; BARC los retransmite como `/arm_console_in` y `/arm_console_out`) y, solo en modo WiFi, texto plano en UART0 a `CONFIG_BARC_CONSOLE_BAUD` (por defecto 115200; el modo USB deja UART0 para micro-ROS). Una línea tiene como máximo `CONSOLE_LINE_MAX` (96) caracteres, ASCII. Los comandos (`console.c`, `console.h`):

| Comando | Qué |
|---|---|
| `help [keys]` | los comandos; con `keys`, cada clave con su ayuda y una marca `(boot)` |
| `version` | la placa, su versión, la variante, el contrato, el protocolo CAN, el formato de la configuración |
| `show [config\|staged]` | el estado del brazo y de dónde vino la configuración; `config`: cada clave como corre; `staged`: las claves que difieren de lo guardado |
| `get KEY[.N]` | una clave como corre; también como está guardada para el siguiente arranque y como está preparada, donde difieren |
| `set KEY[.N] VALUES` | prepara un cambio, para una junta (`.N`, 1..6), las seis, o un solo valor |
| `defaults` | prepara los valores por defecto compilados |
| `discard` | prepara de nuevo lo guardado |
| `save` | valida lo preparado, lo escribe en flash y corre con ello; rechazado solo mientras el brazo se mueve |
| `cal ...` | una prueba de calibración (solo hw; el mock la rechaza) |

Nada cambia en el brazo en marcha hasta `save`. La vía micro-ROS responde en `~/console_out` con el `seq` del comando. En la vía serial las líneas de un comando llevan `seq` 0 y terminan en `\r\n`; la vía serial saluda con "PCB-Central console (help)". Un comando corre a la vez (un mutex en `console_port.c`).

**Líneas no solicitadas.** En la variante hw la tarea de control mantiene una cola de 8 líneas (`LINES`, `LINE_LEN` 96; la más antigua sale cuando está llena) que la sesión publica en `~/console_out` con `seq` 0, y BARC las escribe en su registro de eventos. Están en inglés y ASCII. El operador las lee en el idioma de la GUI: `barc_translator` traduce cada una desde su tabla de este firmware, `tables/central_firmware.py`, indexada por la línea exactamente como la construyen `tell()` y `node_words()`, y su prueba `test_firmware_lines.py` lee estas fuentes y falla cuando una línea no tiene entrada. Reescribir una de estas líneas aquí significa cambiar también esa tabla. Son: los eventos del nodo en palabras (`node_words.c`), `STOP button pressed|released`, `CAN link with the node up|lost`, el nodo hablando otro protocolo CAN, `host silent for 3 s: silent stop`, `host heard again`, `CAN bus silent with a driver on: silent stop`, `CAN link back`, `J<n> does not follow its order (<x> deg apart): silent stop`, `J<n>'s following fault forgotten: the stop was released`, `braked: drivers cut but J2, J3 and J5`, `braked: the drivers stay as they are`, y las líneas `calibration: ...`.

## La configuración almacenada

Tres copias (`arm_config.h`, `config_store.c`):

- **por defecto**: compilada, `config/arm_default.h`, en git;
- **activa**: con lo que corre el firmware: el bloque de flash al arrancar si es bueno, si no los valores por defecto;
- **preparada**: lo que edita la consola (`set`, `defaults`, `discard`); `save` la valida (`arm_config_valid`), la escribe y la hace activa. La tarea de control toma la nueva copia activa al inicio de su siguiente tick (`config_store_generation`).

**Dónde se guarda.** NVS, espacio de nombres `barc`, clave de blob `config` (`config_store.c`): un encabezado (`ARM_CONFIG_MAGIC`, `ARM_CONFIG_LAYOUT`, tamaño de la carga, CRC-32) y la carga `arm_config_t`. El número de formato es `ARM_CONFIG_LAYOUT`, 2: agregar un campo a `arm_config_t` lo sube, y un bloque de otro formato se rechaza. Las cuentas de encoder de las juntas del lado del motor están en el mismo espacio de nombres, un `int32` por junta bajo `cnt0`..`cnt5` (`hw_store.c`); un guardado que escribiría el valor ya almacenado no escribe nada.

| Bloque en flash al arrancar | Corre con | `CHECK_CONFIG` |
|---|---|---|
| ninguno (una placa nueva) | los valores por defecto | pasa |
| bueno | el bloque | pasa |
| magic malo, otro formato, tamaño erróneo, falla de CRC, o un valor fuera de rango | los valores por defecto | falla hasta que se guarde una configuración |

**Claves.** Toda clave se puede leer con `get`. Una clave "boot" se guarda como las demás pero surte efecto en el siguiente arranque, porque el conector de un driver o el montaje de un encoder no se cambian bajo una tarea de control en marcha. Los rangos son los de `KEYS` en `arm_config.c`; `save` también rechaza un `drv_conn` que use un conector dos veces y un `tilt_critical` que no esté por encima de `tilt_warn`.

| Clave | Por junta | Unidad y rango | Por defecto | Surte efecto |
|---|---|---|---|---|
| `steps_per_rev` | sí | pulsos por vuelta del motor, 200..51200 | 1600 1600 1600 1600 6400 6400 | en `save` |
| `reduction` | sí | vueltas del motor por vuelta de la junta, 0.1..1000 | 44/30, 17.85, 19.32, 26+103/121, 34/22, 1 | en `save` |
| `direction` | sí | +1 o -1 | +1 en todas | en `save` |
| `drv_conn` | sí | conector 0..5 = M1..M6 | 5 4 3 2 1 0 | siguiente arranque |
| `max_vel` | sí | rad/s, 0.01..10 | 2.0944 2.0944 2.0944 2.1061 2.0944 2.0944 | en `save` |
| `max_accel` | sí | rad/s2, 0.01..50 | 2.0 1.0 1.0 2.0 2.25 2.0 | en `save` |
| `stop_accel` | sí | rad/s2, 0.01..50: el frenado del paro de trayectoria | 90 % de `max_accel` | en `save` |
| `estop_accel` | sí | rad/s2, 0.01..50: el freno de emergencia | 100 % de `max_accel` | en `save` |
| `follow_vel_margin` | no | 1..2, veces `max_vel` | 1.1 | en `save` |
| `follow_accel_factor` | no | 1..5, veces `max_accel` | 2 | en `save` |
| `encoder_on_motor` | sí | 0 o 1 | 0 0 0 1 0 1 | siguiente arranque |
| `encoder_sign` | sí | +1 o -1 | +1 en todas | en `save` |
| `following_limit` | sí | grados, 0.5..90 | 5 | en `save` |
| `following_time_ms` | no | ms, 20..5000 | 200 | en `save` |
| `tilt_warn` | no | grados, 0.5..45 | 10 | en `save` |
| `tilt_critical` | no | grados, 1..90, por encima de `tilt_warn` | 25 | en `save` |
| `closed_loop` | sí | 0 abierto, 1 cerrado (PID) | 0 | en `save` |
| `pid_kp` | sí | 1/s, 0..100 | 2 | en `save` |
| `pid_ki` | sí | 1/s2, 0..1000 | 0 | en `save` |
| `pid_kd` | sí | s, 0..10 | 0 | en `save` |
| `pid_max_correction` | no | fracción de `max_vel`, 0..1 | 0.2 | en `save` |
| `backlash_up` | sí | grados, -10..10: el error de la salida tras aproximarse subiendo | 0 | en `save` |
| `backlash_down` | sí | grados, -10..10: lo mismo bajando | 0 | en `save` |

Ejemplos: `set direction.3 -1`, `set encoder_sign 1 -1 1 1 1 -1`, `set tilt_warn 7`. `ARM_JOINT_MAX_ACCEL` y `ARM_STOP_ACCEL` son los valores por defecto compilados, las cifras para las que se dimensionó el brazo; los límites de trabajo son los almacenados, y el `joint_limits.yaml` del planificador se mantiene en o por debajo de ellos.

## Pruebas de calibración

El comando `cal` (solo hw) ejecuta una prueba sobre una junta desde la consola, con todos los drivers encendidos, el brazo en reposo y sin paro, y con espacio alrededor de la junta: el movimiento es relativo a donde está la junta. `cal_parse` (`cal_profile.c`) lee:

| Comando | Movimiento | Mide |
|---|---|---|
| `cal reduction J DEG` | DEG de ida y vuelta a `CAL_MOVE_FRACTION` (25 %) de los límites, con espera de 1 s | la reducción real; con el encoder en el motor, los pasos contra el motor (`enc=motor`) |
| `cal backlash J DEG [REPS]` | `REPS` veces (por defecto 3): por debajo y subiendo hasta el inicio, por encima y bajando hasta él, con espera de 1.5 s | `backlash_up`, `backlash_down`; en una junta del lado del motor cada espera aguarda `cal next` (5 min como máximo), mientras el operador mide el enlace |
| `cal step J DEG` | el setpoint salta DEG (como máximo `CAL_STEP_MAX_DEG`, 10) y vuelve, 2 s cada uno | subida, sobreimpulso, asentamiento, error en régimen permanente: el PID |
| `cal sweep J DEG F0 F1 S` | un chirp de F0 a F1 Hz durante S s; rechazado más allá de `CAL_SWEEP_FRACTION` (50 %) de los límites de la junta | ganancia y retardo por frecuencia |
| `cal next` | el operador midió: una prueba en espera continúa | |
| `cal stop` | termina la prueba; la junta se mantiene | |

J es la junta, 1..6. Rangos en `cal_profile.h`: amplitud 0.5..45 grados (`CAL_AMP_MIN_DEG`, `CAL_AMP_MAX_DEG`), como máximo 10 repeticiones (`CAL_REPS_MAX`), frecuencias hasta 10 Hz (`CAL_FREQ_MAX_HZ`), duración del barrido 2..60 s. Las pruebas de reducción y de holgura corren su junta en lazo abierto y sin compensación de holgura, ya que miden la junta tal como la mueven los pasos. Una prueba termina por sí sola (`cal done`), con `cal stop`, un paro, un desarme, una trayectoria de BARC, o la pérdida de su encoder (`cal aborted: ...`). BARC debería estar inactivo mientras tanto: ve moverse la junta en `/joint_states` sin una trayectoria propia.

**El flujo.** La tarea de control pone las líneas en una cola de `CAL_LINES` (32) y la vía que lo pidió (micro-ROS o la consola serial) las vacía, con el `seq` del comando:

```
cal start <kind> j=<J> amp=<deg> reps=<n> f0=<Hz> f1=<Hz> s=<s>  [outside=1] [enc=motor]
cal config red=<> closed=<0|1> kp=<> ki=<> kd=<> bu=<deg> bd=<deg>
cal wait up|down <n>                    (a backlash test waiting for cal next)
cal <t_ms> <set_deg> <meas_deg> <motor_deg>                     (every reading)
cal done dropped=<n>        (or: cal aborted: <why> dropped=<n>)
```

`cal config` da lo que está vigente para la prueba. `motor_deg` es el ángulo que representan los pasos enviados, con la reducción configurada. Una muestra que encuentra la cola llena se pierde y se cuenta en `dropped`; las líneas de inicio, espera y fin conservan `CAL_RESERVED` (3) lugares y no se pierden. El firmware ejecuta las pruebas y transmite; el análisis está en el host:

```
tools/arm_console.py --record step.txt "cal step 2 5"      (--serial PORT in WiFi mode)
tools/cal_analyze.py step.txt                              (--expected DEG, --csv OUT)
```

`arm_console.py` y `cal_analyze.py` leen estas líneas, así que sus palabras son una frontera. `cal_analyze.py` imprime el análisis y las líneas `set` por aplicar; los valores se ingresan luego a mano y se guardan. Para `backlash` en J4 y J6 la holgura está en el enlace posterior a la junta, que el encoder del lado del motor no ve: `arm_console.py --record` pide cada medición del nivel del enlace y la escribe en la grabación como `cal ext ...`, y `cal_analyze.py` toma la diferencia entre los dos sentidos, repartida por igual alrededor de su punto medio o contra `--expected`.

## Compilar y grabar

Desde `projects/barc/firmware/central/`:

```bash
bash build.sh hw|mock|all       # build_hw/, build_mock/
bash flash.sh hw|mock [port]    # writes build_<variant>/flash_args with esptool
```

`build.sh` carga ESP-IDF desde `IDF_PATH` (por defecto `~/esp/esp-idf`) cuando `idf.py` no está en la ruta. Cada variante se compila en su propio directorio con su propio `sdkconfig`: `-DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.<variant>"`, y `set-target esp32p4` la primera vez. Exporta `IDF_COMPONENT_CHECK_NEW_VERSION=0`: las versiones de `esp_hosted` (2.12.7) y `esp_wifi_remote` (1.5.2) están fijadas en `main/idf_component.yml` y el árbol resuelto en `dependencies.lock.esp32p4`, que se mantiene en git. Tras la compilación ejecuta `../tools/check_arm_interfaces.sh` para confirmar que la biblioteca micro-ROS lleva `arm_interfaces` tal como está en el repositorio.

**La versión fijada del toolchain.** `../toolchains.env` contiene `IDF_VERSION` (v5.3.5). `CMakeLists.txt` lo lee y se detiene cuando ESP-IDF es otra versión; con `-DBARC_ALLOW_OTHER_TOOLCHAIN=ON` compila con una advertencia.

**micro-ROS.** `CMakeLists.txt` ejecuta dos scripts de `../tools/` en cada configuración, antes de que el componente compile `libmicroros`: `fetch_micro_ros.sh` descarga micro-ROS en los commits fijados en `micro_ros/sources.lock` (mediante `uros_pinned_clone.sh`) hacia `components/`, y `sync_arm_interfaces.sh` copia los mensajes de `arm_interfaces` a su compilación. La configuración corre de nuevo cuando cambia un archivo de mensaje, `sources.lock`, `colcon.meta` o uno de esos scripts. La primera compilación necesita la red y toma varios minutos. `components/` y `managed_components/` se descargan, código de terceros.

`flash.sh` no recompila. Entorno: `IDF_PATH` y `FLASH_BAUD` (por defecto 460800). El puerto por defecto es `/dev/ttyACM0`, el CH343. Solo un proceso puede tener el puerto, así que baja BARC primero (`scripts/stop.sh`). El script comprueba que la compilación existe, que el puerto existe y que nada lo tiene tomado; la placa se reinicia en el firmware nuevo. Graba la variante hw la primera vez con la alimentación de los motores apagada: [`first_flash.md`](first_flash.md).

## Pruebas del host

`projects/barc/firmware/test/CMakeLists.txt` compila, desde `central/main/`, estos archivos con gcc simple (`bash test/run.sh` desde `projects/barc/firmware/`), con `central/main` y `central/config` en la ruta de inclusión:

| Prueba | Compila |
|---|---|
| `test_player` | `player.c` (con el reloj propio de la prueba, `player_port_host.c`) |
| `test_drives` | `drives.c` |
| `test_step_follow` | `step_follow.c`, `arm_config.c` |
| `test_joint_unwrap` | `joint_unwrap.c`, `arm_config.c` |
| `test_central_checks` | `following.c`, `arm_checks.c`, `central_link.c`, `node_words.c`, `arm_config.c` |
| `test_arm_config` | `arm_config.c` |
| `test_console` | `console.c`, `arm_config.c` |
| `test_closed_loop` | `closed_loop.c`, `step_follow.c`, `arm_config.c` |
| `test_cal_profile` | `cal_profile.c` |

`tools/test_cal_analyze.py` prueba `cal_analyze.py` en la misma ejecución.

## Límites conocidos

- `on_knob` (`uros.c`), caso 3: en la variante `hw` el caso registra que la variante tiene el botón real y termina con `break`. Las líneas posteriores, que invertirían el paro físico simulado (`player_set_estop` con lo opuesto de `player_estop_pressed`) y registrarían "pressed" o "released", se compilan pero nunca corren allí. En la variante mock el `break` no se compila y corren.
- `config_store_drv_conn(joint)` (`config_store.c`) no revisa `joint`. Indexa el arreglo `drv_conn` de la configuración activa (6 entradas), así que un valor fuera de 0 a 5 lee la memoria junto al arreglo y devuelve lo que haya allí, sin error. Sus dos llamadores, `byte_of_mask` (`hw_enables.c`) e `init_channel` (`hw_stepper.c`), pasan índices de bucle de 0 a `ARM_JOINT_COUNT - 1`. `init_channel` revisa el conector que recibe de vuelta; `byte_of_mask` lo usa para indexar `EN_BIT` sin revisión.
- `config_store_boot` lee cualquier falla de `nvs_open` (no solo un espacio de nombres ausente) como "nada guardado". El resultado de la carga es entonces `ARM_CONFIG_NONE`, que no es una falla: la placa corre con los valores por defecto compilados de `arm_default.h` y no se rechaza armar. Una falla de `nvs_flash_init` es distinta: el resultado es un bloque malo, la placa usa los valores por defecto y rechaza armar hasta que se guarde uno.

## Mapa de archivos

`main/`:

| Archivo | Qué |
|---|---|
| `main.c` | `app_main`: el brazo o el reproductor, el cerrojo de la consola, la tarea `uros` |
| `CMakeLists.txt`, `Kconfig.projbuild`, `idf_component.yml` | las fuentes de cada variante, las opciones (`BARC_VARIANT`, `BARC_USB_BAUD`, `BARC_USB_WINDOW_MS`, `BARC_CONSOLE_BAUD`), los componentes WiFi fijados |
| `uros.c`, `uros.h` | la tarea de la sesión micro-ROS: entidades, el bucle, el reloj, la clave de cliente, `/joint_states`, `/estop_button`, `~/exec_status` |
| `uros_v2.c`, `uros_v2.h` | las demás entidades del contrato (información del firmware, falla, encoders, herramienta, consola, drivers, cero, modo de control) |
| `contract.h`, `contract_check.c` | las constantes del contrato como C simple, y la verificación del lado de la placa contra los encabezados generados |
| `player.c`, `player.h` | el anillo de trayectoria, la reproducción, los paros y el frenado de trayectoria (puro) |
| `player_port.h`, `player_port_esp.c`, `player_port_esp.h` | el reloj y el cerrojo del reproductor en la placa, y el temporizador de tick del mock |
| `drives.c`, `drives.h` | las máscaras de los drivers y las reglas de quién puede cambiarlas (puro) |
| `link.c`, `link.h`, `link_transports.h` | la elección del transporte al arrancar |
| `link_uart.c`, `link_udp.c`, `link_softap.c` | los dos transportes personalizados y el punto de acceso |
| `reset_listener.c` | el reinicio UDP |
| `console.c`, `console.h` | los comandos de la consola (puro) |
| `console_port.c`, `console_port.h` | la consola en la placa: el cerrojo, los ganchos, `ControlMode`, la vía de entrada serial |
| `arm_config.c`, `arm_config.h` | la configuración: valores por defecto, bloque de flash, claves (puro) |
| `config_store.c`, `config_store.h` | las tres copias y el bloque NVS |
| `arm_hw.c`, `arm_hw.h` | hw: la tarea de control, el CAN de entrada y salida, los juicios, la calibración, la API de la sesión |
| `arm_checks.c`, `arm_checks.h` | hw: la lista de verificación de armado (puro) |
| `following.c`, `following.h` | hw: el monitor de seguimiento (puro) |
| `step_follow.c`, `step_follow.h` | hw: de objetivos a velocidades de pasos, y el freno de emergencia (puro) |
| `closed_loop.c`, `closed_loop.h` | hw: el PID y la holgura (puro) |
| `cal_profile.c`, `cal_profile.h` | hw: los movimientos de las pruebas de calibración y `cal_parse` (puro) |
| `joint_unwrap.c`, `joint_unwrap.h` | hw: los ángulos de los encoders convertidos en cuentas continuas, las vueltas de J4 (puro) |
| `central_link.c`, `central_link.h` | hw: el lado de la central del enlace con el nodo (puro) |
| `node_words.c`, `node_words.h` | hw: los eventos del nodo en palabras (puro) |
| `hw_io.h` | hw: la interfaz de los drivers de la placa |
| `hw_enables.c` | hw: el 74HC595 en GPIO26, 22, 23; EN alto es deshabilitado, "todo deshabilitado" es 0x7E |
| `hw_stepper.c` | hw: un temporizador MCPWM por conector en modo de velocidad, pulsos de 10 us, como máximo 20000 pasos/s, 50 us de preparación de DIR, cada pulso contado en la ISR del comparador |
| `hw_stop_button.c` | hw: GPIO27 con el antirrebote |
| `hw_can.c` | hw: TWAI en GPIO20 (TX) y GPIO21 (RX) mediante un SN65HVD230, `CAN_BITRATE_KBPS`; recuperación de bus-off |
| `hw_store.c` | hw: las cuentas de encoder en NVS |

`config/`:

| Archivo | Qué |
|---|---|
| `arm_default.h` | los valores por defecto compilados de la configuración (C puro, también usado por las pruebas del host) |
| `network.defaults` | la red WiFi del brazo y la dirección del agente; `network.local` (no está en git) la reemplaza |

Junto a ellos: `micro_ros/colcon.meta` y `sources.lock` (las opciones de compilación de micro-ROS y los commits fijados), `sdkconfig.defaults`, `sdkconfig.hw`, `sdkconfig.mock`, `dependencies.lock.esp32p4`, `version.txt` (la versión del firmware, informada en `FirmwareInfo`), `build.sh`, `flash.sh`.
