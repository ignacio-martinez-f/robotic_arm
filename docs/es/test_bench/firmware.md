> English version: [../../en/test_bench/firmware.md](../../en/test_bench/firmware.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El firmware del banco de pruebas

Dos placas ejecutan firmware escrito y compilado en este repositorio, en
[`projects/test_bench/firmware/`](../../../projects/test_bench/firmware/):

| | Controlador de motor | Nodo de encoder |
|---|---|---|
| Carpeta | `motor_controller_esp32p4/` | `sensor_node_rp2040/` |
| Placa | ESP32-P4 | RP2040 |
| Cadena de herramientas | ESP-IDF (el `sdkconfig` versionado es de 5.3.5) | Pico SDK, C++ |
| Se comunica con | ROS 2 por micro-ROS (UDP, sobre WiFi); el nodo de encoder por CAN | El controlador de motor por CAN |
| Hace | Da los pasos del motor, cierra el lazo de posición con el encoder, expone las interfaces de ROS 2 | Lee el AS5600, cuenta vueltas, guarda el cero en flash |

Cómo encajan las dos con el PC está en [`index.md`](index.md). El lado ROS 2 de las
interfaces que se nombran aquí está en [`ros.md`](ros.md).

## El controlador de motor ESP32-P4

### Archivos

| Archivo | Qué es |
|---|---|
| `main/main.c` | `app_main`: pone todo en marcha e inicia las tareas |
| `main/motor.c`, `motor.h` | Generación de pasos, los dos modos de movimiento, los límites |
| `main/pid.c`, `pid.h` | El controlador PID |
| `main/pico_encoder.c`, `pico_encoder.h` | El enlace CAN con el nodo de encoder |
| `main/node_config.h` | La configuración de la junta en tiempo de compilación y los pines CAN |
| `main/uros.c`, `uros.h` | Las entidades micro-ROS y sus callbacks |
| `main/wifi.c`, `wifi.h` | El SoftAP |
| `main/wifi_reset_listener.c`, `.h` | El reinicio remoto por UDP |
| `main/Kconfig.projbuild` | Las opciones del SoftAP y del agente |
| `main/idf_component.yml`, `main/CMakeLists.txt`, `CMakeLists.txt` | La compilación |
| `sdkconfig.defaults`, `sdkconfig` | La configuración de ESP-IDF. `sdkconfig` es generado, está versionado, y lo edita `config/apply_config.sh` |

### Arranque y tareas

`app_main` ejecuta seis pasos y registra cada uno como `APP step N`:

1. `pico_encoder_init`: el driver TWAI (CAN) en GPIO 20 (TX) y GPIO 21 (RX),
   250 kbit/s.
2. `motor_init`: el pin DIR (GPIO 23) y el canal RMT en el pin STEP
   (GPIO 22).
3. La inversión de dirección y las ganancias del PID de la primera junta activa de
   `NODE_CONFIG`.
4. `wifi_init_ap`: el SoftAP. Si no arranca en 5 s, `app_main` registra
   "WiFi SoftAP failed" y retorna sin iniciar ninguna tarea, así que el motor no
   se mueve.
5. `wifi_reset_listener_start`.
6. Las tareas:

| Tarea | Núcleo | Pila | Hace |
|---|---|---|---|
| `MotorTask` (`motor_task`) | 1 | 4096 | El lazo de movimiento a 50 Hz |
| `URosTask` (`uros_task`) | 0 | 10000 | La sesión micro-ROS, la publicación, los callbacks |
| `PicoEncTask` (`pico_encoder_task`) | 0 | 4096 | Recibe las tramas del nodo de encoder |
| `ResetLis` | cualquiera | 4096 | Espera el paquete de reinicio |

Todas tienen prioridad 5. El watchdog de tareas de ESP-IDF está desactivado en
`sdkconfig.defaults`, porque la transmisión RMT bloquea el lazo brevemente.

La configuración de la junta está en `NODE_CONFIG` (`node_config.h`), en tiempo de
compilación: para J1, id de nodo 1, 200 pasos por vuelta, 8 micropasos, relación de engranaje 1.0,
`dir_invert` true, `encoder_dir_invert` false, y las ganancias Kp 0.15, Ki 0.02,
Kd 0.005. J2 a J6 están inactivas. Solo se usa la primera junta activa. Los
campos de la junta en el `config.yaml` del PC no se envían al firmware.

### Movimiento

`motor_task` se ejecuta cada `CTRL_TS_MS` (20 ms, 50 Hz). En cada ciclo calcula
cuántos pasos caben en el período a la velocidad actual
(`rpm / 60 x 1600 x 0.02`) y los envía como un bloque por el RMT con DMA.
El motor es un NEMA23 con un driver TB6600 a 1/8 de micropaso:
`STEPS_PER_REV` es 1600, y el nivel del pin DIR es la dirección XOR
`g_motor_dir_invert`. Cuando cambia la dirección, se omite un ciclo para que el
driver se estabilice.

**Límites.** `MAX_STEPS` es 800 pasos (más y menos 180 grados). Una meta de
posición más allá se limita. En modo velocidad el número de pasos de cada ciclo se recorta
al espacio que queda, y en el límite la velocidad se pone en 0 y la meta se fija en
el límite. `VEL_MAX_RPM` es 60; `cb_vel_target` limita la velocidad recibida a
ese valor y la trunca a un entero. Estos límites son los del firmware. Los límites de
`system_config` los aplica el PC (ver [`ros.md`](ros.md)).

**Modo velocidad** (`g_vel_target_rpm` no es 0). Una rampa trapezoidal de
`ACCEL_VEL_RPM_S` (460 RPM/s), que parte de `RPM_VEL_START` (10 RPM). Cuando el
comando vuelve a 0 el motor frena por la misma rampa, y por debajo de la mitad de la
velocidad inicial se detiene. En ese momento:

- si lo había pedido una meta de posición forzada (`g_home_requested`), la meta
  pasa a ser 0;
- de lo contrario, si el encoder es utilizable, la posición en lazo abierto toma la
  del encoder y, si está dentro de los límites, pasa a ser la meta, de modo que el lazo de
  posición empieza sin error;
- si el motor se detuvo más allá de un límite, la meta se queda en el límite y el lazo de
  posición lo devuelve.

Mientras está en este modo `g_motor_moving` vale 1, y una meta de posición no
forzada se rechaza.

**Modo posición** (`g_vel_target_rpm` es 0). Una máquina de estados
`DEADBAND -> SCURVE -> PID -> DEADBAND`:

| Estado | Hace |
|---|---|
| `POS_DEADBAND` | En reposo. Sale cuando el error es mayor que `DEADBAND_EXIT` (6 pasos). Si el PID puede funcionar (encoder utilizable, Kp distinto de 0) y el error no es mayor que unos 33 pasos (la distancia de frenado desde `SCURVE_HANDOVER`), pasa directo al PID; de lo contrario, a la curva S |
| `POS_SCURVE` | Acelera a `ACCEL_RPM_S` (120 RPM/s) desde `RPM_START` (10 RPM) hasta `RPM_MAX_POS` (60 RPM), y frena cuando la distancia restante iguala la distancia de frenado. Cuando ha subido por encima de `SCURVE_HANDOVER` (20 RPM) y ha vuelto a bajar hasta él, cede el control al PID (o a la banda muerta si no hay PID) |
| `POS_PID` | La corrección final, a no menos de 10 RPM, hasta que el error es como máximo `DEADBAND_STEPS` (2 pasos) |

El error es la meta menos la posición del encoder cuando el encoder es utilizable,
y menos el conteo en lazo abierto (`g_current_steps`) cuando no lo es. El PID se usa
solo cuando el encoder es utilizable y Kp no es 0. Un cambio de meta reinicia
la máquina de estados. El bloque de cada ciclo nunca pasa de la meta.

**PID** (`pid.c`). Un PID discreto. La entrada es el error en pasos, la salida
es una velocidad con signo en RPM, saturada en `VEL_MAX_RPM`. La integral se acumula como
`error x dt`, y solo mientras la salida no está saturada (anti-windup
condicional). Kp está en RPM por paso, Ki en RPM por paso-segundo, Kd en RPM-segundos
por paso. `pid_reset` borra la integral y el error previo; se ejecuta cuando
cambia el modo, cuando cambia la meta, y en la banda muerta.

**ESTOP.** Mientras `g_estop` vale 1, cada ciclo pone la velocidad en 0, reinicia
los estados de movimiento y el PID, fija la meta en la posición actual y borra
`g_motor_moving` y `g_home_requested`, y no envía pasos. Al liberarlo
el error es 0, así que el motor no reanuda el movimiento anterior.

**Una meta forzada.** `/esp32/set_position_target` con `force` en true pone
`g_vel_target_rpm` en 0, activa `g_home_requested` y guarda la meta. Si el
motor funcionaba en modo velocidad, primero frena, y cuando se detiene la
meta pasa a ser 0 (ver arriba). Si el motor ya estaba en reposo, el indicador se borra
en el siguiente ciclo y la meta se conserva.

### El enlace del encoder (`pico_encoder.c`)

El controlador escucha en el bus CAN con el controlador TWAI y un
transceptor (el código nombra un SN65HVD230). Acepta toda trama, descarta las
que él mismo envió (id de nodo 0), y conserva solo las del id de nodo de la junta
activa. Los formatos de las tramas están en la sección del nodo de encoder más abajo.

- **Conexión.** La primera trama válida marca el nodo como conectado
  (`g_encoder_connected`). Entonces el controlador envía la configuración del motor
  (`MSG_CFG_MOTOR` con 200 pasos y 8 micropasos, dirección 0; toda corrección
  de dirección se hace en el controlador), la relación de engranaje (`MSG_CFG_GEAR`), y pide
  el estado y la calibración. La primera trama de posición tras una
  conexión se adopta como posición en lazo abierto y como meta.
- **Pérdida.** Sin ninguna trama durante `CONN_TIMEOUT_MS` (500 ms) se marca como desconectado.
  `pico_encoder_usable()` es true solo cuando el nodo está conectado y el imán
  es válido; todo lo que cierra el lazo consulta eso, así que el lazo nunca se
  cierra sobre una lectura vencida.
- **Imán.** Una trama de posición marca el imán como válido. Una trama de estado lo marca
  como "detectado y no demasiado débil". `EVT_MAG_LOST` y `EVT_MAG_OK` lo ponen en 0 y 1
  y piden un estado nuevo.
- **Cero.** `EVT_ZERO_BTN` y `EVT_ZERO_SER` ponen en 0 la posición en lazo abierto, la
  meta y la posición del encoder. `/esp32/zero_encoder` activa
  `g_zeroing_pending`, difunde `MSG_CMD_ZERO`, y las tramas de posición se ignoran
  hasta que llega `EVT_ZERO_SER` o pasa 1 s.
- **Errores de bus.** Ante un bus-off de TWAI la tarea inicia la recuperación, y reinicia
  el driver una vez que se ha detenido.

### micro-ROS (`uros.c`)

La sesión es XRCE-DDS sobre UDP hacia el agente en `CONFIG_UROS_AGENT_IP` y
`CONFIG_UROS_AGENT_PORT`. El nodo es `esp32_nema_node`, sin espacio de nombres. Tiene
siete manejadores en el ejecutor.

| Entidad | Nombre | Tipo | Notas |
|---|---|---|---|
| Suscripción | `cmd_vel_target` | `std_msgs/Float32` | RPM con signo, limitadas a más y menos 60 |
| Suscripción | `esp32/link_ping_req` | `std_msgs/UInt32` | Se responde de inmediato en `esp32/link_ping_resp` |
| Publicador | `joint_states` | `sensor_msgs/JointState` | 25 Hz; junta `nema_joint`, marco `base_link`, posición del encoder (o del conteo en lazo abierto) como `steps x 2 pi / 1600`; la marca de tiempo cuenta desde el arranque |
| Publicador | `control_status` | `nema_bench_interfaces/ControlStatus` | Transient local, profundidad 1; se envía cuando cambia un valor o lo pide un refresco |
| Publicador | `esp32/link_ping_resp` | `std_msgs/UInt32` | |
| Servicio | `esp32/refresh_status` | `std_srvs/Empty` | Pide un estado nuevo al nodo de encoder y fuerza un `control_status` |
| Servicio | `esp32/zero_encoder` | `std_srvs/Trigger` | El cero (arriba) |
| Servicio | `esp32/set_estop` | `std_srvs/SetBool` | `true` activa `g_estop`, pone la velocidad en 0 y borra la petición de home; `false` borra `g_estop` |
| Servicio | `esp32/set_position_target` | `Esp32SetPositionTarget` | De radianes a pasos, limitado (`ok_clamped`); sin `force`, `rejected_velocity_mode` mientras `g_motor_moving` vale 1 |
| Servicio | `esp32/soft_reset` | `std_srvs/Trigger` | Responde, y luego reinicia el chip 500 ms después |

El espacio 0 de `control_status` lleva `encoder_connected`, `agc`, `mag`, `mag_flags`,
`raw_zero`, `calib_source` y, en el bit 0 de `fault_flags`, "conectado con un
imán inutilizable". La alarma, el paro de emergencia físico, la inclinación y los campos de herramienta
son marcadores de posición fijos (false y 0).

**Recuperación de la sesión.** `uros_task` crea las entidades, espera 500 ms, y hace ping
al agente (3 intentos, 500 ms cada uno); si no responde, destruye las
entidades y vuelve a intentar. En el lazo de publicación, cinco fallos de publicación seguidos
provocan un ping al agente: si no hay respuesta se reconstruye la sesión; si hay respuesta se cuenta un
"ciclo vencido", y el tercero también la reconstruye (el agente o los nodos de ROS 2
se reiniciaron y dejaron huérfana la sesión del cliente). Nada de esta tarea cambia
los comandos del motor: tras perder la sesión el último comando de velocidad sigue vigente
hasta que un nuevo comando, `set_estop`, un límite o un reinicio lo cambie.

`uros_init_transport` no tiene quien la llame; el socket se abre cuando se crea
la sesión.

### WiFi (`wifi.c`)

El P4 es el punto de acceso. La radio WiFi es un chip aparte al que se accede mediante
esp-hosted sobre SDIO (`esp_hosted` y `esp_wifi_remote` en
`idf_component.yml`). El SoftAP usa el SSID, la contraseña y el canal de
`CONFIG_ESP_WIFI_*` (WPA2-PSK, o una red abierta cuando la contraseña está vacía),
hasta 4 estaciones, sin ahorro de energía. La dirección del P4 es 192.168.4.1, y su servidor
DHCP asigna desde .2; el PC toma .2 o una dirección fija que coincida con
`CONFIG_UROS_AGENT_IP`. Las opciones y sus valores por defecto están en
`main/Kconfig.projbuild`; `config/apply_config.sh` las mantiene en sincronía con
`config/network.env` (ver [`../../../projects/test_bench/config/README.md`](../../../projects/test_bench/config/README.md)).

### El escucha de reinicio (`wifi_reset_listener.c`)

Una tarea que enlaza el puerto UDP 9999 (`RESET_LISTENER_PORT`) y reinicia el chip
(`esp_restart`) 200 ms después de un datagrama que empiece con `RESET_NEMA_P4`. No
depende de micro-ROS, así que funciona mientras la sesión está atascada, siempre que el WiFi
esté activo. `scripts/reset_p4.sh wifi` lo envía; el watchdog llama a ese script.

### Compilar y grabar

La compilación necesita el componente micro-ROS, que es de terceros y se mantiene
fuera del repositorio: `main/CMakeLists.txt` requiere
`micro_ros_espidf_component`, y el firmware lo busca en
`components/micro_ros_espidf_component`. Esa ruta es un enlace hecho por
`scripts/bootstrap.sh` hacia `<umbrella>/robotic_arm_external/test_bench/esp_components/`
(git la ignora). Sin el componente la compilación falla. Prepáralo como
indica [`dependencies.md`](../../../projects/test_bench/dependencies.md), y compila
también los mensajes de `nema_bench_interfaces` dentro del componente, ya que `uros.c`
los incluye.

```bash
source ~/esp/esp-idf/export.sh
cd projects/test_bench/firmware/motor_controller_esp32p4
idf.py build
idf.py -p <port> flash monitor
```

La primera compilación descarga `esp_wifi_remote` y `esp_hosted` en
`managed_components/`. Tras cambiar `config/network.env`, ejecuta
`config/apply_config.sh` antes de compilar.

## El nodo de encoder RP2040

### Archivos

| Archivo | Qué es |
|---|---|
| `main.cpp` | El lazo: lee el ángulo, cuenta vueltas, envía la posición, revisa el imán, atiende el botón de cero |
| `config.h` | Los pines, los tiempos, los ids y códigos CAN |
| `as5600.h`, `as5600.cpp` | El AS5600 por I2C |
| `can_protocol.h`, `can_protocol.cpp` | Las tramas CAN, enviadas y recibidas, y la recuperación del MCP2515 |
| `storage.h`, `storage.cpp` | El registro en flash y la configuración mecánica |
| `mcp2515_lib/` | El driver del MCP2515 (un port a Pico SDK de `arduino-mcp2515`), MIT, con su `LICENSE` |
| `pico_sdk_import.cmake`, `CMakeLists.txt`, `setup_toolchain.sh` | La compilación |

### Hardware

| Pieza | Pines |
|---|---|
| AS5600, dirección 0x36 | I2C0, SDA GP4, SCL GP5, 400 kHz, con un tiempo límite de 2 ms en cada transferencia |
| MCP2515 | SPI1 a 1 MHz: SCK GP10, MOSI GP11, MISO GP12, CS GP13; INT GP14 está configurado pero no se usa (el búfer de recepción se consulta por sondeo); 250 kbit/s, ajustado para un cristal de 8 MHz |
| Botón de cero | GP22, a tierra, pull-up interno |
| LED | El LED de la placa |

El transceptor CAN (el código nombra un SN65HVD230) conecta el MCP2515 al
bus.

### El lazo

El lazo se ejecuta cada `PERIOD_US` (6897 us, unos 145 Hz). Cada pasada:

1. Lee las tramas del controlador (`can_poll_rx`).
2. Si el controlador envió `MSG_CMD_ZERO`, toma el ángulo actual como cero,
   lo guarda en flash con la fuente `ser`, y envía `EVT_ZERO_SER` y
   `MSG_CALIB`.
3. Lee el ángulo de 12 bits y suma la diferencia envuelta respecto a la última lectura
   a un conteo acumulado (solo mientras el imán es válido), de modo que el conteo sigue las
   vueltas. La posición en pasos es `count x steps_per_rev / 4096`, redondeada, negada
   si la dirección está invertida. `steps_per_rev` es 1600 hasta que el controlador o
   la flash dan otro valor.
4. Con un imán válido, envía `MSG_POS`. Sin él no envía posición, pero sí un
   `MSG_STATUS` cada 30 pasadas (unos 0.2 s), de modo que el controlador sigue viendo el
   nodo en línea con una falla. El LED muestra dos parpadeos cortos y una pausa.
5. Cada 145 pasadas (unos 1 s) lee el estado del imán. Tres lecturas malas seguidas
   (imán no detectado, o demasiado débil) envían `EVT_MAG_LOST` y activan la alerta;
   dos buenas seguidas la borran, reajustan la referencia del ángulo para que la posición no
   salte, y envían `EVT_MAG_OK` y un estado.
6. Ejecuta la recuperación del CAN (`can_recovery_tick`, como máximo una vez por segundo).
7. Una sola vez, en la pasada 300 (unos 2 s después del arranque), envía el estado de nuevo, porque el
   primero se lee antes de que el sensor se estabilice.
8. Si el botón se mantiene pulsado `BTN_HOLD_MS` (5000 ms), toma el ángulo actual como
   cero, lo guarda con la fuente `btn`, envía `EVT_ZERO_BTN` y `MSG_CALIB`,
   y hace parpadear el LED 5 veces.

Al arrancar envía un `MSG_STATUS` y un `MSG_CALIB` antes del lazo. Si la
flash contiene un registro válido, la primera posición es el ángulo relativo al
cero guardado, envuelto a más o menos media vuelta; de lo contrario el cero es el
ángulo de ese momento, y no se escribe nada.

El MCP2515 se reinicia cuando el contador de errores de transmisión supera 100, cuando el indicador
de bus-off está activo, o tras 4 envíos fallidos seguidos; los indicadores de
desbordamiento de recepción se borran.

### Protocolo CAN

Tramas estándar de 11 bits a 250 kbit/s, siempre con 4 bytes de datos. El id es
`(node << 7) | message`, donde `node` es el emisor: 0 para el controlador (el
ESP32-P4), 1 para esta junta (`NODE_ID`). El conjunto de tramas es el propio del banco; el
protocolo del brazo en [`can_protocol.md`](../firmware/can_protocol.md) es uno
distinto.

Del nodo de encoder al controlador (nodo 1):

| Id | Mensaje | Datos |
|---|---|---|
| 0x090 | `MSG_POS` (0x10) | pasos int32, little-endian |
| 0x091 | `MSG_EVENT` (0x11) | el byte 0 es el código, el resto 0: `EVT_ZERO_BTN` 0x01, `EVT_ZERO_SER` 0x02, `EVT_MAG_LOST` 0x03, `EVT_MAG_OK` 0x04 |
| 0x092 | `MSG_STATUS` (0x12) | indicadores (bit 2 imán detectado, bit 1 demasiado fuerte, bit 0 demasiado débil), AGC, byte alto de la magnitud, byte bajo de la magnitud |
| 0x093 | `MSG_CALIB` (0x13) | byte bajo del cero crudo, byte alto del cero crudo, fuente (0 botón, 1 serial, 0xFF ninguna), 0 |

Del controlador al nodo de encoder (nodo 0):

| Id | Mensaje | Datos |
|---|---|---|
| 0x021 | `MSG_CFG_MOTOR` (0x21) | pasos por vuelta del motor (alto, bajo), micropasos, inversión de dirección. Se aplica solo si ambos números son mayores que 0 |
| 0x022 | `MSG_CFG_GEAR` (0x22) | relación de engranaje, float32 little-endian. Se aplica si es mayor que 0: multiplica los pasos por vuelta y escribe el registro en flash |
| 0x030 | `MSG_CMD_ZERO` (0x30) | no usa ninguno. Fija el cero |
| 0x040 | `MSG_REQ_STATUS` (0x40) | no usa ninguno. El nodo lee el estado y envía `MSG_STATUS` |
| 0x041 | `MSG_REQ_CALIB` (0x41) | no usa ninguno. El nodo envía `MSG_CALIB` |

El nodo de encoder ignora cualquier trama cuyo emisor no sea 0.

### El registro en flash

Un registro en el último sector de la flash (`PICO_FLASH_SIZE_BYTES -
FLASH_SECTOR_SIZE`), borrado y reescrito completo (`storage_save`). Campos:
la palabra mágica `0xA55601CA`, el cero crudo (16 bits), su fuente, los pasos por
vuelta de la junta (32 bits) y el indicador de inversión de dirección. Un sector sin la
palabra mágica cuenta como no calibrado: `MSG_CALIB` entonces informa cero 0 y fuente
`0xFF`. La configuración mecánica (pasos por vuelta, dirección) se
restaura desde el mismo registro al arrancar.

### Compilar y grabar

```bash
bash projects/test_bench/firmware/sensor_node_rp2040/setup_toolchain.sh   # once
cd projects/test_bench/firmware/sensor_node_rp2040
mkdir -p build && cd build && cmake .. && make
```

`setup_toolchain.sh` instala el compilador y el Pico SDK y fija
`PICO_SDK_PATH` (ver [`dependencies.md`](../../../projects/test_bench/dependencies.md)).
La compilación produce `sensor_node.uf2` (`pico_add_extra_outputs`). Cópialo a la
placa mientras está en su modo de arranque USB. El stdio por USB está habilitado en `CMakeLists.txt`
para el truco de regrabación a 1200 baudios, y la UART no se usa; el firmware no imprime
nada.

## Límites conocidos

- `cb_srv_set_pos` (`uros.c`) con `motor.c`: una petición con `force` activo guarda
  la meta, pone en cero `g_vel_target_rpm` y activa `g_home_requested`. Si el motor
  todavía está frenando desde el modo velocidad, la rama de detención de la tarea de control en
  `motor.c` ve `g_home_requested` y escribe la meta 0 sobre la que acaba de
  guardarse. Una meta distinta de cero enviada en esa ventana nunca se alcanza, y
  la meta de `MoveToPosition` termina con `timeout`.
- El firmware no tiene tiempo límite de comandos. `g_vel_target_rpm` conserva el último
  `/cmd_vel_target` hasta que otro comando, `set_estop`, un límite de posición o un
  reinicio lo cambie, así que tras perder la sesión el motor mantiene la última velocidad.
