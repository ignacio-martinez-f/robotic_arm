> English version: [../../en/test_bench/index.md](../../en/test_bench/index.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El banco de pruebas

El banco de pruebas es un motor paso a paso NEMA23 de un solo eje que se controla desde ROS 2
a través de un microcontrolador, con un encoder magnético absoluto que cierra el lazo. Es
una versión pequeña de la cadena de control del brazo, usada para probar esa cadena
por separado: ROS 2, micro-ROS, un controlador de motor, un bus CAN y un nodo de encoder. Es
independiente, en
[`projects/test_bench/`](../../../projects/test_bench/), y no necesita el resto
del repositorio.

El manual tiene tres páginas:

- esta página: el hardware, cómo se comunican las piezas, la configuración, cómo ejecutarlo
  y las reglas de seguridad;
- [`ros.md`](ros.md): el espacio de trabajo de ROS 2, nodo por nodo, y las interfaces;
- [`firmware.md`](firmware.md): el controlador de motor ESP32-P4 y el nodo de
  encoder RP2040.

La guía breve del propio banco, con la lista de carpetas, es el
[`README.md`](../../../projects/test_bench/README.md) del proyecto, y lo que hay que
instalar está en [`dependencies.md`](../../../projects/test_bench/dependencies.md).

## Hardware

| Pieza | Qué es | Conexión |
|---|---|---|
| Placa ESP32-P4 | El controlador de motor. Ejecuta el firmware de `motor_controller_esp32p4/`. Tiene un chip de radio WiFi aparte, al que se accede por SDIO | STEP en GPIO 22, DIR en GPIO 23; CAN TX en GPIO 20, RX en GPIO 21 |
| Motor NEMA23 y driver TB6600 | El motor, a 1/8 de micropaso: 200 x 8 = 1600 pasos por vuelta | STEP y DIR desde el ESP32-P4 |
| Placa RP2040 | El nodo de encoder. Ejecuta `sensor_node_rp2040/` | I2C0 al AS5600; SPI1 al MCP2515 |
| AS5600 | Un encoder magnético absoluto de 12 bits (dirección 0x36), leído por I2C | SDA GP4, SCL GP5 |
| MCP2515 y un transceptor CAN | La interfaz CAN del RP2040 | SCK GP10, MOSI GP11, MISO GP12, CS GP13 |
| Botón de cero | En el RP2040, a tierra | GP22 |
| Mando | Un mando tipo Xbox leído por el `joy_node` de ROS 2. El mando del proyecto es Bluetooth, y su mapeo es el perfil `xbox_arthos` | El PC |
| PC | Ubuntu con ROS 2 Jazzy, una pantalla y WiFi | |

El ESP32-P4 usa su propio controlador CAN (TWAI) con un transceptor; el MCP2515
está del lado del RP2040. Los pines, los ajustes eléctricos y el comportamiento del nodo
están en [`firmware.md`](firmware.md).

## Cómo se comunican las piezas

```
 gamepad --USB/BT--> PC (ROS 2 Jazzy) ---- WiFi (the P4's SoftAP) ----> ESP32-P4
                     joy_node                  UDP, micro-ROS agent       motor_task
                     input_router              (XRCE-DDS, port 8888)      uros_task
                     motion_controller                                    PicoEncTask
                     system_watchdog                                          |
                     system_config                                  CAN, 250 kbit/s
                     nema_gui + RViz2 (in Xephyr)                             |
                                                                          RP2040 + AS5600
```

- **PC a ESP32-P4: micro-ROS.** El ESP32-P4 ejecuta un cliente micro-ROS que habla
  con el agente micro-ROS del PC. El ESP32-P4 es un punto de acceso WiFi
  (SoftAP); el PC se une a él, el P4 está en 192.168.4.1 y el PC toma
  192.168.4.2 por defecto. El firmware de este repositorio abre solo una sesión
  UDP (`rmw_uros_options_set_udp_address` en `uros.c`). El lanzador ofrece además
  dos opciones seriales, para firmware compilado con un transporte serial (ver
  "Arranque y ejecución").
- **ESP32-P4 a RP2040: CAN.** 250 kbit/s, con el conjunto de tramas del protocolo
  propio del banco (ids 0x090 a 0x093 desde el nodo de encoder, 0x021 a 0x041 desde la
  central). El nodo de encoder envía la posición en pasos; la central envía
  su configuración y sus peticiones. Las tramas están en
  [`firmware.md`](firmware.md).
- **Camino de reinicio.** El ESP32-P4 también escucha en el puerto UDP 9999 un paquete
  de reinicio, independiente de micro-ROS, y `scripts/reset_p4.sh` también puede reiniciarlo
  conmutando DTR y RTS en su puerto serial USB.

El lado del PC son seis nodos y el archivo de lanzamiento; en [`ros.md`](ros.md) se ve qué
tópico va a dónde.

## Configuración

Existen dos tipos de configuración: las rutas y la red del banco, que se fijan
antes de una ejecución, y la configuración en tiempo de ejecución, que los nodos leen y escriben
mientras corren.

### Rutas y red: `config/`

| Archivo | Contiene |
|---|---|
| `config/paths.env` | La raíz del repositorio, el almacén de ejecución (`NEMA_RUNTIME_DIR`), el espacio de trabajo del agente micro-ROS (`MICROROS_WS`, por defecto `~/microros_ws`) y el script de reinicio (`RESET_SCRIPT`) |
| `config/network.env` | El SSID, la contraseña, el canal y la dirección del SoftAP, la dirección y el puerto del agente, y los valores del paquete de reinicio |
| `config/apply_config.sh` | Escribe los valores de red en la configuración de compilación del firmware |
| `config/config.example.yaml` | Una referencia del esquema de ejecución (ningún programa la lee) |

El SoftAP y la dirección del agente son ajustes de tiempo de compilación del firmware, así que
después de editar `network.env` se ejecuta `apply_config.sh` y se vuelve a compilar el firmware.
El procedimiento está en
[`config/README.md`](../../../projects/test_bench/config/README.md).

### El almacén de ejecución y `config.yaml`

`system_config` guarda la configuración de ejecución en `<config_dir>/config.yaml`.
El lanzador fija `config_dir` en `NEMA_RUNTIME_DIR`, que es
`<umbrella>/robotic_arm_external/test_bench/runtime`, fuera del repositorio;
sin el lanzador la carpeta es `~/.nema_bench`. El archivo se crea a partir de los
valores por defecto incorporados del nodo en la primera ejecución, y se lee cuando el nodo arranca. Para
cambiarlo mientras el banco funciona, llama a `/system_config/set`; para cambiarlo a mano,
edita el archivo y reinicia. Un archivo con el formato antiguo (una clave `node_configs` o
`motion_tuning`) se migra, y se conserva una copia como `config.yaml.bak`.

Unidades: los ángulos se guardan en grados (`*_deg`); los nodos convierten a radianes cuando
los leen.

| Categoría y clave | Por defecto | Quién la lee |
|---|---|---|
| `joints.J1.limit_neg_deg`, `limit_pos_deg` | -180.0, 180.0 | `motion_controller`: límites para movimientos e incrementos |
| `joints.J1.goal_tolerance_deg` | 1.15 | `motion_controller`: un movimiento termina cuando el error es menor que ella |
| `joints.J1.goal_timeout_s` | 15.0 | `motion_controller`: un movimiento que no ha llegado en este tiempo termina con `timeout` |
| `joints.J1.encoder_alive_timeout_s` | 2.0 | Lo lee `motion_controller`; ningún código lo usa |
| `joints.J1.node_id`, `active`, `steps_base`, `microsteps`, `gear_ratio`, `dir_invert`, `pid` | 1, true, 200, 8, 1.0, false, `{kp: 0, ki: 0, kd: 0}` | Solo se guardan. El firmware los toma de `node_config.h` |
| `tools.active`, `tools.profiles` | null, `{}` | Se validan y se guardan; ningún nodo los lee |
| `calibration.J1` a `J6`, `TOOL` | `raw_zero` 0, `source` `none`, `timestamp` vacío | Los escribe `motion_controller` para `J1` cuando cambia el cero del encoder; una copia de lo que el nodo de encoder guarda en flash |
| `system_tuning.feedback_period_s` | 0.1 | `motion_controller`: el período de la retroalimentación de un movimiento |
| `system_tuning.state_pub_period_s` | 0.05 | `motion_controller`: el período de `/controller_state`, se lee al arrancar |
| `feature_flags.debug_usb`, `motion_log_verbose` | false, false | Solo se guardan |
| `ui.language` | `en` | `nema_gui`, `motion_controller`, `system_watchdog`: `en` o `es`, se lee al arrancar |

`system_config` valida lo que recibe: los límites deben cumplir
`limit_neg_deg <= 0 <= limit_pos_deg`, la tolerancia debe ser 0 o más, los
tiempos de espera y los períodos mayores que 0, y el idioma `en` o `es`. Un `set` reemplaza
todo el valor de la clave. Los límites y los parámetros ajustables que `motion_controller` sigue
en vivo se aplican al siguiente movimiento, no a uno en curso.

Para cambiar la interfaz a español, y luego reiniciar el banco:

```bash
ros2 service call /system_config/set nema_bench_interfaces/srv/SetConfig \
  "{category: ui, key: language, value_json: '\"es\"', persist: true}"
```

## Arranque y ejecución

### Una vez

1. Instala lo que indica [`dependencies.md`](../../../projects/test_bench/dependencies.md),
   y ejecuta `scripts/bootstrap.sh`.
2. Ajusta `config/paths.env` y `config/network.env`, y ejecuta
   `config/apply_config.sh`.
3. Compila y graba los dos firmware ([`firmware.md`](firmware.md)).
4. Compila el espacio de trabajo: `cd projects/test_bench/ros2_ws && colcon build`.

### Cada vez

Ejecuta `projects/test_bench/scripts/launch_nema_bench.sh`
(`scripts/desktop/install.sh` pone un ícono de escritorio para él en `~/Desktop`). Con el
ESP32-P4 encendido, y el PC unido a su SoftAP en la dirección de
`network.env`:

1. Carga `config/paths.env` y `config/network.env`, y carga el entorno de ROS 2
   Jazzy y del espacio de trabajo del agente.
2. Pregunta por el transporte:

   | Opción | Agente | Valor del transporte |
   |---|---|---|
   | 1 | `serial` en `/dev/ttyUSB0` a 921600 | `usb` |
   | 2 | `udp4` en el puerto del agente (8888) | `wifi` |
   | 3 | `serial` en `/dev/ttyACM1` a 115200, tras `stty -hupcl` en el puerto | `usb` |

   El firmware de este repositorio habla solo UDP, así que la opción 2 es la que
   le corresponde. El valor del transporte va a `system_watchdog` y le indica a
   `reset_p4.sh` cómo reiniciar la placa.
3. Detiene cualquier agente anterior (`pkill`), inicia el nuevo en segundo plano,
   comprueba que el espacio de trabajo esté compilado, y ejecuta
   `ros2 launch nema_bench nema_twin.launch.py` con el transporte, el script de
   reinicio y la carpeta de ejecución.
4. Cuando el lanzamiento termina, lo que ocurre al cerrar el panel, detiene el
   agente.

El lanzador no reinicia el firmware al arrancar. El ESP32-P4 arma su sesión
micro-ROS por sí mismo cuando aparece el agente, y el watchdog usa el reinicio
solo como último recurso.

Ejecutar `ros2 launch nema_bench nema_twin.launch.py` directamente sirve para
depurar, pero no inicia el agente, deja desactivado el reinicio automático
(sin script de reinicio) y usa `~/.nema_bench` para la configuración.

### El agente y las herramientas de reinicio

| Script | Qué hace |
|---|---|
| `scripts/launch_agent.sh` | Pide las mismas tres opciones y ejecuta el agente en primer plano |
| `scripts/start_agent_bg.sh [verbosity]` | Inicia un agente `udp4` en segundo plano, con `-v` igual al argumento (4 por defecto). El registro es `/tmp/agent.log` y el id del proceso `/tmp/agent.pid` |
| `scripts/reset_p4.sh usb\|wifi\|both` | Reinicia el ESP32-P4. `usb` conmuta DTR y RTS en `/dev/ttyACM0`, `ACM1` o `ttyUSB0` (el primero que exista, requiere pyserial). `wifi` envía 5 paquetes de la cadena mágica, con 100 ms de separación, a cada dirección de `P4_IPS`. Luego espera `BOOT_WAIT` (5 s). El entorno puede sobrescribir `P4_IPS`, `P4_UDP_PORT`, `MAGIC`, `BOOT_WAIT` y `WIFI_RETRIES`; el lanzador exporta los tres primeros desde `network.env` |

`reset_p4.sh` se ejecuta en dos casos: el `system_watchdog` lo inicia cuando el enlace
lleva caído más de 10 s (ver "Seguridad"), y se puede ejecutar a mano.

### El panel

El lanzamiento abre una pantalla X anidada (Xephyr, 1920 x 1080) con el panel a la
izquierda (420 píxeles de ancho) y RViz2, con el gemelo del motor, a la derecha.
`xephyr_resize` los mantiene en mosaico cuando se cambia el tamaño de la ventana.

| Área | Contenido |
|---|---|
| Seguridad | Un banner (operativo, en pausa o ESTOP activo), los botones ESTOP y PLAY |
| Estado | El ping del enlace con la placa (un punto que cambia de color a 50, 200 y 500 ms, y muestra el enlace como caído ante un ping perdido), el mando, el motor, el encoder y su imán, el modo del controlador, y una barra de progreso del movimiento en curso |
| Mando | El perfil activo, el valor del stick y su zona de velocidad, la cruceta, y el comando de velocidad |
| Motor | La posición, la meta, el error, y una barra de posición |
| Control manual | Un deslizador (un movimiento comienza al soltarlo), un campo de ángulo con un botón "Go", HOME, ZERO, STATUS, y botones CCW y CW (15 grados; mantener para repetir) |
| Registro | Las líneas para el operador de `/ui/event_log` |

### El mando

Con el perfil por defecto (`xbox_arthos`):

| Control | Hace |
|---|---|
| Stick, horizontal (eje 0) | Velocidad, por zonas: 10, 20, 35, 45, 53 y 60 RPM, con una zona muerta de 0.30 |
| Cruceta, horizontal | Un paso de 15 grados, repetido mientras se mantiene |
| Botón 1 (B) | ESTOP activado y desactivado |
| Botón 11 (Start) | PLAY y pausa |
| Botón 15 (Guide) | HOME: mover a 0 |
| Botón 4 (Y) | ZERO |
| Botón 0 (A) | STATUS: una línea en el registro |

El stick debe estar una vez en su zona muerta antes de que envíe velocidad, al arrancar y
después de perder el mando o de un HOME.

## Seguridad

Las reglas siguientes son lo que hace el código. Están escritas contra
`safety.py`, `jog.py`, `move_action.py`, `config_client.py` y
`firmware_link.py` de `motion_controller`, `system_watchdog_node.py`,
`input_router_node.py` y los `motor.c` y `uros.c` del firmware.

### ESTOP

El ESTOP es un cerrojo que se mantiene en dos lugares: el `motion_controller` y el
firmware.

- **Al activarlo** (el botón, la B del mando, o `ESTOP_ENGAGE` o
  `ESTOP_TOGGLE` en `/ui/intent/safety`): el controlador entra en el estado `estop`,
  llama a `/esp32/set_estop(true)`, publica velocidad 0 en `/cmd_vel_target` y
  aborta el movimiento en curso. En el firmware, se activa `g_estop` y se borran el comando
  de velocidad y la petición de home. Desde el siguiente ciclo de 20 ms `motor_task`
  no envía pasos, y en cada ciclo fija la meta en la posición actual.
- **Mientras está activo**: las intenciones de velocidad se ignoran; los movimientos, incrementos, PLAY y
  ZERO se rechazan. Solo sirve liberarlo.
- **Al liberarlo** siempre pasa a `paused`, nunca directamente a `operational`, y
  llama a `/esp32/set_estop(false)`. Como la meta del firmware se mantuvo en la
  posición actual, el motor se queda donde está. Reanudar queda a cargo del operador.
- **Límites del cerrojo.** La llamada a `/esp32/set_estop` no se espera: si
  el servicio no está listo, el controlador registra una advertencia y no se avisa
  al firmware. El cerrojo vive en la memoria del controlador, que arranca en
  `operational`; el indicador del firmware se borra con `set_estop(false)` o con un
  reinicio de la placa.

### PAUSE

`PLAY_TOGGLE` desde `operational` guarda la meta actual, entra en `paused`,
aborta el movimiento, publica velocidad 0 y le dice al firmware que mantenga la posición
actual. En `paused`, la cruceta del mando y los botones CW y CCW del panel
no actúan. Un comando de velocidad, un movimiento o un incremento sale de `paused` hacia
`operational` de inmediato. PLAY desde `paused` vuelve a `operational`, y mueve
a la meta guardada si el motor está a más de 0.01 rad de ella.

### Límites

Se aplican tres capas, y la más estrecha gana para un comando dado:

1. **Configuración** (`joints.J1.limit_neg_deg` y `limit_pos_deg`, por defecto más
   y menos 180 grados). `motion_controller` limita la meta de cada movimiento
   e incremento a ellos, y rechaza un incremento que apunta lejos de un límite
   que el motor ya ha sobrepasado. No se aplican al flujo de velocidad.
2. **El rango del firmware**, más y menos 800 pasos (más y menos 180
   grados), fijo en `motor.h` (`MAX_STEPS`). Las metas de posición se limitan a
   él. En modo velocidad el motor no da pasos más allá, y una detención más allá de él
   devuelve el motor al límite.
3. **Velocidad**: el firmware limita `/cmd_vel_target` a más y menos 60 RPM
   (`VEL_MAX_RPM`).

### Las salvaguardas del mando

El stick está inactivo hasta que se ha centrado (armado). El botón ESTOP
se atiende primero y siempre. Un mando que deja de enviar durante más de 1.0 s hace que el enrutador
envíe velocidad 0. Una trama de más de 0.15 s de antigüedad cuenta como un stick centrado.
Los botones ignoran pulsaciones repetidas dentro de 0.25 s.

### Cuando se pierde el enlace

- El `system_watchdog` envía un contador cada segundo; un contador sin eco en
  2 s es un ping perdido, y publica `-1.0` en `/esp32/link_ping_ms` (el panel
  muestra el enlace como caído). El primer ping perdido registra el evento "link lost".
- Si el enlace sigue caído más de 10 s, el watchdog ejecuta
  `reset_p4.sh <transport>`. Luego espera hasta 20 s a que el enlace vuelva,
  registra el resultado, y puede intentarlo de nuevo. Los diez segundos le dan al firmware tiempo
  para reconstruir primero su propia sesión.
- Sin un `reset_script` (un `ros2 launch` a secas) el watchdog no reinicia.
- **El watchdog no detiene el motor y no activa el ESTOP.**
  `motion_controller` tampoco reacciona a un enlace perdido. El firmware no tiene
  tiempo límite de comandos: en `motor.c` y `uros.c` nada borra el comando de velocidad
  cuando se pierde la sesión, así que un comando de velocidad vigente sigue vigente hasta un nuevo
  comando, `set_estop`, el límite de +-180 grados o un reinicio de la placa. Un
  movimiento de posición continúa hasta su meta. La pérdida del mando (arriba) envía velocidad 0
  por el mismo enlace, así que no ayuda cuando lo que se perdió es el enlace
  mismo. El botón ESTOP tiene la misma dependencia del enlace.

### Cuando se pierde el encoder

Si el nodo de encoder no envía ninguna trama durante 500 ms, o su imán falta o es demasiado
débil, el controlador no usa el encoder: las posiciones salen de contar los
pasos que envió, y no se usa el PID. La posición en `/joint_states` es entonces
el conteo en lazo abierto. El panel muestra el encoder como desconectado cuando no
llegan tramas, y el bit 0 de `control_status.fault_flags[0]` se activa cuando el nodo está
en línea pero su lectura no es utilizable.

### Lo que no existe

El firmware no lee un paro de emergencia físico, un sensor de inclinación ni una alarma del
driver: `alarm`, `alarm_source`, `estop_physical` y `tilt_deg` de
`/control_status` se publican como false, 0, false y 0.0. La alimentación del motor
no la conmuta el software.

## Solución de problemas

| Síntoma | Causa a la que apunta el código |
|---|---|
| El lanzador imprime `workspace not built` | Falta `ros2_ws/install/setup.bash`: ejecuta `colcon build` en `projects/test_bench/ros2_ws` |
| La opción 3 imprime `/dev/ttyACM1 does not exist` | La placa no está en ese puerto; la opción solo comprueba que el puerto exista |
| El agente no puede enlazar su puerto | Otro proceso lo tiene ocupado. El lanzador primero ejecuta `pkill -f 'micro_ros_agent '` para limpiar agentes anteriores |
| El panel muestra el mando como desconectado | `/joy` no ha llegado en 1 s: revisa `joy_node` y el mando |
| El stick no hace nada | Debe centrarse primero (armado), y el controlador no debe estar en `estop`. El enrutador registra `Joystick armed` |
| La cruceta no hace nada | El controlador está en pausa, o el stick está fuera de su zona muerta |
| Un movimiento termina con `timeout` | No llegó en `goal_timeout_s`. Con el encoder perdido la posición es en lazo abierto; revisa la línea STATUS |
| Un movimiento es `rejected` | El ESTOP está activado |
| El registro dice `config_server did not respond in 5s` | `system_config` no estaba arriba cuando arrancó `motion_controller`; conserva los valores por defecto hasta que se reinicie o llegue un valor por `/system_config/set` |
| La consola de `motion_controller` dice `unavailable` y `command lost` para un servicio | El servicio del firmware no está listo: la sesión micro-ROS no está arriba |
| `no 'reset_script' parameter` en la consola del watchdog | El lanzamiento se ejecutó sin el lanzador |
| `Magnet:not detected`, `too weak` o `too strong` en la línea STATUS | Los indicadores del AS5600: revisa la distancia y la alineación del imán |
| El panel o RViz2 no aparecen | El lanzamiento fuerza Qt sobre X11 dentro de Xephyr; si RViz2 no abre, el resto sigue funcionando |
| `Auto-recovery #n` aparece en el registro | El enlace estuvo caído más de 10 s y se ejecutó el reinicio; `reset_p4.sh` necesita pyserial para `usb` |
| La consola de la placa muestra `WiFi SoftAP failed` | El SoftAP no arrancó en 5 s, y las tareas del motor no se iniciaron |
| La consola del P4 muestra `Agent not responding after create_entities, retrying...` | El agente no está en ejecución o no es alcanzable en `CONFIG_UROS_AGENT_IP` y el puerto |

## Otras páginas

- [`ros.md`](ros.md): los nodos, los tópicos, las interfaces, el archivo de lanzamiento, las
  pruebas.
- [`firmware.md`](firmware.md): el controlador de motor, el nodo de encoder, las tramas
  CAN, cómo compilar y grabar.
- [`../convenciones.md`](../convenciones.md): cómo está escrito el código del repositorio.
