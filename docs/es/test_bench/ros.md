> English version: [../../en/test_bench/ros.md](../../en/test_bench/ros.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El espacio de trabajo ROS 2 del banco de pruebas

El espacio de trabajo es
[`projects/test_bench/ros2_ws/`](../../../projects/test_bench/ros2_ws/). Contiene
dos paquetes: `nema_bench`, los nodos, el archivo de lanzamiento, el modelo del motor
y las pruebas, y `nema_bench_interfaces`, los mensajes, servicios y la acción
que comparten los nodos y el firmware. Cómo encaja todo el banco está en
[`index.md`](index.md); el firmware que responde a estas interfaces está en
[`firmware.md`](firmware.md).

Compílalo con `colcon build` desde `projects/test_bench/ros2_ws/`. El lanzador
([`scripts/launch_nema_bench.sh`](../../../projects/test_bench/scripts/launch_nema_bench.sh))
se niega a arrancar cuando falta `install/setup.bash`.

## Los nodos

`setup.py` de `nema_bench` declara seis ejecutables.

| Ejecutable | Nombre del nodo | Función |
|---|---|---|
| `system_config` | `system_config` | Guarda la configuración del banco y la sirve |
| `motion_controller` | `motion_controller` | El único nodo con autoridad sobre el firmware: máquina de estados, límites, movimientos |
| `input_router` | `input_router` | Convierte el mando en las mismas intenciones que envía el panel |
| `system_watchdog` | `system_watchdog` | Ping del enlace, reinicio automático, la línea STATUS |
| `nema_gui` | `nema_gui` | El panel del operador (Qt) |
| `xephyr_resize` | ninguno (no usa ROS) | Mantiene el panel y RViz2 en mosaico dentro de la ventana de Xephyr |

El nodo propio del firmware es `esp32_nema_node`; sus interfaces son los nombres
`esp32/*` de abajo.

### Quién habla con quién

Tópicos:

| Tópico | Tipo | Lo publica | Lo lee |
|---|---|---|---|
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `input_router`, `nema_gui` |
| `/ui/intent/velocity` | `std_msgs/Float32` (RPM con signo) | `input_router` | `motion_controller`, `nema_gui` |
| `/cmd_vel_target` | `std_msgs/Float32` (RPM con signo) | `motion_controller` | firmware |
| `/joint_states` | `sensor_msgs/JointState` | firmware | `motion_controller`, `nema_gui`, `robot_state_publisher` |
| `/control_status` | `ControlStatus` (transient local, profundidad 1) | firmware | `motion_controller`, `system_watchdog`, `nema_gui` |
| `/controller_state` | `ControllerState` | `motion_controller` | `input_router`, `system_watchdog`, `nema_gui` |
| `/ui/event_log` | `std_msgs/String` | `motion_controller`, `system_watchdog` | `nema_gui` |
| `/esp32/link_ping_req` | `std_msgs/UInt32` | `system_watchdog` | firmware |
| `/esp32/link_ping_resp` | `std_msgs/UInt32` | firmware | `system_watchdog` |
| `/esp32/link_ping_ms` | `std_msgs/Float32` | `system_watchdog` | `motion_controller`, `nema_gui` |
| `/input_router/active_profile` | `RouterProfile` (transient local, profundidad 1) | `input_router` | `nema_gui` |
| `/system_config/changes` | `ConfigChange` (transient local, profundidad 10) | `system_config` | `motion_controller` |

Servicios y acción:

| Nombre | Tipo | Lo sirve | Lo llama |
|---|---|---|---|
| `/ui/intent/safety` | `SafetyAction` | `motion_controller` | `input_router`, `nema_gui` |
| `/ui/intent/pos_incr` | `PositionIncrement` | `motion_controller` | `input_router`, `nema_gui` |
| `/ui/intent/move_to_position` (acción) | `MoveToPosition` | `motion_controller` | `input_router`, `nema_gui` |
| `/motion_controller/get_state` | `GetControllerState` | `motion_controller` | nadie en el paquete; para pruebas y depuración |
| `/ui/intent/refresh_status` | `std_srvs/Trigger` | `system_watchdog` | `input_router`, `nema_gui` |
| `/input_router/get_profile` | `GetRouterProfile` | `input_router` | nadie en el paquete; para scripts y depuración |
| `/system_config/get`, `/set`, `/list` | `GetConfig`, `SetConfig`, `ListConfigKeys` | `system_config` | `motion_controller` (get, set), `system_watchdog` y `nema_gui` (get, mediante `read_language`) |
| `/system_config/save` | `std_srvs/Trigger` | `system_config` | nadie en el paquete |
| `/esp32/set_position_target` | `Esp32SetPositionTarget` | firmware | `motion_controller` |
| `/esp32/set_estop` | `std_srvs/SetBool` | firmware | `motion_controller` |
| `/esp32/zero_encoder` | `std_srvs/Trigger` | firmware | `motion_controller` |
| `/esp32/refresh_status` | `std_srvs/Empty` | firmware | `system_watchdog` |
| `/esp32/soft_reset` | `std_srvs/Trigger` | firmware | nadie en el paquete |

### system_config

Archivo: `system_config_node.py`. La única fuente de verdad de la configuración
del banco. Mantiene un archivo YAML, valida cada escritura, y anuncia cada
cambio en un tópico retenido para que otros nodos lo recojan mientras corren.

- **Parámetro** `config_dir` (cadena, por defecto vacía). La carpeta que contiene
  `config.yaml`. Vacía significa `~/.nema_bench`. El lanzador pasa
  `NEMA_RUNTIME_DIR` de `config/paths.env`.
- **Arranque.** Si `config.yaml` no existe se crea a partir de
  `DEFAULT_CONFIG`. Si usa el formato antiguo (tiene una clave `node_configs` o
  `motion_tuning`), se copia a `config.yaml.bak` y se migra
  (`_migrate_schema`). Una categoría que falta en un archivo existente se agrega
  desde los valores por defecto.
- **Servicios.** `/system_config/get` devuelve un valor como JSON,
  `/system_config/set` valida y guarda un valor, `/system_config/list`
  devuelve las claves de una categoría, `/system_config/save` escribe toda la
  configuración en disco.
- **Set.** `value_json` es todo el valor nuevo de la clave (un `set` de
  `joints.J1` reemplaza todo el diccionario `J1`). Con `persist` en true el archivo
  se escribe de inmediato; de lo contrario el valor queda en memoria hasta
  `/system_config/save`. Cada set aceptado se publica en
  `/system_config/changes`.
- **Validación** (`_validate`): `joints.<J>` debe ser un diccionario, con
  `limit_neg_deg <= 0`, `limit_pos_deg >= 0`, `limit_neg_deg <= limit_pos_deg`,
  `goal_tolerance_deg >= 0`, `goal_timeout_s > 0` y
  `encoder_alive_timeout_s > 0` cuando están presentes; `tools.active` es un nombre de perfil
  o null, y las entradas de `tools.profiles` tienen un `type` de `servo`, `pneumatic` o
  `digital_output` con los campos obligatorios de ese tipo; todo valor de `system_tuning`
  es un número mayor que 0; `ui.language` es `en` o `es`. Las demás categorías
  (`feature_flags`, `calibration`, las desconocidas) se aceptan tal como llegan.

El esquema, los valores por defecto y qué nodos leen qué están en la sección de
configuración de [`index.md`](index.md).

### motion_controller

Archivo: `motion_controller_node.py` contiene el encabezado, el cableado y `main`; el
resto está en clases parciales, una por responsabilidad, que comparten el estado de un
objeto.

| Archivo | Responsabilidad |
|---|---|
| `controller_states.py` | Los nombres de los modos del motor (`idle`, `velocity`, `position`) y de los tres estados del sistema (`operational`, `paused`, `estop`) |
| `config_client.py` (`ConfigClientMixin`) | Parámetros ajustables y límites desde `system_config`: la lectura al arrancar, de grados a radianes, recarga en caliente |
| `safety.py` (`SafetyMixin`) | La máquina de estados ESTOP / PAUSE / OPERATIONAL y `/ui/intent/safety` |
| `jog.py` (`JogMixin`) | El flujo de velocidad y `/ui/intent/pos_incr` |
| `move_action.py` (`MoveActionMixin`) | La acción `MoveToPosition`: aceptar, interrumpir, ejecutar, frenar |
| `firmware_link.py` (`FirmwareLinkMixin`) | Las llamadas al firmware, la meta de posición, los cachés de la posición de la junta y del ping del enlace |
| `calibration_sync.py` (`CalibrationSyncMixin`) | Refleja en `system_config` el cero del encoder informado en `/control_status` |
| `state_report.py` (`StateReportMixin`) | `/controller_state`, `/motion_controller/get_state` y `/ui/event_log` |

No tiene parámetros de ROS. Corre en un `MultiThreadedExecutor`: sus
suscripciones, servicios y clientes comparten un grupo de callbacks mutuamente excluyente,
y el servidor de la acción tiene el suyo propio, reentrante, de modo que un movimiento puede ejecutar
su lazo mientras se atienden los demás callbacks.

**Estado.** Tres estados del sistema, uno de tres modos del motor, y dos metas:

- `operational`: sin restricción. Es el estado al arrancar.
- `paused`: frenado, con la meta guardada. Un comando de velocidad o una nueva meta de
  posición lo devuelve a `operational`; también PLAY.
- `estop`: bloqueado. Las intenciones de velocidad se ignoran, las metas y los incrementos se
  rechazan. Al liberarlo siempre pasa a `paused`.

**Servicios.** `/ui/intent/safety` recibe los códigos de acción de `SafetyAction`:

| Acción | Qué hace |
|---|---|
| `ESTOP_ENGAGE` | Entra en `estop` (se rechaza con `already_engaged` si ya está). Guarda la meta actual si venía de `operational`, llama a `/esp32/set_estop(true)`, publica velocidad 0, aborta la meta activa |
| `ESTOP_RELEASE` | Sale de `estop` hacia `paused` (se rechaza con `not_engaged` si no está activado) y llama a `/esp32/set_estop(false)` |
| `ESTOP_TOGGLE` | Libera si está activado, activa en caso contrario |
| `PLAY_TOGGLE` | Desde `paused`: vuelve a `operational`, y a un movimiento hacia la meta guardada si el motor está a más de 0.01 rad de ella. En otro caso: guarda la meta actual, entra en `paused`, aborta la meta, publica velocidad 0 y ancla la meta del firmware en la posición actual. Se rechaza con `estop_active` en `estop` |
| `ZERO` | Aborta la meta, publica velocidad 0, llama a `/esp32/zero_encoder`, fija la meta en 0. Se rechaza en `estop` |
| `REQ_STATUS` | Siempre se rechaza, con la razón `use_/ui/intent/refresh_status`; la línea STATUS es del watchdog |

`/ui/intent/pos_incr` mueve a `current target + delta_rad` (la meta actual más el delta), limitada a los
límites, y la envía al firmware con `force` en true. Rechaza en `estop`
(`estop_active`), y rechaza un delta que apunta lejos de un límite que el motor ya
ha sobrepasado (`over_pos_limit_no_outward`, `over_neg_limit_no_outward`).

**Velocidad.** `/ui/intent/velocity` se reenvía a `/cmd_vel_target`. Se
ignora en `estop`. Un valor 0 detiene el flujo y devuelve el modo a `idle`;
cualquier otro valor aborta la meta activa, saca al controlador de `paused`,
y pone el modo en `velocity`. Los límites de la configuración no se
aplican a este flujo; sí el límite propio del firmware.

**Acción** `/ui/intent/move_to_position`:

- Una meta se rechaza solo en `estop`. Una meta nueva aborta la que está en ejecución.
- La meta se limita a los límites vigentes cuando la meta comienza, y se envía al
  firmware con `force` en true. La tolerancia, el tiempo límite y el período de retroalimentación se
  leen en el mismo momento, así que un cambio de configuración durante una meta se aplica a la
  siguiente.
- El lazo se ejecuta cada `feedback_period_s`. Termina, en este orden de prioridad,
  con `estop`, `paused`, `canceled`, `preempted`, `timeout` (más de
  `goal_timeout_s`), o `completed` (distancia menor que la tolerancia). Solo
  `completed` tiene éxito. Tras `estop`, `canceled` y `timeout` frena:
  velocidad 0 y la meta del firmware fijada en la posición actual.
- El resultado tiene `success`, `reason`, `final_pos_rad` y `elapsed_s`; la
  retroalimentación tiene la posición, la distancia restante y el progreso.

**Configuración.** Al arrancar espera hasta 5 s a `/system_config/get`, y luego
lee `system_tuning.feedback_period_s`, `system_tuning.state_pub_period_s`,
`joints.J1` y `ui.language` (un segundo cada uno). Si el servicio no responde
conserva los valores por defecto y registra una advertencia.

| Valor | Por defecto | Desde |
|---|---|---|
| `goal_tolerance_rad` | 0.02 | `joints.J1.goal_tolerance_deg` |
| `goal_timeout_s` | 15.0 | `joints.J1.goal_timeout_s` |
| `encoder_alive_timeout_s` | 2.0 | `joints.J1.encoder_alive_timeout_s` (se lee, no se usa; ver abajo) |
| `feedback_period_s` | 0.1 | `system_tuning.feedback_period_s` |
| `state_pub_period_s` | 0.05 | `system_tuning.state_pub_period_s` (se lee una vez, cuando arranca el nodo) |
| límites | -pi, +pi | `joints.J1.limit_neg_deg`, `limit_pos_deg` |

Después del arranque sigue `/system_config/changes` para `system_tuning` y
`joints.J1`.

**Calibración.** Cuando cambia `raw_zero[0]` o `calib_source[0]` de `/control_status`,
escribe `calibration.J1` (`raw_zero`, `source` como `btn`, `ser` o
`none`, y un `timestamp` UTC) en `system_config` con `persist` en true. La
flash del nodo de encoder es la autoridad; el YAML es una copia legible.

**Registro de eventos.** Cada manejador publica la línea para el operador en
`/ui/event_log`, en el idioma de `ui.language`. Una línea igual a la anterior
se descarta.

**Sin conectar.** `_fetch_tunable` (`config_client.py`) y
`_motor_is_connected` (`firmware_link.py`) no tienen quien las llame. Como consecuencia el
controlador no reacciona a un enlace perdido, y `encoder_alive_timeout_s` se lee
pero no se usa.

### input_router

Archivos: `input_router_node.py` (el nodo) y `gamepad_profiles.py` (el
tipo `GamepadProfile` y la tabla de mandos conocidos, sin ROS).

Lee `/joy` y `/controller_state`, y envía las intenciones que envía el
panel: `/ui/intent/velocity`, `/ui/intent/safety`, `/ui/intent/pos_incr`,
`/ui/intent/refresh_status` y la acción `MoveToPosition`. Publica el
perfil activo en `/input_router/active_profile` (retenido) y sirve
`/input_router/get_profile`.

- **Parámetro** `gamepad_profile` (cadena, por defecto `xbox_arthos`). Un nombre
  desconocido registra un error y recurre a `xbox_arthos`. El perfil no puede cambiar
  mientras el nodo corre.
- **Lazo.** 100 Hz (`TICK_HZ`). Un botón se dispara en su flanco de subida, y no de nuevo
  dentro de `BTN_DEBOUNCE_S` (0.25 s).
- **Perfil `xbox_arthos`:**

  | Control | Índice | Acción |
  |---|---|---|
  | Stick, eje 0 (invertido) | `axis_vel_x` | Velocidad |
  | Cruceta, eje 6 (invertido) | `axis_fine_x` | Pasos finos de 15 grados; tras 0.40 s mantenido, uno más cada 0.30 s |
  | Botón 1 (B en los comentarios del código) | `btn_estop` | `ESTOP_TOGGLE`; siempre se atiende, antes que todo lo demás |
  | Botón 15 (Guide) | `btn_home` | `MoveToPosition(0)` |
  | Botón 11 (Start) | `btn_play` | `PLAY_TOGGLE` |
  | Botón 4 (Y) | `btn_zero` | `ZERO` |
  | Botón 0 (A) | `btn_status` | `/ui/intent/refresh_status` |

- **Zonas de velocidad.** Zona muerta 0.30. La deflexión del stick, en valor
  absoluto, elige la primera zona cuyo umbral no ha superado: 0.42 da 10 RPM,
  0.53 20, 0.65 35, 0.77 45, 0.88 53, y todo lo que está por encima 60 RPM. La velocidad se
  envía en cada ciclo mientras el stick está fuera de la zona muerta, y un 0 cuando
  vuelve.
- **Armado.** El stick debe estar dentro de la zona muerta una vez antes de que envíe
  velocidad: al arrancar, tras perder el mando, y tras el botón HOME.
- **Mando perdido.** Si `/joy` se detiene más de `joy_timeout_s` (1.0 s) envía
  velocidad 0 (salvo en `estop`). Una trama de más de `joy_stale_s`
  (0.15 s) de antigüedad se trata como un stick centrado; el archivo de lanzamiento ejecuta `joy_node` con
  `autorepeat_rate` 20 para que un stick mantenido siga llegando.
- **En `estop`** solo actúa el botón ESTOP. La cruceta no actúa mientras
  el controlador está en `paused`, ni mientras el stick está fuera de la zona muerta.

Para agregar un mando, agrega un `GamepadProfile` a `GAMEPAD_PROFILES`, con los índices
que muestra `ros2 topic echo /joy`, y selecciónalo con el parámetro.

### system_watchdog

Archivo: `system_watchdog_node.py`. No guarda estado de control: observa, avisa
y recupera.

- **Parámetros.** `transport` (cadena, por defecto `usb`; `usb` o `wifi`, cualquier otro
  valor registra una advertencia y usa `usb`) es el modo que pasa al script de reinicio.
  `reset_script` (cadena, por defecto vacía) es la ruta de ese script; vacía
  desactiva el reinicio automático, y una advertencia lo indica. El archivo de lanzamiento fija ambos.
- **Ping del enlace.** Cada `LINK_PING_PERIOD_S` (1.0 s) publica un contador en
  `/esp32/link_ping_req`; el firmware lo devuelve en `/esp32/link_ping_resp`; el
  viaje de ida y vuelta, en milisegundos, va a `/esp32/link_ping_ms`. Una petición sin
  respuesta tras `LINK_PING_TIMEOUT_S` (2.0 s) se descarta y se publica `-1.0`,
  una vez por ciclo mientras dure.
- **Reinicio automático.** El primer ping perdido inicia el reloj y registra el evento
  "link lost". Si el enlace sigue caído más de
  `LINK_DOWN_THRESHOLD_S` (10.0 s), ejecuta `<reset_script> <transport>` sin
  esperarlo, e ignora pérdidas posteriores hasta que el enlace responda o hayan pasado
  `RESET_COOLDOWN_S` (20.0 s). El primer ping respondido después
  registra la recuperación. Los diez segundos son el tiempo que tiene el firmware para reconstruir su
  sesión por sí mismo; el reinicio es el último recurso.
- **Primera conexión.** En el primer `/controller_state` visto con
  `/esp32/refresh_status` listo, pide un refresco de estado y registra el tiempo
  hasta que `/control_status` muestra por primera vez el encoder conectado ("Connection
  successful", con los segundos). Lo hace de nuevo tras un reinicio automático.
- **Línea STATUS.** `/ui/intent/refresh_status` llama a
  `/esp32/refresh_status` del firmware, espera el siguiente `/control_status` y registra una
  línea en `/ui/event_log`: el motor (OK, o reiniciando mientras corre un reinicio), el
  encoder (conectado o no), el imán (OK, demasiado débil, demasiado fuerte o no detectado,
  según los indicadores del AS5600), y el AGC. Pasados `STATUS_FRESH_TIMEOUT_S` (1.0 s) sin
  un nuevo `/control_status` registra los valores en caché y agrega
  `[cached, no refresh]`.

No detiene el motor y no activa el ESTOP cuando el enlace se cae.

### nema_gui

Archivos: `nema_gui_node.py` (el cableado de la ventana, el ciclo y `main`),
`gui_ros.py` (`NemaNode`, el nodo que guarda cada suscripción y cliente y
los cachés que llenan), `gui_range.py` (`MAX_POS_RAD`, el ángulo en el extremo del
deslizador y de la barra de posición), y las tres clases parciales de la ventana:
`gui_layout.py` (`LayoutMixin`, construye los widgets), `gui_render.py`
(`RenderMixin`, dibuja el estado) y `gui_commands.py` (`CommandsMixin`, lo que
envían los controles).

El panel no toma ninguna decisión. Muestra lo que lee y envía las intenciones del
operador.

- **Lee.** `/joy` y `/ui/intent/velocity` (para mostrar), `/joint_states`,
  `/control_status`, `/controller_state`, `/esp32/link_ping_ms`,
  `/ui/event_log` (escrito en el widget del registro) y `/input_router/active_profile`
  (las zonas y la zona muerta que dibuja). Lee `ui.language` al arrancar.
- **Envía.** ESTOP, PLAY y ZERO por `/ui/intent/safety`; STATUS por
  `/ui/intent/refresh_status`; HOME, el deslizador (al soltar) y el campo de ángulo "Go"
  por la acción `MoveToPosition`; los botones CW y CCW por
  `/ui/intent/pos_incr` (15 grados, con los mismos tiempos de mantenido y repetición que la
  cruceta del mando, y no en `estop` ni en `paused`).
- **Rango.** El deslizador y la barra de posición llegan a más y menos pi
  (`MAX_POS_RAD`); el campo "Go" limita lo que escribes a más y menos 180
  grados.
- **Tiempos límite.** Marca el motor como desconectado tras 2.0 s sin
  `/joint_states`, el mando tras 1.0 s sin `/joy`, y el controlador
  tras 1.0 s sin `/controller_state`. Esto solo cambia lo que se muestra.
- **Entorno.** `NEMA_GUI_X`, `NEMA_GUI_Y`, `NEMA_GUI_W` y `NEMA_GUI_H`
  (por defecto 0, 0, 420, 1080) ubican la ventana; el archivo de lanzamiento los fija.

### xephyr_resize

Archivo: `xephyr_resize.py`. Un programa pequeño, no un nodo ROS, que usa libX11
mediante `ctypes`. Encuentra el panel y las ventanas de RViz2 en la pantalla de Xephyr
(`DISPLAY`, por defecto `:10`), las pone en mosaico con el panel a la izquierda en la proporción
`NEMA_GUI_RATIO` (por defecto 0.2; el archivo de lanzamiento pasa 420 / 1920), vuelve a ponerlas en mosaico cuando
se cambia el tamaño de la ventana de Xephyr, y devuelve una ventana a su sitio cuando alguien la mueve.
Espera hasta 30 s (60 intentos cada 0.5 s) a que aparezcan ambas ventanas.

### i18n

Archivo: `i18n.py`. Los textos del operador en inglés y español (`STRINGS`),
`tr(lang, key)` (recurre al inglés, y luego a la clave) y
`read_language(node)`, que lee `ui.language` de `system_config` y
devuelve `en` si no puede (espera hasta 2 s al servicio y 2 s a la
respuesta). El panel y `system_watchdog` lo usan; `motion_controller` lee
`ui.language` con su propio `_fetch_value`.

## Las interfaces

Paquete `nema_bench_interfaces` (CMake, `rosidl_generate_interfaces`). El
firmware se compila contra las mismas definiciones.

### Mensajes

**`ControllerState`**, publicado por `motion_controller` (20 Hz por defecto).

| Campo | Significado |
|---|---|
| `bool estop_active` | El cerrojo del ESTOP está activado |
| `bool paused` | El controlador está en pausa |
| `string mode` | `idle`, `velocity` o `position` |
| `float32 current_target_rad` | La meta que se dio al firmware por última vez |
| `float32 saved_target_rad` | La meta guardada al pausar o al activar el ESTOP |
| `builtin_interfaces/Time stamp` | Cuándo se construyó el mensaje |

**`ControlStatus`**, publicado por el firmware cuando cambia un valor, o cuando se pide un
refresco. Seis espacios por arreglo (`NUM_JOINTS = 6`); el banco llena el
índice 0.

| Campo | Significado |
|---|---|
| `bool[6] encoder_connected` | El nodo de encoder envía tramas por el bus CAN |
| `uint8[6] agc` | Control automático de ganancia del AS5600 |
| `uint16[6] mag` | Magnitud del campo del AS5600 |
| `uint8[6] mag_flags` | Estado del AS5600: bit 2 imán detectado, bit 1 demasiado fuerte, bit 0 demasiado débil |
| `int32[6] raw_zero` | El ángulo crudo del encoder que define el cero |
| `uint8[6] calib_source` | De dónde vino ese cero: 0 botón, 1 comando serial, 0xFF ninguno |
| `uint8[6] fault_flags` | Bit 0: el nodo está en línea pero su lectura no es utilizable |
| `bool alarm`, `uint8 alarm_source`, `bool estop_physical`, `float32 tilt_deg` | El firmware publica false, 0, false y 0.0; nada en el banco lee un sensor de inclinación ni un paro de emergencia físico |
| `bool tool_present`, `uint8 tool_type` | Se publican como false y 0 |

**`RouterProfile`**, retenido, publicado por `input_router`.

| Campo | Significado |
|---|---|
| `string name`, `string description` | El nombre y la descripción del perfil |
| `float32 deadzone` | Una deflexión del stick menor que esto se trata como centrada |
| `float32[] zone_thresholds` | Límite superior de cada zona de velocidad, ascendente |
| `float32[] zone_rpms` | La velocidad de cada zona, en paralelo con los umbrales |

**`ConfigChange`**, retenido, publicado por `system_config` en cada set.
`category`, `key` y `value_json` (el valor nuevo como JSON).

### Servicios

| Servicio | Petición | Respuesta |
|---|---|---|
| `SafetyAction` | `uint8 action`: `ESTOP_ENGAGE` 1, `ESTOP_RELEASE` 2, `ESTOP_TOGGLE` 3, `PLAY_TOGGLE` 4, `ZERO` 6, `REQ_STATUS` 7 | `bool accepted`, `string reason` |
| `PositionIncrement` | `float32 delta_rad` | `bool accepted`, `string reason`, `float32 effective_target_rad` (la meta tras la suma y el límite) |
| `Esp32SetPositionTarget` | `float32 target_rad`, `bool force` | `bool accepted`, `string reason` (`ok`, `ok_clamped`, `rejected_velocity_mode`), `float32 effective_target_rad` |
| `GetControllerState` | ninguno | `ControllerState state` |
| `GetRouterProfile` | ninguno | `RouterProfile profile` |
| `GetConfig` | `string category`, `string key` | `bool success`, `string value_json`, `string error` |
| `SetConfig` | `string category`, `string key`, `string value_json`, `bool persist` | `bool success`, `string error` |
| `ListConfigKeys` | `string category` | `bool success`, `string[] keys`, `string error` |

### Acción

**`MoveToPosition`**

| Parte | Campos |
|---|---|
| Meta | `float32 target_rad` |
| Resultado | `bool success`; `string reason` (`completed`, `canceled`, `estop`, `paused`, `preempted`, `timeout`); `float32 final_pos_rad`; `float32 elapsed_s` |
| Retroalimentación | `float32 current_pos_rad`; `float32 distance_remaining_rad`; `float32 progress_pct` (0.0 al inicio, 1.0 en la meta) |

## El archivo de lanzamiento

`launch/nema_twin.launch.py` inicia todo el lado del PC. Argumentos:

| Argumento | Por defecto | Significado |
|---|---|---|
| `transport` | `usb` | `usb` o `wifi`; se pasa a `system_watchdog` |
| `reset_script` | vacío | Ruta de `reset_p4.sh`; vacío desactiva el reinicio automático |
| `config_dir` | vacío | Carpeta de `config.yaml`; vacío usa `~/.nema_bench` |

Lo que inicia, en orden: Xephyr en la pantalla `:10` (1920 x 1080, redimensionable),
`joy_node` (`autorepeat_rate` 20), `robot_state_publisher` con `urdf/nema.urdf`,
`system_config`, `motion_controller`, `input_router`, `system_watchdog`; luego,
tras 0.5 s, `nema_gui` y `rviz2` (con `rviz/nema.rviz`), y tras 1.5 s
`xephyr_resize`. El panel, RViz2 y el gestor de disposición corren con
`DISPLAY=:10` y `QT_QPA_PLATFORM=xcb`, lo que hace que Qt use X11 incluso en un
escritorio Wayland. Cerrar el panel apaga todo el lanzamiento; `rviz2` no está
atado a él, así que el panel sigue utilizable si RViz2 no logra abrir.

El archivo de lanzamiento no inicia el agente micro-ROS. Lo inicia el lanzador.

## El modelo y la disposición

`urdf/nema.urdf` es el gemelo: un `base_link` (el cuerpo del motor) y un `shaft_link`,
unidos por la junta continua `nema_joint`, el nombre que el firmware pone en
`/joint_states`. `rviz/nema.rviz` muestra el modelo del robot y una cuadrícula, con
`base_link` como marco fijo.

## Las pruebas

`nema_bench/test/` contiene las tres pruebas de lint de ament:

| Prueba | Ejecuta | Estado |
|---|---|---|
| `test_flake8.py` | `ament_flake8` sobre todo el paquete | se ejecuta |
| `test_pep257.py` | `ament_pep257` sobre el paquete y `test` | se ejecuta |
| `test_copyright.py` | `ament_copyright` | omitida por su decorador `@pytest.mark.skip` |

El paquete no tiene pruebas del comportamiento de los nodos, y `nema_bench_interfaces`
no tiene ninguna. Ejecútalas con `colcon test --packages-select nema_bench` y léelas
con `colcon test-result --verbose`.

## Límites conocidos

- `launch_nema_bench.sh` ofrece dos opciones de agente serial (1, `/dev/ttyUSB0`, y
  3, `/dev/ttyACM1`). El firmware solo tiene un transporte UDP (el transporte UART
  está desactivado en `sdkconfig.defaults`), así que con esas opciones el agente nunca encuentra un
  cliente. La opción 2 (UDP) es la que funciona.
- Antes de iniciar su agente el lanzador ejecuta `pkill -f 'micro_ros_agent '`. Eso
  termina todo proceso del usuario cuya línea de comandos contenga el texto, incluidos
  agentes iniciados para otro trabajo, no solo el agente de una ejecución anterior del banco.
- `xephyr_resize.py` encuentra el panel por el texto de título 'Control Panel'. El
  título del panel es el `win_title` del idioma de `ui.language`: con `es` es
  'Panel de Control', que no coincide. El programa entonces espera los 30 s,
  imprime que solo encontró RViz2 y deja el panel con el tamaño y la posición
  que se dio a sí mismo. El título depende de `ui.language`, no del idioma
  del escritorio.
