> English version: [../../en/packages/barc_gui.md](../../en/packages/barc_gui.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_gui

**La ventana del operador: un periférico más del sistema.** Muestra lo que
publican los demás nodos y envía sus órdenes por la misma puerta que el mando y
la terminal (`input_router`). Nada se pinta por haber pulsado un botón: un
control cambia solo cuando llega el tópico que informa del cambio.

Es un programa en C++ y Qt5 porque la vista 3D es el `RenderPanel` propio de
RViz incrustado en la ventana, y RViz no tiene un binding de Python para él
(`view.hpp`, `package.xml`).

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_gui/`. Las fuentes
están en `src/`, las cabeceras en `include/barc_gui/` y las pruebas en `test/`.
Cada `.cpp` tiene una cabecera del mismo nombre, salvo que se indique otra cosa.

| Ruta | Responsabilidad |
|---|---|
| `src/main.cpp` | Inicia rclcpp y Qt, crea el `Bridge` y la `Window`, hace girar ROS en su propio hilo y cierra en orden. Envía el registro de RViz a rcutils bajo el logger `barc_gui.rviz`. |
| `src/bridge.cpp` | El constructor de `Bridge`: declara los parámetros y crea cada suscripción, cliente y temporizador. |
| `src/bridge_port.cpp` | El enlace: nombres de puerto hacia y desde las palabras del router, vaciado de las lecturas en una sesión nueva, y la carpeta de mundos. |
| `src/bridge_readings.cpp` | Digiere los mensajes en las estructuras de `readings.hpp`: juntas, encoders, latidos de los nodos, la punta (`tcpReading`). |
| `src/bridge_requests.cpp` | La cola de peticiones y las llamadas a `ui_action`, los envoltorios de `set_driver`, `zero_joint` y `control_mode`, y las cargas de rutinas. |
| `src/bridge_teach.cpp` | Cinemática directa de los puntos enseñados (`/compute_fk`), para los milímetros de un empalme. |
| `src/bridge_translation.cpp` | Los lotes enviados al traductor. |
| `src/window.cpp` | El constructor de `Window`, los menús, `closeEvent`, `releaseResources`. |
| `src/window_commands.cpp` | La pulsación del botón de paro, los comandos locales (`localCommand`, `/status`, `/help`), `sendCommand` y `launchDetached`. |
| `src/window_language.cpp` | Cambio de idioma, `retranslate`, `paintEstop`, la barra de estado. |
| `src/window_layout.cpp` | La columna, la pestaña Estado, el bloque permanente bajo las pestañas, las confirmaciones. |
| `src/window_updates.cpp` | Los slots de estado, eventos, alarmas, juntas, punta, nodos y fps; las acciones de Gazebo y del mando; las traducciones. |
| `src/window_help.cpp` | Acerca de, Atajos, Mapa del mando, apertura de carpetas y URL. |
| `src/window_restart.cpp` | El reinicio de la capa y el diálogo que le sigue. |
| `src/window_teach.cpp` | El lado de la ventana en el enseñado: grabar marcas, la pregunta del borrador pendiente. |
| `src/view.cpp` | La vista 3D: displays de RViz, cámara, fps, la etiqueta "sin modelo". |
| `src/spinner.cpp` | La rueda que se muestra mientras cambia el enlace. |
| `src/status_logic.cpp` | Las decisiones detrás de los controles de estado, como funciones simples sin widgets (`drivesLook`, `driversBlocked`, `zeroBlocked`, `controlModeBlocked`, `checkKey`...). |
| `src/status_look.cpp` | Colores, nombres de severidad y escape de HTML. |
| `src/mode_panel.cpp` | El banner de modo, su tabla de colores, la tabla de causas de alarma, la marca de grabación. |
| `src/alarms_panel.cpp`, `src/alarm_dialog.cpp` | La franja de alarmas y el diálogo que abre (`alarmKey` nombra las alarmas). |
| `src/link_panel.cpp`, `src/link_panel_draw.cpp`, `src/link_port.cpp` | El panel del enlace: construcción, estado y disponibilidad; el dibujo del puerto, las opciones, la ayuda y el enlace; la tabla de puertos `kPortSides`. |
| `src/position_panel.cpp`, `src/coordinates_panel.cpp`, `src/units.cpp`, `src/number_text.cpp` | Las líneas de posición, los campos de coordenadas, grados y radianes, el formato de números. |
| `src/joints_panel.cpp`, `src/drivers_panel.cpp`, `src/control_mode_panel.cpp`, `src/nodes_panel.cpp` | La tabla de juntas con Fijar cero, las casillas de drivers, las casillas del modo de control, la lista de nodos. |
| `src/log_panel.cpp`, `src/command_line.cpp`, `src/commands.cpp` | El registro, la línea de comandos y el catálogo de comandos leído de `commands.yaml`. |
| `src/motion_tab.cpp`, `src/motion_tab_jog.cpp`, `src/motion_tab_goals.cpp` | La pestaña Movimiento: construcción y refresco; el pad de jog, las juntas y los pasos; el cuadro Metas y sus puntos guardados. |
| `src/routines_tab.cpp`, `src/routines_tab_list.cpp`, `src/routines_tab_run.cpp`, `src/routine_table.cpp` | La pestaña Rutinas: construcción; la biblioteca, el catálogo y la tabla de pasos; el panel de ejecución, la reproducción y las teclas; el auxiliar de tablas. |
| `src/teach_tab.cpp`, `src/teach_tab_steps.cpp`, `src/teach_ask.cpp`, `src/teach_cells.cpp`, `src/teach_mini.cpp` | El enseñado: la página; el cuadro del paso y el empalme; las preguntas; los auxiliares de celdas; el pequeño panel flotante. |
| `src/tool_tab.cpp`, `src/tool_tab_build.cpp`, `src/tool_tab_library.cpp`, `src/tool_tab_orders.cpp` | La pestaña Herramienta: la página; el menú construido a partir de la ficha de la herramienta; la fila de la biblioteca; las órdenes y sus permisos. |
| `src/pad_map.cpp`, `src/pad_canvas.cpp` | La ventana del mapa del mando y su dibujo (`kSpots`, `kRoutes`). |
| `src/texts.cpp`, `src/translator.cpp` | La tabla de textos de la ventana en ambos idiomas, y el cambio de idioma. |
| `src/clickable.cpp`, `src/fonts.cpp`, `src/no_wheel_combo.cpp`, `src/separators.cpp`, `src/wrapped_tip.cpp` | Widgets y auxiliares pequeños. |
| `include/barc_gui/readings.hpp` | Las lecturas digeridas que emite el `Bridge` (`JointReading`, `TcpReading`, `PortState`, `PadState`...). |
| `include/barc_gui/colors.hpp`, `pad_drawing.hpp`, `clamped_label.hpp` | Colores de los ejes como los dibuja RViz, `kBoxOpacity`, y una etiqueta limitada a unas pocas líneas (solo cabecera). |
| `include/barc_gui/*.hpp` | Una cabecera por cada `.cpp` de arriba. |
| `test/` | Cinco ejecutables gtest (véase Pruebas). |
| `icons/` | `arm6dof.ico`, `arm6dof_{16,32,48,64,128,256,512}.png` y `SOURCE.txt`. El único recurso en tiempo de ejecución; se instala en la carpeta share. |
| `CMakeLists.txt`, `package.xml` | Compila la biblioteca `barc_gui_lib` (todo menos `main.cpp`) y el ejecutable `barc_gui` (`main.cpp`). |

## La regla: las órdenes salen, el estado entra

La ventana no guarda ningún estado propio del brazo. Una pulsación envía una
palabra de acción al servicio `ui_action` de `input_router`
(`barc_interfaces/srv/TriggerAction`: `action`, `argument`); el router decide, y
un rechazo vuelve como una línea del registro (`log_rejected`: la acción y el
motivo, con el motivo traducido). Si el router no está listo, o no responde, el
registro lo dice (`log_no_router`, `log_no_response`) y la petición se descarta,
no se reintenta.

## Hilos

| Hilo | Qué corre | Regla |
|---|---|---|
| Principal | Qt: todos los widgets, todos los slots. | Nunca llama a rclcpp. |
| Spin | El `SingleThreadedExecutor` de rclcpp (`main.cpp`). | Nunca toca un widget. |

- **De ROS a Qt**: los callbacks emiten señales de Qt. Los tipos que llevan se
  registran con `qRegisterMetaType` en el constructor de `Bridge`.
- **De Qt a ROS**: `Bridge::request` mete en una cola protegida por un mutex;
  un temporizador de reloj de pared de 50 ms del lado de ROS la vacía
  (`drainQueue`, `drainLoads`).
- `QT_XCB_GL_INTEGRATION` no se toca.
- **Cierre**: `executor.cancel()`, unir el hilo, `delete bridge` y después
  `rclcpp::shutdown()`.

Los temporizadores del `Bridge`: la cola 50 ms; la vigilancia de la conexión
500 ms; las lecturas a `readout_rate`; las traducciones 200 ms; el grafo de
nodos 1 s.

## Los dos idiomas

La ventana habla `es` y `en` (los nombres del menú son "Espanol" y "English").

- **Los textos propios de la ventana** son la tabla compilada en `texts.cpp`:
  `T("key")` da el texto en el idioma actual, con `%1`, `%2` posicionales. Una
  clave que falta en la tabla pinta `<key?>`. `check()` (`translator.cpp`) y las
  pruebas `test_texts` y `test_keys` mantienen la tabla completa.
- **Los textos de otros nodos** (el detalle de una alarma, un mensaje de estado,
  un problema de una rutina) pasan por el servicio `barc_translator/translate`:
  en lotes cada 200 ms, con caché por (texto, idioma); se muestra el original
  hasta que llega la traducción. Sin un traductor en marcha las frases no se
  traducen.
- El registro conserva el original de cada línea (`text`, `key`, argumentos) y
  la repinta cuando cambia el idioma.
- El parámetro `language` elige el idioma al inicio; un valor desconocido avisa y
  usa `es`. Archivo > Idioma lo cambia en ejecución.

## Interfaces

### Suscripciones

"Latched" es reliable con durabilidad transient-local, profundidad 1.

| Tópico | Tipo de uso | QoS | Qué alimenta |
|---|---|---|---|
| `/system_state` | `SystemState` | latched | Modo, permisos, alarma, banderas de paro, drivers. |
| `/arm_position` | `ArmPosition` | profundidad 10 | La punta: BPos, MPos, WPos0, WPos, espacio de trabajo activo. |
| `/ui/event_log` | registro de eventos | profundidad 50 | El registro. |
| `/active_alarms` | alarmas | latched | La franja y el diálogo de alarmas. |
| `/arm_fault` | `ArmFault` | profundidad 10 | Falla del firmware y bits de los drivers. |
| `/arm_encoders` | `EncoderState` | reliable, profundidad 10 | Las columnas enc, modo y cero, modo de control. |
| `/arm_readiness` | `ArmReadiness` | latched | Línea de disponibilidad, casillas de drivers, verificación del contrato. |
| `/node_heartbeat` | latidos | profundidad 20 | La lista de nodos y la marca del driver del mando. |
| `/joint_states` | `JointState` | profundidad 10 | La tabla de juntas. |
| `/link_state` | `LinkState` | latched | Puerto, fase, sesión, señal. |
| `/routine_catalogue` | catálogo | latched | La biblioteca. |
| `/playback_state` | `Playback` | latched | El panel de ejecución. |
| `/routine_values` | valores | latched | La tabla de valores de la rutina. |
| `/controller_bindings` | asignaciones | latched | El mapa del mando. |
| `/tool_state`, `/tool_library` | herramienta | latched | La pestaña Herramienta. |
| `/teach_state` | enseñado | latched | La página Enseñar y `TeachMini`. |
| `/gamepad_driver/ui_request` | `std_msgs/String` | profundidad 10 | Pulsaciones del mando sobre el cuadro Metas y la pestaña Movimiento. |
| el parámetro `joy_topic` | `Joy` | datos de sensor (best effort) | El mapa del mando; reducido a uno de cada `pad_input_period`. |
| `/robot_description`, `/tool_description` | displays de RViz | los de RViz | Los modelos del robot y de la herramienta en la vista 3D. |

Hay un buffer y un listener de `tf2_ros` en el `Bridge`, y el buffer se vacía en
una sesión nueva, pero nada lee una transformada de él: la punta sale de
`/arm_position`.

### Servicios llamados

| Servicio | Para qué se usa |
|---|---|
| `input_router/ui_action` (parámetro `action_service`) | Cada orden de la ventana. |
| `barc_translator/translate` (`translate_service`) | Los lotes de traducción. |
| `routine_manager/load_routine` (`load_routine_service`) | Leer los pasos de una rutina. Una a la vez, con `load_timeout`. |
| `/compute_fk` (`fk_service`, absoluto) | Los milímetros de los puntos enseñados (`moveit_msgs/GetPositionFK`, con `base_frame` y `tcp_frame`). Las respuestas se guardan en caché por valores de junta. |

El grafo de nodos se lee una vez por segundo; un nodo en el grafo sin latido se
muestra como "iniciando".

### Palabras de acción enviadas a `ui_action`

| Palabra | Desde |
|---|---|
| `estop` | El botón de paro, y Liberar paro de la franja de drivers. |
| `enable`, `disable` | La franja de drivers. |
| `home`, `set_zero` (argumento `x`, `y`, `z`, cada uno opcionalmente con `;rot`, o `rot`) | El bloque permanente. |
| `connect` (argumento: la palabra de puerto `sim`, `usb` o `wifi`, y luego una opción), `disconnect`, `rescan` (una palabra de puerto) | El panel del enlace. |
| `reset_world` | Utilidades. |
| `clear_alarm` | El diálogo de alarmas. |
| `set_driver` (`jN:on`, `jN:off`, `all:on`, `all:off`) | Las casillas de drivers. |
| `zero_joint` (`jN`) | Fijar cero. |
| `control_mode` (`closed:none`, `closed:all` o `closed:j1,j2,...`) | El panel del modo de control. |
| `set_work_space` (`abs` o `N`) | El selector de espacio de trabajo. |
| `move` (`cart:x,y,z`, opcional `;rpy:r,p,y`, `;lin`) | El cuadro Metas. |
| `jog` (como `+x`, `-z`, `+x+y`, `+rx`), `joint` (`jN:deg`), `set_jog_step` (`<mm>`, `deg:<deg>`) | La pestaña Movimiento. |
| `run_routine` (`name:loop` o `once:from:speed:accel`), `play`, `pause`, `stop`, `goto` (`routine/point`) | La pestaña Rutinas y sus teclas. |
| `routine_edit` (`declare_tool:name:tool` o `none`) | El botón Declarar herramienta. |
| `tool`, `tool_set` (`name=value`), `set_tool`, `tool_save_action` | La pestaña Herramienta. |
| `teach_start`, `teach_resume`, `teach_discard`, `teach_finish`, `teach_save`, `teach_goto`, `teach_tool`, `teach_reteach`, `teach_delete`, `teach_cursor`, `teach_cursor_prev`, `teach_cursor_next`, `teach_step_prev`, `teach_step_next`, `teach_move` (`up` o `down`), `teach_blend` (`a:b:pct`), `teach_update` | La página Enseñar y `TeachMini`. |
| Lo que se escriba | La línea de comandos: la primera palabra es la acción, el resto su argumento. |

### La línea de comandos

Una línea que empieza con `/` es propia de la ventana y nunca llega al brazo
(`Window::localCommand`). Cualquier otra línea va al router.

| Comando | Qué hace |
|---|---|
| `/clear` | Vacía el registro. |
| `/clear_point_<n>` o `/clear_point_all` | Borra un punto guardado del cuadro Metas, o todos. |
| `/status` | Imprime modo, puerto, rutina y mando. |
| `/help` | La ayuda por tema; `/help <topic>`, `/help <command>`, `/help <words>` buscan; `/help console` para los comandos de la consola. Se lee de las secciones `door`, `gui` y `terminal` de `commands.yaml` en la carpeta share de `barc_input_router` (a través de `ament_index`), en el idioma actual. |
| `/pad [on|off]` | Inicia o detiene el driver del mando; avisa si `gamepad_command` está vacío. |
| `/gui_off` | Cierra solo esta ventana; el sistema sigue en marcha. |

Un comando `/` desconocido registra `cmd_local_unknown`. El cuadro guarda 100
líneas de historial (Arriba y Abajo), Tab toma la fila resaltada o la primera, y
la lista desplegable muestra como máximo 10 filas de `commands().completions`.
`test_commands` comprueba que la sección `gui` del catálogo y `localCommand`
nombran los mismos comandos.

## Parámetros

Todos se declaran en `bridge.cpp`.

| Parámetro | Valor por defecto | Significado |
|---|---|---|
| `action_service` | `input_router/ui_action` | La puerta. |
| `state_timeout` | 3.0 s | Sin `/system_state` durante este tiempo el registro lo dice (`log_no_state`). |
| `language` | `es` | Idioma al inicio (`es` o `en`). |
| `arm_network` | `ArmNet` | Un nombre de red entregado al panel del enlace (`LinkPanel`). |
| `stop_command` | vacío | Lo ejecuta Cerrar BARC para detener el sistema. Vacío: cerrar solo cierra la ventana. |
| `restart_command` | vacío | Lo ejecuta el botón de reinicio. Vacío: no se ofrece. |
| `gazebo_gui_command` | vacío | Lo ejecuta Utilidades > Ventana de Gazebo. Vacío: deshabilitado. |
| `gamepad_command` | vacío | Se ejecuta como `"<cmd>" start` o `stop`. Vacío: la entrada Mando se oculta. |
| `docs_url` | `https://github.com/ignacio-martinez-f/robotic_arm/blob/main` | Base de las entradas de Ayuda. Vacío: se ocultan. |
| `log_folder` | vacío | Carpeta de Archivo > Abrir carpeta de logs. Vacío: oculta. |
| `version` | vacío | La muestra Acerca de; vacío muestra "unknown". |
| `repo_url` | `https://github.com/ignacio-martinez-f/robotic_arm` | El enlace en Acerca de. Vacío vuelve a la misma dirección. |
| `jog_steps_mm` | 0.5, 1, 5, 10, 50, 100 | Los pasos lineales ofrecidos. |
| `jog_steps_deg` | 0.25, 0.5, 1, 5, 10, 45, 90 | Los pasos angulares ofrecidos. |
| `translate_service` | `barc_translator/translate` | El traductor. |
| `base_frame` | `base_link` | Marco del encabezado de las peticiones FK. |
| `tcp_frame` | `tcp` | Enlace que se pide a FK, y la referencia de los ejes del TCP en la vista 3D. |
| `readout_rate` | 10.0 Hz | Con qué frecuencia se emiten las lecturas (al menos 1). |
| `heartbeat_timeout` | 5.0 s | Un nodo se da por caído tras este tiempo sin latido. |
| `known_nodes` | `mode_manager`, `system_watchdog`, `link_manager`, `input_router`, `motion_controller`, `routine_manager`, `tool_manager`, `gamepad_driver`, `barc_translator` | Los nodos que lista el panel de nodos. |
| `core_nodes` | `mode_manager`, `link_manager`, `motion_controller`, `input_router` | Nodos que se muestran como DOWN (rojo) en lugar de ausentes cuando faltan. |
| `load_routine_service` | `routine_manager/load_routine` | |
| `load_timeout` | 3.0 s | Espera por una carga de rutina. |
| `joy_topic` | `/gamepad_driver/joy` | La entrada del mando. |
| `fk_service` | `/compute_fk` | Cinemática directa. |
| `joint_names` | `joint_1` a `joint_6` | Orden de la tabla de juntas. |
| `pad_input_period` | 0.03 s | Tiempo mínimo entre entradas del mando atendidas. |
| `encoder_timeout` | 1.0 s | Una lectura de encoder más vieja que esto se muestra como guiones. |

El lanzador (`projects/barc/scripts/nodes_common.sh`) fija `restart_command`,
`language`, `stop_command`, `gazebo_gui_command`, `gamepad_command`,
`log_folder`, `version` y `repo_url`. Un lanzamiento a mano es
`ros2 run barc_gui barc_gui --ros-args -p language:=en`; las líneas de registro
propias de RViz se ocultan salvo que se pidan con `--log-level barc_gui.rviz:=debug`.

## La ventana

Un splitter con una columna de ancho fijo a la izquierda y la vista 3D a la
derecha. La columna contiene un widget de pestañas con su propia barra oculta,
una línea y el bloque permanente. Cuatro botones en una barra de herramientas
eligen la pestaña: Estado, Movimiento, Rutinas, Herramienta. El título es
`BARC Sim` cuando el puerto de `/link_state` es el simulador y `BARC` en caso
contrario.

El bloque permanente, siempre visible bajo la línea:

- **HOME** envía `home`.
- **PONER CERO** envía `set_zero`; la casilla "superficie normal" añade `rot`.
  X=0, Y=0 y Z=0 envían `set_zero x`, `y`, `z` (con `;rot` si está marcada).
- **El botón de paro** (siguiente sección).
- El registro (8 líneas visibles, 500 guardadas, sin filtro; niveles info, warn,
  error, la marca se muestra solo para warn y error) y la línea de comandos.

La barra de estado muestra la posición de trabajo y roll, pitch y yaw, y los
cuadros por segundo de la vista.

### Menús y teclas

| Menú | Entradas |
|---|---|
| Archivo | Abrir carpeta de rutinas; Abrir carpeta de mundos; Abrir carpeta de logs (solo si `log_folder` está definido); Idioma; Salir (Ctrl+Q). |
| Utilidades | Ventana de Gazebo (habilitada cuando el simulador está conectado y `gazebo_gui_command` está definido); Reponer el mundo (envía `reset_world`; habilitado cuando el simulador está conectado); Mando (marcable; se muestra solo si `gamepad_command` está definido; ejecuta `"<cmd>" start` o `stop`; la marca sigue el latido de `gamepad_driver`). |
| Ayuda | Guía de BARC: abre `<docs_url>/docs/<lang>/index.md`. Uso por terminal: abre `<docs_url>/docs/<lang>/barc/terminal.md`. `<lang>` es el idioma de la interfaz, `es` o `en`. Ambas se ocultan si `docs_url` está vacío. Mapa del mando (marcable; abrirlo inicia el mando si está apagado y `gamepad_command` está definido; cerrarlo no detiene el mando). Atajos y comandos. Acerca de: el parámetro `version`, `ROS_DISTRO` y un enlace a `repo_url`. |

Teclas, desde cualquier pestaña: **P** o **Espacio** pausa o reanuda una rutina,
**M** la detiene. Ninguna tecla inicia una rutina. Ctrl+Q es Archivo > Salir.

## El botón de paro y el rearme

Código: `Window::estopPressed` (`window_commands.cpp`), `Window::paintEstop`
(`window_language.cpp`), `drivesLook` y `stopReleasable` (`status_logic.cpp`).

- El botón de paro envía una sola palabra, `estop`. `input_router` decide si eso
  es un paro o la liberación de un paro enclavado. La ventana no decide.
- No tiene estado deshabilitado, tiene una altura mínima de 56 píxeles y siempre
  está visible.
- Sin paro enclavado dice PARO DE EMERGENCIA (`estop_button`), en rojo.
- Con un paro enclavado dice LIBERAR PARO (`release_stop`): naranja cuando
  `stopReleasable`, rojo oscuro cuando no.
- `stopReleasable` es: el paro está enclavado, el botón físico no está
  pulsado (`estop_hw` falso) y el modo no es ALARM, salvo que la causa de la
  alarma sea una discrepancia de encoder.
- Una pulsación sobre el botón rojo oscuro igualmente envía `estop`; el rechazo
  del router llega al registro.
- Liberar un paro solo lo libera. Armar de nuevo es tarea de la franja de drivers.

### La franja de drivers

En la parte inferior del panel del enlace, un botón cuyo aspecto y acción salen
de `drivesLook`:

| Estado | Texto | Color | Acción | Habilitado cuando |
|---|---|---|---|---|
| Sin estado, o modo NO_PORT o DISCONNECTED | Desarmado | gris | ninguna | no |
| Paro enclavado y `stopReleasable` | Liberar paro | naranja | `estop` | sí |
| Paro enclavado, no liberable | En paro | rojo oscuro | `estop` | no |
| Drivers no habilitados, y un rearme está pendiente o los drivers están encendidos a mano | Rearmar | naranja | `enable` | modo DISABLED |
| Drivers no habilitados en otro caso | Desarmado | rojo | `enable` | modo DISABLED |
| Drivers habilitados, aún sin HOME | Armado | ámbar | `disable` | modo IDLE |
| Drivers habilitados y con HOME | Armado | verde | `disable` | modo IDLE |

Deshabilitar pregunta antes (sí o no). Cuando los drivers están encendidos a mano
el botón tiene una ayuda emergente que lo dice.

## Alarmas

- La franja de alarmas está siempre en el mismo lugar y dice "sin alarmas" cuando
  está vacía. Su color sigue la peor severidad: cualquier `SEVERITY_DEENERGISE`
  rojo oscuro; todas `SEVERITY_NOTICE` ámbar con texto negro; en otro caso rojo.
- Lista la unión de `/active_alarms` y la alarma levantada en `/system_state`
  (añadida si su causa no está ya en la lista).
- Un clic abre el diálogo de alarmas (no modal, 420 por 320): Borrar alarma envía
  `clear_alarm`; Reiniciar la capa está solo si `restart_command` está definido;
  Cerrar.
- Un clic sobre el banner de modo muestra solo las alarmas que no son avisos.
- Los nombres del diálogo están en `alarmKey` (`alarm_dialog.cpp`), por defecto
  `al_other`.
- La tabla de causas del banner (`mode_panel.cpp`) cubre TILT, JOINT_LIMIT,
  ENCODER_MISMATCH, HOMING_FAILED, ROUTINE_INVALID, OTHER, ENCODER_LOST,
  ENCODER_BUS, DRIVER_FAULT y ROUTINE_FAILED (claves `cause_*`). Una causa
  desconocida recurre a `mode_alarm_code` con el número.

## El banner de modo

El texto es blanco sobre el color del modo (`mode_panel.cpp`):

| Modo | Color |
|---|---|
| IDLE | #2d6a4f |
| JOG, ARRIVED, AUTO | #1d4e89 |
| MOVE | #a06000 |
| UNREACHABLE | #b02a37 |
| TEACH | #9c6f19 |
| ESTOP, ALARM | #a4161a |
| NO_PORT | #6c757d |
| DISCONNECTED | #5c4b8a |
| TOOL_CHANGE | #16697a |
| DISABLED | #495057 |

En modo TEACH el banner usa el color de IDLE con el sufijo TEACHING; cuando el
modo base es TEACH y el modo es otro, dice "modo, enseñando". El banner completo
(pestaña Estado) añade el detalle (el mensaje de estado, traducido) y los
permisos de jog, metas y rutinas; el compacto sobre las pestañas Movimiento,
Rutinas y Herramienta muestra solo la franja. Un punto rojo (hueco si el modo
base no es TEACH) con "REC n" aparece cuando hay una sesión de enseñado activa.

## La pestaña Estado

![La pestaña Estado con el simulador conectado y el brazo en HOME](../../media/barc_status_es.png)

En orden: Modo, Alarmas, Enlace, Posición, Juntas, y la casilla Avanzado, que
muestra Drivers, Modo de control y Nodos.

### El panel del enlace

- "Conectar por": un combo (seleccionar, Simulador, USB, WiFi; tabla `kPortSides`
  en `link_port.cpp`), el botón Abrir o Cerrar (pendiente durante 3000 ms tras
  una pulsación), una segunda fila con el combo de opciones, un botón de
  volver a buscar y, solo para el simulador, un botón Carpeta para la carpeta de
  mundos.
- La etiqueta y el detalle del enlace, una barra de ocupado, la etiqueta del
  botón físico, la etiqueta de la trama, la edad de la última trama (se muestra
  desde 1.5 s), un cuadro de cómo conectar (solo cuando hace falta ayuda), la
  línea del firmware y la línea de disponibilidad en rojo:
  "Cannot be armed. Failing: ..." con los nombres `check_can`, `check_node`,
  `check_encoders`, `check_drivers`, `check_tilt`, `check_config`, `check_stop`,
  seguida de la franja de drivers.
- Barras de señal: 4 desde -55 dBm, 3 desde -65, 2 desde -75, en otro caso 1.
- Cerrar se atenúa mientras el brazo se mueve en CONNECTED.
- Fases mostradas: sin puerto, conectando, conectado, enlace perdido (con "intento
  N de M"), cerrando, fallido.
- Si `/system_state` se detiene, el panel conserva el puerto.

### Una conexión es una sesión

Cuando `/link_state.session` cambia (cualquier cambio, no solo un aumento), o la
fase sale de CONNECTED, el `Bridge` borra sus lecturas (`clearReadings`): el
buffer TF, las juntas, la falla del brazo y los encoders. En una sesión nueva
además olvida los latidos de los nodos que no están en `known_nodes`, emite
`sessionStarted` antes de `portChanged`, y la vista reinicia el tiempo de RViz.
`/arm_readiness` no se borra. Las juntas, los encoders y la punta muestran guiones
fuera de CONNECTED; una punta de más de 1 s o no válida también muestra guiones.

### Posición

Cuatro líneas: WPos (el espacio de trabajo activo), origen del TCP, MPos, BPos, y
una nota. Solo se muestran coordenadas cartesianas. El combo de espacio de trabajo
lista Absoluto, Relativo 1 a 3, máquina y base, y envía `set_work_space abs` o `N`.

### Juntas y Fijar cero

La tabla muestra el ángulo de cada junta; las columnas enc, modo y cero aparecen
solo en el brazo real (USB o WiFi). La columna enc es el ángulo del encoder menos
su cero, en gris cuando el encoder no es válido. La etiqueta de modo es una de
lazo abierto (gris), lazo cerrado (verde), cerrado (corriendo abierto) (ámbar).

**Fijar cero** (`zeroBlocked`, `joints_panel.cpp`) se rechaza en la ventana, con
el motivo como ayuda emergente, cuando:

1. no es el brazo real, o no está en CONNECTED, o no hay estado (`real_arm_only`);
2. un cero (de cualquier junta) sigue esperando su respuesta (`zero_block_pending`);
3. el brazo se está moviendo (`drv_block_moving`);
4. el encoder de la junta no es válido (`zero_block_invalid`).

No se rechaza por estar armado. Cuando se permite, pregunta antes (una advertencia,
No por defecto), y luego envía `zero_joint jN`; una marca pendiente se borra a los
6 s o con la respuesta.

### Drivers (Avanzado)

`driversBlocked`: se rechaza salvo que sea el brazo real, CONNECTED y con estado
(`real_arm_only`); se rechaza con un paro enclavado (`drv_block_stop`) o mientras
el brazo se mueve (`drv_block_moving`). Armado o desarmado no importa. Las
casillas muestran los bits de `ArmReadiness.drives` y vuelven a ellos de
inmediato; un clic pregunta antes (una advertencia, No por defecto) y luego envía
`set_driver jN:on` u `off`. El botón de los seis alterna: con todos encendidos
ofrece desenergizar todos, en otro caso energizar todos, y envía `set_driver
all:on` o `all:off`. Una línea ámbar dice "drivers on by hand" cuando
`drivers_by_hand` está activo en el brazo real.

### Modo de control (Avanzado)

`controlModeBlocked` devuelve el primero de: no es el brazo real, CONNECTED y con
estado (`real_arm_only`); el firmware es conocido y el contrato no coincide
(`ctl_block_contract`); no hay datos de encoder (`ctl_block_no_data`); un cambio
pendiente (`ctl_block_pending`); los drivers habilitados (`zero_block_armed`); el
brazo en movimiento (`drv_block_moving`). Las casillas J1 a J6 muestran el modo de
la placa hasta que se edita una; Aplicar se habilita solo cuando la edición
difiere de la placa; un botón de alternar pone todas en abierto o todas en
cerrado. Una confirmación (una advertencia, No por defecto) precede a
`control_mode closed:none`, `closed:all` o `closed:j1,j2,...`. La marca pendiente
se borra a los 6 s; un rechazo del router la borra y conserva la elección. Una
línea lista en ámbar las juntas "corriendo abiertas" (lazo cerrado pedido pero no
activo).

### Nodos (Avanzado)

Cuatro grupos: en marcha; iniciando (un nodo en el grafo sin latido); centrales y
DOWN (rojo); ausentes (gris). El estado de un nodo en marcha se colorea ok,
degradado u ocupado.

## La pestaña Movimiento

![La pestaña Movimiento: posición, pad de jog, paso y metas](../../media/barc_motion_es.png)

- **Pad de jog**: una cuadrícula de 3 por 3, con las esquinas enviando ambos ejes
  en una sola petición (`+x+y`) y HOME en el centro; RX, RY y RZ con más y menos.
  Los botones mantenidos repiten tras 400 ms cada 250 ms.
- **Juntas**: más y menos por junta, y un campo (Enter envía `joint jN:deg`).
- **Pasos**: un paso lineal y uno angular, tomados de `jog_steps_mm` y
  `jog_steps_deg`, siendo el primero elegido la entrada más cercana a 1. Un cambio
  envía `set_jog_step`; el paso inicial no se envía al inicio. x10 y /10 actúan
  solo sobre el paso lineal.
- **Unidades**: un botón alterna grados y radianes para toda la ventana
  (internamente siempre grados; 2 decimales para grados, 3 para radianes).
- **Metas**: PTP o LIN (CIRC y sus campos están deshabilitados); campos de
  posición y orientación (un campo vacío significa no pedido); Tomar actual copia
  WPos; Limpiar; Ir envía `move`. Una lista de sesión de hasta 10 puntos guardados,
  no conservados entre sesiones: Añadir guarda el punto escrito con su espacio de
  trabajo, Borrar quita el punto cuyas cifras coinciden. Cargar un punto pide su
  espacio de trabajo y espera a que el estado lo confirme. El mando puede pulsar
  estos botones.

## La pestaña Rutinas

![La pestaña Rutinas con la rutina de ejemplo cargada](../../media/barc_routines_es.png)

Dos subpestañas, Biblioteca y Enseñar.

**Biblioteca**: un combo de rutinas (un signo de advertencia delante de una rota,
el motivo al pasar el cursor), un botón de recargar y un botón Carpeta, la
descripción, la tabla de pasos (filas rojas para los pasos que no pueden
ejecutarse), una etiqueta de problemas, y Declarar herramienta
(`routine_edit declare_tool`). El panel de ejecución muestra una franja, la
acción "N de M", una barra de progreso y la tabla de valores de la rutina (oculta
cuando está vacía), que queda sobre los controles de transporte. Los controles:
reproducir, pausa y paro, Desde el paso, Cíclico, Ir al punto, y los deslizadores
de velocidad y aceleración (5 a 100 por ciento, por defecto 50 y 20). Reproducir
reanuda una rutina en pausa, en otro caso envía
`run_routine routine:loop:from:speed:accel`. El botón Ejecutar da su motivo como
ayuda emergente cuando está bloqueado: sin rutina, sin leer, problema de
herramienta, pasos no válidos, vacía, ya en ejecución, sin permiso
(`allow_routine`) o modo TEACH. Ir al punto es solo para puntos enseñados. Un
botón Ver aparece cuando la rutina en ejecución no es la seleccionada.

**Enseñar** (`TeachTab`): nueva y abrir; la línea de estado; reanudar, terminar y
descartar; la tabla del borrador, donde la fila elegida es el cursor; el cuadro
del paso (nombre, PTP o LIN, velocidad 5 a 100 por ciento con una casilla "de la
rutina", espera 0 a 600 s en pasos de 0.5, descripción, Aplicar); el cuadro del
empalme (un porcentaje de 1 a 100, por defecto 25, limitado a `BLEND_MAX_PERCENT`
de `RoutineStep.msg`, con los milímetros de cada esquina a partir de la FK);
ensayar anterior, ir a y siguiente; guardar punto, herramienta, re-enseñar,
borrar, subir y bajar. Re-enseñar, borrar y descartar preguntan antes. `TeachMini`
es un panel sin marco en la parte superior izquierda de la vista 3D con el
cursor y las mismas acciones, que se muestra mientras hay una sesión abierta y la
página Enseñar no. Un borrador pendiente hace que la ventana pregunte una vez si
reanudarlo o descartarlo.

## La pestaña Herramienta

![La pestaña Herramienta con la pinza AR4 montada](../../media/barc_tool_es.png)

Se construye a partir de la ficha de la herramienta montada (`/tool_state`,
`/tool_library`). Los botones de la herramienta se permiten salvo que no haya
herramienta, esté ocupada, o el modo sea AUTO. Cambiar la herramienta (Montar,
Retirar, ambos preguntan antes) requiere que no esté ocupada y que no haya estado
o que el modo sea IDLE o DISABLED sin paro enclavado. Una fila de la biblioteca
tiene un botón Carpeta. Forzar una entrada se ofrece cuando el driver de la
herramienta es simulado (`tool_->simulated`). Guardar como acción guarda el
valor actual como una acción. Los botones envían `tool [action[:value]]`,
`tool_set name=value` y `set_tool`.

## La vista 3D

`view.cpp`: un `rviz_common::RenderPanel` en la ventana, con su propio nodo
`barc_gui_view`. Displays: Grid; Robot (`/robot_description`); Tool
(`/tool_description`); TF (apagado por defecto); Axes "TCP" (apagado por defecto,
marco de referencia `tcp_frame`, longitud 0.12, radio 0.006). Solo se monta la
herramienta MoveCamera. La cámara orbital parte con yaw 0.785, pitch 0.615,
distancia 2.2, punto focal z 0.4. Los displays del robot y de la herramienta se
habilitan solo en CONNECTED. Una etiqueta sobre la vista dice por qué no hay
modelo: conectando, sin enlace, cerrando, sin respuesta o sin modelo (la rueda
gira mientras se conecta, se cierra o se pierde el enlace). `View::start()` se
ejecuta después de mostrar la ventana (`win->startView()`). `View::release()` es
idempotente; se llama desde `~View`, desde `Window::releaseResources` en
`aboutToQuit` y desde `closeEvent`.

## El mapa del mando

Ayuda > Mapa del mando: una ventana de herramientas sin marco sobre la parte
superior derecha de la vista, con un ancho de seis décimas del de la vista,
limitado a 560 a 860, con la opacidad `kBoxOpacity` (0.6). Muestra "no pad"
cuando no llega `/joy` durante 1500 ms, y la marca del driver a partir del latido.
Las líneas guía de las etiquetas a los controles siguen carriles (`kRoutes` en
`pad_canvas.cpp`); `test_pad_map` los comprueba.

## Cierre y reinicio

**Cerrar** (`Window::closeEvent`): si se usó `/gui_off`, o `stop_command` está
vacío, la ventana se cierra sola (`releaseResources`). En otro caso un diálogo
pregunta con Cerrar BARC (aceptar) y Cancelar (por defecto). Añade una advertencia
si el modo es JOG, MOVE o AUTO y, si hay una sesión de enseñado activa o con un
borrador pendiente, una nota y una casilla "descartar el borrador". Al aceptar con
la casilla marcada envía `teach_discard` y espera 600 ms, luego libera la vista,
ejecuta `bash -lc "<stop_command>"` desacoplado y cierra. Cancelar ignora el
evento.

**Reiniciar la capa** (`window_restart.cpp`): presente solo si `restart_command`
está definido. Tras una pregunta de sí o no ejecuta el comando desacoplado y
muestra una lista no modal de los nodos que estaban vivos en ese momento, cada uno
ok o esperando. Se cierra cuando se vio caer a alguien y cada nodo de la lista ha
vuelto; tras 90 s con alguno faltando añade la línea `restart_slow` al encabezado
del diálogo.

## Pruebas

Cinco ejecutables gtest (`colcon test --packages-select barc_gui`); ninguno
necesita pantalla.

| Ejecutable | Qué comprueba |
|---|---|
| `test_texts` | La tabla está completa en ambos idiomas con los mismos marcadores; el número de claves está fijado; el cambio de idioma; `<key?>` para una clave que falta; marcadores posicionales. |
| `test_keys` | Lee las fuentes: cada `T("key")` existe en la tabla; ninguna clave queda sin usar salvo que esté en `kept()`; las claves conservadas existen. |
| `test_pad_map` | Cada control con etiqueta tiene una línea guía; las líneas van rectas o a 45 grados, no se tocan entre sí y se mantienen alejadas de otros controles. |
| `test_status_logic` | `drivesLook`, `driversBlocked`, `zeroBlocked`, `controlModeBlocked`, `controlModeToggle`, `controlModeArgument`, `controlModeKey`, `allDriversToggle`, `checkKey`, y que cada clave que devuelven esté en la tabla. |
| `test_commands` | El catálogo carga con uso, grupo y resumen en ambos idiomas; la sección `gui` es igual a lo que responde `localCommand`; búsquedas con y sin la barra; búsqueda sin acentos; temas; completados; un archivo ilegible lo dice. |
