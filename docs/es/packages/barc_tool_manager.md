> English version: [../../en/packages/barc_tool_manager.md](../../en/packages/barc_tool_manager.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_tool_manager

**La biblioteca de herramientas, la herramienta montada en el brazo y lo que esa herramienta está haciendo.**

Una herramienta **no es un accesorio**. Fija el punto de trabajo contra el que se enseñó cada rutina, y su masa cuenta contra lo que el brazo puede cargar. Cambiar de herramienta cambia ambas cosas.

Cómo describir una herramienta (los bloques de una ficha, cada campo, los puertos, los ejemplos) está escrito para quien escribe una, en [`projects/barc/config/tools/README.md`](../../../projects/barc/config/tools/README.md). Esta página explica cómo funciona el nodo que está detrás.

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_tool_manager/`, y el módulo Python es `barc_tool_manager/` dentro de ella. La clase del nodo se arma a partir de clases parciales (mixins), una por responsabilidad. Comparten el estado de un solo objeto, y cada una lista en el docstring de su módulo los atributos del nodo que lee y escribe. Cada función se describe en el archivo donde vive.

| Archivo | Responsabilidad |
|------|----------------|
| `tool_manager_node.py` | El mapa del nodo: encabezado, importaciones, la clase que reúne las clases parciales, sus conexiones (`__init__`: cada parámetro, publicador, suscripción, servicio y temporizador) y `main`. |
| `motion.py` | Puro, sin ROS. Una salida en camino: dónde está, calculado a partir de su inicio, su destino y el tiempo (`_Motion`). |
| `library.py` (`LibraryMixin`) | La carpeta de fichas y los puertos del brazo: crear una biblioteca inicial, volver a leer la carpeta cuando cambia, revisar cada ficha y su modelo; el temporizador de 2 s. |
| `editing.py` (`EditingMixin`) | El servicio `~/edit_tool`: revisar, guardar, renombrar y borrar una ficha; guardar las salidas como una acción. |
| `fitting.py` (`FittingMixin`) | Qué herramienta está montada: `~/set_tool`, montar, volver a montar desde una ficha editada, quitar; levantar y bajar el nodo de una herramienta externa. |
| `tcp.py` (`TcpMixin`) | Dónde están el punto de trabajo y el modelo de la herramienta en la brida: `/tf_static` `end_efector -> tcp` y el archivo con el que arranca `move_group`. |
| `model_view.py` (`ModelViewMixin`) | El modelo de la herramienta montada: `/tool_description`, sus juntas en `/tf_static`, y en Gazebo mover sus juntas y leerlas de vuelta. |
| `channels.py` (`ChannelsMixin`) | Las salidas y entradas de la ficha montada y dónde está cada salida: sujeción, tiempo de recorrido, fijar salidas (la entrada común del driver). |
| `firmware_driver.py` (`FirmwareDriverMixin`) | El lado ROS del driver de firmware: `/arm_tool_config`, `/arm_tool_outputs`, lectura de `/arm_tool_status`, entradas que quedan obsoletas. |
| `actions.py` (`ActionsMixin`) | El servicio `~/command`: ejecutar una acción (en pines, o reenviada al nodo de una herramienta externa) y fijar un canal a mano. |
| `own_action.py` (`OwnActionMixin`) | Qué acción significa una pulsación de "la herramienta": el par toggle, y si una acción no cambiaría nada. |
| `link.py` (`LinkMixin`) | Seguir `/link_state`: qué driver (simulado o de firmware), si se pueden forzar las entradas, el `simulated` del nodo externo. |
| `stop.py` (`StopMixin`) | Seguir `/system_state`: el paro que se enclava (el `on_estop` de cada salida, una acción en curso termina) y el brazo habilitado. |
| `initial.py` (`InitialMixin`) | La acción `initial` de la ficha: cuándo corresponde y cuándo puede ejecutarse. |
| `messages.py` (`MessagesMixin`) | Los dos mensajes enclavados construidos con el estado del nodo: `/tool_state` y `/tool_library`. |
| `tool_schema.py` | Puro, sin ROS ni archivos. La definición del formato de la ficha: las revisiones, la calibración, las acciones, volcar y agregar una acción al texto de una ficha. Un solo archivo porque cada sección sirve a esa única interfaz. |
| `firmware.py` | Puro, sin nodo ROS. Una ficha como valores crudos y los mensajes del firmware. |
| `external.py` | Una herramienta externa tal como este nodo la maneja: sus entradas `start`, su nodo, sus acciones. |
| `launch/tool_manager.launch.py` | Archivo de lanzamiento. |
| `test/` | Pruebas del nodo, de los módulos puros y la verificación de flake8. |

## Interfaces

### Publica
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/tool_state` | `barc_interfaces/ToolState` | **Enclavado**, en cada cambio y cada 2 s, y cada 50 ms mientras una salida se mueve: la herramienta montada, su montaje, la carga útil restante, el valor de cada canal en su unidad, las acciones y lo que haría ahora la tecla de herramienta. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | **Enclavado**, en cada cambio de la biblioteca: cada ficha con su texto y sus errores, y los puertos del brazo. |
| `/ui/event_log` | `barc_interfaces/EventLog` | El resultado de cada acción, cada rechazo de `~/command`, `~/set_tool` y `~/edit_tool` (una revisión no se registra), y los cambios de herramienta y de biblioteca. |
| `/tf_static` `end_efector -> tcp` | `tf2_msgs/TFMessage` | **Enclavado.** Enviado al arrancar y en cada cambio de herramienta. Ver abajo. |
| `/tool_description` | `std_msgs/String` | **Enclavado.** El URDF de la herramienta montada colgado de `end_efector`, para la vista 3D; sin modelo, solo `end_efector`. |
| `/tf_static` las juntas del modelo | `tf2_msgs/TFMessage` | `end_efector -> <root>` y cada junta del modelo, las móviles a partir del `joint` de las salidas; se envía de nuevo con cada `/tool_state`. Estático por la misma razón que el TCP. |
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | **Enclavado** (RELIABLE, TRANSIENT_LOCAL, profundidad 1). Los puertos para la herramienta montada, crudos, con un `seq` creciente; ver *El driver de firmware*. |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | RELIABLE, profundidad 10. Uno por `set`, solo en el driver de firmware. |
| `/tool_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Las juntas de la herramienta en Gazebo; ver *La herramienta en Gazebo*. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | El latido del nodo para el watchdog. |

### Se suscribe a
| Tópico | Para qué |
|-------|----------|
| `/system_state` | Cuando el paro se enclava, cada salida hace lo que dice el `on_estop` de su ficha; `drives_enabled` al subir vuelve a enviar `/arm_tool_config` y hace que corresponda la acción `initial` de la ficha. El modo y el paro deciden si se puede cambiar de herramienta. |
| `/link_state` | El puerto: forzar entradas solo en SIM; el driver de firmware en USB y WIFI. Que el puerto esté conectado y que el simulador se esté recargando decide cuándo se ejecuta la acción `initial`. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus`, RELIABLE, profundidad 10 (10 Hz): las entradas en el driver de firmware, y lo que la placa hizo por su cuenta. |
| `/tool_state_broadcaster/joint_states` | `sensor_msgs/JointState`: dónde tiene Gazebo las juntas de la herramienta. |

### Servicios
| Servicio | Tipo | Propósito |
|---------|------|-----------|
| `~/command` | `barc_interfaces/ToolCommand` | Ejecutar una acción de la herramienta montada, o fijar un canal a mano. |
| `~/set_tool` | `barc_interfaces/SetTool` | Montar una herramienta, o quitar la montada. |
| `~/edit_tool` | `barc_interfaces/EditTool` | Revisar una ficha (`OP_VALIDATE`), guardar o borrar una, o agregar las salidas tal como están como una acción de la herramienta montada. |

### Quién puede pedir, y qué se rechaza

Todo lo que cambia algo pasa por la puerta (`input_router`): `tool` y `tool_set` llaman a `~/command`, `set_tool` llama a `~/set_tool`, y `tool_save`, `tool_delete` y `tool_save_action` llaman a `~/edit_tool`. Los rechazos de la puerta, de `_tool_refused` de `input_router`:

- **Operar la herramienta** (`tool`, `tool_set`) se rechaza durante TOOL_CHANGE y mientras corre una rutina (AUTO). **No** se rechaza con el paro enclavado (ver *El paro*).
- **Montar o quitar una herramienta** (`set_tool`) se rechaza con el paro enclavado ("release it first"), durante TOOL_CHANGE, en AUTO, en JOG o MOVE, y en cualquier otro modo salvo IDLE y DISABLED. No mira qué drivers están encendidos a mano. También se rechaza mientras una sesión de enseñanza guarda puntos enseñados con la herramienta, o quedó con ella un borrador de enseñanza sin terminar.
- Las tres operaciones de edición (`tool_save`, `tool_delete`, `tool_save_action`) no tienen rechazo en la puerta; el nodo las revisa.

El nodo rechaza también `~/set_tool`, quienquiera que lo llame (`_srv_set_tool` en `fitting.py`): con el paro enclavado, con el modo (una vez que se oye `/system_state`) en cualquiera salvo IDLE o DISABLED, y con una acción en curso. El modo no se revisa antes de oír `/system_state`, de modo que el nodo solo, en una prueba o un script, puede montar una herramienta. `~/command` rechaza una segunda acción mientras corre una.

## Parámetros

| Nombre | Valor por defecto | Notas |
|------|---------|-------|
| `library_dir` | `""`; el archivo de lanzamiento pasa `data_path("tools")` | La carpeta de fichas, `~/.local/share/barc/tools`. Vacío: `$BARC_TOOL_LIBRARY`, luego la carpeta de datos. |
| `ports_file` | `""` | Los puertos del brazo. Vacío: `projects/barc/config/tool_ports.yaml` del repositorio desde el que se compiló. |
| `examples_dir` | `""` | Con lo que empieza una biblioteca nueva. Vacío: `projects/barc/config/tools/`. |
| `fitted_tool` | `""` | Montada al arrancar; vacío para la de `fitted_tool.yaml` (una brida desnuda si no hay ninguna). |
| `flange_frame` | `end_efector` | Donde se atornilla la herramienta. |
| `tcp_frame` | `tcp` | El marco que publica este nodo. |
| `use_sim_time` | `false` en el archivo de lanzamiento | El reloj del puerto, fijado por `restart_clock_nodes.sh` en cada conexión. Ver *El reloj y el TCP*. |

**En cada montaje y cada retiro este nodo anota la herramienta** en `~/.local/share/barc/fitted_tool.yaml` (`barc_utils/fitted.py`: `name`, `tcp_m`, `tcp_rpy_rad`), y con `fitted_tool` vacío monta la herramienta anotada allí: una herramienta sigue atornillada entre reinicios, así que el programa no debe olvidarla. `launch_barc.sh` pasa `fitted_tool:=ar4_gripper` solo cuando ese archivo no existe, en una máquina que nunca ejecutó BARC, y deja el nodo apagado con `--no-tool`; así, en un arranque normal una brida desnuda es algo que se pide y no lo que se obtiene. `restart_app.sh` y los reinicios del reloj leen primero la herramienta en `/tool_state` y ponen exactamente esa; si no pueden leerla, dejan `fitted_tool` vacío y decide el archivo. Los archivos de lanzamiento que inician `move_group` leen el mismo archivo (`barc_utils.fitted.planner_model()`), de modo que el modelo del planificador arranca con el TCP de esta herramienta.

## La biblioteca es una carpeta de fichas

Un archivo YAML por herramienta, `<name>.yaml`, en la carpeta de datos junto a las rutinas: configuración de un brazo particular, no código. Un archivo por herramienta conserva los comentarios y la disposición de cada operador tal como los escribió, y hace de la herramienta algo que se puede copiar y compartir por sí solo.

- **Revisada, toda.** Cada ficha se lee a través de `tool_schema` contra los puertos del brazo, y una con errores queda en la biblioteca, marcada, con sus errores; no se puede montar hasta que se corrija. Un campo que un bloque no conoce es un error, no algo que se ignora: las fichas se escriben copiando bloques.
- **Leída de nuevo cuando cambia.** Cada 2 s se comparan los archivos de la carpeta y sus fechas; una ficha editada a mano está en la biblioteca un momento después. Si es la de la herramienta montada y todavía se lee bien, la herramienta se vuelve a montar desde ella, conservando lo que tienen sus canales. Si tiene errores, la herramienta sigue montada como se leyó, y se registra una advertencia.
- **Creada la primera vez.** Sin carpeta, se copian los ejemplos de `projects/barc/config/tools/`, con su README y las carpetas de modelos junto a las fichas. Si un único `tools.yaml` está junto a la carpeta (en la carpeta de datos), se convierte en una ficha por herramienta y se conserva como `tools.yaml.migrated`: una herramienta así mantiene cada acción como una espera de su duración, y sus salidas las agrega el operador. Sin ejemplos que copiar tampoco, la biblioteca recibe una herramienta, `ar4_gripper`, con dos acciones temporizadas (`FALLBACK_LEGACY` en `library.py`).
- **Escrita completa o nada**: un archivo temporal, luego un renombrado.

Guardar una acción a partir de las salidas (`OP_SAVE_ACTION`) agrega una línea al final del bloque `actions` de la ficha, antes de su `toggle` y `initial`, de modo que la ficha conserva sus comentarios; una ficha cuyo bloque `actions` no es el último se escribe de nuevo completa, y la respuesta dice que se perdieron los comentarios.

## Los puertos

`projects/barc/config/tool_ports.yaml` dice qué ofrece la muñeca: las alimentaciones que puede tomar una herramienta, la carga útil que el brazo puede cargar, y los puertos por nombre: `output1`...`output5` (los pares de una misma porción PWM comparten frecuencia) y `input1`...`input5` (`input3` y `input5` también miden). Una ficha nombra solo estos; los pines detrás de ellos (GP6 a GP15 del nodo RP2040) son del firmware.

## Ejecutar una acción

Una acción ejecuta sus partes en orden:

1. **`set`**, luego su **`then`** si lo tiene: las salidas a valores físicos, **todas a la vez**, cada paso. Un paso dura el tiempo de la distancia del servo más lento a su `speed`, y nunca menos de 0.1 s. Un servo del bloque `squeeze_us` se empuja desde donde lo dejó el último paso, como un paso más. En Gazebo el paso también espera a que las juntas de la herramienta estén en reposo (ver abajo).
2. **`until`**: las entradas se miran cada 50 ms hasta que todas lo digan; si pasa antes `timeout` (2 s cuando la acción no lo indica), la acción **falla**, y dice qué esperaba.
3. **`wait`**: luego esa espera.

Con `wait_for_completion` la llamada responde cuando la acción termina; sin él, de inmediato, y la acción sigue en segundo plano con la herramienta ocupada. Una herramienta ejecuta una acción a la vez.

Sin acción nombrada, la propia de la herramienta: una de su `toggle`, su única acción si solo tiene una, y un rechazo en otro caso (`_own_action` en `own_action.py`). Del par `toggle`, una herramienta en pines hace la segunda cuando la primera no cambiaría nada (sus salidas ya donde las fija la primera, una salida nunca fijada o sin pulso contando en el extremo bajo de su rango) y la primera en caso contrario (`_already_there`): se guía por dónde están las salidas, no por lo que hizo la última vez, de modo que una pinza que arranca cerrada abre en la primera pulsación. Una herramienta externa se guía por la última acción que hizo, la primera desde el reposo: sus salidas son de su nodo. Eso es lo que piden la tecla de herramienta del mando y un paso de herramienta sin nombre.

**La acción inicial** (el `actions.initial` de la ficha, `initial.py`): la hace este mismo nodo, mediante el mismo `_command` que cualquier otra y registrada, para que BARC y la herramienta arranquen en el mismo estado: un servo no se puede leer, solo enviarle. Corresponde cuando `drives_enabled` de `/system_state` sube (el brazo habilitado: el último paso del protocolo de encendido, tras los drivers y el primer HOME), cuando se monta una herramienta (también la recordada al arrancar), y cuando el simulador devuelve el brazo (el `reloading` de `/link_state` vuelve a falso, sus juntas en 0). Se hace en cuanto el puerto está CONNECTED y sin recargar, el brazo está habilitado, el paro no está enclavado y la herramienta no está ocupada; una herramienta externa espera además a que su nodo esté listo (el temporizador de 2 s vuelve a intentarlo). Una vez por ocasión. Una herramienta montada en un brazo DISABLED espera a que se habilite el brazo.

**A mano** (`channel` fijado en la solicitud): una salida se envía a ese valor, limitado a su rango, y se rechaza mientras corre una acción; una entrada se FUERZA a él, solo mientras el puerto del simulador está abierto (`/link_state`), y así es como se prueba un `until` sin el sensor. En cualquier otro puerto se rechaza forzar, y lo forzado se olvida cuando cambia el puerto.

**Dónde está una salida.** A un servo se le envía una posición y llega por sí solo: el pulso ES el destino, y nada lee dónde está en el camino. Así que dónde está se calcula (`_Motion`): desde donde estaba, hacia donde se le envió, al `speed` de la ficha. `ToolChannel` lleva tanto `value` (ahora) como `target`, y `moving`; mientras algo se mueve `/tool_state` sale cada 50 ms, de modo que el menú lo muestra recorrer. Se confía en que el servo va adonde se le envía, tan rápido como dice su ficha, en cualquiera de los dos drivers.

## Una herramienta externa

Una ficha con `driver: external` no tiene pines: su lógica corre en su propio nodo (`config/tools/README.md`, "External tools"; `barc_tool_sdk` es el lado del nodo). `external.py` es el lado de este nodo, con `sheet.py` de `barc_tool_sdk` (el bloque driver y las acciones de la ficha, revisados como `tool_schema` revisa el resto) y `processes.py` (las entradas `start`, el mismo código que usa `check`):

- **Montada**: una vez conocido el puerto, las entradas `start` suben en orden, cada una en un grupo de procesos propio, con `simulated` verdadero en el puerto SIM y `tool` el nombre de la ficha. Luego espera, dentro de `ready_timeout`, a que `<node>/state` diga listo y a que el nodo sirva las acciones de la ficha. Todo en un hilo: `~/set_tool` responde de inmediato ("starting its node"), y `/tool_state` dice cómo va (`external`, `node_ready`, `node_status`). Lo que no sube deja la herramienta montada y no lista, con el motivo.
- **Una acción**: su valor se revisa aquí contra la ficha, luego una meta en `<node>/execute` con el `timeout` de la ficha, cancelada pasado este (con una gracia de 2 s). Su progreso (`progress`, `progress_status`) y sus resultados (`last_values`; `values` en la respuesta de ToolCommand) salen; las lecturas en vivo del nodo son `values` en `/tool_state`.
- **El paro** cancela la meta en curso; el nodo también se detiene por sí solo.
- **Silencio**: sin `<node>/state` por más de 1 s: no listo, dicho una vez.
- **Quitada**, o la ficha editada, o el puerto cambiado entre SIM y uno real: la meta cancelada, las entradas abajo en orden inverso (SIGINT a cada grupo, luego SIGTERM, luego SIGKILL).
- **Matada**: los grupos se anotan mientras corren (`$TMPDIR/barc_tool_groups_<uid>`). `stop.sh` los baja después de sus pasadas, y un tool_manager que arranca recoge lo que dejó uno anterior.

`test/test_external_tool.py` ejecuta el tool_manager real con la ficha del destornillador de ejemplo. Sus cinco pruebas comprueban que: montada, inicia su nodo una vez conocido el puerto (no lista antes, con "port" en su estado; lista después, con las dos acciones de la ficha y sus dos valores de resultado); una acción va al nodo y vuelve con sus resultados, un valor fuera de rango se rechaza aquí, y una acción que no recibe valor rechaza uno; el paro termina una acción a medias, y cambiar de herramienta se rechaza mientras el paro está enclavado; quitada, su nodo baja y su grupo de procesos se borra; matada con SIGKILL, el siguiente tool_manager recoge su grupo.

## El paro

Cuando `/system_state` dice que el paro se enclavó, cada salida de la herramienta montada hace lo que dice su ficha: `hold` se queda, `off` cae (sin pulso, 0 %, inactiva), un valor va allí. Un paro que suelta lo que la herramienta sostiene puede ser peor que el movimiento que detuvo, por lo que es por canal. En el driver de firmware la placa lo hace por su cuenta, sin esperar a este nodo (el `on_estop` de ToolConfig): este nodo solo anota adónde fueron las salidas, y no envía nada.

**El paro detiene la herramienta, no la bloquea.** El `on_estop` se hace una vez, cuando el paro se enclava, y una acción en curso termina allí (para la acción `close` en `ar4_gripper`: `'close' stopped on 'ar4_gripper': the stop latched, each output did its on_estop`): un destornillador o una herramienta en movimiento no debe seguir trabajando. La meta en curso de una herramienta externa se cancela. Después `~/command` se obedece como siempre, con paro o sin paro: el operador puede abrir la pinza desde BARC (el `tool` y `tool_set` de la puerta; la pestaña Herramienta de la GUI), y en el driver de firmware va como ToolOutputs, que la placa obedece durante el paro (`ToolOutputs.msg`: solo los rechaza con el bus CAN caído). Solo sin BARC o sin el bus CAN queda como única vía el modo seguro del nodo (E1+E6). Cambiar de herramienta sigue rechazado con el paro enclavado.

## El driver es independiente de la ficha

Este nodo sabe qué ES una herramienta y ejecuta lo que se le pide en valores **físicos**. Convertirlos en pulsos en pines es trabajo de un driver:

- **simulado**: las salidas son lo que se les fijó, las entradas leen lo que se fuerza a mano, y `ToolState.simulated` lo dice (la pestaña Herramienta lo muestra);
- **el del firmware**: las mismas llamadas, `_set_outputs` enviando los valores CRUDOS de todas las salidas de un `set` en un solo comando (BARC, micro-ROS, ESP32-P4, CAN, RP2040), y las entradas leídas del estado periódico de la placa. Antes de eso, bajan el modo de cada puerto, la frecuencia, los límites crudos y lo que hace en el paro, en una pérdida de CAN y en el modo seguro; el RP2040 se limita a ellos y los aplica por su cuenta. Más abajo, *El driver de firmware*.

Cuál se elige lo decide el puerto de `/link_state`: **SIM y sin puerto, el simulado; USB y WIFI, el del firmware**. Un cambio de puerto empieza el nuevo desde cero (las entradas forzadas o leídas se olvidan).

La biblioteca, el menú y las rutinas no cambian entre los dos.

## El driver de firmware

`firmware.py` es su lado puro (una ficha como valores crudos, los mensajes); `firmware_driver.py` es su lado ROS (`_send_config`, `_send_outputs`, `_on_tool_status`). Este nodo nunca habla con el firmware: `arm_control` es el único que lo hace, y retransmite tres tópicos fijos del host a los del propio nodo del firmware:

| Tópico del host | Tipo | Sentido | QoS | Qué |
|------------|------|-----|-----|------|
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | hacia el firmware | RELIABLE, TRANSIENT_LOCAL, profundidad 1 | Cómo se usan los diez puertos. arm_control guarda el último y lo envía de nuevo a cada sesión nueva del firmware (una placa que se reinició no sabe nada). |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | hacia el firmware | RELIABLE, profundidad 10 | Un `set`. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus` | desde el firmware | RELIABLE, profundidad 10 | Los puertos como los tiene la placa, 10 Hz. |

**Los puertos.** T1..T10 del contrato son GP6..GP15 del nodo RP2040; cuál de los puertos de BARC es cuál sale del `gp` de `tool_ports.yaml` (índice de puerto = `gp` - 6). En el `tool_ports.yaml` del repositorio, `output1`..`output5` son T1..T5 (los pares A = T1/T2 y B = T3/T4 comparten frecuencia PWM; T5 es el par C solo) y `input1`..`input5` son T6..T10. Un `tool_ports.yaml` cuyo `gp` falta, queda fuera de GP6..GP15 o se repite deja al driver de firmware sin configuración (registrado al arrancar); al driver simulado no le importa.

**Valores crudos** (la calibración de la ficha, en ambos sentidos, `firmware.py`):

| Señal | Modo | Crudo | Desde la ficha |
|--------|------|-----|----------------|
| salida `servo` | `MODE_SERVO`, 50 Hz | pulso [us] | el crudo de la calibración; límites: `range` a través de la calibración, nunca más allá de `pulse_us` |
| salida `pwm` | `MODE_PWM`, `freq_hz` | ciclo de trabajo [por mil] | el crudo de la calibración es %, por 10; límites: `range` a través de la calibración |
| salida `digital` | `MODE_DIGITAL_OUT` | 0 / 1 | verdadero/activo = 1; límites 0..1 |
| entrada `digital` | `MODE_DIGITAL_IN` | nivel 0 / 1 | `active: high` (por defecto) lee 1 como activo, `active: low` lee 0 como activo |
| entrada `pwm_in` | `MODE_PWM_IN` | ciclo de trabajo [por mil] | dividido por 10 hacia el % de la calibración |
| entrada `frequency` | `MODE_FREQUENCY_IN` | Hz | hacia la calibración (uint16: como máximo 65535 Hz) |
| un puerto que la ficha no usa | `MODE_OFF` | ninguno | sin pulso, alta impedancia |

Los valores se redondean a unidades crudas enteras y se limitan a los límites del puerto antes de enviarse; la placa limita de nuevo.

**ToolConfig.** Se envía siempre en `/arm_tool_config` y cualquiera sea el puerto (de modo que el mensaje enclavado es siempre el de la herramienta montada):

- cuando se monta una herramienta, la montada se vuelve a montar (su ficha editada), o se quita. Con **ninguna herramienta, o una herramienta externa** (su nodo maneja su propio hardware), cada puerto es `MODE_OFF`;
- cuando el puerto pasa a USB o WIFI;
- cuando `SystemState.drives_enabled` sube (el brazo armado);

cada una con un `seq` uno más que el anterior. `seq` empieza en 1 con cada arranque de este nodo: **compáralo por cambio, no por crecimiento** (como `LinkState.session`). Por puerto lleva el modo, `frequency_hz` (SERVO y PWM; 0 en otro caso), `raw_min`/`raw_max` (salidas; 0 para entradas y puertos sin uso), y tres comportamientos de cada salida, cada uno una acción (`ACTION_HOLD`, `ACTION_OFF`, `ACTION_VALUE`) y un valor crudo:

| ToolConfig | Cuándo lo aplica la placa | Desde la ficha | Sin decir |
|------------|---------------------------|----------------|--------|
| `on_estop`, `estop_value` | el paro de emergencia del brazo se activa | el `on_estop` de la salida | `hold` |
| `on_can_loss`, `can_loss_value` | el nodo ya no oye a la central (CAN en silencio) | el `on_can_loss` de la salida | `hold`: el servo de una pinza mantiene su lugar, no suelta la pieza (ver [`can_protocol.md`](../firmware/can_protocol.md), "The tool") |
| `safe_mode`, `safe_value` | E1+E6 del nodo mantenidos 1 s con el bus caído | el bloque `safe_mode` de la herramienta, la entrada de la salida | `hold` en cada puerto = la herramienta no tiene modo seguro |

Las entradas y los puertos sin uso: `ACTION_HOLD`, valor 0, en las tres.

**Las claves de la ficha para estos comportamientos** (opcionales; un campo que un bloque no conoce sigue siendo un error):

| Clave | Dónde | Valores | Por defecto | Notas |
|-----|-------|--------|---------|-------|
| `on_estop` | cada salida | `hold`, `off`, o un valor | `hold` | Qué hace la salida cuando el paro se enclava. |
| `on_can_loss` | cada salida (`servo`, `pwm`, `digital`) | `hold`, `off`, o un valor dentro del rango del canal (en su unidad; `true`/`false` para una salida digital) | `hold` | Qué hace el nodo con esa salida por su cuenta cuando el bus se queda en silencio. |
| `safe_mode` | un bloque propio, entre `inputs` y `streams` | `{output: hold \| off \| value, ...}` nombrando salidas de la herramienta | sin bloque: sin modo seguro | Lo ejecuta E1+E6 del nodo con el bus caído, para soltar una pieza antes de rearmar: para una pinza, su valor de apertura. Una salida que no nombra se mantiene. Un bloque vacío, un nombre que no es una salida, un valor fuera de rango: errores. No se permite en la ficha de una herramienta externa. |

Los tres (`on_estop`, `on_can_loss`, una entrada de `safe_mode`) toman los mismos valores con el mismo significado: `hold` se queda como está; `off` es sin pulso (servo: flojo), 0 % de ciclo de trabajo (pwm), inactiva (digital); un valor va allí, a través de la calibración. YAML lee un `off` sin comillas como falso y `on` como verdadero: para un servo o pwm falso significa `off`, verdadero es un error; para una salida digital verdadero y falso son sus valores, y falso es lo mismo que `off`. Una pinza que abre en su modo seguro y se mantiene en una pérdida de CAN:

```yaml
outputs:
  jaw:
    port: output1
    signal: servo
    # ... pulse_us, calibration, range, speed ...
    on_estop: hold
    on_can_loss: hold         # the default, written for whoever reads it

safe_mode:
  jaw: 27.7                   # open: let the part go before rearming
```

La pinza AR4 de `projects/barc/config/tools/` está en pines y tiene este bloque: `safe_mode: {jaw: 27.7}`, su valor de apertura, y `on_can_loss: hold` en su mandíbula. Las fichas de ejemplo de `barc_tool_examples` no están en pines (su pinza y su destornillador son externos), así que no llevan `safe_mode`.

**ToolOutputs.** `_set_outputs` con el driver de firmware envía **un ToolOutputs por `set`** (el `set` de una acción, su `then`, su squeeze, un canal a mano): el valor crudo de cada salida del set en su puerto, `mask` con el bit p para el puerto T(p+1) de cada una de ellas y solo ellas, y un `seq` uno más que el anterior (desde 1 en cada arranque; compáralo por cambio). No se envía nada para una herramienta externa, sin herramienta, ni en el driver simulado. La placa lo obedece con o sin el brazo armado, también mientras el paro se mantiene (solo lo rechaza con su enlace caído).

**Dónde está una salida** sigue como en el driver simulado: se confía en que un servo va adonde se le envía, a la `speed` de su ficha (`_Motion`); el estado de la placa no se usa para ello, ya que la posición de un servo no se puede leer y el estado informa el pulso enviado. La única excepción: cuando el estado dice que el nodo movió las salidas **por su cuenta** (`SITUATION_CAN_LOSS`, `SITUATION_SAFE_MODE`), donde las puso (los valores crudos del estado a través de la calibración) pasa a ser donde están, de modo que el menú y el toggle se guían por dónde las tiene la placa.

**Las entradas** son los valores crudos del estado a través de la calibración. Hasta el primer estado de una sesión, y cuando no llega ninguno por 1 s (`STATUS_STALE`, registrado una vez), son **desconocidas** (`ToolChannel.known` falso), y un `until` espera sobre ellas como sobre una condición falsa. Forzar una entrada a mano sigue siendo solo del simulador.

**La situación de la placa** (`ToolStatus.situation`: normal, paro, pérdida de CAN, modo seguro) se registra una vez en cada cambio.

Lo que el nodo no hace con la respuesta de la placa:

- `ToolStatus.config_seq` y `outputs_seq` no se comparan con lo enviado; una acción cuenta como hecha cuando pasó su tiempo, como en el driver simulado.
- El `pull` de una entrada digital (`up`, `down`, `none`) no tiene campo en ToolConfig (versión 2 del contrato): se revisa en la ficha y no se envía.
- El modo seguro es una posición de las salidas; ToolConfig no lleva un protocolo para él.

## La herramienta en Gazebo

En el puerto SIM la herramienta está en la física. Sus juntas se mueven desde aquí como un servo: los valores de las salidas, a la velocidad de la ficha, convertidos en posiciones de junta mediante el `joint` de cada salida (`q = value * per_unit + offset`) y enviados a `tool_controller` en `/tool_controller/joint_trajectory` (un punto un poco adelante, 0.1 s: el movimiento ya está dosificado aquí), también las juntas mimic. Lo que las juntas alcanzan de verdad vuelve en `/tool_state_broadcaster/joint_states`, y eso es lo que dibuja la vista 3D, así que una mandíbula detenida por una pieza se muestra detenida. Una lectura de más de 0.5 s no se usa y la vista vuelve a las salidas. Un `set` termina cuando las juntas de la herramienta están en reposo (menos de 0.002 m/s o rad/s por 0.1 s), como máximo 1.5 s más allá del tiempo estimado: las mandíbulas siguen a través de un PID y se retrasan un poco, y una rutina que avanzara levantaría antes de que agarren. El `model` de la ficha se lee y se revisa con la ficha: un modelo que no se puede usar es un error de la ficha. Va al planificador congelado abierto, en los archivos con los que se inicia `move_group` (`barc_utils.fitted`), y a la vista tal como es.

## El TCP es una transformación estática, enviada de nuevo cuando cambia la herramienta

`end_efector -> tcp` sale en `/tf_static` **una vez al arrancar y una vez por cada cambio de herramienta** (cada montaje, cada retiro, y un nuevo montaje desde una ficha editada), y en ningún otro momento. Las transformaciones estáticas valen para todo el tiempo, así que la marca de tiempo no importa, y `/tf_static` está enclavado, así que quien empiece a escuchar más tarde recibe el TCP actual sin esperar nada.

Estática, no una transformación dinámica, porque este nodo cambia de reloj en cada conexión (`link_manager` lo reinicia con el reloj del puerto): un `tcp` dinámico quedaría en dos líneas de tiempo en cada búfer que sobrevive al cambio (`move_group`, RViz, la GUI) y saldría como `TF_OLD_DATA` y un `tcp` mal ubicado.

Un TCP estático sí se mueve cuando cambia la herramienta, con un cuidado. tf2 reemplaza una transformación estática por la siguiente para el mismo hijo, pero el `StaticTransformBroadcaster` de rclpy solo agrega un `child_frame_id` que no ha visto antes y en otro caso vuelve a publicar el **primer** mensaje que recibió para ese hijo, de modo que enviar un nuevo `TransformStamped` para `tcp` no cambia nada. El nodo, por lo tanto, mantiene un mensaje durante toda su vida y lo reescribe en su sitio antes de cada envío (`_publish_tcp` en `tcp.py`); el broadcaster guarda ese mismo objeto, de modo que lo que vuelve a publicar es siempre la herramienta montada en ese momento. Las juntas del modelo se mantienen del mismo modo, un mensaje por marco hijo. Construye un mensaje nuevo por envío y el TCP nunca se mueve.

Esta transformación es **la verdad declarada** sobre el TCP: la GUI, `mode_manager` y `motion_controller` la leen, y el jog en el marco de la herramienta y las metas relativas a la herramienta se resuelven a través de ella, de modo que una herramienta distinta cambia adónde apuntan sin cambiar código. El planificador tiene su propia copia, el enlace `tcp` del modelo de MoveIt, construida desde `fitted_tool.yaml` cuando arranca `move_group`; tras un cambio `motion_controller` ve que los dos no coinciden, `link_manager` relanza `move_group`, y `mode_manager` mantiene el sistema en TOOL_CHANGE hasta que coincidan de nuevo. **Sin herramienta el TCP queda en la brida**, de modo que el marco siempre existe y nada aguas abajo tiene que tratar aparte un brazo desnudo.

## El reloj y el TCP

Este nodo corre con el reloj del puerto: es uno de los dos nodos que `link_manager` reinicia tras conectar (`restart_clock_nodes.sh`), con tiempo simulado para SIM y tiempo de pared en los demás casos. Lo que lee ese reloj aquí es el driver simulado (el tiempo que toma un `set` y el `wait` de una acción se duermen con él) y las marcas de tiempo de `/tool_state` y `/ui/event_log`.

**El TCP no.** Una transformación dinámica tendría que compartir una línea de tiempo con `robot_state_publisher`, porque una consulta de `base_link -> tcp` compone esos enlaces con este y TF exige que las marcas de tiempo calcen. Con el reloj equivocado la cadena deja de resolverse ("Lookup would require extrapolation into the past"), y con un reloj que cambia bajo un búfer en marcha se queda obsoleta. Una transformación estática vale para todo el tiempo, así que ninguna de las dos cosas puede pasarle a `tcp`. La regla: **un nodo de aquí que publica una transformación dinámica hereda para ella el reloj del puerto**; una estática no.

**Todo el sistema trabaja con `tcp`.** `mode_manager` y `barc_gui` toman por defecto su `tcp_frame`, el `tip_frame` de `motion_controller` es `tcp`, y el `available_frames` de `mode_manager` (la lista por la que alterna el marco de referencia del operador) es `base_link` y `tcp`. La comprobación es un comando contra un simulador en marcha:

```
ros2 run tf2_ros tf2_echo base_link tcp
```

## Lo que no hace

**Nunca mueve el brazo y nunca decide cuándo actuar.** `motion_controller` lo llama entre segmentos de movimiento, porque el brazo tiene que estar quieto para cerrar una pinza sobre algo.

**No procesa flujos.** Una cámara o cualquier sensor con un driver ROS propio se nombra en la ficha (`streams`) para que el menú pueda mostrar que pertenece a la herramienta; lo que publica va a quien se suscriba, no pasa por aquí.

**No valida las acciones guardadas en rutinas.** Una rutina puede contener `close` para una herramienta que aún no está montada; el rechazo ocurre cuando la acción se ejecuta, que es cuando la respuesta es realmente verdadera.

## Si vas a extender esto

**Para agregar una herramienta**: escribe su ficha en la carpeta de la biblioteca (**Carpeta…** de la pestaña Herramienta la abre), o copia una allí y cámbiala. Sin código.

**Para agregar una acción**: una línea en las `actions` de la ficha, o mueve los controles y *Guardar como acción…*.

**Para agregar un tipo de señal**: sus campos y revisiones en `tool_schema.py` (`FIELDS`, `_check_channels`, el README de las fichas), qué significa para el driver simulado de aquí, y el lado del firmware.

**Para agregar una clave a lo que hace una salida cuando las cosas salen mal**: su campo en `FIELDS`, `fallback_ok` para su revisión, su arreglo en `firmware.config_arrays` (y ToolConfig en `arm_interfaces`, un cambio de contrato), y su fila en las tablas de arriba.

**Para usar el TCP desde otro nodo**: busca `flange_frame -> tcp_frame` en TF. No leas `tcp_offset` de `/tool_state` para aplicarlo tú mismo; TF ya lo compone con la pose del brazo.
