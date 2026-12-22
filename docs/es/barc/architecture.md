> English version: [../../en/barc/architecture.md](../../en/barc/architecture.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Arquitectura de BARC

Cada página de paquete explica su propio nodo. Esta página explica cómo suman
entre todos: qué procesos existen, qué lleva cada canal entre ellos y cuáles de
las decisiones de abajo son estructurales y no simple costumbre. El detalle de
un nodo se enlaza, no se repite. La tabla de contenidos de todo el manual es
[../index.md](../index.md).

## Las tres capas

```
+---------------------------------------------------------------------------+
| APPLICATION   mode_manager   motion_controller   input_router              |
|               routine_manager  tool_manager        system_watchdog           |
|               link_manager   (opens and closes the port below)             |
|               peripherals:   barc_gui   gamepad_driver   barc_translator    |
+----------------------------------|----------------------------------------+
    /move_action   /sequence_move_group   /compute_ik   /compute_fk
+----------------------------------v----------------------------------------+
| PLANNING      move_group, plan only                                        |
|               Pilz plans LIN and CIRC and blends routine sequences         |
|               Model: barc_moveit_config                                    |
+----------------------------------|----------------------------------------+
    /arm_controller/follow_joint_trajectory
    (motion_controller executes here everything that moves the arm: the
     trajectories move_group planned for it, every jog step -- no plan, no
     collision check, no planning latency -- and the hold order)
+----------------------------------v----------------------------------------+
| SIMULATION    Gazebo Harmonic + gz_ros2_control                            |
|               arm_controller (JointTrajectoryController), 200 Hz           |
|               joint_state_broadcaster    robot_state_publisher             |
|               ros_gz_bridge -> /clock                                      |
+----------------------------------|----------------------------------------+
    /joint_states   /tf   /tf_static   /robot_description   /clock
                    (back up to both layers above)
```

Las dos capas inferiores son la **pila del puerto SIM**. El lanzador no las
inicia: `link_manager` las levanta con `sim_stack.sh` cuando se abre el puerto
del simulador y las baja cuando se cierra. La capa de aplicación arranca
primero, con el reloj de pared y sin puerto.

Con **USB o WiFi** la capa de aplicación es la misma, y lo que queda debajo es
la pila del brazo real, levantada por `arm_stack.sh`:

```
+---------------------------------------------------------------------------+
| APPLICATION   the same nodes, the same door, the same /link_state          |
+----------------------------------|----------------------------------------+
    /move_action   /sequence_move_group   /compute_ik   /compute_fk
+----------------------------------v----------------------------------------+
| PLANNING      move_group, plan only    robot_state_publisher (plain URDF)  |
+---------------------------------------------------------------------------+
    /arm_controller/follow_joint_trajectory, from motion_controller
+---------------------------------------------------------------------------+
| CONTROLLER    arm_control: resamples each trajectory and feeds it to the   |
|               firmware's ring in chunks, and carries the host's emergency  |
|               stop down to it (this box and the ones above: the wall       |
|               clock, from link_manager's real_stack.launch.py)             |
+----------------------------------|----------------------------------------+
    arm_interfaces: the firmware's topics, down and up
+----------------------------------v----------------------------------------+
| AGENT         micro_ros_agent: serial on the USB device, or udp4           |
+----------------------------------|----------------------------------------+
    XRCE-DDS over the serial line, or over the arm's own WiFi network
+----------------------------------v----------------------------------------+
| FIRMWARE      the arm's controller (an ESP32-P4): plays the ring with its  |
|               own clock; publishes /joint_states and /estop_button;         |
|               stops at once and cuts the drives on its button or on Estop  |
+---------------------------------------------------------------------------+
```

Aquí no hay `/clock` por debajo de la capa de aplicación: el brazo real corre
con el reloj de pared, y también todo lo que habla con él. `arm_control` ocupa
el lugar del controlador de Gazebo en el puerto del simulador: sirve la misma
acción con el mismo nombre, y el firmware reproduce lo que se le entrega con su
propio reloj. Lo que comparten las dos pilas es el **contrato** por encima del
ejecutor: la acción `FollowJointTrajectory` y `/joint_states`. Quien sirva esa
acción es dueño del brazo, y nada por encima sabe qué brazo está manejando ni
por qué cable.

El modelo está en capas de la misma manera. `barc_gazebo/urdf/arm.gazebo.xacro`
incluye `barc_description/urdf/arm.urdf.xacro` y agrega las partes exclusivas
del simulador, entre ellas el sistema `ros2_control` (`arm.ros2_control.xacro`,
con el complemento `gz_ros2_control/GazeboSimSystem`). En el brazo real
`ros2_control` no ejecuta nada. La pila real publica el URDF simple
(`arm_no_tool.urdf`) de `barc_description`, que tiene las mismas juntas y los
mismos límites. Véanse [barc_description](../packages/barc_description.md) y
[barc_gazebo](../packages/barc_gazebo.md).

## Quién autoriza, quién mueve, quién es la puerta, quién es dueño del puerto

| | |
|---|---|
| **`mode_manager` autoriza, y nunca ordena** | Publica `/system_state`: lo que está permitido en este momento. No tiene clientes de ningún tipo, así que no puede causar movimiento. |
| **`motion_controller` es el único nodo que mueve el brazo** | Es el único que tiene un cliente de `FollowJointTrajectory`, `MoveGroup` o `MoveGroupSequence` en el espacio de trabajo. |
| **`input_router` es la única puerta por la que entra una orden del operador** | El único cliente de un periférico que puede cambiar algo es `TriggerAction` sobre `input_router/ui_action`. Sus otros clientes solo leen. Ni la interfaz ni el mando saben que existen `mode_manager` o `motion_controller`. |
| **`link_manager` es el único nodo que abre y cierra un puerto** | Publica `/link_state` y ejecuta el script de la pila del puerto. Vigila los procesos de la pila y nunca habla con `move_group`. |

Las tres primeras filas se comprueban con un grep cada una, ejecutado desde
`projects/barc/ros2_ws/src`:

```sh
# row 1: no output. mode_manager holds no client of any kind.
grep -n 'create_client\|ActionClient' barc_mode_manager/barc_mode_manager/*.py

# row 2: three hits, all in motion_controller. Nothing else in the workspace
# can reach the planner or the trajectory controller.
grep -rn 'ActionClient(' --include='*.py' --include='*.cpp' . \
  | grep -v __pycache__ | grep 'MoveGroup\|FollowJointTrajectory'

# row 3: five hits. Two are TriggerAction (the GUI's and the pad's). The other
# three are the GUI's and only read: Translate, to barc_translator; LoadRoutine,
# to routine_manager, which hands back a routine's steps for the Routines tab;
# and GetPositionFK, to move_group.
grep -rn 'create_client\|ActionClient' --include='*.py' --include='*.cpp' \
     barc_gui/ barc_gamepad_driver/ | grep -v __pycache__
```

Los periféricos son periféricos. `launch_barc.sh` levanta el sistema sin
ninguno de los dos, y eso no es una comodidad de depuración: una instalación sin
pantalla que recibe sus órdenes por ssh no quiere interfaz ni mando, y la puerta
es lo que hace que sea el mismo sistema y no un segundo sistema. Sin opciones,
el lanzador inicia solo la interfaz; el mando se enciende y se apaga mientras el
resto corre (desde la interfaz, o con `gamepad.sh`), y `barc_headless.sh` inicia
el sistema sin ninguno de los dos. Véase [scripts.md](scripts.md).

La puerta es un servicio que recibe dos cadenas, así que una consola de comandos
es un periférico como cualquier otro:

```sh
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"
```

`barc_cmd.sh` hace esta llamada desde una terminal. El vocabulario completo, y
qué leer para saber si el brazo de verdad llegó, está en
[terminal.md](terminal.md).

```
   barc_gui ----.                          Neither peripheral can reach
                |  TriggerAction           mode_manager or motion_controller.
   gamepad_ ----+--> input_router/ui_action
   driver  |
           `--- JogStep on /gamepad_driver/jog
                     |
                     v
             +----------------+
             |  input_router  |   THE ONLY DOOR
             +----------------+
               |      |      |
   service     |      |      |  /jog_step  (validated against the URDF limits
   clients <---+      |      |              it read from /robot_description)
   (mode_manager,     |      +--------------------------.
    link_manager...)  |                                 |
      MoveToPosition  |                                 |
      ExecuteRoutine    v                                 v
              +----------------------------------------------+
              |             motion_controller                |  THE ONLY MOVER
              +----------------------------------------------+
                |   |              |                  |
   /execution_  |   | MoveGroup /  | LoadRoutine        | ToolCommand
   state        |   | MoveGroup-   v                  v
                |   | Sequence  +-----------------+  +--------------+
                v   |           | routine_manager |  | tool_manager |
      +--------------+          +-----------------+  +--------------+
      | mode_manager |  <-- /link_state --  link_manager       |
      |  AUTHORISES  |                      (the port)         v
      +--------------+                              /tf_static  (the tcp frame)
             |
             |  /system_state, latched
             v
      read by motion_controller, input_router, gamepad_driver,
      system_watchdog, link_manager, tool_manager and the GUI.
      Nobody is COMMANDED by it.
```

## Los nodos

Veintiún paquetes viven en `projects/barc/ros2_ws/src/`. Once de ellos ejecutan
un nodo propio; la tabla los enumera. Un paquete se llama `barc_<node>` (el
nombre corto del nodo), salvo `arm_interfaces`, cuyo nombre queda compilado en
el firmware.

| Nodo | Paquete | Función | Inicio |
|---|---|---|---|
| `mode_manager` | [barc_mode_manager](../packages/barc_mode_manager.md) | Publica `/system_state`. Es dueño del cerrojo del paro de emergencia, del estado de alarma, de los drivers, del marco de referencia y de los orígenes de trabajo; deriva `NO_PORT` y `DISCONNECTED` de `/link_state`. | lanzador, primero (núcleo) |
| `system_watchdog` | [barc_system_watchdog](../packages/barc_system_watchdog.md) | Juzga síntomas y los convierte en alarmas. Es el único nodo que ordena el paro de emergencia y los drivers del brazo (a través de `arm_control`), y el único publicador de `/link_ok`. | lanzador, segundo |
| `link_manager` | [barc_link_manager](../packages/barc_link_manager.md) | Es dueño del puerto: publica `/link_state`, abre y cierra la pila del puerto (`sim_stack.sh` para SIM, `arm_stack.sh` para USB y WiFi), reinicia los nodos de reloj con el reloj del puerto, recorre la escalera de reconexión. | lanzador (núcleo) |
| `tool_manager` | [barc_tool_manager](../packages/barc_tool_manager.md) | La biblioteca de herramientas, las acciones de la herramienta y el marco `tcp` en `/tf_static`. | lanzador (`--no-tool` lo omite) |
| `routine_manager` | [barc_routine_manager](../packages/barc_routine_manager.md) | Guarda y sirve las rutinas enseñadas y ejecuta la sesión de enseñanza. Nunca mueve nada. | lanzador (`--no-routines` lo omite) |
| `input_router` | [barc_input_router](../packages/barc_input_router.md) | La puerta. Valida, arbitra entre periféricos y llama a todo lo demás. | lanzador (núcleo) |
| `motion_controller` | [barc_motion_controller](../packages/barc_motion_controller.md) | Convierte una solicitud autorizada en movimiento. Sirve `move_to_position` y `execute_routine`; ejecuta rutinas con lógica. | lanzador (núcleo) |
| `gamepad_driver` | [barc_gamepad_driver](../packages/barc_gamepad_driver.md) | El mando, con su `joy_node`. | a pedido (`--pad`, `--both`, `gamepad.sh`) |
| `barc_translator` | [barc_translator](../packages/barc_translator.md) | Traduce las cadenas de otros nodos para quien las muestra. | con la interfaz |
| `barc_gui` | [barc_gui](../packages/barc_gui.md) | Interfaz Qt/C++ con RViz incrustado. Un segundo nodo, `barc_gui_view`, sirve la vista 3D. | lanzador por defecto (`--gui`, `--both`) |
| `arm_control` | [barc_arm_control](../packages/barc_arm_control.md) | El servidor de trayectorias del brazo real y el único nodo que habla con el firmware. | `arm_stack.sh`, con USB y WiFi |

Los otros diez paquetes no ejecutan nada por sí solos:

| Paquete | Qué es |
|---|---|
| [barc_utils](../packages/barc_utils.md) | Lo que todo nodo debe hacer de manera idéntica: el latido, la línea del registro de eventos, la QoS retenida, las rutas del repositorio y de la carpeta de datos, la convención de rotación. |
| [barc_interfaces](../packages/barc_interfaces.md) | Los mensajes, servicios y acciones que habla la aplicación. |
| [arm_interfaces](../packages/arm_interfaces.md) | El contrato con el firmware: catorce mensajes, versión de contrato 3. Se mantiene aparte para que el firmware no se recompile con cada cambio de la aplicación. |
| [barc_routine_logic](../packages/barc_routine_logic.md) | El lenguaje de una rutina con lógica; `routine_manager` carga con él y `motion_controller` ejecuta con él. |
| [barc_description](../packages/barc_description.md) | El modelo, compartido por el brazo simulado y el real. |
| [barc_gazebo](../packages/barc_gazebo.md) | La pila del puerto SIM: mundos, controladores, archivos de lanzamiento. |
| [barc_moveit_config](../packages/barc_moveit_config.md) | El modelo de planificación. |
| [barc_tool_sdk](../packages/barc_tool_sdk.md) | El lado de BARC de una herramienta que tiene su propio nodo (Python y C++). |
| [barc_tool_examples](../packages/barc_tool_examples.md) | Herramientas escritas con el SDK; solo corren cuando la ficha de una herramienta montada las inicia. |
| [barc_signal_examples](../packages/barc_signal_examples.md) | No es BARC: productores de las señales de una rutina, que se inician a mano. BARC solo los conoce como tópicos. |

Las pilas de los puertos no están en la tabla de nodos, porque el lanzador no
inicia ninguna. SIM: Gazebo, `robot_state_publisher`, el puente de `/clock` y
`move_group`. USB y WiFi: el agente micro-ROS, `robot_state_publisher`,
`move_group` y `arm_control`. `link_manager` las inicia, las detiene y las
vigila; `system_watchdog` juzga los nodos de la capa, no las piezas de la pila
de un puerto.

`system_watchdog` trata a `routine_manager`, `tool_manager` y `gamepad_driver`
como opcionales (y el lanzador agrega `barc_gui` y `barc_translator` cuando los
inicia). Si están ausentes, no levantan nada. **Opcional compra silencio ante
lo que nunca aparece, no ante lo que muere**: uno que estaba corriendo y se
quedó callado sigue reportándose (un NOTICE, que no bloquea nada).

## Cómo se comunican

### Tópicos

LATCHED en este sistema significa exactamente `KeepLast(1) + RELIABLE +
TRANSIENT_LOCAL` (`barc_utils.qos.LATCHED`). Todos los demás tópicos usan el
perfil volátil por defecto con una cola. «Published by» y «Read by» son los
nodos del código; los nombres se comprobaron en él.

| Tópico | Tipo | Publicado por | Leído por | Latched | Lleva |
|---|---|---|---|---|---|
| `/system_state` | `barc_interfaces/SystemState` | `mode_manager` | `motion_controller`, `input_router`, `gamepad_driver`, `system_watchdog`, `link_manager`, `tool_manager`, `barc_gui`, herramientas construidas sobre el SDK | sí | Lo que está permitido en este momento. Se republica a `publish_rate` además de en cada cambio, para que un lector pueda distinguir un publicador muerto de un estado sin cambios. |
| `/link_state` | `barc_interfaces/LinkState` | `link_manager` | `mode_manager`, `system_watchdog`, `input_router`, `tool_manager`, `barc_gui` | sí | El puerto, su fase y su sesión, y lo que ofrece cada puerto. Solo al cambiar. |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | `system_watchdog` | `barc_gui`, `mode_manager` | sí | Lo que está mal ahora. `mode_manager` lo lee solo para retirar un `NOTICE` cuya causa ya no existe. |
| `/estop_button` | `std_msgs/Bool` | `system_watchdog` con SIM o sin puerto; el firmware con USB y WiFi | `mode_manager` | sí | El botón físico, publicado solo al cambiar. |
| `/link_ok` | `std_msgs/Bool` | `system_watchdog` | `mode_manager`, `link_manager` | no, a propósito | El brazo es alcanzable (está llegando `/joint_states`), en cualquier puerto. Se publica en cada verificación, así que no hay nada que retener. |
| `/execution_state` | `barc_interfaces/ExecutionState` | `motion_controller` | `mode_manager`, `link_manager` | no | Lo que el brazo está ejecutando. Es lo que hace que `mode_manager` informe JOG, MOVE o AUTO: se le dice, no concede. Su `model` indica si el TCP del planificador coincide con el de la herramienta montada; un modelo desactualizado hace que `link_manager` relance `move_group`. |
| `/jog_step` | `barc_interfaces/JogStep` | `input_router` | `motion_controller` | no | Un incremento, ya verificado contra los límites de las juntas. |
| `/gamepad_driver/jog` | `barc_interfaces/JogStep` | `gamepad_driver` | `input_router` | no | El incremento crudo del mando, antes de la validación. |
| `/input_router/ui_jog` | `barc_interfaces/JogStep` | nadie | `input_router` | no | La primera entrada de `jog_sources`: una ranura para una pantalla que hace jog por tópico. La interfaz hace jog a través del servicio de la puerta, así que nadie publica aquí. |
| `/arm_position` | `barc_interfaces/ArmPosition` | `mode_manager` | `barc_gui` | no | Dónde está el brazo en los tres sistemas: BPos (TCP desde `base_link`), MPos (brida desde el cero de máquina), WPos (TCP desde el cero activo). Se calcula una sola vez, para todas las interfaces. |
| `/tf_static` (`machine_zero`, `work_0` .. `work_N`) | `tf2_msgs/TFMessage` | `mode_manager` | `motion_controller` | sí (perfil de tf2) | Los espacios de trabajo como marcos: las metas, los jogs y los puntos de rutina escritos en un espacio se resuelven mediante TF. |
| `/tf_static` (`tcp`) | `tf2_msgs/TFMessage` | `tool_manager` | `motion_controller`, `mode_manager`, `barc_gui` | sí (perfil de tf2) | El punto de trabajo de la herramienta montada sobre la brida. |
| `/tf` | `tf2_msgs/TFMessage` | `robot_state_publisher` | `motion_controller`, `mode_manager`, `barc_gui` | no | La pose viva del TCP. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (Gazebo) con SIM; el firmware, a través del agente, con USB y WiFi | `motion_controller`, `input_router`, `routine_manager`, `system_watchdog`, `barc_gui`; `arm_control` y `link_manager` con USB y WiFi | no | Dónde están las juntas; también lo que sirve para juzgar si «el brazo es alcanzable». |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` de la pila del puerto | `motion_controller`, `input_router`, el RViz de la interfaz | sí | El modelo. Los límites y ejes de las juntas se leen de aquí, no se copian a parámetros, así que no pueden quedar desactualizados a espaldas del planificador. |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge`, solo SIM | todo nodo con `use_sim_time`; `link_manager` mientras un reinicio de reloj lo espera | no | Tiempo simulado. Véase [Los dos relojes](#the-two-clocks). |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | los diez nodos Python, mediante `barc_utils.heartbeat` | `system_watchdog`, `link_manager`, `barc_gui` | no | La única manera de distinguir un nodo inactivo de uno trabado. `barc_gui` no publica ninguno. |
| `/ui/event_log` | `barc_interfaces/EventLog` | los diez nodos Python, mediante `barc_utils.eventlog` | `barc_gui` | no | Una línea para el panel de registro del operador, en inglés; la interfaz pide a `barc_translator` el español. |
| `/arm_fault` | `arm_interfaces/ArmFault` | `system_watchdog` mientras simula fallas (SIM o sin puerto); el firmware con USB y WiFi | `system_watchdog`, `barc_gui` | no | Lo que la máquina dice de sí misma: la falla y la junta, sin texto. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | `arm_control` | `mode_manager`, `barc_gui` | sí | Si el brazo real puede armarse y por qué no: quién es el firmware, su versión de contrato frente a la de este BARC, las verificaciones fallidas de la lista de armado, los drivers encendidos. Nadie lo publica con SIM. |
| `/arm_encoders` | `arm_interfaces/EncoderState` | `arm_control` | `barc_gui` | no (reliable) | El ángulo de cada encoder, si lee, los modos de control configurados y el resultado del último cero o cambio de modo. |
| `/arm_tool_config`, `/arm_tool_outputs` | `arm_interfaces/ToolConfig`, `ToolOutputs` | `tool_manager` | `arm_control`, que los releva al firmware | config sí; outputs reliable | Cómo se usan los puertos de la herramienta y qué hace cada uno ante un paro y una pérdida de CAN; cada `set` de una acción. |
| `/arm_tool_status` | `arm_interfaces/ToolStatus` | `arm_control`, relevando al firmware | `tool_manager` | no (reliable) | Los puertos de la herramienta tal como los tiene el nodo. |
| `/arm_console_in`, `/arm_console_out` | `std_msgs/String` | in: quien escriba un comando de consola; out: `arm_control` | `arm_control`; quien lea las respuestas | no (reliable) | La consola del firmware dentro de la sesión. |
| `/tool_state` | `barc_interfaces/ToolState` | `tool_manager` | `link_manager`, `mode_manager`, `routine_manager`, `barc_gui` | sí | Qué herramienta está montada y si está ocupada. |
| `/tool_library` | `barc_interfaces/ToolLibrary` | `tool_manager` | `routine_manager`, `barc_gui` | sí | Las herramientas disponibles y sus acciones. |
| `/tool_description` | `std_msgs/String` | `tool_manager` | el RViz de la interfaz | sí | El URDF de la herramienta montada, para la vista 3D. |
| `/routine_catalogue` | `barc_interfaces/RoutineCatalogue` | `routine_manager` | `barc_gui` | sí | La lista de rutinas y la carpeta de la biblioteca. |
| `/teach_state` | `barc_interfaces/TeachState` | `routine_manager` | `input_router`, `barc_gui` | sí | El cursor y el borrador de la sesión de enseñanza. |
| `/playback_state` | `barc_interfaces/PlaybackState` | `motion_controller` | `barc_gui` | sí | Dónde va la rutina en ejecución, para los observadores que no la iniciaron. |
| `/routine_values` | `barc_interfaces/RoutineValues` | `motion_controller` | `barc_gui`, `barc_cmd.sh status` | sí | Las señales y variables de la rutina con lógica en ejecución, solo para observar. |
| `/routine_capture` | `barc_interfaces/RoutineCapture` | `motion_controller` | nadie en BARC | no | Dónde terminó un movimiento con guarda (`capture:`). |
| las señales de una rutina | lo que dice el encabezado `signals:` | otros nodos (`sub`); `motion_controller` (`pub`) | `motion_controller` (`sub`) | según se declare | Se suscribe y se publica solo mientras esa rutina corre. Los tópicos y tipos propios de BARC se rechazan como señales. |
| `/controller_bindings` | `barc_interfaces/ControllerBindings` | `gamepad_driver` | `barc_gui` | sí | Qué hace cada control del mando en el perfil actual. |
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `gamepad_driver` | no | El mando crudo. `joy`, nunca `joy_linux`: `joy_linux` no se reconecta por Bluetooth. |
| `/gamepad_driver/joy`, `/gamepad_driver/ui_request` | `sensor_msgs/Joy`, `std_msgs/String` | `gamepad_driver` | `barc_gui` | no | El mando en el orden canónico, y lo que el mando le pide a la pantalla. |

Los tópicos propios del firmware cuelgan del nombre de su nodo (`<firmware>`, el
parámetro `firmware_node` de `arm_control`) y existen solo con USB y WiFi.
`arm_control` es el único nodo que habla con ellos:

| Tópico | Tipo | Sentido | Lleva |
|---|---|---|---|
| `<firmware>/trajectory_chunk` | `TrajectoryChunk` | del host al brazo | Las muestras de una trayectoria. |
| `<firmware>/exec_command` | `ExecCommand` | del host al brazo | STOP de la trayectoria retenida. |
| `<firmware>/estop` | `Estop` | del host al brazo | El paro de emergencia del host y su liberación, repetido cada 0.5 s mientras se mantiene. |
| `<firmware>/drives` | `Drives` | del host al brazo | Qué drivers están encendidos, una máscara, repetida cada 0.5 s mientras haya alguno encendido. |
| `<firmware>/zero_joint`, `<firmware>/control_mode` | `ZeroJoint`, `ControlMode` | del host al brazo | El cero de un encoder; cada junta en lazo abierto o cerrado. |
| `<firmware>/tool_config`, `<firmware>/tool_outputs`, `<firmware>/console_in` | `ToolConfig`, `ToolOutputs`, `ConsoleLine` | del host al brazo | Los puertos de la herramienta; la consola. |
| `<firmware>/exec_status` | `ExecStatus` | del brazo al host | Qué contiene y reproduce el anillo, quién mantiene el brazo detenido, qué drivers están energizados, qué verificaciones de armado fallan. 20 Hz y al cambiar. |
| `<firmware>/firmware_info` | `FirmwareInfo` | del brazo al host, latched | Quién es el firmware y la versión de contrato con la que fue compilado, cada vez que se abre una sesión. |
| `<firmware>/encoders`, `<firmware>/tool_status`, `<firmware>/console_out` | `EncoderState`, `ToolStatus`, `ConsoleLine` | del brazo al host | Los encoders; los puertos de la herramienta; la consola. |

Todos los tipos están en `arm_interfaces`; los campos están en la
[página de arm_interfaces](../packages/arm_interfaces.md).

### Servicios

Todo servicio `~/` se resuelve bajo el nombre de su nodo: `~/set_mode` de
`mode_manager` es `/mode_manager/set_mode`. Los tipos son de `barc_interfaces`
salvo que se califiquen; `Trigger` y `SetBool` son de `std_srvs`.

| Servicio | Tipo | Servidor | Llamado por | Para |
|---|---|---|---|---|
| `/input_router/ui_action` | `TriggerAction` | `input_router` | `barc_gui`, `gamepad_driver` | LA PUERTA: una acción en cadena más un argumento en cadena. El despacho es por nombre de método (`_act_<action>`), así que una acción desconocida falla por nombre. `success` significa despachado, no hecho. |
| `/mode_manager/set_mode` | `SetMode` | `mode_manager` | `input_router` | Pedir un modo (TEACH es el único estado que se pide). |
| `/mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager` | `input_router` | Elegir el marco de jog y de metas. |
| `/mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager` | `input_router` | Elegir el espacio absoluto o uno de los espacios de trabajo relativos. |
| `/mode_manager/set_zero`, `clear_zero` | `SetZero`, `Trigger` | `mode_manager` | `input_router`; `motion_controller` (`set_zero`, para los `work_zeros:` de una rutina) | Marcar o desmarcar un cero de trabajo. |
| `/mode_manager/estop` | `Trigger` | `mode_manager` | `input_router` | Solicitar un paro. No es un interruptor: una llamada reintentada no debe liberar el paro. |
| `/mode_manager/rearm` | `Trigger` | `mode_manager` | `input_router` | Liberar un paro solicitado. |
| `/mode_manager/enable`, `disable`, `homed` | `Trigger` | `mode_manager` | `input_router` | El protocolo de encendido. Véase [más abajo](#the-power-on-protocol). |
| `/mode_manager/set_driver` | `SetDriver` | `mode_manager` | `input_router` | Un driver, o todos, encendidos o apagados a mano. |
| `/mode_manager/clear_alarm` | `Trigger` | `mode_manager` | `input_router` | Borrar una falla detectada. Lo que la detectó la vuelve a levantar en la siguiente verificación. |
| `/mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager` | `system_watchdog`; `motion_controller` (una rutina que falló) | El único servicio de `mode_manager` que la puerta no llama. Los nodos reportan síntomas, el watchdog juzga, a `mode_manager` se le informa. |
| `/link_manager/set_port`, `rescan` | `SetPort` | `link_manager` | `input_router` (`connect`, `rescan`) | Abrir un puerto con una opción (para SIM, el mundo), o volver a mirar qué ofrece cada puerto. |
| `/link_manager/disconnect`, `reset_world` | `Trigger` | `link_manager` | `input_router` | Cerrar el puerto; devolver a su sitio los objetos sueltos del simulador. |
| `/motion_controller/set_playback` | `SetPlayback` | `motion_controller` | `input_router` | Reproducir, pausar o detener la rutina en ejecución. STOP aquí es una decisión de operación, no un paro de emergencia. |
| `/routine_manager/save_waypoint`, `list_routines`, `edit_routine`, `set_library_path`, `teach` | `SaveWaypoint`, `ListRoutines`, `EditRoutine`, `SetLibraryPath`, `TeachCommand` | `routine_manager` | `input_router` | Enseñar una posición, listar, editar, reubicar la biblioteca, manejar la sesión de enseñanza. |
| `/routine_manager/load_routine` | `LoadRoutine` | `routine_manager` | `motion_controller`, `barc_gui` | Los puntos de una rutina: `motion_controller` cuando la ejecuta, la interfaz para mostrar sus pasos. |
| `/tool_manager/command` | `ToolCommand` | `tool_manager` | `input_router`, `motion_controller` | Actuar sobre la herramienta montada. `motion_controller` lo llama entre segmentos de rutina, con el brazo quieto. |
| `/tool_manager/set_tool`, `edit_tool` | `SetTool`, `EditTool` | `tool_manager` | `input_router` | Montar o quitar una herramienta (cambia el marco `tcp`); editar una ficha. |
| `/barc_translator/translate` | `Translate` | `barc_translator` | `barc_gui` | Traducir una cadena para mostrarla. Sin él, la interfaz muestra el texto original y nada más se rompe. |
| `/system_watchdog/expect_restart` | `Trigger` | `system_watchdog` | `restart_app.sh`, `restart_clock_nodes.sh`, `link_manager` | «Estoy a punto de matar nodos a propósito.» Se llama antes de matarlos, para que el remedio de una alarma no levante otra. |
| `/system_watchdog/expect_stop/<node>` | `Trigger` | `system_watchdog`, uno por cada nodo a pedido (`gamepad_driver`) | `gamepad.sh stop` | Lo mismo, para apagar el mando. |
| `/system_watchdog/simulate_estop_button` | `SetBool` | `system_watchdog` | `input_router` | Presionar o soltar el botón que el simulador no tiene. Se rechaza con USB o WiFi abierto: el botón es del firmware. |
| `/system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog` | a mano | Hacer que el brazo reporte una falla, para ejercitar todo el camino. Se rechaza con USB o WiFi abierto. |
| `/arm_control/estop` | `SetBool` | `arm_control` | `system_watchdog` | Activar (`true`) o liberar (`false`) el paro de emergencia del host. Solo USB y WiFi. |
| `/arm_control/set_drives` | `SetDrives` | `arm_control` | `system_watchdog` | La máscara de los drivers, tomada de `SystemState.drives`. Solo USB y WiFi. |
| `/arm_control/zero_joint`, `set_control_mode` | `ZeroJoint`, `SetControlMode` | `arm_control` | `input_router` | El cero de un encoder; cada junta en lazo abierto o cerrado. Responden con el resultado del firmware. Solo USB y WiFi. |
| `/compute_ik`, `/compute_fk` | `moveit_msgs/GetPositionIK`, `GetPositionFK` | `move_group` | `motion_controller` (ambos); `barc_gui` (`/compute_fk`) | De poses a valores de junta, para las metas y para cada paso de jog cartesiano; de valores de junta a una posición del TCP. |

### Acciones

| Acción | Tipo | Servidor | Cliente | Para |
|---|---|---|---|---|
| `move_to_position` | `barc_interfaces/MoveToPosition` | `motion_controller` | `input_router` | Un destino: juntas, una pose o un waypoint almacenado. |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | `motion_controller` | `input_router` | Reproducir una rutina almacenada. |
| `/move_action` | `moveit_msgs/MoveGroup` | `move_group` | `motion_controller` | Planificación libre para un solo destino; solo planifica. |
| `/sequence_move_group` | `moveit_msgs/MoveGroupSequence` | `move_group` (capacidad Pilz) | `motion_controller` | Una serie de movimientos de rutina como una sola secuencia con empalme, para que el brazo no se detenga en cada punto enseñado; solo planifica. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | el JTC dentro de Gazebo con SIM; `arm_control` con USB y WiFi | `motion_controller` | Todo lo que mueve el brazo: trayectorias planificadas, pasos de jog, la retención. La única llamada idéntica en simulación y en el brazo real. |
| `<tool node>/execute` | `barc_interfaces/ToolAction` | el nodo propio de una herramienta, construido sobre `barc_tool_sdk` | `tool_manager` | Una acción de una herramienta externa. Véase [tools.md](tools.md). |

`move_to_position` y `execute_routine` se escriben **sin barra inicial en ambos
lados**, servidor y cliente. En el espacio de nombres por defecto son
`/move_to_position` y `/execute_routine`, pero los nombres relativos hacen que
los dos lados viajen juntos si la capa de aplicación se lanza dentro de un
espacio de nombres. Con nombres absolutos, los servidores se moverían bajo el
espacio de nombres y los clientes se quedarían en la raíz: nada lanza error, y
el síntoma son acciones que nunca responden. Los clientes de servicio de la capa
también son relativos. Lo que permanece absoluto es lo de MoveIt
(`/move_action`, `/sequence_move_group`, `/compute_ik`, `/compute_fk`) y la
acción del controlador: son parte de la pila del puerto, no de la capa.

Dos caminos llegan al brazo, a propósito. Un destino lo planifica `move_group`:
planificación libre, con detección de colisiones, segundos de trabajo. Un paso
de jog no: medio milímetro no necesita evitar obstáculos, y pagar latencia de
planificación en cada tick del stick haría que el jog se sintiera como caminar
dentro del agua. Los pasos se resuelven mediante `/compute_ik`. Ambos terminan
en la misma acción, `/arm_controller/follow_joint_trajectory`, enviada por
`motion_controller`. `move_group` planifica y devuelve el plan, porque una
rutina pausada a medias tiene que reanudarse desde el plan, y la razón por la
que un controlador se rinde tiene que llegar al operador. Véase
[barc_motion_controller](../packages/barc_motion_controller.md).

`barc_gui` nunca aparece en una columna «Published by», y no es una omisión:
`grep -rn create_publisher barc_gui/` no devuelve nada. Se suscribe, y todo lo
que hace lo hace mediante una llamada de servicio. Tampoco publica latido. Eso
es silencioso en lugar de ruidoso porque un nodo opcional sin latido registrado
se omite (`nodes_alarm` en el `alarm_rules.py` del watchdog), y `launch_barc.sh`
incluye a `barc_gui` entre los nodos opcionales cuando lo inicia. Una interfaz
que nunca se abrió y una que se cerró se ven igual desde el asiento del
watchdog, que es la respuesta correcta para una pantalla y sería la incorrecta
para cualquier cosa que se mueva.

## Rutinas con lógica

Una rutina puede leer y escribir tópicos (sus `signals:`), mantener variables,
esperar, bifurcar, repetir ciclos, llamar subrutinas, calcular sus puntos,
reaccionar durante un movimiento (`watch:`) y detener un movimiento con una
señal (movimientos con guarda). Para escribir una, lee
[routines_guide.md](routines_guide.md); el formato del archivo está en
[barc_routine_manager](../packages/barc_routine_manager.md), «Signals and
logic».

```
routine file --routine_manager--> compiled list (barc_routine_logic: blocks -> jumps)
             --load_routine-----> motion_controller: an interpreter over the list,
                                  moves still flown as Pilz sequences between
                                  logic steps; a signal manager subscribes and
                                  publishes the header's topics while it runs
```

- **Corre dentro de AUTO, por debajo del paro.** Stop, Pause y el paro de
  emergencia actúan sobre una rutina con lógica exactamente igual que sobre una
  sin ella. Ninguna señal puede armar el brazo, liberar un paro ni saltarse un
  modo, y un `pub` sobre tópicos o tipos propios de BARC se rechaza al cargar.
- **No es una función de seguridad.** Una señal es un tópico: tardía, perdida o
  errónea. Un hombre muerto (dead-man) leído a través de una señal pausa una
  rutina; no protege a una persona. Un valor más viejo que su `stale` es
  desconocido, y un valor desconocido vuelve falsa la comparación en la que
  está.
- **Una falla de lógica es una detención, con la razón**: `ALARM_ROUTINE_FAILED`,
  `SEVERITY_HALT` (el brazo se detiene, se mantiene la energía), `routine
  '<name>', step '<step>': <why>`.
- **Se escribe en el archivo.** La pantalla muestra una rutina con lógica (sus
  bloques con sangría, lo que espera, sus señales y variables en vivo) pero no
  la edita: la enseñanza y las ediciones por índice se rechazan para ella. Lo
  que el programa deja fuera está en [not_done.md](not_done.md).

## La regla de la QoS retenida

Los tópicos marcados como latched arriba lo son porque cada uno es un estado, y
un estado que solo habla cuando cambia deja a quien llega después sin nada.
`barc_utils.qos.LATCHED` es el único perfil, en ambos extremos.

**Un suscriptor con la QoS por defecto sobre uno de ellos no recibe la muestra
retenida.** DDS deja que la conexión se forme (un escritor TRANSIENT_LOCAL
satisface a un lector VOLATILE), así que no hay error, ni advertencia, ni
pista. El suscriptor espera el siguiente cambio, y en un tópico que solo habla
al cambiar eso puede estar a horas de distancia o no llegar nunca.

`/estop_button` es donde más cuesta. Se publica al cambiar y solo al cambiar. Un
`mode_manager` suscrito a él como VOLATILE y reiniciado con el botón presionado
volvería creyendo que el botón está suelto, informaría IDLE y publicaría
`allow_jog`, `allow_goal` y `allow_routine` en verdadero: autorizando movimiento
con el paro de emergencia activado. `restart_app.sh` con el botón presionado es
el camino corto a ese síntoma. La suscripción lleva el mismo perfil latched que
el publicador (en `ModeManager.__init__`), y
`barc_mode_manager/test/test_estop_qos.py` lo protege.

**El error también corre en sentido contrario, y ese es más ruidoso.** Un lector
TRANSIENT_LOCAL frente a un escritor VOLATILE es un par incompatible: el enlace
nunca se forma. `/link_ok` es exactamente ese caso: el watchdog lo republica en
cada ciclo desde un publicador VOLATILE, así que `mode_manager` y
`link_manager` se suscriben con la QoS por defecto a propósito. Pedir
TRANSIENT_LOCAL ahí desconectaría en silencio al único tópico que condiciona
todo movimiento.

La regla que resulta: **coincidir con el publicador.** Un panel que lee
`/tool_state` o `/routine_catalogue` tiene que suscribirse latched, o se abre en
blanco y sigue en blanco hasta que alguien cambie la herramienta o la
biblioteca. `barc_gui` hace esto en `bridge.cpp`. `ros2 topic echo` no es prueba
de que un suscriptor escrito a mano funcionará: inspecciona primero los
publicadores y se pasa solo a TRANSIENT_LOCAL cuando todos lo son. Un
suscriptor escrito a mano no hace nada de eso.

<a id="the-two-clocks"></a>
## Los dos relojes

`/clock` no es gratis: todo nodo con `use_sim_time` se suscribe a él y gasta CPU
poniendo marcas de tiempo, y `/joint_states` suma más. Dos archivos fijan las
dos frecuencias: `barc_gazebo/worlds/arm_world.sdf` (`max_step_size` de 4 ms, de
modo que `/clock` late a 250 Hz) y `barc_gazebo/config/controllers.yaml`
(`update_rate: 200`, el bucle del `controller_manager` y con él `/joint_states`).
La capa de aplicación no necesita control al milisegundo, así que no paga por un
reloj más rápido. El mundo del cubo (`cube_stacking.sdf`) avanza a 2 ms, porque
una pinza que sostiene una pieza lo necesita, y `/clock` late a 500 Hz ahí. Las
mediciones están en la [página de barc_gazebo](../packages/barc_gazebo.md),
«Performance».

**La regla: un nodo que no interactúa directamente con el simulador no necesita
su reloj.** El lanzador inicia todos los nodos con el reloj de pared. Los dos
que necesitan el reloj del puerto son reiniciados con él por `link_manager`
cuando se abre un puerto, y de vuelta con el reloj de pared cuando se cierra
(`restart_clock_nodes.sh sim` y `restart_clock_nodes.sh real`).

**El reloj viene con el ejecutor.** La pila de cada puerto trae el reloj en que
vive el brazo que hay detrás: Gazebo publica `/clock` y su pila corre con él; el
brazo real no tiene `/clock`, y su pila (el agente, `robot_state_publisher`,
`move_group`, `arm_control`) corre con el reloj de pared. Así que abrir un
puerto es siempre el mismo acto: levantar la pila, reiniciar los dos nodos de
reloj con el reloj del puerto (`sim` o `real`) y solo entonces `CONNECTED`. Con
USB o WiFi ese reinicio cae sobre el reloj en que ya estaban, y se hace de todos
modos: un solo camino para tres puertos, y un reloj que nunca se cambia bajo un
nodo en ejecución.

| Nodo | `use_sim_time` con SIM abierto | Por qué |
|---|---|---|
| `motion_controller` | true | Pone marcas de tiempo a las trayectorias que ejecuta el controlador y lee TF contra el tiempo simulado. También sostiene ambos relojes a la vez: el plazo de liberación del jog es `time.monotonic()` a propósito, porque mide cuánto tiempo lleva una mano fuera del stick, y un Gazebo en pausa congelaría un plazo simulado. |
| `tool_manager` | true | Su driver simulado duerme la duración de una acción en su reloj, y marca el tiempo de `/tool_state` y `/ui/event_log`. |
| Gazebo, `robot_state_publisher`, `move_group` | true | Se fija en `sim_moveit.launch.py` y `sim_move_group.launch.py`: parte de la pila del puerto. |
| `robot_state_publisher`, `move_group`, `arm_control` with USB or WiFi | false | Se fija en `real_stack.launch.py`: el brazo real no tiene un `/clock` que esperar. |
| `routine_manager` | false | Solo marca el tiempo de `EventLog` y `RoutineCatalogue`; los puntos que guarda no llevan tiempo. |
| `mode_manager` | false | Su única medición de tiempo es cuánto lleva un estado en pantalla, que es tiempo de pared (`time.monotonic`). Sus consultas de TF piden la última transformación (`Time()`), así que no necesitan un reloj compartido. |
| `input_router` | false | Valida y reenvía. |
| `system_watchdog` | false | Envejece latidos. Un watchdog sobre un reloj que Gazebo puede pausar deja de vigilar cuando Gazebo se pausa. |
| `link_manager` | false | Vigila procesos y envejece `/link_ok`; abre el puerto, no vive en él. |

**Un nodo que publica una transformación dinámica hereda para ella el reloj del
puerto**, porque una consulta de TF compone la cadena y a TF le importa que las
marcas de tiempo coincidan. Un desajuste se ve así:

```
Lookup would require extrapolation into the past. Requested time 453.784000
but the earliest data is at time 1788225129.767125
```

453 s es tiempo simulado; 1788225129 s es el reloj de pared. El `tcp` de
`tool_manager` lo esquiva siendo una transformación estática, que vale para todo
tiempo.

## Una conexión es una sesión

Los nodos que no se reinician con el puerto (`barc_gui`, `mode_manager`,
`system_watchdog`) conservan estado derivado del tiempo: buffers de tf, el reloj
de RViz, las últimas juntas, la última falla del brazo. `link_manager` suma 1 a
`session` en `/link_state` cada vez que llega a `CONNECTED`, después de que los
nodos de reloj fueron reiniciados con el reloj del puerto, y cada uno de esos
nodos vacía lo que depende del tiempo cuando ve que `session` cambia. Lo que es
una decisión (el cerrojo del paro, el modo base, los ceros de trabajo, la
herramienta, la biblioteca de rutinas) vive en nodos que no se reinician,
precisamente para que sobreviva. `sim_stack.sh` inicia cada Gazebo en el tiempo
de pared (`initial_sim_time`), de modo que una sesión nueva nunca marca tiempos
anteriores a los de la última.

Las alarmas siguen a su origen: un Close que el operador pidió elimina las
alarmas del brazo y las de la pila del puerto y conserva las del sistema; el
paro permanece hasta que se libera. La tabla está en
[barc_mode_manager](../packages/barc_mode_manager.md).

<a id="the-power-on-protocol"></a>
## El protocolo de encendido

Toda conexión empieza **DISABLED** (`MODE_DISABLED`, `drives_enabled` en falso):
el firmware arranca con sus drivers apagados, y al simulador se le dice lo
mismo. Nada se mueve hasta que el operador arma el brazo, desde la franja al pie
del panel de enlace en la pestaña Estado o con el `enable` de la puerta. La
franja muestra *Desarmado*, *Armado* (ámbar hasta el primer HOME, luego verde),
*En paro* (el paro cerrojado, el botón presionado), *Liberar paro* (el paro se
puede liberar) o *Rearmar* (desarmado tras un paro de un brazo armado, o tras
un driver puesto a mano: el armado, con ese nombre); sin puerto está en gris y
no se puede presionar.

1. **Enable.** `input_router` pide `mode_manager/enable`. El estado pasa a IDLE
   con `drives_enabled` en verdadero y `drives` en 63 (todos los drivers), y
   `system_watchdog`, que vigila `drives` igual que vigila `estop_sw`, reenvía
   la máscara al brazo (`arm_control/set_drives`, que publica
   `arm_interfaces/Drives`; en el simulador registra «[sim] would be sent»).
   `enable` se rechaza sin brazo, con el paro cerrojado («rearm first»), con una
   alarma bloqueante, durante un cambio de herramienta, y en USB y WiFi mientras
   `/arm_readiness` no esté listo («the arm cannot be armed: <reason>»). Eso es
   un firmware que no ha dicho quién es, uno de otra versión de contrato, o una
   verificación fallida de la lista de armado del firmware (CAN, el nodo, los
   encoders, los drivers, la inclinación, la configuración, un paro cerrojado).
   El firmware rechaza la orden por las mismas razones; la verificación de este
   lado existe para que el operador lea por qué.
2. **El primer HOME**, de inmediato, enviado por `input_router` apenas el estado
   dice que los drivers están encendidos: `home_position` en juntas,
   **sin planificar** (`MoveToPosition.unplanned`). `motion_controller` le
   entrega al controlador un punto, a la mitad del ritmo del jog
   (`HOMING_SLOWER` en `goals.py`), sin MoveIt y sin los límites de software. Un
   brazo cuyos drivers estaban apagados queda donde cayó, a menudo más allá de un
   límite de software, y MoveIt se niega a planificar desde ahí; los ángulos de
   junta tampoco necesitan IK. Hasta que ese HOME termina, `homed` es falso: solo
   se autoriza una meta, y `system_watchdog` no levanta «joint outside its
   travel». Su final llama a `mode_manager/homed`, y desde entonces rigen los
   límites de software.
3. **La acción `initial` de la herramienta** (`initial: open` para las pinzas),
   ejecutada por `tool_manager` en el mismo flanco de `drives_enabled`.

**Disable** (solo desde IDLE, confirmado en la interfaz): `input_router` lleva
el brazo a `rest_position` (un parámetro de `input_router`: J1 en 0, J2 y J3 en
sus límites para que el brazo se recueste sobre su hombro, J5 de modo que la
herramienta cuelgue a plomo), y luego llama a `mode_manager/disable`. Antes de
que haya terminado el primer HOME el camino hacia allá es sin planificar, en
juntas; después, planificado como cualquier meta. `mode_manager` rechaza
`disable` mientras el brazo se mueve. El siguiente enable parte de ahí.

**Un paro queda en medio.** El paro virtual (el `Estop` del host) y el físico
(el botón) hacen lo mismo al brazo; solo difiere su camino. El botón actúa sobre
el hardware en el firmware sin preguntar a BARC y reporta el cambio; BARC
cerroja el paro para el resto del sistema. Cada junta frena a su desaceleración
máxima, luego se corta cada driver salvo J2, J3 y J5; el paro queda cerrojado y
todo movimiento bloqueado. Las salidas de la herramienta hacen lo que diga el
`on_estop` de su ficha (la pinza AR4 se mantiene: no se abre en un paro) y una
acción en ejecución termina. El paro detiene la herramienta pero no la bloquea:
mientras BARC esté conectado, el operador todavía puede accionarla a mano
(`tool`, `tool_set`, la pestaña Herramienta). Cambiar la herramienta sigue
rechazado. **Liberar el paro** (*Liberar paro*, o el `estop` de la puerta otra
vez; para el botón, soltarlo) **deja el brazo DISABLED**, con J2, J3 y J5
todavía sosteniéndolo: no se rearma por sí solo. Si estaba armado cuando llegó
el paro, se activa `SystemState.rearm_due` y el siguiente armado se llama
*Rearmar*. **El rearme es exactamente el primer armado**: el `enable` de la
puerta, la misma verificación de `/arm_readiness`, todos los drivers encendidos,
y el primer HOME de inmediato, sin planificar y sin los límites de software, que
vuelven a regir cuando termina. `rearm` se rechaza con una alarma bloqueante (la
alarma de desajuste de encoder se borra con la propia liberación), sin enlace
con el brazo, y mientras el botón físico esté presionado (entonces solo se borra
la fuente virtual).

**Qué deja encendido un paro.** J2 y J3 cargan el peso del brazo y J5 el de la
muñeca (el `DRIVES_HOLD_MASK` del firmware; `ExecStatus.drives` los lee).
Mientras un paro sostiene, ninguna orden los corta ni enciende nada. Liberado,
siguen sosteniendo hasta una orden **nueva** de `Drives`: la del rearme
(`DRIVES_ALL`, tras la verificación de armado), una máscara puesta a mano, o
`DRIVES_NONE` con el brazo en reposo. El mismo `seq` repetido solo confirma la
orden anterior. Las fuentes del paro son el botón, el `Estop` del host, el host
callado durante 3 s (`STOP_HOST_SILENT`), el bus CAN callado durante 3 s
(`STOP_CAN_SILENT`) y una junta que no sigue su orden (`STOP_FOLLOWING`).
`mode_manager` cerroja el paro cuando aparece una de estas tres fuentes de
silencio o de seguimiento en un brazo real (`/arm_readiness`). Las reglas de
`Drives` están escritas en `arm_interfaces/msg/Drives.msg`.

**Un driver a mano.** La sección Avanzado de la pestaña Estado enciende o apaga
un driver (o todos, junta 0), tras una advertencia (el `set_driver jN:on|off`
de la puerta, o `all:on|off`; `mode_manager/set_driver`). Solo en el brazo real
por USB o WiFi, sin paro cerrojado y con el brazo quieto, armado o desarmado.
Parte de los drivers tal como están (todos si está armado, la máscara puesta a
mano, o lo que reporte el firmware) y deja el brazo DISABLED con esa máscara:
`SystemState.drivers_by_hand` es verdadero, `SystemState.drives` lleva la
máscara, y todo movimiento se rechaza hasta el siguiente enable (mostrado como
*Rearmar*), que vuelve a encender todos los drivers y vuelve a exigir el primer
HOME. Los seis encendidos a mano es energizado, no armado.

**Ceros con el brazo en reposo.** El cero de un encoder (el `zero_joint jN` de
la puerta, o uno de los botones del nodo mantenido 2 s) se acepta siempre que el
brazo esté en reposo, armado o desarmado, también con J2, J3 y J5 sosteniendo
tras un paro o con drivers encendidos a mano. Mientras el brazo se mueve, o con
el bus CAN caído, se rechaza.

**Los drivers se apagan.** Una alarma de corte de energía
(`SEVERITY_DEENERGISE`) pasa el brazo a DISABLED, y el siguiente HOME vuelve a
ser el primero. Una sesión nueva o un puerto perdido también lo pasan a
DISABLED; en el brazo real J2, J3 y J5 siguen sosteniendo en ese caso, porque
un firmware que perdió a su host hace un paro silencioso y no corta nada
(`_drives_off_holding` en `mode_manager`). Se puede cambiar una herramienta con
el brazo DISABLED.

## Orden de arranque, y por qué

`launch_barc.sh` **nunca mata nada** y nunca lanza encima de lo que ya está
corriendo; para reiniciar algo se lo baja primero, con `stop.sh`. Todo nodo
arranca con el reloj de pared, y el lanzador no se conecta a nada por su
cuenta. Los scripts, sus opciones y sus registros están en
[scripts.md](scripts.md); la primera ejecución está en
[getting_started.md](getting_started.md).

1. **`mode_manager`**: quien publica el estado primero, quien lo consulta
   después. Todo lo que está aguas abajo se niega a actuar sin un `SystemState`,
   porque la ausencia de autoridad tiene que significar ausencia de movimiento y
   no movimiento libre.
2. **`system_watchdog`**, segundo, en segundo plano con su salida en la terminal
   del lanzador. Es el único publicador de `/link_ok` y el que responde a
   `expect_restart`, y `link_manager` necesita ambos antes del reinicio de
   reloj. Su `startup_grace` (20 s) evita que juzgue un sistema a medio
   arrancar: durante ese lapso mantiene `/link_ok` al día y no juzga a nadie. Su
   lista de nodos opcionales es lo que pide este lanzamiento más lo que ya
   estuviera arriba; el mando, en cambio, es a pedido, y un paro anunciado
   mediante `expect_stop` no levanta nada.
3. **`link_manager`**: con `--port` abre el puerto de inmediato
   (`initial_port`), así que Gazebo y MoveIt cargan en paralelo con el resto de
   la capa; el reinicio de reloj espera por sí solo a que existan
   `motion_controller` y `tool_manager`.
4. **`tool_manager`**, luego **`routine_manager`**: los dos almacenes
   opcionales, arriba antes de que algo pueda pedirles una herramienta o una
   rutina. `tool_manager` monta la herramienta escrita en `fitted_tool.yaml` en
   la carpeta de datos de BARC, la que estaba puesta cuando BARC corrió por
   última vez, porque una herramienta sigue atornillada entre reinicios; solo
   cuando ese archivo no existe el lanzador pasa `fitted_tool:=ar4_gripper`. Una
   brida desnuda es lo que hay que pedir: `--no-tool` omite el nodo, un
   `set_tool` vacío quita la herramienta de un nodo que está arriba. Los
   archivos de lanzamiento que inician `move_group` leen el mismo archivo, así
   que el planificador planifica para el TCP de esa herramienta desde el
   comienzo.
5. **`input_router`**: la puerta, abierta una vez que hay algo detrás.
6. **`motion_controller`**.
7. **Los periféricos** que se pidieron. Sin opciones, la interfaz sola:
   `barc_translator` y `barc_gui`. Con `--pad` o `--both`, primero
   `gamepad_driver`.

Abrir el puerto SIM, desde el selector, la puerta o `--port`: `link_manager`
ejecuta `sim_stack.sh up <world>` (Gazebo sin interfaz gráfica, los
controladores, `move_group`), espera `move_action`, `/link_ok` y un mensaje de
`/clock`, reinicia `motion_controller` y `tool_manager` con
`use_sim_time:=true` (`restart_clock_nodes.sh sim`), y llega a `CONNECTED` una
vez que ambos vuelven a latir. Cerrar es el espejo: `sim_stack.sh down` y
`restart_clock_nodes.sh real`.

Abrir USB o WiFi es el mismo camino con la otra pila: `link_manager` ejecuta
`arm_stack.sh up usb <device>` o `up wifi` (el agente micro-ROS, luego
`robot_state_publisher`, `move_group` y `arm_control` con el reloj de pared),
espera `move_action` y muestras de `/joint_states` del brazo, que llegan cuando
su firmware ha abierto una sesión con el agente, luego `/link_ok`, reinicia los
nodos de reloj con `restart_clock_nodes.sh real`, y llega a `CONNECTED` una vez
que ambos vuelven a latir. Cerrar es `arm_stack.sh down` y
`restart_clock_nodes.sh real`, lo que deja libre el dispositivo serial.

`restart_app.sh` reinicia los nodos propios de la capa de aplicación
(`mode_manager`, `tool_manager`, `routine_manager`, `input_router`,
`motion_controller`, y el mando si estaba encendido), los que estaban arriba, en
ese orden y nada más, con el reloj del puerto abierto. Llama primero a
`system_watchdog/expect_restart` para que el remedio no levante su propia
alarma, y repone solo lo que ya estaba arriba.

## Llevarlo al brazo real

Al brazo real se llega por dos puertos, y difieren solo por debajo del agente.
Por encima de él (`robot_state_publisher`, `move_group`, `arm_control`, toda la
capa de aplicación) USB y WiFi son la misma pila, levantada por el mismo script,
vigilada por el mismo módulo (`barc_link_manager/barc_link_manager/stack_arm.py`),
y el firmware habla el mismo contrato por ambos. El firmware se describe en
[../firmware/overview.md](../firmware/overview.md); las tramas entre sus dos
placas están en [../firmware/can_protocol.md](../firmware/can_protocol.md); lo
que hay que instalar en el PC está en [dependencies.md](dependencies.md).

| | USB | WiFi |
|---|---|---|
| La línea | el puente USB-serial de la placa controladora, nombrado por su enlace `/dev/serial/by-id` | la red propia del brazo: su controlador es el punto de acceso |
| El agente | `micro_ros_agent serial`, con la velocidad en baudios y las banderas de `stty` que `projects/barc/config/link.env` da al chip, buscado por sus ids USB | `micro_ros_agent udp4`, en `AGENT_UDP_PORT` del mismo archivo |
| Lo que debe cumplirse de antemano | hay conectado un dispositivo de un chip conocido | esta máquina está en `ARM_NETWORK` y tiene `AGENT_ADDRESS`, la dirección a la que el firmware envía su sesión; unirse se hace en la configuración de red del sistema operativo, y nada en BARC busca el brazo |
| La segunda fila del selector | los dispositivos seriales, cada uno con su chip | una entrada: la red en que está esta máquina, en gris y con la razón cuando no es la del brazo |
| Peldaño 1 de la escalera de reconexión (`link_grace_<port>`) | 3 s: una línea serial no parpadea | 10 s: un enlace WiFi parpadea, y relanzar por un parpadeo es peor que el parpadeo |

En ambos, la sesión es del firmware para abrirla: hace ping al agente hasta que
responde, y tras un agente relanzado o una placa reiniciada abre una nueva por
sí mismo. Así que `link_manager` espera al brazo en lugar de buscarlo, y un
enlace perdido se repara solo de este lado: el agente se relanza si murió, y el
firmware nunca se resetea, porque un firmware que se reinicia suelta los
drivers y J2, J3 y J5 sostienen el brazo contra la gravedad.

**Qué llega a cada extremo de cada canal**, por puerto:

| Canal | Cliente | Servidor con SIM | Servidor con USB o WiFi | Sin puerto |
|---|---|---|---|---|
| `/move_action`, `/sequence_move_group`, `/compute_ik`, `/compute_fk` | `motion_controller` | `move_group` de la pila SIM, reloj simulado | `move_group` de la pila real, reloj de pared | ninguno; `mode_manager` no autoriza nada, así que nadie pregunta |
| `/arm_controller/follow_joint_trajectory` | `motion_controller`: metas, rutinas, jog, la retención | el JTC dentro de `gz_ros2_control` | `arm_control` | ninguno |
| los tópicos del firmware (`arm_interfaces`) | `arm_control` | no existe | el firmware, a través del agente | ninguno |
| `/arm_control/estop` | `system_watchdog` | no existe: el watchdog registra el paro como «[sim] would be sent» | `arm_control` | ninguno |
| `/joint_states` | los lectores de la tabla de tópicos | `joint_state_broadcaster` | el firmware, a través del agente | ninguno, así que `/link_ok` es falso |
| `/robot_description` (latched) | `input_router`, `motion_controller`, el RViz de la interfaz | `robot_state_publisher`, el URDF de Gazebo | `robot_state_publisher`, el URDF simple | ninguno; los nodos arrancan sin él y lo leen cuando llega |
| `/clock` | los nodos con `use_sim_time` | `ros_gz_bridge` | no existe | no existe, y por eso la capa arranca con el reloj de pared |
| `/estop_button`, `/arm_fault` | `mode_manager`, `system_watchdog` | `system_watchdog`, simulándolos | el firmware, a través del agente | `system_watchdog`, simulándolos |

**El ejecutor es `arm_control`, y el firmware reproduce.** Ni el cable ni el
WiFi pueden llevar un lazo de control a la frecuencia del motor, así que al
brazo no se le envían consignas. `arm_control` sirve
`/arm_controller/follow_joint_trajectory` (el nombre que da
`moveit_controllers.yaml`), remuestrea cada trayectoria a un periodo fijo
(`period_ms`, 10 por defecto) con una posición y una velocidad por junta, y la
alimenta en bloques de `SAMPLES_PER_CHUNK` (32) muestras a un anillo en la placa
controladora a medida que el anillo se vacía. El firmware reproduce el anillo
con su propio reloj y no calcula nada sobre la trayectoria. El contrato entre
ambos es el paquete `arm_interfaces` y es todo lo que un firmware tiene que
cumplir de este lado; los campos y las reglas de cada mensaje están en su
[página](../packages/arm_interfaces.md), y el lado del host con sus parámetros
está en la [página de barc_arm_control](../packages/barc_arm_control.md).

El firmware dice con qué versión de contrato fue compilado cuando se abre su
sesión (`FirmwareInfo.CONTRACT_VERSION`, **3**), y `arm_control` publica en
`/arm_readiness` si coincide, porque el agente micro-ROS empareja tópicos solo
por nombre de tipo y un firmware de otra versión se conectaría y leería mal la
disposición. BARC se niega a armar un firmware de otra versión.

**Quién lleva cada paro, y en qué sentido.** El brazo se detiene de tres
maneras, y difieren en quién decide, en qué sentido viaja la orden y qué hace
falta para volver a moverse. Los dos paros de emergencia hacen lo mismo al
brazo; vienen de extremos opuestos:

| | Decide | Viaja | En el firmware | Se reporta | Lo libera |
|---|---|---|---|---|---|
| El botón físico | el operador, junto al brazo | a ninguna parte: el botón está cableado al firmware, que actúa sin ROS | de inmediato: cada junta frenada a su desaceleración máxima, el anillo vaciado, los drivers cortados salvo J2, J3 y J5, cada bloque descartado; `stop` `STOP_BUTTON` | hacia arriba: `/estop_button` (latched) a `mode_manager`, que cerroja el paro; `ExecStatus` a `arm_control`, que termina la meta | el botón soltado: eso libera el paro (el virtual sigue al botón), y el brazo queda DISABLED con J2, J3 y J5 sosteniendo hasta que se arme otra vez |
| El paro del host: el `estop` de la puerta, o una alarma `DEENERGISE` | `mode_manager` (`estop_sw`); `system_watchdog` para la alarma | hacia abajo: `system_watchdog` ve `estop_sw` en `/system_state` y llama al `~/estop` de `arm_control`; `arm_control` publica `Estop` en `<firmware>/estop` y lo repite cada 0.5 s mientras se mantiene | lo mismo, dentro de un periodo de control sin importar cuántos bloques haya en cola; `stop` `STOP_HOST` (`STOP_BOTH` con el botón) | `ExecStatus.stop` y `drives` a `arm_control`, que termina la meta, rechaza nuevas y reporta degradado hasta la liberación | la liberación en `mode_manager` (su `rearm`; borrar la alarma, para la alarma): el watchdog llama a `~/estop` con `false`, y `arm_control` envía un `Estop` con `engage` en falso. Borra solo `STOP_HOST`; el brazo queda DISABLED hasta que se arme otra vez |
| El STOP de una trayectoria: stop, pausa, una meta sobre una en ejecución, la retención | `motion_controller`; `arm_control` para una meta que desplaza a otra | hacia abajo: `ExecCommand` STOP en `<firmware>/exec_command` | el firmware frena a lo largo de la trayectoria con su rampa y sostiene; los drivers siguen energizados | `ExecStatus`: `HOLDING` con `ERROR_STOPPED` | nada: se reproduce la siguiente trayectoria |

`motion_controller` sostiene el brazo en el flanco de estop sea cual sea el
paro, y `mode_manager` rechaza todo movimiento hasta que se libere el paro y se
arme otra vez el brazo. Si `arm_control` no responde, el watchdog lo dice (un
WARN en el registro de eventos), vuelve a enviar el paro apenas `arm_control`
regresa, y el movimiento permanece retenido entre tanto. Con el simulador no hay
firmware al que enviarlo, y el watchdog registra la orden como «[sim] would be
sent».

Dos junturas merecen nombre porque son seguridad, no plomería. El paro físico se
resuelve **en hardware** y nunca viaja por el camino de ROS: el botón llega
directo al firmware, y `/estop_button` solo lo reporta. El paro virtual va al
revés (`system_watchdog` vigilando `estop_sw`, `arm_control` llevándolo como
`Estop`) y el firmware lo obedece igual, antes que cualquier cosa puesta en cola
para la trayectoria. Y **qué juntas se desenergizan es política del firmware**:
J2, J3 y J5 sostienen el brazo contra la gravedad, y una configuración de ROS
desactualizada que las omitiera convertiría un paro de seguridad en una caída.
`Estop` dice detente, nunca qué juntas.

El firmware tiene dos variantes de la placa central, `hw` (el brazo: drivers,
CAN, el botón de paro) y `mock` (sin drivers y sin CAN: reproduce el anillo y
reporta las muestras como sus estados de junta, de modo que ambos puertos se
pueden probar sin el brazo); una compilación sirve a USB y WiFi, con el puerto
elegido al arrancar. Cómo se prueba BARC con la variante `mock` está en
[barc_link_manager](../packages/barc_link_manager.md), «Trying USB and WiFi
without the arm». El primer grabado y la calibración de las placas reales están
en [../firmware/first_flash.md](../firmware/first_flash.md).

| Reemplazado en USB y WiFi | Se conserva |
|---|---|
| Gazebo, `gz_ros2_control` y el JTC, por `arm_control` de este lado del agente y el anillo y la reproducción del firmware del otro | El **contrato**: la acción `FollowJointTrajectory` y `/joint_states` |
| `joint_state_broadcaster`, por el firmware publicando `/joint_states` él mismo | El modelo, las juntas y sus límites: el URDF simple es el sobre el que se construye el modelo simulado |
| `/clock` de `ros_gz_bridge`, por ningún reloj: todo con el reloj de pared | `use_sim_time`: nada que cambiar; `link_manager` reinicia los nodos de reloj con el tiempo de pared para todo puerto cuyo reloj sea real |
| `system_watchdog` simulando `/estop_button` y `/arm_fault`, por el firmware publicándolos, y los servicios del watchdog se rechazan | Los tópicos mismos, sus tipos y su QoS: `/estop_button` latched, `/arm_fault` al cambiar |
| | Toda la capa de aplicación; `barc_gui` se nombra a sí misma según el puerto en `/link_state` |
