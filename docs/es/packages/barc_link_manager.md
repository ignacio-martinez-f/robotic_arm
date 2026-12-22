> English version: [../../en/packages/barc_link_manager.md](../../en/packages/barc_link_manager.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_link_manager

**Por qué puerto se llega al brazo, y en qué fase está.** El programa tiene tres
puertos (el simulador, USB y WiFi) y este es el nodo que sabe cuál está elegido
y levanta lo que hay detrás. Lo publica en `/link_state`, con latch, y todas las
demás partes del sistema se enteran de los puertos desde ahí y de ningún otro
lugar.

Es el único nodo que inicia y detiene la pila de un puerto: el simulador, y el
agente micro-ROS y el servidor de trayectorias del brazo real detrás de USB y
WiFi. "Quién levantó Gazebo" se responde con un solo nombre, igual que "quién
movió el brazo".

Por qué no la GUI: es un periférico y no decide; una instalación `--none`
manejada por ssh también tiene que poder conectar. Por qué no el watchdog:
juzga y no ejecuta, y un `ros2 launch` que se cuelga detendría su bucle de
revisión.

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_link_manager/`, y el
módulo Python es `barc_link_manager/` dentro de ella. La clase del nodo se arma
a partir de clases parciales (mixins), una por responsabilidad. Comparten el
estado de un único objeto, y cada una lista en el docstring de su módulo los
atributos del nodo que lee y escribe. Cada función se describe en el archivo
donde vive.

| Archivo | Responsabilidad |
|------|----------------|
| `link_manager_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne los mixins, su cableado (`__init__`: cada parámetro, publicador, suscripción, servicio y cliente), el tick `_check` que entrega cada fase a su mixin, y `main`. |
| `readings.py` (`ReadingsMixin`) | Lo que el nodo oye del watchdog y de `mode_manager`: `/link_ok` y su frescura, `/system_state`, `/node_heartbeat`. |
| `reporting.py` (`ReportingMixin`) | Lo que el nodo dice: `/link_state` (publicación, detección de cambios, la cuenta de sesión), su estado de latido, y una negativa escrita una sola vez en `/ui/event_log`. |
| `rescan.py` (`RescanMixin`) | Qué puertos ofrece esta máquina: volver a escanear cada pila, el reescaneo periódico en `NO_PORT`, `~/rescan`. |
| `clock_restart.py` (`ClockRestartMixin`) | El protocolo del reinicio del reloj: las banderas y códigos de salida del script, la escucha de `/clock`, preguntar a los nodos de reloj de una pila adoptada por `use_sim_time`, avisar al watchdog, los textos del paso del reloj. |
| `opening.py` (`OpeningMixin`) | Abrir un puerto: las reglas de `~/set_port`, el puerto inicial, iniciar la pila, adoptar una pila encontrada levantada al nacer. |
| `closing.py` (`ClosingMixin`) | Cerrar un puerto: `~/disconnect`, `DISCONNECTING` (vaciar, bajar la pila, devolver los nodos de reloj al reloj de pared), entrar en `NO_PORT`. |
| `bringup.py` (`BringupMixin`) | `CONNECTING`: los pasos bajar, subir, listo, reloj, latidos; su `detail`; un arranque que falla (bajar, esperar, subir de nuevo); las salidas a `CONNECTED` y `FAILED`. |
| `connected.py` (`ConnectedMixin`) | `CONNECTED`: vigilar una pérdida, dar al planificador la herramienta montada (el relanzamiento de `move_group`, el brazo simulado generado de nuevo), y `~/reset_world`. |
| `ladder.py` (`LadderMixin`) | `LINK_LOST` y `FAILED`: perder el enlace, la escalera de reconexión por capas, el reinicio del reloj como peldaño, rendirse, una llegada tardía. |
| `processes.py` | Los procesos de una pila vistos desde fuera de ROS: lanzar desacoplado con el encabezado del log, releer la última línea útil de un script, patrones de proceso, visibilidad de `move_action`. |
| `stack_sim.py` | El puerto SIM: la pila de Gazebo, la lista de mundos, `reset_world`, la generación del brazo con su herramienta. Declara la interfaz que da cada módulo de puerto. |
| `stack_arm.py` | Lo que comparten USB y WiFi: el agente micro-ROS y la pila con reloj de pared, juzgadas por procesos y por `/joint_states` frescos. |
| `stack_usb.py` | El puerto USB: los dispositivos seriales y sus chips. |
| `stack_wifi.py` | El puerto WiFi: la red del brazo, leída de NetworkManager. |
| `world_file.py` | Lectura pura de los objetos de un archivo de mundo: dónde va cada uno, si es estático, cómo se crea de nuevo. Sin ROS, sin Gazebo. |
| `launch/link_manager.launch.py` | El nodo solo, con `initial_port` y `initial_option`. |
| `launch/real_stack.launch.py` | La pila real junto al agente: `robot_state_publisher`, `move_group`, `arm_control`, cada uno con un interruptor (`rsp`, `move_group`, `arm_control`). |
| `launch/sim_move_group.launch.py` | `move_group` solo, tal como lo ejecuta la pila del simulador. |
| `test/` | `test_world_objects.py` (el lector de archivos de mundo) y la revisión de flake8. |

## Qué hace, y solo esto

1. **Es el único que sabe qué puerto está elegido y en qué fase.** Lo publica
   en `/link_state`, con latch, junto con el número de sesión (ver *Una
   conexión, una sesión*).
2. **Levanta y baja la pila del puerto**: `sim_stack.sh up|down` (Gazebo,
   `gz_ros2_control`, `robot_state_publisher`, el puente de `/clock` y
   `move_group`), y para USB y WiFi `arm_stack.sh up|down` (el agente
   micro-ROS, y `robot_state_publisher`, `move_group` y `arm_control`, el
   servidor de la acción de trayectoria, con reloj de pared).
3. **Reinicia los dos nodos de reloj** (`motion_controller`, `tool_manager`)
   con el reloj del puerto después de cada conexión, y con el reloj de pared
   después de cada desconexión (`restart_clock_nodes.sh sim|real`), avisando
   antes al watchdog con `expect_restart` (ver *El reinicio del reloj*).
4. **Hace cumplir las dos reglas**: un puerto se abre solo desde `NO_PORT`; un
   puerto se cierra solo con `motion_active` en falso, salvo en `LINK_LOST` y
   `FAILED`, donde cerrar siempre se acepta.
5. **Vigila lo que levantó**, a `check_rate`: los procesos, el avance del
   arranque, `/link_ok`. De ahí salen `CONNECTING`, `CONNECTED`, `LINK_LOST` y
   `FAILED`. En `LINK_LOST`, y cuando un arranque no sube, vuelve por el mismo
   puerto con la escalera de reconexión, hasta que lo consigue, se rinde, o
   alguien cierra el puerto.
6. **Dice qué puertos puede ofrecer esta máquina**, y por qué no los demás.
7. **Arranca mirando, no suponiendo.** Una pila encontrada levantada al nacer
   se adopta, nunca se duplica (ver *Adoptar una pila*). Eso es lo que permite
   que un `link_manager` que muere y vuelve deje el brazo en paz. Las pilas se
   lanzan en su propia sesión por la misma razón.
8. **Da al planificador la herramienta montada**: cuando `/execution_state`
   dice que `move_group` planifica para otro TCP, relanza `move_group` (ver
   *Dar la herramienta al planificador*).
9. **Repone el mundo del simulador** con `~/reset_world`.

## Qué NO hace

No autoriza ni decide modos (`mode_manager`); no juzga fallas ni levanta
alarmas ([`system_watchdog`](barc_system_watchdog.md)); no mueve el brazo y no
tiene ningún cliente de `FollowJointTrajectory` ni de `MoveGroup`
(`motion_controller` es el único); no habla con el firmware; no sabe qué
periférico pidió algo (la puerta, `input_router`, lo oculta); y no mata nada
fuera de su pila (`stop.sh` es el único paro total). **Nunca reinicia el P4**:
`reset_p4.sh` jamás se llama desde un automatismo.

## A quién reporta

| Qué | Por dónde | Quién lo lee |
|---|---|---|
| Su ESTADO: puerto, fase, detalle, qué ofrece cada puerto, la sesión, si se está recargando el planificador | `/link_state`, con latch | `mode_manager` (`NO_PORT` / `DISCONNECTED`, `TOOL_CHANGE`), `system_watchdog` (la fase, para olvidar la sesión del brazo), `barc_gui` (el selector) |
| Sus SÍNTOMAS: `busy` mientras conecta, cierra, espera en `LINK_LOST` o relanza `move_group` por la herramienta; `degraded` en `LINK_LOST` mientras relanza una pieza del puerto abierto que murió | `/node_heartbeat`, vía `barc_utils.heartbeat` | `system_watchdog`, que juzga |
| Lo que el operador debe leer | `/ui/event_log` | las interfaces |
| La respuesta a cada petición: aceptada o rechazada, y por qué | `SetPort.message`, `Trigger.message` | `input_router`, que la transmite |

## Interfaces

### Publica
| Tópico | Tipo | Notas |
|-------|------|-------|
| `/link_state` | `barc_interfaces/LinkState` | **Con latch** (`TRANSIENT_LOCAL`, `RELIABLE`, `KEEP_LAST` 1), en cada cambio. Lleva `port`, `phase`, `attempt`, `max_attempts`, `detail`, `ports` (un `LinkPort` por puerto), `active_option`, `session` y `reloading`. `reloading` es verdadero mientras `move_group` se relanza por la herramienta montada (y, en el simulador, el brazo se genera de nuevo); la fase sigue siendo `CONNECTED`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Lo que el operador debe leer, incluida cada negativa. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | El suyo propio. |

### Se suscribe a
| Tópico | Tipo | Para qué se usa |
|-------|------|----------|
| `/link_ok` | `std_msgs/Bool` | El veredicto del watchdog sobre el brazo. Una muestra de más de 2 s (`LINK_OK_MAX_AGE`) cuenta como falsa, y ninguna muestra fresca como "sin watchdog". |
| `/system_state` | `barc_interfaces/SystemState` | **Con latch.** `motion_active`. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | El reinicio del reloj espera a que los nodos de reloj vuelvan a latir. |
| `/tool_state` | `barc_interfaces/ToolState` | **Con latch.** La herramienta que el reinicio del reloj vuelve a poner (`--tool=`). |
| `/execution_state` | `barc_interfaces/ExecutionState` | Solo `model` y `model_detail`: si `move_group` planifica para la herramienta montada (ver *Dar la herramienta al planificador*). |
| `/clock` | `rosgraph_msgs/Clock` | Best effort, solo mientras el reinicio del reloj lo espera (`--clock-heard`). |
| `/joint_states` | `sensor_msgs/JointState` | Best effort, solo mientras se usa USB o WiFi: si las muestras del brazo llegan después del último arranque del agente. |

### Servicios
| Servicio | Tipo | Propósito |
|---------|------|---------|
| `~/set_port` | `barc_interfaces/SetPort` | Abrir un puerto: `port` es `LinkState.SIM`, `USB` o `WIFI`; una `option` vacía es la predeterminada del puerto. |
| `~/disconnect` | `std_srvs/Trigger` | Cerrar el puerto. |
| `~/rescan` | `barc_interfaces/SetPort` | Volver a mirar lo que ofrece `port` (`option` se ignora). |
| `~/reset_world` | `std_srvs/Trigger` | Devolver los objetos sueltos del simulador a como dice el archivo de mundo. Solo con el simulador en `CONNECTED`, nada en movimiento (`motion_active` en falso) y sin un cambio de herramienta en curso; de lo contrario se rechaza con `only with the simulator connected`, `stop first` o `the tool is being changed: wait`. |

### Llamadas
| Servicio | Tipo | Propósito |
|---------|------|---------|
| `system_watchdog/expect_restart` | `std_srvs/Trigger` | Anuncia un reinicio deliberado. Se llama, nunca se espera. |
| `motion_controller/get_parameters`, `tool_manager/get_parameters` | `rcl_interfaces/GetParameters` | Solo al adoptar una pila: `use_sim_time` de los nodos de reloj que están levantados. |

Las negativas, en `message`: `close the port first`, `wait: the port is closing`,
`unknown port: N`, el `unavailable_reason` del puerto, `world X does not exist`;
`stop first`, `no port is open` y `the port is already closing` para
`disconnect`; y `wait: adopting the stack` para ambos, durante los primeros
segundos de una adopción. Este nodo también escribe cada negativa una vez en
`/ui/event_log` ("connect refused: ...", "disconnect refused: ...", "rescan
refused: ...", "reset_world refused: ..."), e `input_router` no la repite.

## Fases

```
          +-- stack did not come up: down, wait, up, "attempt N of M" --+
          v                                                            |
NO_PORT --set_port--> CONNECTING --stack up, /link_ok, clock nodes back--> CONNECTED
                          |                                                  |
                          +--ladder spent, the clock   --> FAILED   /link_ok lost or a piece died
                             restart spent its tries,      ^                 v
                             or no watchdog/motion         +-- ladder spent -- LINK_LOST
any phase but NO_PORT --disconnect--> DISCONNECTING (port already NONE) --> NO_PORT
```

**Abrir SIM**: `sim_stack.sh up <world>` desacoplado; `detail` a 1 Hz
("starting Gazebo", "Gazebo up, waiting for move_action", "move_action up,
waiting for the controllers"). Una vez que `move_action` está servido,
`/link_ok` es verdadero y se oye un mensaje de `/clock`: `expect_restart`,
`restart_clock_nodes.sh sim`, `detail` "setting the clock of the motion nodes";
cuando los dos nodos de reloj vuelven a latir: `CONNECTED`. Si la pila no sube,
se baja y se levanta de nuevo, con la escalera de más abajo; cuando la escalera
se agota: `FAILED` con la razón del último intento y el archivo que la contiene
(ver *Por qué falló, y dónde queda escrito*), puerto aún fijado, y lo que haya
subido se deja arriba.

**Abrir USB o WiFi**: `arm_stack.sh up usb <device>` o `arm_stack.sh up wifi`
desacoplado, que inicia el agente micro-ROS sobre el dispositivo serial o sobre
UDP, y `robot_state_publisher`, `move_group` y `arm_control` con reloj de pared.
`detail` sigue a la pila a medida que sube: "starting the micro-ROS agent",
"agent up, starting robot_state_publisher, move_group and arm_control", y luego
"agent up, waiting for the arm's session". El agente es un servidor, y la
sesión la abre el firmware. La pila está lista cuando sus cuatro piezas están
arriba, `move_action` está servido y han llegado al menos tres muestras de
`/joint_states` después de este arranque, la última con menos de 1 s (ver "Why
ready listens to /joint_states itself" en `stack_arm.py`). Con `/link_ok`
verdadero ejecuta `expect_restart` y `restart_clock_nodes.sh real`: el reloj
del puerto es el reloj de pared, y los nodos de reloj se reinician igualmente,
porque abrir es un solo camino para los tres puertos. `CONNECTED` llega cuando
ambos vuelven a latir. Un agente que espera sin sesión no es una falla hasta que
se agota `stack_timeout`; entonces la pila baja y sube de nuevo como un intento
más, y la última razón pregunta lo que corresponde al puerto ("no session from
the arm: is the arm on, and does it run the firmware for the serial line?").

**Un arranque que no sube también sube la escalera**, en todos los puertos. Una
pila no sube por el mismo tipo de razones por las que se pierde un enlace (un
spawner de controlador que murió mientras Gazebo cargaba, un agente que cayó
mientras el brazo abría su sesión) y un arranque más es lo que la trae de
vuelta. Así que una falla de la pila misma (su script terminó con error,
`stack_timeout` agotado, una pieza suya hallada muerta una vez terminado su
script, o la pila lista y `/link_ok` aún en falso tras `link_up_timeout`, que es
`move_action` servido y sin `/joint_states`) no es `FAILED` de inmediato:

1. la razón va a `/ui/event_log` como advertencia, y luego "attempt N of M:
   relaunching the SIM stack" (o la pila USB o WiFi);
2. la pila se baja (`sim_stack.sh down`, o `arm_stack.sh down`), se espera
   `link_grace_<port>` x N, y se vuelve a subir desde `up`, con `detail`
   "attempt N of M: <the step>" todo el tiempo;
3. en `max_attempts`, o `give_up_after` s después de la primera falla de este
   arranque, `FAILED` con la razón del último intento.

Que falte el watchdog, que `motion_controller` no aparezca y que falle un
reinicio del reloj no son fallas de la pila: relanzarla no los resolvería, y
van directo a `FAILED`.

Con `initial_port` la pila arranca al nacer y el reinicio del reloj espera hasta
que exista `motion_controller` (`detail` "waiting for motion_controller"), solo
por él: `tool_manager` es opcional, el lanzador lo inicia antes que
`motion_controller` cuando existe, y el script lo reinicia solo si estaba
arriba. La espera tiene su propio `stack_timeout`, contado desde el momento en
que la pila está lista: "motion_controller did not appear in 120 s; its output
is in /tmp/arm_launch.log". Un `motion_controller` que aparece más tarde aún
cuenta desde `FAILED`.

**`/link_ok` viene del watchdog, y `detail` lo dice.** Mientras la pila está
lista y no hay ningún `/link_ok` fresco, `detail` es "waiting for the watchdog
(/link_ok)"; "waiting for /joint_states" es para un watchdog que está presente
y dice falso. El lanzador inicia el watchdog antes que este nodo, así que en un
arranque normal el primero no se ve. Un `stack_timeout` agotado con la pila
lista y sin watchdog falla como "the watchdog (system_watchdog) is not
publishing /link_ok; it writes to the launcher's terminal" (el watchdog es el
único nodo que no escribe su log en `/tmp/arm_launch.log`), no como "the
simulator did not come up", y un `/link_ok` tardío todavía se escucha desde
`FAILED`.

### El reinicio del reloj

Está en el camino de toda conexión: el ícono del escritorio pasa por él igual
que Abrir en el selector, y los nodos de reloj nunca se inician con tiempo
simulado para saltárselo. Ejecutado solo, el script gastaría la mayor parte del
tiempo en llamadas a la CLI de `ros2` que descubren el grafo desde cero. Este
nodo tiene un participante ya caliente, así que le pasa al script lo que sabe:

- `--warned`: acaba de llamar a `expect_restart` él mismo (si el servicio
  estaba), así que el script no lo vuelve a llamar: un solo "restart
  announced" en `/ui/event_log` por reinicio, no dos. Cerrar hace lo mismo con
  `restart_clock_nodes.sh real`.
- `--tool=NAME`: la herramienta de `/tool_state`, leída por suscripción (vacío
  significa ninguna), en lugar de que la lea el script.
- `--clock-heard`: cuando todo lo demás está listo, escucha `/clock` hasta
  `CLOCK_LISTEN` (3 s; `detail` "waiting for /clock") y pasa esto con el primer
  mensaje, que no puede ser un publicador viejo ni un descubrimiento sin
  terminar. Si no se oye en ese tiempo, el script corre sin ella y espera
  `/clock` por su cuenta, con la salida 3 y los reintentos de más abajo
  incluidos. La suscripción existe solo para esa espera: `/clock` corre al ritmo
  del simulador.

Lo que no sabe, el script lo averigua por sí mismo: las banderas ahorran
tiempo, nunca cambian el resultado.

**El reinicio del reloj se reintenta cuando nadie se oye en `/clock`.** Un
Gazebo recién iniciado puede tardar más de una espera en publicar su primer
`/clock`. `restart_clock_nodes.sh sim` espera un mensaje de `/clock` antes de
tocar nada (hasta 3 intentos de 10 s cada uno) y sale con 3, sin haber tocado
nada, si no llega ninguno. El nodo lo ejecuta entonces hasta `CLOCK_TRIES` (3)
veces, avisando de nuevo al watchdog cada vez, y `detail` dice por qué y cuál
ejecución es ("clock: nobody publishes /clock, try 2 of 3"). Solo cuando se
agotan falla, con la razón tras el prefijo fijo: "could not set the clock of the
motion nodes: nobody publishes /clock (3 tries)". Las otras fallas del reinicio
del reloj no se reintentan: los nodos se mataron y no volvieron ("...
motion_controller or tool_manager did not start: <the script's last line>"), o
volvieron y no laten (30 s, `BEATS_TIMEOUT`: "... no heartbeat from
motion_controller after the restart"). Ninguna se escucha desde `FAILED`: la
pila está bien, así que "llegar tarde" sería cierto de inmediato.

### Cerrar

`DISCONNECTING` con `port` = NONE y "closing the SIM port" en `detail`;
`expect_restart`; `sim_stack.sh down` (`arm_stack.sh down` para USB y WiFi, que
suelta el dispositivo serial); `restart_clock_nodes.sh real --warned`,
SIEMPRE, porque cerrar refleja a abrir; `NO_PORT`. Mientras dura, `set_port` se
rechaza. Un `real` fallido es una advertencia en `/ui/event_log` con la última
línea del propio script ("the motion nodes did not come back on the wall clock:
..."), y el puerto se cierra de todos modos.

### Por qué falló, y dónde queda escrito

Lo que dicen los scripts que ejecuta este nodo va a `/tmp/arm_link_manager.log`,
y solo los NODOS que ellos inician (Gazebo, `move_group`, los nodos de reloj)
escriben en `/tmp/arm_launch.log`. Cada falla lleva su razón y nombra el archivo
correcto:

| Dónde se detuvo | `detail` |
|---|---|
| `sim_stack.sh up` salió con 2 | "the simulator did not come up: sim_stack.sh exited with 2: world X does not exist; its output is in /tmp/arm_link_manager.log" |
| `sim_stack.sh up` salió con cualquier otro código | "the simulator did not come up: sim_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log" |
| `stack_timeout` agotado esperando (script aún corriendo, o arriba y no listo), una pieza hallada muerta una vez terminado el script, o `link_up_timeout` agotado con la pila lista y `/link_ok` en falso | "the simulator did not come up in 120 s: <the missing piece>; Gazebo's and move_group's output is in /tmp/arm_launch.log"; la pieza es "Gazebo is not up", "move_group is not up", "no move_action" o "move_action up and no /joint_states" |
| `restart_clock_nodes.sh` salió con 1 | como en el reinicio del reloj de arriba: su última línea, y este archivo |
| `arm_stack.sh up` salió con un error | "the arm's stack did not come up: arm_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log": 2 no existe el dispositivo, 3 el agente no está compilado, 4 un chip que no está en `link.env`, 5 el dispositivo, el puerto UDP o el lugar está ocupado por otra cosa (el encabezado del script) |
| `stack_timeout` agotado en USB o WiFi | "the arm's stack did not come up in 120 s: <the missing piece>", que es el agente ("its output is in /tmp/arm_agent.log"), `robot_state_publisher`, `move_group` o `arm_control` ("their output is in /tmp/arm_launch.log"), `move_action`, "the arm's session is open and /joint_states is not arriving", o "no session from the arm: <the question for that port>; the agent's output is in /tmp/arm_agent.log" |

Para USB y WiFi los tres archivos son `/tmp/arm_link_manager.log` para lo que
dice `arm_stack.sh`, `/tmp/arm_agent.log` para el agente (ahí se lee si el brazo
abrió una sesión), y `/tmp/arm_launch.log` para `robot_state_publisher`,
`move_group` y `arm_control`.

"Su última línea útil" la relee del log `processes.reason()`: el `Popen` recuerda
dónde empieza su propia salida, la lectura se detiene en el encabezado del
siguiente lanzamiento, y un log que el script cita después de sus propias
palabras (una línea que termina en "log:") se deja fuera.

### La escalera de reconexión en `LINK_LOST`

Por capas:

1. **Esperar** `link_grace_<port>` (5 s SIM, 3 s USB, 10 s WiFi). Si `/link_ok`
   vuelve: `CONNECTED`, sin tocar nada ("link recovered").
2. **Diagnosticar y reparar la capa.** Procesos vivos y sin datos: "simulator
   paused?" (SIM) o "agent up, waiting for the arm's session" (USB, WiFi), se
   sigue esperando, no se relanza nada. Un simulador en pausa y uno colgado se
   ven igual, y cerrar el puerto es lo que despeja un cuelgue; el firmware hace
   ping al agente y abre su sesión de nuevo por sí solo. `move_group` muerto:
   relanzar `move_group` solo (`sim_move_group.launch.py`), y decir `degraded`
   en el latido. Gazebo muerto: `expect_restart` en el mismo tick en que se ve,
   luego `sim_stack.sh down` + `up <world>` + `restart_clock_nodes.sh sim`,
   porque nace un `/clock` nuevo. Un proceso muerto se repara de inmediato:
   esperar no lo trae de vuelta. En USB y WiFi un agente, `robot_state_publisher`,
   `move_group` o `arm_control` muerto se relanza solo (`arm_stack.sh up` de
   nuevo, que inicia solo lo que falta), con `degraded` en el latido. El brazo
   no tiene `/clock`, así que ahí nunca puede ser que muera la fuente del reloj.
   Un agente relanzado cuenta como de vuelta solo cuando llegan muestras de
   `/joint_states` posteriores al relanzamiento: el grafo conserva por un rato
   el publicador del agente muerto, y el `/link_ok` del watchdog sigue en
   verdadero un momento después de la última muestra.
3. **Contar el intento** ("attempt N of M: ..."), esperando gracia x intento
   entre intentos. Un Gazebo relanzado cuyo reinicio del reloj falló vuelve con
   un `/clock` al que los nodos de reloj nunca se pasaron: cuando `/link_ok`
   regresa eso NO es "link recovered" sino un intento más, que vuelve a ejecutar
   el reinicio del reloj. Solo un reinicio del reloj que termina bien pasa a
   `CONNECTED`.
4. **Rendirse** en `max_attempts` o `give_up_after`: `FAILED` "no answer over
   <port>; close the port and try another", pila dejada arriba; o, si lo que
   falta es el reinicio del reloj, la falla del reloj con su razón. Un
   `/link_ok` tardío todavía cuenta y pasa a `CONNECTED`; no hay reintentos
   desde `FAILED`. Una llegada tardía con un reloj al que nadie se ha pasado aún
   vuelve a `CONNECTING` para el reinicio del reloj, con una cuenta nueva de
   `CLOCK_TRIES`.

### Dar la herramienta al planificador

El modelo de `move_group` termina en un enlace `tcp` construido, al iniciar,
con la herramienta que `tool_manager` anotó por última vez (`barc_utils.fitted`;
la leen `sim_move_group.launch.py` y `real_stack.launch.py`). Una herramienta
cambiada con el puerto abierto llega entonces al planificador solo a través de
otro `move_group`. Estando en `CONNECTED`, cuando `/execution_state` ha dicho
`MODEL_STALE` durante 1.5 s (`RELOAD_AFTER`) y nada se mueve, este nodo detiene
`move_group` (lo mata tras `RELOAD_KILL_AFTER`, 10 s, si no se va) y lo inicia
de nuevo mediante el `repair_part()` de la pila, el mismo relanzamiento que el
peldaño 2 de arriba, hecho a propósito. En el simulador, si el brazo que tiene
Gazebo lleva otra herramienta distinta de la montada, el brazo también se genera
de nuevo (`sim_respawn.launch.py`), donde estaba. No es una pérdida del enlace:
la fase sigue en `CONNECTED`, la sesión no cambia, `reloading` en `/link_state`
es verdadero mientras dura, y lo que avisa a todos es el `TOOL_CHANGE` de
`mode_manager`. Hasta `RELOAD_TRIES` (2) intentos por herramienta; un
relanzamiento que falla o no termina en `stack_timeout` es un `LINK_LOST` de
tipo pieza.

"Gazebo muerto" significa su **servidor** (`gz sim -s`, o `gz sim server` de un
lanzamiento que trae ambos), nunca su ventana (`gz sim -g`, abierta por
`gazebo_gui.sh`). Un `gz sim` a secas también coincidiría con la ventana, y con
la ventana abierta y el servidor muerto la escalera tomaría la fuente muerta de
`/clock` por un simulador en pausa y no relanzaría nada hasta rendirse.
`processes.PATTERN_GZ_SERVER` es una copia del de
`projects/barc/scripts/nodes_common.sh`, que `is_sim_up` usa para la misma
pregunta.

La escalera nunca mueve el brazo: un paro de emergencia enganchado cuando se
perdió el enlace sigue enganchado por debajo y vuelve a verse al reconectar.

## Adoptar una pila

Una pila encontrada levantada al nacer tiene detrás dos historias que desde aquí
se ven iguales: este nodo murió y volvió, con los nodos de reloj en el reloj de
la pila desde la conexión que la levantó; o la pila se levantó a mano
(`sim_stack.sh up`) o sobrevivió a un paro parcial, y entonces el lanzador
inicia los nodos de reloj con el reloj de pared, siempre. Entrar directo a
`CONNECTED` es correcto para la primera y, para la segunda, dejaría a
`motion_controller` con hora de pared junto a un `move_group` simulado, donde
todo plan falla. Así que:

1. `/link_state` dice `CONNECTING`, "adopting the SIM stack found up", de
   inmediato, y hasta 3 s (`ADOPT_WINDOW`), hasta la primera muestra de
   `/link_ok`, `set_port` y `disconnect` se rechazan con "wait: adopting the
   stack". Una desconexión aceptada en esa ventana sería sobrescrita por la
   adopción (puerto NONE con la pila arriba).
2. Con `/link_ok`: "ready", que espera a `motion_controller` como arriba y luego
   pregunta a los nodos de reloj que están arriba por `use_sim_time`, de forma
   asíncrona (hasta 5 s, `ASK_TIMEOUT`). Todos ya en el reloj del puerto:
   `CONNECTED`, sin reiniciar a nadie, porque un reinicio del reloj ahí tumbaría
   a `motion_controller` en medio de lo que estuviera haciendo. Cualquier otra
   cosa, o sin respuesta: el reinicio del reloj, como en cualquier conexión.
3. Con un `/link_ok` que dice falso: `LINK_LOST`, con el reloj aún pendiente,
   de modo que la escalera pregunta y reinicia de la misma manera cuando el
   enlace vuelva. Ninguna muestra en los 3 s es un watchdog que aún no publica,
   que es lo que ocurre en una adopción al arrancar el lanzador, y sigue también
   a "ready", que lo espera ("waiting for the watchdog (/link_ok)"), en lugar de
   registrar "link lost" y "link recovered" sin que nada se haya perdido.

La pila del brazo real se adopta de la misma manera: el agente en un transporte,
con `robot_state_publisher` y `move_group` portando la marca de la pila real
(`barc_stack:=real`, de `real_stack.launch.py`) y `arm_control` arriba, es la
pila de ese puerto. Para USB el dispositivo es el que tiene abierto el agente en
ejecución, así que un relanzamiento del agente lo abre de nuevo.

## Una conexión, una sesión

**Una conexión es una sesión; lo que depende del tiempo se vacía con ella, lo
que es una decisión la sobrevive.**

Los nodos que no se reinician con el puerto (`barc_gui`, `mode_manager`,
`system_watchdog`) guardan estado derivado del tiempo entre conexiones: un
buffer de tf, el reloj de RViz, las últimas juntas y la última falla del brazo
vista. Otro puerto es otro reloj debajo de ellos. Dos piezas los mantienen
coherentes:

- **`session` en `/link_state`**: 0 hasta la primera conexión, y +1 cada vez
  que la fase llega a `CONNECTED` (desde `CONNECTING`, `LINK_LOST`, `FAILED` o
  al adoptar una pila), lo que ocurre siempre después de que los nodos de reloj
  se reiniciaron con el reloj del puerto, cuando había un reinicio que hacer. Se
  cuenta en `_set`, el único lugar donde una fase se convierte en lo que dice
  `/link_state`, así que ningún camino a `CONNECTED` puede olvidarla. Un nodo
  que la ve **cambiar** vacía su estado derivado del tiempo; el enganche del
  paro, el modo base, los ceros de trabajo, la herramienta y la biblioteca de
  rutinas son decisiones y nunca se vacían: viven en nodos que justamente por
  eso no se reinician. Se compara por cambio, no por crecimiento: un
  `link_manager` que se reinicia vuelve a contar desde 0.
- **El reloj del puerto parte del reloj de pared**: `sim_stack.sh up` inicia
  Gazebo con `initial_sim_time:=$(date +%s)`, de modo que cada sesión estampa
  más tarde que la anterior y los buffers aceptan los datos en lugar de
  descartarlos por viejos. El brazo real no tiene `/clock`; sus puertos corren
  con el reloj de pared.

## Los puertos

Tres puertos, un programa: el simulador, y el brazo real por una línea serial
(USB) o por su propia red WiFi. Lo que hay detrás de cada uno:

| Puerto | Su pila | Su opción | Su reloj |
|---|---|---|---|
| SIM | `sim_stack.sh`: Gazebo con `gz_ros2_control`, `robot_state_publisher`, el puente de `/clock`, `move_group` | el mundo | simulado, de Gazebo |
| USB | `arm_stack.sh up usb <device>`: el agente micro-ROS sobre el dispositivo serial, `robot_state_publisher` con el URDF plano, `move_group`, `arm_control` | el dispositivo serial | el reloj de pared |
| WiFi | `arm_stack.sh up wifi`: lo mismo, con el agente sobre UDP | la red en que está esta máquina | el reloj de pared |

**El contrato de módulo.** Un módulo por puerto, con la misma interfaz hacia la
parte común: `stack_sim.py` para el simulador, `stack_usb.py` y `stack_wifi.py`
para el brazo real, ambos sobre `stack_arm.py`, que levanta y vigila la pila de
`arm_stack.sh`. El nodo nunca pregunta con qué puerto trata, le pregunta a la
pila. La interfaz está listada completa en el encabezado de `stack_sim.py`; en
resumen, un módulo de puerto da:

- `port`, `key`, `name`, `clock`: su constante de `LinkState`, el sufijo de sus
  parámetros (`link_grace_<key>`), su nombre para el operador, y el argumento
  para `restart_clock_nodes.sh` (`sim` o `real`);
- `grace`: el peldaño 1 de la escalera;
- `entry()`, `rescan()`, `summary()`: lo que ofrece, como un `LinkPort` para
  `/link_state`; volver a mirar, diciendo si cambió; y una línea de lo que se
  encontró, para `/ui/event_log`;
- `option_error(option)`, `label(option)`: por qué una opción no se puede abrir
  (vacío si se puede), y a qué se resuelve una opción vacía;
- `up(option)`, `down()`, `repair_part()`: el script propio de la pila,
  desacoplado;
- `alive()`, `check()`, `ready(node)`: la pila entera arriba (para adoptarla);
  qué murió (`ok`, `part` para una pieza que se puede relanzar sola, `clock`
  para la fuente de `/clock`); y si sirve lo que necesita el movimiento;
- `progress(node)`, `silent_detail`, `why_failed(...)`: lo que dice `detail`
  mientras conecta, mientras está vivo y en silencio, y cuando la pila nunca
  subió, con el archivo que contiene la razón.

**La opción de USB es el dispositivo serial**, por su enlace de
`/dev/serial/by-id`, que sobrevive a desconectar y volver a conectar, con su
chip buscado por ids USB en la tabla `SERIAL_CHIPS` de
`projects/barc/config/link.env`: la velocidad en baudios y las banderas de la
línea van con el chip y nunca se eligen. El predeterminado es el primer
dispositivo de un chip conocido; un dispositivo cuyo chip no está en la tabla se
lista en gris (su velocidad se desconoce), y si no hay ninguno de un chip
conocido el puerto no está disponible, con lo hallado como razón.

**WiFi tiene una sola entrada, y la red es del sistema.** El controlador del
brazo es el punto de acceso de su propia red (`arm_network`, por defecto
`ARM_NETWORK` en `link.env`), y unirse a ella es asunto del sistema operativo,
que se hace en su propia configuración de red: este nodo lee de NetworkManager
(`nmcli`) en qué red está esta máquina y nunca se une, sale ni escanea. La
entrada muestra esa única red con la señal del enlace propio de esta máquina
con el punto de acceso, en dBm; la lista se republica solo cuando la señal se
mueve 6 dB o más o cambia cualquier otra cosa. La línea de ayuda dice en qué red
está esta máquina. La entrada está disponible cuando es la red del brazo y esta
máquina tiene ahí la dirección del agente; si no, está en gris con la razón
("this PC is on 'Home', not on 'ArmNet'"), y `set_port` se rechaza con las
mismas palabras. Un reescaneo vuelve a leer NetworkManager.

**El firmware lleva la dirección del agente.** La sesión la abre el firmware,
hacia una dirección y un puerto UDP fijos escritos en su propia configuración
de compilación: la dirección que el punto de acceso da a la primera máquina que
se une, y el puerto en que escucha el agente. `link.env` contiene los mismos dos
valores (`AGENT_ADDRESS`, `AGENT_UDP_PORT`) para que los dos extremos no puedan
discrepar sin que se note: `arm_stack.sh` inicia el agente en ese puerto, y este
nodo revisa la dirección antes de abrir. Nada busca al brazo: el agente lo
espera, y una máquina que tenga otra dirección esperaría una sesión que va a
otra parte.

**La opción de SIM es el mundo**: cada `*.sdf` de la carpeta de mundos (creada
si falta y publicada en `folder`), y siempre `arm_world.sdf`, copiado de vuelta
desde el share de `barc_gazebo` si alguien lo borró. Un mundo con un include
cuyo archivo no se encuentra se lista en gris con el include nombrado, y abrirlo
se rechaza. La lista se vuelve a leer con `~/rescan`, al entrar en `NO_PORT` y
cada `rescan_period` s mientras se está ahí; `/link_state` se republica solo si
cambió. Un `~/rescan` pedido deja una línea INFO en `/ui/event_log` cambie o no
la lista, "worlds: 2 in the folder; SIM list unchanged" (el `summary()` de la
pila: "serial devices: 1, 1 of a known chip" para USB, "WiFi network: ArmNet"
para WiFi); el periódico no la deja.

`active_option` en `/link_state` es la opción ya resuelta: abierta con la
predeterminada, dice `arm_world.sdf`, no una cadena vacía. `max_attempts`
también viaja en `/link_state`, de modo que la pantalla muestra la M real de
"attempt N of M".

**`~/reset_world`** devuelve los objetos sueltos del simulador a su sitio. A
Gazebo se le pregunta qué modelos tiene; se quita cada uno salvo el brazo y los
estáticos del archivo (los objetos sueltos del archivo y todo lo que se agregó a
mano o desde la ventana de Gazebo), y los objetos del archivo se crean de nuevo
donde el archivo los pone (`world_file.py` lo lee), en una sola llamada. Quitar
y crear, no mover, de modo que un cubo repuesto mientras deslizaba parte en
reposo. Los estáticos del archivo solo se devuelven a su lugar. El simulador
sigue corriendo y el brazo no se toca.

## Probar USB y WiFi sin el brazo

Un firmware de prueba para la placa controladora del brazo (un ESP32-P4) habla
el lado del controlador de ambos puertos sin motores ni encoders. Abre la sesión
micro-ROS y ejecuta trayectorias como lo hace el controlador real: `arm_control`
alimenta su anillo, él reproduce las muestras y reporta la muestra que reproduce
como sus estados de junta, de modo que el modelo en pantalla sigue la trayectoria
planificada. Es la **variante `mock` del firmware de la central**, en
`projects/barc/firmware/central`, cuyo
[README](../../../projects/barc/firmware/central/README.md) dice lo que habla y
cómo compilarlo y grabarlo.

**Una compilación para ambos puertos**, elegido al arrancar: la placa hace ping
al agente por USB durante 10 s, y si no hay respuesta levanta su punto de acceso
y sigue por WiFi; la elección se mantiene hasta que la placa se reinicia.

| Puerto | Transporte | Red |
|---|---|---|
| USB | micro-ROS serial sobre el puente USB-UART de la placa (un CH343, `1a86:55d3`), 921600 baudios | ninguna |
| WiFi | micro-ROS UDP a `192.168.4.2:8888` | la placa es el punto de acceso `ArmNet`; también se reinicia con un paquete UDP al puerto 9999, el que envía `reset_p4.sh wifi` |

Una placa ya casada con un puerto no responde en el otro: reiníciala
(`reset_p4.sh usb` o `wifi`, o su botón) con el puerto elegido en BARC abierto
(*El protocolo de conexión* del README del firmware).

Habla como el nodo `barc_link_mock`, el valor predeterminado de `firmware_node`
de `arm_control`: `/joint_states` (25 Hz), `/estop_button`, `~/exec_status`,
`~/firmware_info`, `/arm_fault` (`FAULT_NONE` al iniciar la sesión), los
encoders, los puertos de la herramienta y la consola, y acepta la trayectoria,
los paros, la máscara de drivers, los ceros, la configuración y las salidas de
la herramienta, y `~/test_knob`, los escenarios de prueba: 1 descartar el
siguiente fragmento, 2 vaciar el anillo ahora, 3 pulsar o soltar el paro
físico, 4 no publicar estado durante 3 s. Su `/estop_button` se repite a 2 Hz y
en cada cambio; un botón real se reporta en cada cambio, con latch (ver
[`barc_system_watchdog`](barc_system_watchdog.md)).

Con él se puede ejercitar todo el camino: USB y WiFi abiertos, el watchdog deja
de simular el botón y sus servicios se rechazan, un agente matado con SIGKILL
queda en `LINK_LOST` y luego de nuevo en `CONNECTED` solo por la escalera, y el
brazo se mueve (metas, jog, rutinas, pausa, paro, las fallas del anillo). Cómo
`arm_control` lleva las órdenes está en [`barc_arm_control`](barc_arm_control.md).

## Parámetros

| Nombre | Predeterminado | Unidad y notas |
|---|---|---|
| `initial_port` | `''` | `sim`, `usb` o `wifi` lo abre al nacer; un puerto que no está disponible se rechaza con su razón |
| `initial_option` | `''` | su opción; vacío es la predeterminada |
| `link_grace_sim` / `link_grace_usb` / `link_grace_wifi` | 5.0 / 3.0 / 10.0 | s, peldaño 1 de la escalera |
| `max_attempts` | 3 | cuenta, relanzamientos de la escalera, en `LINK_LOST` y en un arranque que no sube |
| `give_up_after` | 120.0 | s desde que se perdió el enlace, o desde la primera falla de un arranque |
| `stack_timeout` | 120.0 | s para que una pila suba, y para que aparezca `motion_controller` |
| `link_up_timeout` | 30.0 | s para que `/link_ok` pase a verdadero una vez que la pila está lista y se oye al watchdog; pasado este tiempo el intento falló |
| `check_rate` | 5.0 | Hz, el tick |
| `rescan_period` | 5.0 | s, mientras está en `NO_PORT` |
| `worlds_folder` | `worlds` dentro de la carpeta de datos de BARC | ruta; la carpeta de datos es `$BARC_DATA_DIR`, si no `$XDG_DATA_HOME/barc`, si no `~/.local/share/barc` (`barc_utils.paths.data_path`) |
| `arm_network` | `ARM_NETWORK` en `projects/barc/config/link.env` (`ArmNet`) | la red que abre el brazo; WiFi solo se puede abrir en ella |
| `restart_clock_cmd`, `sim_stack_cmd`, `arm_stack_cmd` | `restart_clock_nodes.sh`, `sim_stack.sh`, `arm_stack.sh` en `projects/barc/scripts/` | los scripts que llama |

Lo demás que necesitan USB y WiFi no es un parámetro: los chips seriales, el
puerto UDP y la dirección del agente son hechos del firmware, leídos de
`projects/barc/config/link.env` mediante `barc_utils.link_env`, el mismo archivo
que carga `arm_stack.sh`. Sin ese archivo ambos puertos no están
disponibles, y la razón dice que no se puede leer.

La salida de todo lo que lanza va a `/tmp/arm_link_manager.log`, agregada al
final, cada ejecución bajo un encabezado con su hora local y su línea de comando
(`== link_manager <ISO time>: .../sim_stack.sh up arm_world.sdf`);
`launch_barc.sh` lo vacía en cada lanzamiento, igual que `/tmp/arm_launch.log`.
Los nodos de la pila (Gazebo, `robot_state_publisher`, `move_group`,
`arm_control`) y los nodos de reloj escriben su log en `/tmp/arm_launch.log`,
con todos los demás nodos; el agente micro-ROS escribe en `/tmp/arm_agent.log`.

## Ejecutarlo

`launch_barc.sh` lo inicia con `ros2 run barc_link_manager link_manager`,
pasando `initial_port` cuando se pide un puerto, y `stop.sh` lo baja junto con
el resto. Por su cuenta, contra un sistema ya levantado (adopta la pila si
está):

```
ros2 launch barc_link_manager link_manager.launch.py
ros2 launch barc_link_manager link_manager.launch.py initial_port:=sim initial_option:=arm_world.sdf
ros2 topic echo /link_state --once
ros2 service call /link_manager/disconnect std_srvs/srv/Trigger
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 1, option: ''}"
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 2, option: ''}"   # USB, the default device
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 3, option: ''}"   # WiFi
ros2 service call /link_manager/reset_world std_srvs/srv/Trigger
```

Pruebas: `colcon test --packages-select barc_link_manager`.
