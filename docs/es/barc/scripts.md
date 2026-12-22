> English version: [../../en/barc/scripts.md](../../en/barc/scripts.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Los scripts de BARC

`projects/barc/scripts/` contiene los quince archivos que instalan, inician,
detienen y reparan BARC en una máquina. Cada uno lleva un encabezado que explica
su propio razonamiento. Esta página es el mapa entre ellos: cuál llama a cuál,
cuál se ejecuta a mano, cuál es un botón de la interfaz, qué decide el lanzador,
dónde está cada registro y cómo se configura la pila del brazo real.

Está escrita para quien mantiene el arranque. Para ejecutar BARC desde una
terminal sin interfaz, iniciarlo, detenerlo y darle órdenes, lee
[terminal.md](terminal.md). Para instalarlo, lee
[getting_started.md](getting_started.md) y, para los pasos a mano,
[dependencies.md](dependencies.md). Cómo encajan los nodos está en
[architecture.md](architecture.md). El índice del manual es
[../index.md](../index.md).

Cada script resuelve sus rutas a partir de su propia ubicación
(`${BASH_SOURCE[0]}` a `SCRIPT_DIR` a `REPO_ROOT`), así que la carpeta funciona
desde cualquier copia del repositorio: no lleva escrita ninguna ruta al
repositorio ni ningún directorio personal. Aun así hay unos pocos literales
escritos: `/opt/ros/jazzy`, y los registros en `/tmp` (`arm_launch.log`,
`arm_link_manager.log`, `barc_gui.log`, `arm_agent.log`, `barc_headless.log`).
Se tratan más abajo. El único archivo que necesita una ruta absoluta completa, la
entrada de escritorio, se genera y no se guarda: véase `install_launcher.sh`.

Todos los scripts corren con `set -u`, relajado solo alrededor del `source` de los
archivos de configuración de ROS. Los tres scripts de instalación, `install.sh`,
`bootstrap.sh` e `install_launcher.sh`, corren además con `set -e` y lo dicen en
su encabezado.

`bootstrap.sh` y `reset_p4.sh` son copias propias de BARC de dos herramientas que
el banco de pruebas también lleva. Están duplicadas a propósito: cualquiera de los
dos proyectos puede obtenerse solo y seguir funcionando.

## Los archivos

| Archivo | Se invoca | Qué hace |
|---------|-----------|----------|
| `launch_barc.sh` | A mano, desde la entrada de escritorio, o desde `barc_headless.sh` (`--none --port ...`). | Levanta `mode_manager`, luego `system_watchdog` (en segundo plano, su salida en la terminal, con `link_manager` entre sus nodos centrales y `gamepad_driver` como su nodo bajo demanda), luego `link_manager`, `tool_manager`, `routine_manager`, `input_router` y `motion_controller` (todos con el reloj de pared), luego los periféricos. Sin opción de periféricos inicia solo la interfaz, sin preguntar; `--gui`, `--pad`, `--both` y `--none` eligen otra cosa. Al final espera al watchdog. No conecta nada: sin `--port` la capa queda sin puerto, y con `--port sim[:world]`, `usb` o `wifi` entrega el puerto a `link_manager` como `initial_port`, y `link_manager` levanta la pila. Omite lo que ya esté en marcha, verifica cada nodo tras iniciarlo, vuelve a pasar lista al final y cierra nombrando todo lo que no está y dónde está cada registro. `--status` informa y sale sin iniciar nada. |
| `stop.sh` | A mano; desde el diálogo de cierre de la interfaz; acción de escritorio "Stop BARC"; `launch_barc.sh` se convierte en él (`exec`) con Ctrl+C o al cerrar su terminal. | El único script que baja todo. Véase [stop.sh](#stopsh). |
| `restart_app.sh` | Desde el diálogo de alarmas de la interfaz, botón "Reiniciar la capa"; a mano. | Reinicia solo los nodos de la aplicación y el mando. Véase [Reinicio](#restarting-the-layer-and-the-clock-nodes). |
| `restart_clock_nodes.sh` | A mano; desde `link_manager` en cada conexión y cada cierre. | Reinicia solo `motion_controller` y `tool_manager`, con el reloj del puerto. Véase [Reinicio](#restarting-the-layer-and-the-clock-nodes). |
| `gazebo_gui.sh` | Desde la interfaz, menú Utilidades, "Ventana de Gazebo"; a mano. | Conecta la propia ventana 3D de Gazebo al servidor que ya está en marcha, desacoplada con `setsid` para que sobreviva a quien la abrió. No hace nada si ya hay una ventana abierta (`Gazebo's window is already open`), y se niega, con salida 1, si no hay un servidor en marcha. Cerrar la ventana no detiene la simulación. Su registro es `${TMPDIR:-/tmp}/gazebo_gui.log`. |
| `gamepad.sh` | Desde la interfaz, menú Utilidades, "Mando"; desde `barc_cmd.sh pad on\|off\|status`; a mano. | `start`, `stop` o `status` del mando (`gamepad_driver` con su `joy_node`) mientras el resto sigue en marcha. `start` lo dice cuando no hay mando conectado (no hay `/dev/input/js*`), escribe la línea en `arm_launch.log` e inicia el driver de todas formas: `joy_node` toma el mando cuando aparece. `stop` primero llama a `/system_watchdog/expect_stop/gamepad_driver`, así que apagarlo no levanta alarma, y luego baja el driver y el `joy_node` de su propia sesión, nunca los de otro espacio de trabajo. Un mando que muere por su cuenta no avisa: el watchdog levanta un NOTICE que no bloquea nada. Salida 0 hecho, 1 no inició o no se detuvo, 2 argumento incorrecto. |
| `barc_headless.sh` | A mano, desde una terminal. | BARC sin interfaz ni mando: se requiere `sim [world]`, `usb [device]` o `wifi` (sin él, el uso y salida 1). Ejecuta `launch_barc.sh --none --port ...` desacoplado, su salida en `/tmp/barc_headless.log`, y espera CONNECTED, imprimiendo cada nodo iniciado y cada paso de `/link_state`. Salida 0 conectado, 1 no conectado (se imprime la razón), 2 BARC ya estaba en marcha y no se inició nada. Véase [terminal.md](terminal.md). |
| `barc_cmd.sh` | A mano, desde una terminal. | Órdenes a un BARC en marcha: `<action> [argument]` llama a `/input_router/ui_action` e imprime `accepted` o `refused` con la razón, luego las líneas de `/ui/event_log` del momento siguiente. Sus propios comandos son `status`, `gui [on\|off]`, `pad on\|off\|status` (`gamepad.sh`) y `help` (del catálogo de comandos; funciona con BARC caído). Véase [terminal.md](terminal.md). |
| `sim_stack.sh` | Desde `link_manager` cuando el puerto del simulador se abre o se cierra; desde `stop.sh` (`down`); a mano. | La pila del puerto del simulador por sí sola. Véase [La pila del simulador](#the-simulators-stack). |
| `arm_stack.sh` | Desde `link_manager` cuando el puerto USB o WiFi se abre o se cierra, y para volver a lanzar una pieza que murió; desde `stop.sh` (`down`); a mano. | La pila del brazo real. Véase [La pila del brazo real](#the-real-arms-stack-and-linkenv). |
| `nodes_common.sh` | Se carga con `source` desde los scripts anteriores, nunca se ejecuta. | Todos los patrones de proceso (`PATTERN_*`) y las funciones sobre las que se construye todo lo demás. Véase [nodes_common.sh](#nodes_commonsh). |
| `install.sh` | Una vez, a mano, en una máquina nueva; de nuevo cuando sea (omite lo ya hecho). | La instalación en un solo comando. Lee `/etc/os-release` e instala de forma nativa donde ROS 2 Jazzy tiene paquetes (`UBUNTU_CODENAME=noble`: Ubuntu 24.04, Mint 22, Pop!_OS, Zorin y similares), o en un distrobox de Ubuntu 24.04 en cualquier otro lugar. Primero verifica cada paso de [dependencies.md](dependencies.md), imprime el plan marcando lo que necesita `sudo`, pregunta una vez, y luego hace solo lo que falta: la fuente apt de ROS, los paquetes, rosdep, `colcon build --symlink-install`, `bootstrap.sh --quiet` e `install_launcher.sh`. `--check` solo informa (salida 1 si falta algo), `--yes` no pregunta, `--arm` agrega el agente micro-ROS y el grupo `dialout`, `--test` ejecuta `colcon test`, `--no-launcher` omite el ícono. |
| `install_launcher.sh` | Una vez, a mano; desde `install.sh`. | Escribe `barc.desktop` en la carpeta del escritorio (`xdg-user-dir DESKTOP`, si no `~/Desktop` o `~/Escritorio`) y la misma entrada en `~/.local/share/applications`, así que también está en el menú de aplicaciones. Con `--box NAME` cada comando pasa por `distrobox enter NAME --`. Un doble clic ejecuta `launch_barc.sh` (solo la interfaz), y las acciones del clic derecho son **BARC** y **Stop BARC**. Ninguna entrada abre un puerto: BARC arranca sin puerto y el puerto se elige en la interfaz. Marca la entrada como de confianza con `gio`, porque GNOME rechaza en silencio un lanzador no confiable: el ícono aparece y el doble clic no hace nada. |
| `bootstrap.sh` | Una vez, a mano; desde `install.sh` (`--quiet`). | Crea la carpeta de datos del operador (`~/.local/share/barc`, véase [Variables de entorno](#environment-variables)) y llena `routines/` desde `projects/barc/config/examples/routines/` cuando la carpeta no tiene ninguna. No se reemplaza nada existente. Es opcional: los nodos crean lo que necesitan la primera vez que escriben. No inicia nada, e informa si existe el espacio de trabajo del agente micro-ROS. |
| `reset_p4.sh` | A mano; nada en BARC lo llama. | Reinicio de firmware de último recurso para el ESP32-P4: `usb` alterna DTR y RTS en el dispositivo serie, `wifi` envía un paquete UDP a las direcciones candidatas de la placa, `both` prueba ambos. Es para una placa colgada que no puede reconectarse por sí sola. |

Grafo de llamadas:

```
~/Desktop/barc.desktop        <- written by install_launcher.sh
   |  double click, or its right-click actions
   +--> launch_barc.sh   (double click and "BARC": no option, so the
   |                      interface alone, no port)
   +--> stop.sh          ("Stop BARC")

barc_headless.sh --> launch_barc.sh --none --port ...   (detached)
barc_cmd.sh      --> /input_router/ui_action            (every action)
barc_cmd.sh      --> gamepad.sh start|stop|status       (pad on|off|status)
gamepad.sh       --> /system_watchdog/expect_stop/gamepad_driver   (before stop)

launch_barc.sh  --> link_manager         (initial_port with --port)
launch_barc.sh  ==> stop.sh              (exec: Ctrl+C or closing its terminal)
link_manager    --> sim_stack.sh up|down (opening or closing the SIM port)
link_manager    --> arm_stack.sh up|down (opening or closing USB or WiFi;
                                          `up` again relaunches a dead piece)
link_manager    --> restart_clock_nodes.sh sim|real
stop.sh         --> arm_stack.sh down    (last, after every node)
stop.sh         --> sim_stack.sh down    (last, after every node)

launch_barc.sh, or barc_cmd.sh gui
   |  starts barc_gui, handing it the paths of four other scripts
   v
barc_gui
   +--> restart_app.sh    alarms dialog, "Restart the layer"
   +--> stop.sh           close dialog, "Close BARC"
   +--> gazebo_gui.sh     Utilities menu, "Gazebo window"
   +--> gamepad.sh        Utilities menu, "Pad" (start / stop)

nodes_common.sh  is sourced by launch_barc.sh, stop.sh, restart_app.sh,
                 restart_clock_nodes.sh, gazebo_gui.sh, gamepad.sh,
                 barc_headless.sh, barc_cmd.sh, sim_stack.sh and
                 arm_stack.sh, and executed by none of them.
```

## El lanzador

### Opciones

| Opción | Efecto |
|--------|--------|
| `--gui` / `--pad` / `--both` / `--none` | Qué periféricos. Sin una de estas, solo la interfaz. |
| `--port sim[:world]` / `usb` / `wifi` | Hace que `link_manager` abra ese puerto en cuanto esté en marcha: `initial_port`, y el texto después de los dos puntos como `initial_option` (`--port sim:cube_stacking.sdf`). Sin ella, no se conecta nada. `usb` abre el primer dispositivo serie de un chip conocido, `wifi` la red del brazo, a la que esta máquina ya debe estar conectada. Un puerto que esta máquina no puede ofrecer lo rechaza `link_manager` con su razón, y la capa queda sin puerto. |
| `--no-routines` | No inicia `routine_manager`. |
| `--no-tool` | No inicia `tool_manager`. |
| `--status` | Solo informa lo que está en marcha y el enlace, y sale. |
| `--help`, `-h` | Uso. |

`BARC_LANG=es|en` elige el idioma en que se abre la interfaz (por defecto `es`);
véase [Variables de entorno](#environment-variables).

`--none` no es un modo degradado. Todo el sistema funciona sin ningún periférico,
porque `input_router` es una puerta y no un backend de GUI: una instalación que
recibe órdenes por ssh o HTTP no quiere ni pantalla ni mando.
`barc_headless.sh` es el punto de entrada de esa instalación.

### Qué inicia, y en qué orden

1. `mode_manager`, que publica el estado del sistema antes de que alguien lo lea.
2. `system_watchdog`, en segundo plano de la propia terminal del lanzador. Va en
   segundo lugar porque es el único publicador de `/link_ok` y el que responde
   `expect_restart`, y `link_manager` no puede reiniciar los nodos de reloj sin
   ambos. Durante su `startup_grace` (20 s por defecto) publica `/link_ok` y no
   juzga a nadie, así que los nodos lanzados después pueden levantarse sin ser
   juzgados.
3. `link_manager` (con `initial_port` e `initial_option` cuando se da `--port`).
4. `tool_manager` (salvo `--no-tool`). Se inicia con `fitted_tool:=ar4_gripper`
   solo cuando `fitted_tool.yaml` no existe en la carpeta de datos; si existe,
   monta la herramienta que dejó anotada.
5. `routine_manager` (salvo `--no-routines`).
6. `input_router`, luego `motion_controller`.
7. Los periféricos: `gamepad_driver` para `--pad` o `--both`; `barc_translator` y
   `barc_gui` para la interfaz.

Todo nodo salvo el watchdog se inicia con `setsid`, en una sesión propia, igual
que `link_manager` inicia la pila y `gazebo_gui.sh` la ventana, y `restart_app.sh`
reinicia la capa. Eso los mantiene fuera del alcance del SIGINT que la terminal
envía a todo su grupo de procesos: `rclpy` y `ros2 launch` instalan su propio
manejador, así que ese SIGINT bajaría los nodos todos a la vez y sin orden (y no
a Gazebo ni a `move_group` en absoluto). Con `setsid` solo llega al lanzador y al
watchdog, y el cierre es de `stop.sh`, en su orden, verificado al final.

Nada se inicia con el reloj simulado. El lanzador levanta todos los nodos con el
reloj de pared, porque con `use_sim_time` y sin `/clock` los temporizadores nunca
disparan. `link_manager` pasa `motion_controller` y `tool_manager` al reloj del
simulador, mediante `restart_clock_nodes.sh sim`, una vez que el puerto está
abierto y existe `/clock`.

### Las listas del watchdog

El watchdog recibe tres listas. Sus nodos centrales son `mode_manager`,
`link_manager`, `motion_controller` e `input_router`. Sus nodos opcionales son los
que pide este lanzamiento (`routine_manager`, `tool_manager`, y `barc_gui` con
`barc_translator` cuando se quiere la interfaz) más lo que ya estuviera en marcha.
El mando no está en ninguna: siempre se pasa como bajo demanda
(`on_demand_nodes`), porque se enciende y apaga mientras el resto sigue en marcha.
`gamepad.sh stop` anuncia el paro y no se levanta nada, y un mando que muere por
su cuenta es un NOTICE.

Un nodo opcional pedido que no logra iniciar no levanta alarma por sí mismo: el
watchdog solo echa de menos a un nodo central que nunca dio latido, y dice algo de
uno opcional solo si dio latido y luego se quedó callado. El pase de lista final
igual lo nombra. Si el watchdog ya está en marcha, el lanzador no puede cambiar su
lista, así que lo dice y te indica ejecutar `stop.sh` primero.

### El lanzador nunca mata nada

`launch_barc.sh` verifica cada nodo antes de iniciarlo y deja exactamente como
está lo que ya esté en marcha, diciéndolo (`already up, left alone: ...`). No
tiene ningún `pkill`. Bajar algo es trabajo de `stop.sh` y solo de `stop.sh`,
también cuando el propio lanzador se cierra con Ctrl+C: tampoco mata nada
entonces, se convierte en `stop.sh`.

La razón es que un lanzador que inicia a ciegas produce dos interfaces hablando
con el mismo brazo, o dos `motion_controller` comandándolo a la vez. El segundo no
falla, pelea con el primero, así que el síntoma no se parece en nada a la causa.
Obligar a que un reinicio pase por `stop.sh` significa que no hay manera de
relanzar sobre algo que seguía vivo sin darse cuenta.

Antes de iniciar nada, el lanzador cuenta las instancias y advierte, una vez,
nombrando solo lo que está duplicado:

```
   WARNING: more than one instance of: motion_controller(2)
   There should be one of each. Bring it all down and launch again:
      .../projects/barc/scripts/stop.sh
```

`--status` imprime en cambio el pase de lista completo, una línea por nodo, y
marca dentro de él los duplicados:

```
   [!!] motion_controller  -- 2 instances, there should be one
```

La misma regla rige dentro de `restart_app.sh` y `restart_clock_nodes.sh`: si un
nodo sobrevive tanto a `-TERM` como a `-KILL`, imprimen `survived the stop; not
starting another on top` y lo dejan.

### La terminal del lanzador es la consola del programa

El lanzador queda esperando a `system_watchdog` al final del arranque, con su
salida en la terminal. Ctrl+C ahí (SIGINT), cerrar su ventana (SIGHUP) o un
SIGTERM al lanzador cierra todo el programa: cada nodo, Gazebo y `move_group`. Las
trampas se arman antes de que arranque el primer nodo, así que un Ctrl+C a medio
arranque también deja todo abajo. El lanzador imprime
`== closing the whole program (stop.sh)` y se convierte en `stop.sh` con `exec`,
cuya salida y código de salida siguen en la misma terminal.

Es `exec` y no una llamada porque `stop.sh` primero mata cualquier lanzador que
siga en marcha: un lanzador esperando a su propio `stop.sh` sería muerto por él,
dejando el paro huérfano. Tras el `exec` el proceso es `bash .../stop.sh` y ya no
queda ningún lanzador con el que coincidir. El `stop.sh` ejecutado con `exec`
ignora SIGINT y SIGHUP, así que un segundo Ctrl+C impaciente o el SIGHUP tardío
de una ventana que se cierra no pueden cortar el cierre a la mitad. Cuando el TERM
viene de un `stop.sh` que ya está en marcha (a mano, el diálogo de cierre de la
interfaz, la acción de escritorio "Stop BARC") el lanzador simplemente sale, en
lugar de iniciar un segundo cierre encima.

Desde la entrada de escritorio el lanzador corre dentro de
`bash -c "launch_barc.sh ...; read -p 'Press Enter to close...'"`, así que la
ventana sigue abierta mientras el programa corre. Cerrar esa ventana cierra el
programa, exactamente como Ctrl+C. Tras un Ctrl+C la ventana queda abierta en
`Press Enter to close...` con la salida del cierre encima. Iniciado con `nohup` o
en segundo plano no hay consola que cerrar: `stop.sh` es el camino para bajarlo,
como siempre.

### El pase de lista final

Iniciar algo en segundo plano no dice nada de si sobrevivió: una dependencia
faltante o un parámetro mal escrito mata el proceso en el primer segundo y el `&`
no se entera. Por eso cada nodo se verifica de nuevo una vez iniciado, y al final
se vuelve a pasar lista completa. Lo que no era visible en su propio margen recibe
una segunda mirada cuando han pasado los márgenes de todo lo lanzado después,
porque un nodo lento no es un nodo muerto. Lo que sí era visible también se mira
de nuevo, porque se vio en su propio margen y nada lo ha verificado desde
entonces. El conteo final tiene tres encabezados, porque los remedios difieren:

| Encabezado | Qué pasó | Dónde está escrita la razón |
|------------|----------|-----------------------------|
| `DID NOT START` | Este lanzamiento lo inició y nunca lo vio. | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` para la interfaz. |
| `STARTED AND DIED` | Este lanzamiento lo inició, lo vio, y murió mientras el resto se levantaba. | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` para la interfaz. |
| `FELL ON THE WAY` | Ya estaba en marcha cuando empezó el lanzamiento, así que no se tocó ni se relanzó, y ya no está al final. | Aquí no: lo tiene quien lo inició antes. Este registro se vació al comienzo de este lanzamiento; el camino de vuelta es `stop.sh` y una ejecución limpia. |

Con cualquiera de las tres listas no vacía, la última línea dice `Up is what the count says, NOT everything` en lugar de `All up`. Cuando se dio
`--port` y `link_manager` dejó la capa sin puerto, el conteo agrega que
`link_manager` NO abrió ese puerto.

### Lo que el lanzador fija para la interfaz

La interfaz se abre en la pantalla de la propia máquina, nunca en tu terminal.
Antes de iniciar nada, el lanzador fija `DISPLAY` en `:0` si no está definido,
exporta `QT_QPA_PLATFORM=xcb`, y reemplaza `XAUTHORITY` por el
`$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*` más reciente cuando hay uno: la cookie
de GNOME, cuyo sufijo cambia con cada inicio de sesión gráfica, y por eso se
descubre y no se escribe. Así que `--gui` necesita una sesión gráfica abierta en
esa máquina, y `ssh -X` no es una manera de obtenerla: el `DISPLAY` reenviado
sobrevive mientras sus credenciales se reemplazan (véase
[dependencies.md](dependencies.md), sección 6).

El lanzador se niega a iniciar sin el espacio de trabajo compilado: sin
`projects/barc/ros2_ws/install/setup.bash` lo dice e imprime la línea de
`colcon build`.

### Gazebo se inicia sin su ventana

`sim_stack.sh up` pasa `gz_args:="-s -r -v1"` y `world:=<the world>`, lo que anula
el valor por defecto del propio archivo de lanzamiento (ese trae la ventana). La
vista 3D ya está dentro de `barc_gui`, y con la ventana maximizada no hay dónde
poner la de Gazebo. El lanzador no tiene opción de ventana. A mano,
`sim_stack.sh up --window` no pasa ningún `gz_args` y deja que gane el valor por
defecto del archivo de lanzamiento, y `gazebo_gui.sh` abre la ventana después.

<a id="stopsh"></a>
## stop.sh

`stop.sh` es el único script que baja todo. En orden:

1. Los scripts que inician nodos por su cuenta. Son los ayudantes que
   `link_manager` ejecuta en su propia sesión (`restart_clock_nodes.sh`,
   `sim_stack.sh up`, y un `arm_stack.sh up` a medias), que sobreviven a
   `link_manager`, y un `launch_barc.sh` o `restart_app.sh` todavía a medias. Si
   se dejaran, relanzarían nodos o seguirían levantando la pila tras el paro. Los
   lanzadores se identifican como el proceso del propio script y nunca como el
   envoltorio `bash -c` de la entrada de escritorio, así que su terminal sigue
   esperando Enter. Un lanzador que se ha convertido en `stop.sh` no coincide, así
   que el paro nunca se mata a sí mismo.
2. Los periféricos: el watchdog, la interfaz, el traductor y el mando.
3. La capa de aplicación: `input_router`, `motion_controller`, `routine_manager`,
   `tool_manager`, `link_manager` y `mode_manager`.
4. Los procesos de herramientas externas. Una herramienta que ejecuta su propio
   proceso registra su grupo de procesos en `${TMPDIR:-/tmp}/barc_tool_groups_<uid>`;
   `stop.sh` envía a cada grupo SIGINT, espera 3 s y envía SIGKILL, y borra el
   archivo.
5. Las pilas de los puertos, mediante `arm_stack.sh down` y `sim_stack.sh down`.

Cada pasada es primero `-TERM`, luego `-KILL`. Después ejecuta `ros2 daemon stop`
y verifica: los nodos, los ayudantes, Gazebo, `move_group` y el agente micro-ROS.
Sale con código distinto de cero y nombra lo que sobrevivió, o imprime
`BARC stopped`. También borra el archivo de estado del mando, así que el siguiente
inicio parte de los valores por defecto.

### stop.sh llega fuera de este repositorio

Los nodos de este espacio de trabajo se identifican por su ruta de instalación,
`/lib/<package>/`, que no puede coincidir con un espacio de trabajo cuyos paquetes
se llaman de otra manera. Dos copias de este repositorio son otra cosa: ambas se
instalan en `.../install/barc_routine_manager/lib/barc_routine_manager/`, el
patrón no tiene nada que nombre un árbol en lugar del otro, y `stop.sh` en uno
baja también los nodos del otro.

Otros procesos no tienen ninguna protección. `stop.sh` también mata, por nombre
simple (`joy_node` mismo, el resto mediante `sim_stack.sh down` y
`arm_stack.sh down`, que los imprimen de la misma manera):

| Patrón | De dónde viene |
|--------|----------------|
| `robot_state_publisher` | Paquete `robot_state_publisher`, iniciado por `barc_gazebo/launch/gazebo.launch.py`. |
| `parameter_bridge`, `ros_gz_bridge` | Paquete `ros_gz_bridge`, el mismo archivo de lanzamiento. |
| `rviz2` | Paquete `rviz2`. Dos archivos de lanzamiento pueden abrir uno: `sim_moveit.launch.py` con `rviz:=true` y `gazebo.launch.py` con `gz_rviz:=true`. `sim_stack.sh` siempre pasa `rviz:=false`, así que este patrón es para un RViz abierto a mano. |
| `joy_node` | Paquete `joy`, iniciado por `gamepad_driver.launch.py`. |
| `micro_ros_agent` | El agente micro-ROS, iniciado por `arm_stack.sh up`. |
| `gz sim`, `gz-sim-server`, `gz-sim-gui`, `moveit_ros_move_group/move_group`, `sim_moveit.launch.py` | Gazebo y MoveIt. |

Ninguno de estos lleva en su línea de comandos marca alguna del espacio de trabajo
al que pertenece, así que no hay manera confiable de distinguir el
`robot_state_publisher` de BARC del de otro. Si el banco de pruebas u otro espacio
de trabajo de ROS está en marcha en la misma máquina, detener BARC se lleva con él
su `robot_state_publisher` y `rviz2`, y lo primero que se ve allá es un RViz sin
TF.

En lugar de ocultarlo, `stop.sh` imprime cada proceso ajeno que encuentra, con su
PID, inmediatamente antes de matarlo:

```
  foreign TERM -> PID 4711: /opt/ros/jazzy/lib/rviz2/rviz2 ...
```

La segunda pasada, la de `-KILL`, lista lo que no obedeció al `-TERM`. Si falta un
nodo en otro espacio de trabajo, ese listado es la única evidencia de que este
script se lo llevó.

<a id="restarting-the-layer-and-the-clock-nodes"></a>
## Reiniciar la capa y los nodos de reloj

**`restart_app.sh`** reinicia solo los nodos propios de la capa de aplicación:
`mode_manager`, `input_router`, `motion_controller`, y `routine_manager` y
`tool_manager` si estaban en marcha, y el mando con su `joy_node` si estaba
encendido. La pila del puerto, `link_manager`, la interfaz y el watchdog siguen en
marcha, porque un remedio que mata a quien lo pidió deja al operador mirando una
pantalla muerta. Llama primero a `/system_watchdog/expect_restart`, para que la
cura no levante su propia alarma. Vuelve a poner exactamente lo que estaba en
marcha, nunca más:

- `motion_controller` y `tool_manager` vuelven con el reloj del puerto abierto
  tal como lo da `/link_state`: simulado para SIM en CONNECTED o LINK_LOST, de
  pared en otro caso, y de pared también si `link_manager` no responde. El reloj
  nunca se le pregunta a `motion_controller`, que puede ser el nodo colgado.
- `tool_manager` vuelve con la herramienta que tenía puesta, leída de
  `/tool_state`. Si no se puede leer, `tool_manager` monta la que anotó en
  `fitted_tool.yaml`.

Se niega, sin tocar nada y diciendo por qué (salida 2, también escrito en
`arm_launch.log`), mientras el puerto está en CONNECTING o DISCONNECTING o
`restart_clock_nodes.sh` está en marcha: `link_manager` está reiniciando entonces
esos mismos dos nodos. La salida 1 significa que un nodo no inició tras el
reinicio; el brazo no se mueve por nada de esto.

**`restart_clock_nodes.sh`** reinicia solo los dos nodos que viven con el reloj
del ejecutor, `motion_controller` y `tool_manager`: `sim` con
`use_sim_time:=true`, `real` con el reloj de pared. `link_manager` lo ejecuta en
cada conexión y cada cierre: `sim` cuando se abre el puerto del simulador o se
relanza Gazebo, `real` cuando se cierra y cuando USB o WiFi se abre o se cierra.

- `sim` primero espera un mensaje `/clock` (hasta 3 intentos de 10 s) y sale con 3
  sin tocar nada si no llega ninguno, porque con tiempo simulado y sin `/clock`
  sus temporizadores nunca disparan.
- Llama primero a `/system_watchdog/expect_restart`, y trae de vuelta a
  `tool_manager` solo si estaba en marcha, con la herramienta que tenía puesta
  (leída de `/tool_state`; si no se puede leer, la que `tool_manager` anotó en
  `fitted_tool.yaml`).
- Quien llama puede decir lo que ya sabe y omitir esas idas y vueltas por la CLI:
  `--warned` (se avisó al watchdog), `--clock-heard` (se oyó un mensaje `/clock`),
  `--tool=NAME` (la herramienta; vacío para ninguna). `link_manager` pasa los
  tres.
- Tras `-TERM` espera a que ambos se vayan (3 s como máximo, luego `-KILL` y 2 s
  más), y luego hasta 20 s a que ambos vuelvan.
- Salida 0 arriba, 1 uno no subió, 2 argumento incorrecto, 3 sin `/clock`.

`mode_manager`, `input_router` y `routine_manager` nunca se tocan: una conexión no
debe perder el paro de emergencia virtual ni qué periférico tiene el brazo.

<a id="the-simulators-stack"></a>
## La pila del simulador

`sim_stack.sh` es la pila del puerto del simulador por sí sola:

```
sim_stack.sh up [--window] [world]
sim_stack.sh down
sim_stack.sh status
```

- `up` inicia `sim_moveit.launch.py` desacoplado con `setsid`, sin ventana salvo
  `--window`, con `rviz:=false`, y el mundo `arm_world.sdf` salvo que se nombre
  otro. El mundo es un nombre de archivo buscado en `barc_gazebo/worlds` y en la
  carpeta `worlds/` de la carpeta de datos, o una ruta. Luego `up` espera hasta
  120 s a que `move_action` y `arm_controller/follow_joint_trajectory` tengan un
  servidor. `move_action` solo no basta: `move_group` no depende de Gazebo, así
  que se levanta incluso cuando Gazebo murió por un mundo roto. Salida 0 arriba,
  1 no subió a tiempo (se imprime el final del registro), 2 no existe ese mundo.
  Si el simulador ya está en marcha dice `already up, left alone` y no toca nada.
- `down` es `-TERM` y luego `-KILL` sobre Gazebo, MoveIt, `robot_state_publisher`,
  el puente y RViz, imprimiendo primero cada PID. Sale con 1 si algo sobrevive.
- `status` informa y no inicia nada.

Su salida va a `arm_launch.log`, agregada al final.

<a id="the-real-arms-stack-and-linkenv"></a>
## La pila del brazo real, y `link.env`

`arm_stack.sh` es la contraparte de `sim_stack.sh` para USB y WiFi:

```
arm_stack.sh up usb <device>
arm_stack.sh up wifi
arm_stack.sh down
arm_stack.sh status
```

Donde el simulador pone a Gazebo, el brazo real pone al agente micro-ROS, el
puente entre el firmware del brazo (XRCE-DDS sobre una línea serie o sobre UDP) y
ROS 2. A su lado corren `robot_state_publisher` con el URDF simple, `move_group` y
`arm_control`, todos con el reloj de pared, desde el `real_stack.launch.py` de
`link_manager`. `arm_control` es el controlador de esta pila: sirve
`/arm_controller/follow_joint_trajectory`, el papel del controlador dentro de
Gazebo, y entrega cada trayectoria al firmware, que la reproduce (véase
[../packages/barc_arm_control.md](../packages/barc_arm_control.md)).

- **`up` no espera al brazo.** Termina cuando el agente sigue vivo 2 s después de
  iniciar, `robot_state_publisher` corre y `move_action` y la acción de
  trayectoria tienen un servidor (hasta 60 s). La sesión del brazo, y
  `/joint_states`, le toca esperarlas a `link_manager`. Ejecutado de nuevo, inicia
  solo las piezas que faltan, que es como `link_manager` relanza la que murió.
- **Códigos de salida de `up`**: 0 arriba, 1 no subió, 2 no existe ese
  dispositivo, 3 agente no compilado, 4 chip que no está en `link.env`, 5 ocupado
  (el dispositivo abierto en otra parte, el puerto UDP tomado por otro proceso, un
  agente en el otro transporte, o la pila del simulador arriba).
- **Sus piezas llevan una marca.** `robot_state_publisher` y `move_group` se
  inician con `barc_stack:=real` en su línea de comandos, porque de otro modo se
  ven exactamente igual que los del simulador. `PATTERN_REAL_RSP` y
  `PATTERN_REAL_MOVEIT` en `nodes_common.sh` la reconocen, y `down` toma solo
  esos. `arm_control` no necesita ninguna: es un nodo de este repositorio que solo
  esta pila ejecuta, encontrado por su ruta de instalación
  (`PATTERN_ARM_CONTROL`). El agente no tiene tal marca: `PATTERN_AGENT` es su
  nombre simple, y `down` lo lista con su PID primero, como hace `stop.sh`.
- **El agente viene de fuera del repositorio**, del espacio de trabajo que
  `MICROROS_WS` nombra en `projects/barc/config/paths.env` (`~/microros_ws` por
  defecto). Si no está compilado ahí: salida 3, sin lanzar nada. Compilarlo es la
  sección 7 de [dependencies.md](dependencies.md).
- **Su registro es `/tmp/arm_agent.log`**, agregado al final, un encabezado por
  `up` con la hora y el transporte. El lanzador no lo trunca.
- `down` es `-TERM` y, si queda algo, `-KILL`, sobre el agente y las tres piezas,
  imprimiendo primero cada PID. `status` informa de cada pieza y de si
  `/joint_states` tiene un publicador.

`arm_stack.sh` a mano es para mirar la pila, no para conectar: el puerto es de
`link_manager`, y una pila levantada a mano solo la adopta un `link_manager` que
inicie después. `arm_stack.sh up` se niega a iniciar junto a la pila del
simulador (salida 5). `sim_stack.sh up` no busca al agente, así que no lo levantes
a mano mientras la pila del brazo real está arriba: ejecuta primero
`arm_stack.sh down`.

### `link.env`

`projects/barc/config/link.env` contiene lo que el agente necesita y que es un
hecho del hardware y del firmware, no de este programa, escrito una sola vez para
que el script y los nodos no puedan discrepar. `arm_stack.sh` lo incorpora, y los nodos interpretan el mismo archivo mediante
`barc_utils.link_env`, y por eso es `KEY=value` simple, sin ninguna expansión del
shell.

| Clave | Qué | Usada por |
|-------|-----|-----------|
| `SERIAL_CHIPS` | Una línea por chip USB-serie: `VID:PID`, un nombre, la velocidad en baudios que habla su firmware y banderas extra de `stty` (`-` para ninguna). | `arm_stack.sh up usb` busca el chip del dispositivo por los ids que informa `udevadm` e inicia el agente a esa velocidad, tras `stty raw -echo` más las banderas. `link_manager` lista los dispositivos con su chip, y un dispositivo de chip desconocido en gris. |
| `AGENT_UDP_PORT` | El puerto UDP en que escucha el agente (`8888`). | `arm_stack.sh up wifi`. |
| `ARM_NETWORK` | La red que el brazo abre como su punto de acceso (`ArmNet`). | `link_manager`: WiFi solo puede abrirse en ella (parámetro `arm_network`). |
| `AGENT_ADDRESS` | La dirección a la que el firmware envía su sesión (`192.168.4.2`). | `link_manager`: esta máquina tiene que tenerla en la red del brazo. |

Los dos chips que lista son el CH343 (la placa ESP32-P4, `1a86:55d3`, 921600
baudios, `-hupcl`) y el CP210x (las placas ESP32-S3, `10c4:ea60`, 921600 baudios,
sin banderas extra).

No lleva escrita ninguna ruta de dispositivo: el dispositivo lo nombra quien abre
el puerto, por su enlace `/dev/serial/by-id`, que sobrevive a reconectar donde
`/dev/ttyACM0` puede volver como `ttyACM1`. La línea del CH343 lleva `-hupcl` por
una razón: en esa placa DTR y RTS manejan los pines de reinicio y arranque del
chip, y un hang-up cada vez que el agente se detiene reiniciaría el firmware bajo
el brazo. `AGENT_UDP_PORT` y `AGENT_ADDRESS` también están en la propia
configuración de compilación del firmware: cambiar un extremo significa cambiar el
otro.

Nada aquí se une a una red. A qué WiFi está conectada esta máquina es asunto del
sistema operativo, fijado en su propia configuración de red. `link_manager` solo
lo lee de NetworkManager y dice si es la del brazo.

## Cuando algo no se levanta: los registros

Todo lo que el lanzador y los scripts de los puertos inician se inicia en segundo
plano con su salida redirigida a un archivo, uno por tipo de escritor, de modo que
cada error te envía al archivo que guarda su razón.

| Archivo | Quién escribe en él | Búscalo aquí para |
|---------|---------------------|-------------------|
| `/tmp/arm_launch.log` | Todo nodo: los que inicia el lanzador y los que inician los scripts (Gazebo y `move_group` desde `sim_stack.sh`; `robot_state_publisher`, `move_group` y `arm_control` desde `arm_stack.sh`; los dos nodos de reloj desde `restart_clock_nodes.sh`; la capa desde `restart_app.sh`; el mando desde `gamepad.sh`). | Por qué murió un nodo. |
| `/tmp/arm_link_manager.log` | Los scripts que ejecuta `link_manager` (`sim_stack.sh up` y `down`, `arm_stack.sh up` y `down`, `restart_clock_nodes.sh sim` y `real`, el relanzamiento de `move_group`), cada uno bajo un encabezado con su hora local y su línea de comandos. | Por qué un puerto no abrió o no cerró. El `detail` de `link_manager` cita la última línea útil del script y nombra este archivo. |
| `/tmp/arm_agent.log` | El agente micro-ROS que inicia `arm_stack.sh`, cada `up` bajo un encabezado con su hora local y su transporte. Solo se agrega al final, nunca se trunca. | Si el brazo abrió una sesión, y por qué el agente no se mantuvo arriba. |
| `/tmp/barc_headless.log` | El propio lanzador cuando `barc_headless.sh` lo ejecuta desacoplado: su pase de lista y las líneas del watchdog, que de otro modo estarían en su terminal. Se vacía en cada `barc_headless.sh`. | Por qué un inicio sin interfaz no llegó a CONNECTED. |
| `/tmp/barc_gui.log` | La interfaz, sola. | Por qué la interfaz no se levantó o de qué se quejó. |
| `${TMPDIR:-/tmp}/gazebo_gui.log` | `gazebo_gui.sh`. | La ventana de Gazebo. |

Las rutas se fijan una sola vez, en `nodes_common.sh` (`LOG_NODES`, `LOG_LINK`,
`LOG_GUI`, `LOG_AGENT`, `LOG_HEADLESS`), y
`barc_link_manager/barc_link_manager/processes.py` lleva una copia de las rutas
del primero, el segundo y el tercero. El watchdog es la excepción: escribe en la
propia terminal del lanzador. Las últimas líneas del lanzador dicen dónde está
cada registro.

Dos cosas que conviene saber antes de necesitarlas:

- **Los registros propios del lanzador se vacían en cada lanzamiento**
  (`LOG_NODES` y `LOG_LINK` siempre, `LOG_GUI` si existe, antes de iniciar el
  primer nodo). Un lanzamiento que salió mal lo borra el lanzamiento que se
  ejecuta para ver qué salió mal, así que copia los registros primero.
  `sim_stack.sh up` por sí solo solo agrega a `arm_launch.log`.
- `restart_app.sh` y `restart_clock_nodes.sh` agregan al mismo `arm_launch.log`,
  así que una capa reiniciada deja sus razones debajo del lanzamiento original.

<a id="nodes_commonsh"></a>
## nodes_common.sh

`nodes_common.sh` contiene las funciones de proceso `is_up`, `count_up`,
`is_sim_up`, `kill_node`, `start_node`, `wait_down` y `stop_pad`, y los patrones
con que coinciden. También contiene `read_link` (puerto, fase y detalle de
`/link_state`, para `launch_barc.sh`, `restart_app.sh` y `barc_headless.sh`),
`read_tool` (la herramienta en `/tool_state`, para los dos scripts de reinicio),
las líneas de comandos de los periféricos (`PAD_COMMAND`, `gui_command`,
`display_env`, una copia para todo script que los inicia) y las rutas de los
registros.

Una regla lo sostiene: **un nodo de este repositorio se reconoce por su ruta de
instalación, `/lib/<package>/`, y nunca por su nombre.** En ROS el nombre de un
nodo aparece dentro de la línea de comandos de otro: el watchdog se inicia con
`-p optional_nodes:=[routine_manager,tool_manager,barc_gui]`, así que una búsqueda
de `routine_manager` encuentra al watchdog. Los dos errores que siguen son
silenciosos: matar por nombre baja al propio nodo que estaba ahí para ver si la
capa volvía, y preguntar por nombre responde "ya está en marcha" por algo que no
está. Gazebo y MoveIt no salen de ningún paquete de este repositorio, así que
llevan patrones propios, con el servidor y la ventana separados.

`is_sim_up` pregunta por el servidor (`PATTERN_GZ_SERVER`): `gz sim` simple
también coincide con una ventana de Gazebo abierta, lo que mantendría el
simulador "arriba" con su servidor muerto, y `link_manager`, que vigila la pila
con una copia del mismo patrón, tomaría la fuente muerta de `/clock` por un
simulador en pausa. `gz sim` simple (`PATTERN_GAZEBO`) es lo que bajan y listan
`sim_stack.sh down` y `stop.sh`, porque ahí la ventana también tiene que irse.

Todo patrón vive ahí y en ningún otro lugar. Los que podrían terminar escritos en
una línea de comandos llevan un corchete (`restart_clock_node[s]\.sh`), para que
la línea que los nombra no coincida consigo misma. El encabezado del archivo
tiene el razonamiento detrás de cada patrón. Nunca cambies un patrón de ruta por
un nombre simple.

## Los botones de la interfaz son estos scripts

El lanzador los pasa a `barc_gui` como parámetros (`gui_command` en
`nodes_common.sh`). La interfaz ejecuta un comando que se le dio. No sabe detener
ni reiniciar nada por sí sola, y si un parámetro está vacío el control
correspondiente no se ofrece:

| Parámetro | Script | Dónde está en la interfaz |
|-----------|--------|---------------------------|
| `restart_command` | `restart_app.sh` | Diálogo de alarmas, "Reiniciar la capa". |
| `stop_command` | `stop.sh` | Cerrar la ventana: su diálogo, "Cerrar BARC". |
| `gazebo_gui_command` | `gazebo_gui.sh` | Menú Utilidades, "Ventana de Gazebo". |
| `gamepad_command` | `gamepad.sh` | Menú Utilidades, "Mando": marcable, y su marca sigue el latido de `gamepad_driver`, no el clic. |
| `log_folder`, `version`, `repo_url` | ninguno: los lee `gui_command` | Menú Archivo y Acerca de: la carpeta de los registros, la rama y el commit de este árbol, y la dirección del repositorio. |
| `language` | ninguno: `BARC_LANG` | El idioma en que se abre la interfaz. |

Cerrar la ventana cierra BARC: todo el sistema se baja, tras una pregunta con
Cancelar como opción por defecto. La interfaz sola se cierra desde una terminal,
con el sistema en marcha, con `barc_cmd.sh gui off`.

Por eso una interfaz lanzada a mano sin esos parámetros cierra su propia ventana y
nada más: adivinar cómo bajar un sistema es peor que no ofrecerlo.

<a id="environment-variables"></a>
## Variables de entorno

BARC respeta estas variables. Cada una se lee directamente del entorno que heredó
su proceso, y nada las carga desde un archivo, así que tienen que exportarse en el
shell que ejecuta el lanzador, o en `~/.profile`.
`projects/barc/config/paths.env` documenta las cinco primeras con la misma
distinción y se entrega con cada una de esas líneas comentada.

| Variable | La lee | ¿Afecta la ruta del propio lanzador? |
|----------|--------|--------------------------------------|
| `BARC_LANG` | `gui_command` en `nodes_common.sh`, como `${BARC_LANG:-es}` | Sí. |
| `BARC_DATA_DIR` | `barc_utils.paths.data_root()`, y así todo lo que resuelve la carpeta de datos, y la verificación del lanzador de `fitted_tool.yaml` | Sí. |
| `BARC_CONTROLLER_PROFILES` | `barc_gamepad_driver/barc_gamepad_driver/profiles.py` | Sí: `gamepad_driver.launch.py` deja `profiles_file` vacío por defecto, así que el nodo recurre al entorno. |
| `BARC_ROUTINES_DIR` | `routine_manager_node.py` | No. |
| `BARC_TOOL_LIBRARY` | `tool_manager_node.py` | No. |
| `BARC_OS_RELEASE` | `install.sh`, en lugar de `/etc/os-release` | No es parte del lanzador: permite probar `install.sh --check` contra el archivo de release de otra máquina. |

Las dos últimas de las cinco primeras se leen solo cuando su nodo se inicia
directamente, con `ros2 run <pkg> <pkg>` y sin parámetros. El lanzador no hace
eso: pasa por `routine_manager.launch.py` y `tool_manager.launch.py`, y ambos
entregan la ruta como parámetro del nodo, que el nodo verifica antes que el
entorno.

La carpeta de datos es `~/.local/share/barc` (`$XDG_DATA_HOME/barc` si la sesión
lo define). Contiene `routines/`, `tools.yaml`, `controller_profiles.yaml`,
`worlds/` y `fitted_tool.yaml`.

Solo `arm_stack.sh` y `bootstrap.sh` cargan algo de `config/`:
`paths.env` (para `MICROROS_WS`) y, para `arm_stack.sh`, `link.env`. En el caso
ordinario no hay nada que configurar.

`DISPLAY`, `XAUTHORITY`, `XDG_RUNTIME_DIR` y `QT_QPA_PLATFORM` los fija
`display_env` para la interfaz (véase arriba), y `TMPDIR` mueve el registro de la
ventana de Gazebo y el archivo de grupos de herramientas.

## Hechos que pertenecen a esta carpeta

- **`/opt/ros/jazzy` está escrito literalmente** en los diez scripts que cargan
  ROS: `launch_barc.sh`, `stop.sh`, `restart_app.sh`, `restart_clock_nodes.sh`,
  `sim_stack.sh`, `arm_stack.sh`, `gazebo_gui.sh`, `gamepad.sh`,
  `barc_headless.sh` y `barc_cmd.sh`. Un ROS instalado en otro lugar significa
  editar esos diez. `nodes_common.sh` (solo se carga con source),
  `install_launcher.sh` (solo escribe el `.desktop`), `bootstrap.sh` y
  `reset_p4.sh` no cargan ROS y les da igual.
- **El lanzador se niega a iniciar sin el espacio de trabajo compilado**, como se
  describió arriba.
- **`install_launcher.sh` es opcional.** Ejecútalo si quieres la entrada de
  escritorio; todo lo de aquí funciona sin ella.
- La receta de instalación vive en [dependencies.md](dependencies.md), y no se
  repite aquí: un orden escrito en dos lugares se separa con el tiempo, y un
  puntero no.

## Recetas

Ejecútalas desde `projects/barc/scripts/`, o con la ruta completa. Da lo mismo:
los scripts se encuentran a sí mismos.

```bash
# The interface alone, as the desktop icon does; the pad from its Utilities menu
./launch_barc.sh

# Everything, interface and pad
./launch_barc.sh --both

# No interface, from a terminal, connected to the simulator (terminal.md)
./barc_headless.sh sim
./barc_cmd.sh help
./barc_cmd.sh help run_routine --es
./barc_cmd.sh help pinza

# The pad on and off, on a running system
./barc_cmd.sh pad on
./barc_cmd.sh pad off

# No peripherals: to command it over ssh, or from another node
./launch_barc.sh --none

# Lighter still: no routine library, no tool
./launch_barc.sh --none --no-routines --no-tool

# Interface, and open the simulator port right away
./launch_barc.sh --gui --port sim

# The same with another world
./launch_barc.sh --gui --port sim:cube_stacking.sdf

# Interface, and open the real arm over USB (the first device of a known chip)
# or over WiFi (this machine must already be on the arm's network)
./launch_barc.sh --gui --port usb
./launch_barc.sh --gui --port wifi

# What is up right now. Starts nothing, safe at any moment
./launch_barc.sh --status

# Gazebo's own window, on the server that is already running
./gazebo_gui.sh

# Restart the application layer only
./restart_app.sh

# Restart only motion_controller and tool_manager, in simulated or wall time
./restart_clock_nodes.sh sim
./restart_clock_nodes.sh real

# Bring everything down
./stop.sh

# The simulator alone: up (optionally another world), what is up, down
./sim_stack.sh up
./sim_stack.sh up --window cube_stacking.sdf
./sim_stack.sh status
./sim_stack.sh down

# The real arm's stack alone: the agent on a serial device or on UDP, what is
# up (and whether the arm publishes /joint_states), down
./arm_stack.sh up usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./arm_stack.sh up wifi
./arm_stack.sh status
./arm_stack.sh down
```
