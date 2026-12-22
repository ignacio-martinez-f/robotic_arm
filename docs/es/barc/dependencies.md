> English version: [../../en/barc/dependencies.md](../../en/barc/dependencies.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# BARC: dependencias externas e instalación a mano

Todo lo que BARC necesita fuera del repositorio, en el orden en que hay que
hacerlo. El código de terceros no se incluye en el repositorio: cada elemento de
abajo es un paquete de la distribución o un espacio de trabajo externo, y ningún
archivo del repositorio hay que editarlo después.

Esta es la única receta de arranque desde cero del manual; las demás páginas
enlazan aquí en lugar de repetirla. Si solo quieres que BARC funcione, ejecuta
`install.sh` (sección 0) y vuelve aquí cuando se detenga: las secciones de abajo
son lo que hace el script, paso a paso, para hacerlo a mano o entender una falla.
El recorrido corto es [getting_started.md](getting_started.md); el contenido del
manual está en [../index.md](../index.md).

## 0. El camino corto: `install.sh`

Las secciones 1 a 7 también son un solo comando, que se ejecuta desde el clon:

```bash
./projects/barc/scripts/install.sh               # check, print the plan, ask once, do it
./projects/barc/scripts/install.sh --check       # only check and report; changes nothing
./projects/barc/scripts/install.sh --yes         # do not ask (the plan is still printed)
./projects/barc/scripts/install.sh --arm         # also section 7: micro-ROS agent, dialout group
./projects/barc/scripts/install.sh --test        # also colcon test
./projects/barc/scripts/install.sh --no-launcher # no desktop icon
```

Primero revisa cada paso de abajo, imprime lo que falta (marcando los pasos que
necesitan `sudo`), pregunta una vez, y luego hace exactamente esos pasos, en este
orden, con estos comandos. Si se ejecuta de nuevo, encuentra todo hecho y solo
recompila. Un árbol copiado a mano (su `build/` se hizo en otra máquina) y una
disposición `--merge-install` (sección 4) se detectan y se recompilan desde cero.
Termina con la carpeta de datos (sección 5) y el ícono del escritorio (sección
6). Debe ejecutarse como tu usuario, no como root: pide `sudo` por sí mismo donde
lo necesita. `--check` termina con código 1 cuando falta algo.

**Qué máquinas.** Lo que lo decide es si ROS 2 Jazzy existe como paquetes
binarios, y packages.ros.org compila Jazzy para una sola base: Ubuntu 24.04
"noble", amd64 o arm64. Toda distribución construida sobre ella lo dice en
`/etc/os-release` (`UBUNTU_CODENAME=noble`) y se instala de forma nativa: Ubuntu
24.04 y sus variantes, Linux Mint 22, Pop!_OS 24.04, Zorin OS 18, elementary OS 8,
KDE neon. El script lee ese campo, no el nombre de la distribución.

En cualquier otra distribución (Debian, Fedora, Arch, openSUSE, otra versión de
Ubuntu) no hay Jazzy que instalar. Ahí el script ofrece una **distrobox** en su
lugar: instala `distrobox` y `podman` con el gestor de paquetes de la propia
distribución (apt, dnf, zypper o pacman), crea una caja Ubuntu 24.04 llamada
`barc`, se ejecuta a sí mismo dentro de ella (donde encuentra noble y hace la
instalación nativa), y pone el ícono en el escritorio del anfitrión con cada
comando entrando a la caja. La caja comparte el home, la pantalla, la GPU
(`--nvidia` cuando el anfitrión tiene `nvidia-smi`), `/dev` y la red; el
emparejamiento Bluetooth del mando y el WiFi del brazo se hacen en el anfitrión,
como de costumbre, y el grupo `dialout` es el del anfitrión. La caja cuesta unos
4-5 GB de disco además de la instalación nativa. Esta ruta sigue los mismos pasos
que la nativa pero no se ha ejecutado de principio a fin en una máquina que no
sea noble.

## 1. Sistema

Ubuntu 24.04 (Noble), amd64 o arm64, con una sesión de escritorio: la interfaz y
la ventana de Gazebo necesitan una pantalla.

```bash
sudo apt update
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
```

## 2. ROS 2 Jazzy

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $UBUNTU_CODENAME)_all.deb"
sudo dpkg -i ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

`install.sh` descarga ese `.deb` a un archivo temporal y lo borra después de
instalar; a mano, el archivo queda en el directorio actual y se puede quitar
después.

El paquete `ros2-apt-source` escribe la clave y la fuente
(`/etc/apt/sources.list.d/ros2.sources`); es la forma oficial "Ubuntu (deb
packages)" de ROS 2 Jazzy, así que si esa página cambia, síguela hasta este punto
y nada de lo que sigue cambia. En una máquina que ya tiene `ros2.sources`, omite
los tres primeros comandos: una segunda fuente para `packages.ros.org` con otra
clave (un `ros2.list` escrito a mano) hace fallar todo `apt update` con
`Conflicting
values set for option Signed-By`; `install.sh` avisa de ese caso.
Instala ROS en `/opt/ros/jazzy`: los scripts hacen source de
`/opt/ros/jazzy/setup.bash` literalmente.

**`ros-dev-tools` no es opcional aquí**, aunque la página oficial lo marca así.
Es lo que trae un compilador de C++ y `git` a esta receta
(`ros-dev-tools -> ros-build-essential -> build-essential, cmake, git`); un
escritorio normalmente obtiene `g++` por accidente, como un Recommends de una
biblioteca ajena, y lo pierde en cualquier máquina que instale sin recomendados.
Sin él la compilación se detiene en el primer paquete, `barc_description`, con
`No CMAKE_CXX_COMPILER
could be found`, lo que parece un repositorio roto y no lo
es. rosdep no puede avisar de esto: ningún `package.xml` declara un compilador.

## 3. Paquetes

```bash
sudo apt install -y \
  ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-joy ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  qtbase5-dev python3-numpy python3-yaml python3-pytest python3-flake8 \
  python3-colcon-common-extensions python3-rosdep
sudo rosdep init        # once per machine; "already exists" is fine
rosdep update
```

| Paquetes | Para qué |
|---|---|
| ros-jazzy-desktop | rclpy, rclcpp, launch, tf2, los paquetes de mensajes, RViz (`barc_gui` lo incrusta), `joy` |
| ros-jazzy-moveit | move_group, los planificadores OMPL y Pilz, cinemática, moveit_configs_utils |
| ros-jazzy-ros2-control, ros2-controllers | controller_manager, joint_trajectory_controller, joint_state_broadcaster |
| ros-jazzy-ros-gz, gz-ros2-control | Gazebo Harmonic, ros_gz_sim, ros_gz_bridge (`/clock`), el plugin gz_ros2_control |
| ros-jazzy-joy | el mando que lee `barc_gamepad_driver` |
| ros-jazzy-xacro, joint-state-publisher-gui | `barc_description` (su prueba vuelve a aplanar el xacro) y su visor de modelo |
| qtbase5-dev | `barc_gui` (C++, Qt 5) |
| python3-numpy, python3-yaml | `barc_motion_controller`; `barc_routine_manager`, `barc_tool_manager`, `barc_gamepad_driver` |
| python3-pytest, python3-flake8 | `colcon test`: las pruebas de Python y el `test_flake8.py` de cada paquete |
| ros-dev-tools, colcon, rosdep | compilación; rosdep no puede verlos, por eso se listan aquí |

`ros-jazzy-desktop` no trae ningún paquete de simulación de Gazebo, ni
ros2_control, ni MoveIt, ni `xacro`, ni `joint-state-publisher-gui`: hay que
pedirlos por nombre, como arriba.

**Gazebo viene con ROS, no de un segundo repositorio.** Las instrucciones
habituales de Gazebo Harmonic agregan `packages.osrfoundation.org` e instalan
`gz-harmonic`; no lo hagas aquí. En Jazzy las bibliotecas de Gazebo vienen
incluidas dentro de la distribución de ROS (`ros-jazzy-ros-gz-sim` depende de
`ros-jazzy-gz-sim-vendor` y del resto), y el propio `gz` vive bajo
`/opt/ros/jazzy/opt/gz_tools_vendor/bin/`, por lo que no está en el `PATH` hasta
que se hace source de ROS y por lo que `gazebo_gui.sh` fija
`--force-version 8`. Un segundo Gazebo encima deja un `gz` cuya identidad depende
del orden en que se hizo source de los archivos de configuración.

**Pilz viene con `ros-jazzy-moveit`**, a través de `moveit-planners`. Es de lo que
están hechos los movimientos rectos, los arcos y las rutinas: una sola meta con
`lin` o `circ` nombra la tubería de Pilz, y toda rutina va a su acción
`/sequence_move_group`. Nada en `barc_moveit_config` declara la tubería (viene de
los valores por defecto de MoveIt cuando el plugin está instalado), así que una
instalación recortada de solo algunas piezas de MoveIt deja funcionando los
movimientos de juntas y fallando los movimientos rectos y las rutinas
(`/sequence_move_group is not available`). Instala el metapaquete. Ver
[../packages/barc_moveit_config.md](../packages/barc_moveit_config.md).

**`joy`, nunca `joy_linux`.** Ambos publican `sensor_msgs/Joy` y los tutoriales
de mandos a menudo instalan el segundo; `joy_linux` no se reconecta por
Bluetooth, así que el mando muere en silencio la primera vez que se duerme.
`gamepad_driver.launch.py` inicia `joy`
([../packages/barc_gamepad_driver.md](../packages/barc_gamepad_driver.md)).

## 4. Espacio de trabajo

Sirve cualquier directorio padre: la carpeta de datos de BARC no vive en el clon
(sección 5).

```bash
mkdir -p ~/arm && cd ~/arm
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

cd projects/barc/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys warehouse_ros_mongo
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

- El repositorio es público: el clon por https no necesita cuenta. El `README.md`
  de la raíz tiene las rutas que no pasan por GitHub (un clon por ssh desde una
  máquina que tiene el árbol, y un bundle).
- `--skip-keys warehouse_ros_mongo`: `barc_moveit_config`, generado por el MoveIt
  Setup Assistant, lo declara para su `warehouse_db.launch.py` generado, y Jazzy
  no tiene regla de rosdep para él. Ningún archivo de lanzamiento de BARC abre el
  warehouse.
- El `source` no es opcional en una terminal nueva: sin él todo paquete falla con
  `Could not find a package configuration file provided by "ament_cmake"`.
- **No `--merge-install`.** `barc_utils.paths` deriva el repositorio contando
  hacia arriba desde el directorio `share/` instalado de `barc_utils` en la
  disposición aislada por defecto; una instalación fusionada lo deja un nivel más
  arriba, y las rutas derivadas salen un directorio desviadas sin que nada lo
  avise. Compila aislado, o fija `BARC_DATA_DIR` (sección 5) para la carpeta de
  datos.
- Los paquetes de Python pueden imprimir `UserWarning: Unbuilt egg for pytest-repeat` durante la compilación; es inofensivo.
- Un árbol copiado a mano (`scp -r`, una memoria USB) en lugar de clonado lleva
  `build/`, `install/` y `log/` con rutas absolutas de la máquina de donde vino:
  borra los tres en `projects/barc/ros2_ws` antes de compilar. Un clon nunca los
  tiene.
- Para recompilar un espacio de trabajo que ya está configurado, ejecuta de nuevo
  `colcon build --symlink-install` en `projects/barc/ros2_ws`; el lanzador se
  niega a arrancar sin `install/setup.bash` e imprime ese mismo comando.

## 5. Carpeta de datos

Las rutinas, la biblioteca de herramientas, los perfiles del mando y los mundos
extra son datos del operador, fuera de git, en la carpeta de datos del
escritorio:

```
~/.local/share/barc/                 ($XDG_DATA_HOME/barc when it is set)
    routines/                        rutinas enseñadas, un YAML cada una   (routine_manager)
    tools/                           las fichas de herramienta, un YAML cada una   (tool_manager)
    fitted_tool.yaml                 la herramienta montada en el último paro   (tool_manager)
    controller_profiles.yaml         los mapeos del mando   (gamepad_driver)
    NEW_PAD.md, NEW_PAD.es.md        guía: perfiles y un mando nuevo   (gamepad_driver)
    worlds/                          mundos extra de Gazebo   (link_manager)
    models/                          modelos extra de Gazebo   (link_manager)
```

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/bootstrap.sh
```

`bootstrap.sh` crea la carpeta e informa si existe el espacio de trabajo del
agente micro-ROS (sección 7). Una carpeta creada por primera vez también recibe
los ejemplos de `projects/barc/config/examples/routines/`:
`ejemplo_rutinas.yaml`, `stack_cubes.yaml` y `unstack_cubes.yaml`. Se copian solo
en un `routines/` que todavía no existe, así que nada del operador se
sobrescribe nunca y una rutina borrada a propósito no se trae de vuelta.

Es opcional: los nodos llenan la carpeta en el primer uso (`controller_profiles.yaml`
y `NEW_PAD.md` y `NEW_PAD.es.md` junto a él, `worlds/` y las fichas de herramienta
cuando su nodo arranca, `routines/<name>.yaml` cuando se enseña un punto). Un
catálogo de rutinas vacío en una máquina que tiene rutinas significa que los nodos
están mirando en otro lugar: `routine_manager` registra la carpeta que escaneó al
arrancar. Para guardar los datos en otro lugar, fija `BARC_DATA_DIR` a esa carpeta
en la terminal que ejecuta el lanzador (ver `projects/barc/config/paths.env`;
nada hace source de ese archivo para los nodos). Todo paquete encuentra la
carpeta a través de `barc_utils.paths` (`data_root`, `data_path`); ver
[../packages/barc_utils.md](../packages/barc_utils.md).

## 6. Lanzador

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/install_launcher.sh              # optional: desktop icon
./projects/barc/scripts/launch_barc.sh --port sim
```

La capa arranca con el reloj de pared y sin puerto. `link_manager` abre entonces
el puerto del simulador (Gazebo y MoveIt, mediante `sim_stack.sh`), y CONNECTED
llega cuando la pila está arriba (`sim_stack.sh` espera hasta 120 s a MoveIt).
Esa terminal es la consola del programa: el lanzador espera ahí, y Ctrl+C en ella,
o cerrarla, cierra todo el programa mediante `stop.sh`. Sin `--port` no hay nada
conectado: elige un puerto en el panel del enlace y pulsa Open. Sin opción de
periféricos, como aquí o desde la entrada del escritorio, el lanzador inicia solo
la interfaz; el mando se enciende desde su menú Utilidades. Por ssh, sin
pantalla, `./projects/barc/scripts/barc_headless.sh sim` inicia todo el sistema
sin interfaz ni mando y espera a CONNECTED ([terminal.md](terminal.md)). Todas las
opciones del lanzador están en [scripts.md](scripts.md).

La interfaz quiere una sesión gráfica abierta en esa máquina y OpenGL
funcionando. El lanzador fija `DISPLAY` en `:0` si no está definido y toma
`XAUTHORITY` del más reciente `$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*`, así que
`ssh -X` no es una forma de ejecutarla. La vista 3D es OGRE dentro de `barc_gui` y
necesita un contexto GL; un renderizador `llvmpipe` (`glxinfo -B`) dibuja, pero
despacio, e `install.sh` avisa de ello.

Comprobaciones, desde una segunda terminal después de
`source /opt/ros/jazzy/setup.bash; source projects/barc/ros2_ws/install/setup.bash`:

- `ros2 node list` muestra los siete nodos de la aplicación (`/mode_manager`,
  `/system_watchdog`, `/link_manager`, `/tool_manager`, `/routine_manager`,
  `/input_router`, `/motion_controller`), más `/barc_gui`, `/barc_gui_view` y
  `/barc_translator` con la interfaz, y los `/move_group`,
  `/robot_state_publisher` y `/controller_manager` de la pila una vez que el
  puerto está abierto.
- `ros2 action list` muestra `/move_action`, `/sequence_move_group` y
  `/arm_controller/follow_joint_trajectory` una vez que hay un puerto abierto:
  atendidos por el controlador de Gazebo con el simulador, por `arm_control` con
  USB o WiFi. Sin `/sequence_move_group`, falta Pilz (sección 3).
- `./projects/barc/scripts/launch_barc.sh --status` lista lo que está arriba y el
  estado del enlace.

Gazebo corre solo como servidor; su ventana viene del menú Utilidades de la
interfaz o de `./projects/barc/scripts/gazebo_gui.sh`.
`./projects/barc/scripts/stop.sh` detiene todo. Registros: `/tmp/arm_launch.log`
(los nodos), `/tmp/arm_link_manager.log` (los scripts de la pila del puerto),
`/tmp/barc_gui.log` (la interfaz); el watchdog escribe en la terminal del
lanzador.

## 7. Opcional: el agente micro-ROS y el firmware del brazo (puertos USB y WiFi)

No hace falta para el puerto del simulador. Los puertos USB y WiFi hablan con el
firmware del brazo a través del agente micro-ROS, que
`projects/barc/scripts/arm_stack.sh` ejecuta desde `$MICROROS_WS` (`~/microros_ws`,
definido en `projects/barc/config/paths.env`). Se compila desde las fuentes con
`micro_ros_setup`, en su rama Jazzy, en un espacio de trabajo propio fuera del
repositorio. `install.sh --arm` hace exactamente esto:

```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

- `create_agent_ws.sh` clona las fuentes del agente en `src/uros/` y ejecuta
  rosdep sobre ellas por sí mismo. Con la sección 3 instalada no pide nada.
- `build_agent.sh` compila `micro_ros_msgs` y `micro_ros_agent`, y descarga el
  Micro XRCE-DDS Agent de eProsima y `spdlog` mientras compila: este paso también
  necesita la red. colcon informa "1 package had stderr output: micro_ros_agent";
  esa salida son esos dos `git clone`, no un error.
- El resultado es el archivo que busca `arm_stack.sh`,
  `~/microros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent`. Sin
  él `arm_stack.sh up` termina con 3, no lanza nada, y `link_manager` cita eso
  cuando falla la apertura de USB o WiFi.

Compruébalo a mano, y deténlo antes de abrir un puerto (solo un agente puede
tener el puerto UDP o el dispositivo serial):

```bash
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888   # Ctrl+C to stop
```

Dos cosas fuera del espacio de trabajo:

- **El dispositivo serial pertenece al grupo `dialout`**, así que USB necesita al
  usuario en él: `sudo usermod -aG dialout $USER`, y luego volver a iniciar
  sesión. `install.sh --arm` lo hace.
- **WiFi necesita NetworkManager** (`nmcli`, presente en el escritorio de
  Ubuntu), que `link_manager` lee para saber en qué red está esta máquina. Unirse
  a la red del brazo se hace en los ajustes de red del propio sistema: su nombre
  es `ARM_NETWORK` en `projects/barc/config/link.env` (`ArmNet`), y esta máquina
  tiene que tener ahí `AGENT_ADDRESS` (`192.168.4.2`, que el punto de acceso del
  brazo entrega a la primera máquina que se une). El agente escucha en el puerto
  UDP `AGENT_UDP_PORT` (`8888`).

El agente escribe en `/tmp/arm_agent.log`, un encabezado por arranque; ahí hay que
mirar para saber si el brazo abrió una sesión.

### El firmware del brazo: `arm_interfaces` en su biblioteca micro-ROS

El firmware habla `arm_interfaces` (el contrato, versión 3; los mensajes están
listados en [../packages/arm_interfaces.md](../packages/arm_interfaces.md)), así
que su biblioteca micro-ROS tiene que compilarse con ese paquete dentro. El
firmware de la central (`projects/barc/firmware/central`, sobre
`micro_ros_espidf_component`) lo hace en cada compilación, sin ningún paso a mano:

| Paso | Lo hace | Cuándo |
|---|---|---|
| traer micro-ROS en sus commits fijados, con el `colcon.meta` de BARC | `firmware/tools/fetch_micro_ros.sh` | en cada configuración; nada que hacer cuando el bloqueo y el meta no cambiaron |
| copiar `arm_interfaces` a la compilación y quitar lo compilado a partir de una copia más vieja, para que se recompile `libmicroros.a` | `firmware/tools/sync_arm_interfaces.sh` | en cada configuración, y la configuración vuelve a ejecutarse cada vez que cambia un archivo de `arm_interfaces` |
| fallar cuando la biblioteca no lleva el paquete tal como está en el repositorio | `firmware/tools/check_arm_interfaces.sh` | al final de `central/build.sh`, y en la CI |
| comprobar cada constante que usa la lógica del firmware contra los encabezados generados | `firmware/central/main/contract_check.c` | en tiempo de compilación |

```bash
cd projects/barc/firmware          # from the repository's root
bash central/build.sh mock         # or hw, or all
```

Ambas variantes del firmware, su compilación y las demás placas están en
[../firmware/overview.md](../firmware/overview.md) y
[../firmware/central.md](../firmware/central.md). Grabar y calibrar están en
[../firmware/first_flash.md](../firmware/first_flash.md).

- **La primera compilación necesita la red** y varios minutos: trae las fuentes
  de micro-ROS y compila `libmicroros.a`. Las compilaciones siguientes son
  incrementales, y un cambio de `arm_interfaces` recompila solo lo que depende de
  él.
- **Un firmware compilado con otra copia del contrato igual se conecta**, porque
  el agente empareja los tópicos solo por el nombre del tipo, y luego lee mal la
  disposición nueva. El firmware informa la versión del contrato con que se
  compiló (`FirmwareInfo`), y BARC se niega a armar con otra.
- **Un fragmento de trayectoria es más grande que una trama XRCE-DDS**, así que
  los flujos confiables de la sesión del firmware tienen que admitir un mensaje
  fragmentado. En `firmware/central/micro_ros/colcon.meta`,
  `RMW_UXRCE_STREAM_HISTORY_INPUT` y `RMW_UXRCE_STREAM_HISTORY_OUTPUT` valen 16.
  Los límites de entidades del mismo archivo cuentan los tópicos del contrato
  además de los propios del firmware: `RMW_UXRCE_MAX_PUBLISHERS` y
  `RMW_UXRCE_MAX_SUBSCRIPTIONS` valen ambos 10.

### Opcional: un firmware de prueba para la placa controladora del brazo

Para probar USB y WiFi sin el brazo, la **variante `mock`** del firmware de la
central (`firmware/central`, compilada como arriba en `central/build_mock`)
corre en la placa controladora (un ESP32-P4) sin motores ni encoders. Abre la
sesión micro-ROS, respeta `arm_interfaces` y reproduce cada trayectoria con su
propio reloj, así que se pueden ejercitar de punta a punta metas, jog, rutinas,
pausa y paro. Cómo se prueba con BARC está en
[../packages/barc_link_manager.md](../packages/barc_link_manager.md), bajo
"Trying USB and WiFi without the arm".

- Compilarla necesita ESP-IDF en la versión fijada en
  `projects/barc/firmware/toolchains.env` (`central/build.sh` la carga desde
  `$IDF_PATH` o `~/esp/esp-idf`) y, la primera vez, la red.
- `central/flash.sh hw|mock [port]` carga una variante a través del puente
  USB-serial de la placa (por defecto `/dev/ttyACM0`). Graba con el puerto
  cerrado y el agente abajo: solo un proceso puede tener el dispositivo serial, y
  el script se niega cuando otro proceso lo tiene.
- Cuando la placa pasa a WiFi es el punto de acceso `ArmNet`; únete a él desde los
  ajustes de red del sistema (NetworkManager no siempre se vuelve a unir solo
  después de que la placa se reinicia) antes de abrir WiFi.
