> English version: [../../en/packages/barc_utils.md](../../en/packages/barc_utils.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_utils

Lo poco que todos los nodos de este sistema hacen de la misma manera. Es una
biblioteca Python: sin nodo, sin punto de entrada, sin archivo de lanzamiento.
Otros paquetes importan sus módulos, así que las rutas y los nombres de los
módulos son una frontera y no cambian.

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_utils/`, y el módulo
Python es `barc_utils/` dentro de ella.

## Por qué existe

Cada cosa que contiene se desvía en silencio cuando se copia: nada lanza error,
el nodo sigue corriendo, y lo que le llega a una persona es un watchdog que
señala el nodo equivocado, un panel de eventos que nombra la fuente equivocada,
una suscripción que nunca conecta, un operador al que se le dice que no hay
rutinas en una máquina donde sí las hay, o un brazo que llega a un ángulo
distinto del que se escribió. Un módulo por respuesta da a todos los paquetes la
misma.

## Archivos

| Archivo | Qué ofrece | Lo importan |
|------|----------------|-------------|
| `heartbeat.py` | `Heartbeat` | `barc_arm_control`, `barc_gamepad_driver`, `barc_input_router`, `barc_link_manager`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_system_watchdog`, `barc_tool_manager`, `barc_translator` |
| `eventlog.py` | `EventLogger` | los mismos diez paquetes que `heartbeat.py` |
| `qos.py` | `LATCHED` | `barc_gamepad_driver`, `barc_input_router`, `barc_link_manager`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_system_watchdog`, `barc_tool_manager`; `scripts/barc_cmd.sh` |
| `paths.py` | `repo_root`, `data_root`, `data_path`, `resolve`, `gz_resource_dirs` | `barc_gamepad_driver`, `barc_gazebo`, `barc_link_manager`, `barc_routine_manager`, `barc_tool_manager`, `barc_tool_sdk`; `scripts/sim_stack.sh` |
| `link_env.py` | `load`, `read_env`, `link_env_path`, `LinkEnv`, `SerialChip` | `barc_link_manager` |
| `rotations.py` | `rpy_to_quat`, `quat_to_rpy`, `rpy_to_matrix`, `matrix_to_rpy`, `quat_to_matrix`, `matrix_to_quat` | `barc_input_router`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_tool_manager` |
| `fitted.py` | `write_fitted`, `read_fitted`, `planner_model`, `sim_model`, `sim_model_id`, `set_gazebo_model`, `gazebo_model`, `moveit_mappings`, `MODEL_PARAM` | `barc_gazebo`, `barc_link_manager`, `barc_motion_controller`, `barc_tool_manager` |
| `base_correction.py` | `read_correction`, `base_mappings`, `planner_mappings`, `arm_description`, `report`, `correction_path` | `barc_gazebo`, `barc_link_manager`, `barc_description` (`display.launch.py`) |
| `tool_model.py` | `ToolModel`, `ModelError`, `arm_links`, `empty_view`, `model_id` | `barc_tool_manager`; `fitted.py` |

`paths.py` es también la base de `link_env.py` y `fitted.py`, y `rotations.py`
la de `tool_model.py`. Las pruebas están en `test/`, un archivo por módulo más
`test_flake8.py`.

## Heartbeat

```python
from barc_utils.heartbeat import Heartbeat

self._hb = Heartbeat(self)                       # in __init__
self._hb.degraded("no /joint_states")            # when something is wrong
self._hb.ok()                                    # when it is not
```

Publica `barc_interfaces/Heartbeat` en `/node_heartbeat`, cada `period`
segundos (por defecto 1.0) y de inmediato ante un cambio. Pasa `callback_group=`
en un nodo con un `MultiThreadedExecutor`.

- **El temporizador vive dentro**, así que un nodo que olvida todo lo demás
  igual dice que está vivo. Un latido que dependiera de que el nodo recuerde
  enviarlo se callaría por las mismas razones que el nodo.
- **Un tópico compartido**, no uno por nodo: `system_watchdog` toma una sola
  suscripción y puede nombrar un nodo del que nunca se le habló.
- **Tres estados.** `ok`: nada que reportar. `busy`: trabajando, quizá lento en
  responder, no es una falla. `degraded`: algo anda mal, con un detalle escrito
  en palabras que un operador pueda atender (llega a la GUI sin cambios).
- **Reporta, no decide.** `degraded()` es un síntoma, no una alarma:
  `system_watchdog` filtra rebotes y juzga. Un nodo que levantara su propia
  alarma estaría fijando política desde dentro de aquello que se vigila.
- **El temporizador corre con el reloj estable (steady)**, no con el del nodo.
  La pregunta que responde el latido es si el ejecutor del nodo sigue girando,
  lo que no tiene nada que ver con `/clock`: con el reloj del nodo, un nodo con
  `use_sim_time` parecería colgado siempre que Gazebo esté en pausa o ausente.
  La marca de tiempo del mensaje sigue en el reloj del nodo; `system_watchdog`
  juzga la frescura por el momento en que llega un latido, nunca por la marca.
  Todo otro temporizador de un nodo con `use_sim_time` sigue el reloj del nodo y
  se detiene con `/clock`.

## EventLogger

```python
from barc_utils.eventlog import EventLogger

self._log = EventLogger(self).log                # in __init__
self._log(EventLog.LEVEL_WARN, "goal refused: ...")
```

Publica `barc_interfaces/EventLog` en `/ui/event_log` (VOLATILE, cola de 20) con
`source` puesto al nombre del nodo, el nombre que lleva su latido, y escribe el
mismo texto en el logger propio del nodo con la severidad correspondiente
(`error`, `warning` o `info`).

- El panel de eventos de la GUI y `barc_translator` leen por igual las líneas de
  todos los nodos, así que los campos se llenan por igual. El texto sale en
  inglés, exactamente como se escribió; la traducción es trabajo de
  `barc_translator`, y coincide con ese texto.
- Lo que el operador no debe ver va directo a `get_logger()`.
- `/ui/event_log` es un flujo, no un estado: sigue siendo VOLATILE para que un
  lector que se une más tarde no vea una advertencia vieja como si fuera nueva.

## LATCHED

```python
from barc_utils.qos import LATCHED

self.create_publisher(SystemState, "/system_state", LATCHED)
self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED)
```

KEEP_LAST 1, RELIABLE, TRANSIENT_LOCAL. Un tópico de estado lo lee quien llegue
después, y varios se publican solo cuando cambian, así que la muestra guardada
es la única noticia que recibe un lector tardío. TRANSIENT_LOCAL tiene que estar
en **ambos** extremos: un lector VOLATILE nunca recibe la muestra guardada, y la
discrepancia no lanza error.

Entre los tópicos de estado que lo usan están `/system_state`, `/link_state`,
`/active_alarms`, `/estop_button`, `/tool_state`, `/tool_library`,
`/tool_description`, `/teach_state`, `/routine_catalogue`, `/playback_state`,
`/routine_values`, `/controller_bindings`, y `/robot_description` (leído por
`motion_controller`).

No es para eventos: `/link_ok` se republica en cada ciclo del watchdog desde un
publicador VOLATILE, y `/ui/event_log` es un flujo. Pedir TRANSIENT_LOCAL a
cualquiera de los dos vuelve incompatible al lector con su publicador.

## paths

```python
from barc_utils.paths import data_path, repo_root, resolve

library = resolve(g("library_path").value, "BARC_ROUTINES_DIR", "routines")
worlds = data_path("worlds")
scripts = os.path.join(repo_root(), "projects", "barc", "scripts")
```

Las rutinas enseñadas, la biblioteca de herramientas, los perfiles del mando,
los mundos extra y la herramienta montada son datos del operador, no código, así
que viven fuera del repositorio, en la carpeta de datos:

```
~/.local/share/barc/          <- data_root()
    routines/  tools/  controller_profiles.yaml  worlds/  models/  fitted_tool.*
```

| Función | Respuesta |
|----------|--------|
| `repo_root()` | El checkout desde el que se compiló este espacio de trabajo: siete directorios arriba de `share/barc_utils` instalado de `barc_utils`. La cuenta está anclada al propio directorio share de `barc_utils`, de modo que todo quien llama obtiene la misma respuesta sea cual sea la profundidad de su propio paquete; el recorrido está escrito nivel por nivel en `paths.py`. |
| `data_root()` | `$BARC_DATA_DIR` cuando está definida; si no `$XDG_DATA_HOME/barc`; si no `~/.local/share/barc`. Absoluta. No depende de dónde se clonó el repositorio. |
| `data_path(*parts)` | `data_root()` unida con `parts`. |
| `resolve(param, env_var, *parts)` | El orden que sigue todo nodo que lee una biblioteca: el parámetro cuando no está vacío (lo que pasa un archivo de lanzamiento), luego la variable de entorno cuando está definida, luego `data_path(*parts)`. Los dos primeros se expanden (`~`) y se vuelven absolutos. |
| `gz_resource_dirs()` | La ruta de recursos de Gazebo, en orden: el padre del share de `barc_description`, `barc_gazebo/models` y el `models/` de datos, `barc_gazebo/worlds` y el `worlds/` de datos, y luego lo que tuviera `GZ_SIM_RESOURCE_PATH`. Un paquete que no está instalado se omite. |

Reglas:

- **No se comprueba la existencia de nada.** Una carpeta que falta vuelve como
  la ruta a crear; qué hacer con un archivo que falta (sembrarlo, reportarlo,
  rechazar) es decisión de quien llama.
- **El espacio de trabajo tiene que estar cargado con source.** `repo_root()`
  le pregunta a ament dónde está instalado `barc_utils`, sin protección: si no
  está ahí, el entorno nunca se configuró, y fallar con ruido es mejor que
  devolver una ruta que nadie puede explicar.
- Una derivación corta por un directorio igual devuelve una cadena y no lanza
  nada, por lo cual la cuenta vive en un solo lugar.

Quién pregunta:

| Quien llama | Qué pide |
|--------|------------------|
| `routine_manager` (nodo y archivo de lanzamiento) | `routines`: parámetro `library_path`, luego `$BARC_ROUTINES_DIR` |
| `tool_manager` (nodo y archivo de lanzamiento), `barc_tool_sdk` | `tools`: parámetro `library_dir`, luego `$BARC_TOOL_LIBRARY`; `repo_root()/projects/barc/config` |
| `gamepad_driver` (`profiles.py`) | `controller_profiles.yaml`: luego `$BARC_CONTROLLER_PROFILES` |
| `barc_gazebo/gazebo.launch.py`, `link_manager` (`stack_sim.py`), `scripts/sim_stack.sh` | `worlds` y `models`, y `gz_resource_dirs()` |
| `link_manager` | `repo_root()/projects/barc/scripts`, los scripts que ejecuta |

## link_env

```python
from barc_utils.link_env import load

env = load()
env.agent_udp_port                 # 8888
env.agent_address                  # "192.168.4.2"
env.arm_network                    # "ArmNet"
env.serial_chips["1a86:55d3"]      # SerialChip(vid_pid, chip, baud, stty)
```

`projects/barc/config/link.env`, leído como lo lee `scripts/arm_stack.sh`. Las
velocidades en baudios de los chips seriales, el puerto UDP y la dirección del
agente y la red del brazo son hechos del hardware y del firmware; una segunda
copia en Python se desviaría de la del script.

- `read_env(path)` devuelve los pares `KEY=value`, con valores multilínea entre
  comillas dobles; `load(path)` los convierte en un `LinkEnv`. `path` es por
  defecto `link_env_path()`, el archivo del repositorio desde el que se compiló
  el espacio de trabajo.
- No expande nada y no tiene valores por defecto. Un archivo que falta, una
  clave que falta (`SERIAL_CHIPS`, `AGENT_UDP_PORT`, `ARM_NETWORK`,
  `AGENT_ADDRESS`), una comilla sin cerrar o una fila de `SERIAL_CHIPS` que no
  es `VID:PID chip baud stty` lanza `ValueError`. Qué puertos se pueden ofrecer
  sin el archivo es decisión de quien llama.

## rotations

```python
from barc_utils.rotations import rpy_to_quat, quat_to_matrix, matrix_to_quat

qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)       # radians
R = quat_to_matrix(pose.orientation)                 # 3x3 numpy array
```

Ejes fijos X, luego Y, luego Z: `R = Rz(yaw) Ry(pitch) Rx(roll)`, la convención
de `rpy="..."` en un origen de URDF y del RPY que imprime tf2. Los cuaterniones
son `(x, y, z, w)`, como en `geometry_msgs`. Radianes en todo.

Los mismos tres ángulos se escriben en un nodo y se leen en otro: un operador
escribe `rpy:0,90,0` en `input_router`, un punto enseñado guarda
`orientation_rpy` para `motion_controller`, el `tcp_rotation_rpy` de una
herramienta se vuelve el marco del TCP de `tool_manager`. Dejan al brazo en el
mismo lugar solo si todos los nodos convierten los ángulos en una rotación de la
misma manera.

- `rpy_to_quat` es de forma cerrada; las demás pasan por la matriz.
  `quat_to_matrix` normaliza su entrada y toma un cuaternión cero como sin
  rotación.
- `matrix_to_rpy` pone todo en yaw con pitch de +-90 grados, donde roll y yaw
  nombran el mismo giro. Las pruebas comprueban la ida y vuelta lejos de ese
  punto.
- De los dos cuaterniones de una rotación (`q` y `-q`) una función devuelve el
  que dé su fórmula. Nunca toma grados.

## fitted

```python
from barc_utils.fitted import read_fitted, write_fitted, planner_model
```

El modelo de `move_group` es un parámetro que se lee una vez, al iniciar, y los
archivos de lanzamiento que lo inician corren antes de que se pueda oír ningún
tópico, así que ni `/tool_state` ni TF pueden decirle qué herramienta está
puesta. `tool_manager` escribe la herramienta montada en `fitted_tool.yaml` en
la carpeta de datos (`name`, `tcp_m`, `tcp_rpy_rad` desde la brida, `model`) en
cada montaje y retiro, cada archivo de forma atómica.

- `read_fitted()` devuelve el archivo como un dict, o `None` cuando no hay
  archivo, no se puede interpretar o sus números no son tres: el TCP es
  entonces la brida.
- `planner_model()` devuelve los mapeos de xacro del robot y del semántico, y la
  huella del modelo, para el parámetro `barc_tool_model` de `move_group`
  (`MODEL_PARAM`). Los archivos de lanzamiento que lo llaman son
  `sim_moveit.launch.py` (`barc_gazebo`), `real_stack.launch.py` y
  `sim_move_group.launch.py` (`barc_link_manager`). El modelo de la herramienta
  va a xacro como copias nombradas por la huella, de modo que un archivo
  reescrito mientras corre un lanzamiento no puede mezclar dos herramientas.
  `motion_controller` compara la huella con la que se inició `move_group`
  contra la de la herramienta montada.
- Cuando la herramienta tiene un modelo 3D, `write_fitted(..., planner=(urdf, srdf))`
  escribe además `fitted_tool.urdf` y `fitted_tool.srdf` junto al YAML (la
  herramienta congelada para el planificador, y sus pares que nunca se
  revisan), y `model` contiene su huella (`tool_model.model_id`). Con
  `sim=(urdf, control, controllers)` escribe los tres archivos `fitted_tool.sim*`
  para el simulador.
- `sim_model()` devuelve los mapeos de xacro de esos archivos para el
  `arm.gazebo.xacro` de `barc_gazebo` y las juntas que maneja `tool_controller`;
  `sim_model_id()` es su huella. `set_gazebo_model()` y `gazebo_model()` anotan
  y leen con qué herramienta se generó el brazo en Gazebo, de modo que se
  vuelve a generar cuando no es la montada.
- `moveit_mappings()` devuelve los argumentos `tcp_xyz` y `tcp_rpy` del
  `arm.urdf.xacro` de `barc_moveit_config`. Nada fuera de las pruebas lo llama.

El mismo archivo es lo que significa que una herramienta esté en el brazo a
través de un reinicio: la herramienta sigue atornillada cuando se cierra BARC,
así que `tool_manager` sin `fitted_tool` monta la que está escrita aquí, y
`launch_barc.sh` monta `ar4_gripper` solo cuando el archivo no existe.

## base_correction

```python
from barc_utils.base_correction import read_correction, planner_mappings
```

La corrección de la base del brazo, leída de `base_correction.yaml` en la
carpeta de datos. Qué es y cómo escribir el archivo está en
[`../barc/base_correction.md`](../barc/base_correction.md).

- `read_correction()` devuelve la corrección en milímetros y la razón por la que
  se ignoró el archivo, o una razón vacía.
- `base_mappings(xyz)` devuelve los argumentos de xacro de `arm.urdf.xacro`,
  vacíos en cero.
- `planner_mappings(xyz)` devuelve lo mismo más `arm_urdf` para
  `barc_moveit_config`, vacíos en cero.
- `arm_description(xyz)` devuelve el texto del URDF para el
  `robot_state_publisher` del brazo real: el archivo plano en cero, si no el
  xacro expandido.
- `report(xyz, problem, path)` devuelve si es una advertencia y el texto en inglés para el registro de eventos, o
  nada cuando no hay nada que decir.
- `correction_path()` devuelve dónde está el archivo en la carpeta de datos.

## tool_model

```python
from barc_utils.tool_model import ToolModel, ModelError

m = ToolModel(path, arm_links)        # raises ModelError with the reason
m.planner_fragment("end_efector")     # frozen, for xacro
m.planner_srdf("end_efector")         # the pairs never to check
m.view_description("end_efector")     # with its joints, for RViz
m.transforms("end_efector", {"jaw_joint": 0.01})   # for TF
m.sim_fragment("end_efector")         # moving joints free, for Gazebo
```

Una ficha de herramienta puede nombrar un URDF: los links y juntas propios de la
herramienta, con raíz en la cara de la brida, y nada del brazo. `ToolModel` lo
revisa (un árbol con una raíz, tipos de junta, límites, mimics que se resuelven,
mallas que existen, ningún nombre de link o junta del brazo ni de BARC) y lo une
al brazo de tres maneras, que piden cosas distintas:

- **El planificador** recibe la herramienta congelada: toda junta móvil vuelta
  fija en su límite superior, que el URDF de una ficha escribe como abierto, de
  modo que un planificador que evita la pinza abierta evita también la cerrada.
  El SRDF desactiva las colisiones de los links de la herramienta entre sí y con
  la brida.
- **La vista** (RViz) recibe el URDF con sus juntas intactas en un tópico
  propio, y `tool_manager` publica las transformaciones de cada junta a partir
  de los valores de las salidas. Los modelos propios del brazo nunca se tocan.
- **El simulador** (Gazebo) recibe la herramienta con toda junta móvil libre, un
  mimic también, ya que Gazebo no sigue los mimics, más las juntas de
  `ros2_control` y el archivo de controladores. `tool_controller` maneja un
  esfuerzo a través de un PID cuyas ganancias calcula `sim_gains()` a partir de
  la masa o inercia que mueve la junta, de modo que el lazo es estable a la
  frecuencia del gestor de controladores (`SIM_CONTROL_PERIOD`, el `update_rate`
  de `barc_gazebo/config/controllers.yaml`; cámbialos juntos). Una mordaza que
  se cierra sobre una pieza la aprieta con una fuerza acotada en lugar de
  atravesarla.

Las mallas se escriben como rutas absolutas `file://`: las mallas de una
herramienta son archivos junto a su URDF, no en un paquete de ROS. El módulo no
lee ROS y no escribe archivos (`tool_manager` hace ambas cosas), así que sus
pruebas corren a pelo. Sigue siendo un solo archivo porque tiene una sola
responsabilidad, un URDF de herramienta interpretado y revisado una vez y unido
al brazo de tres maneras desde las mismas juntas interpretadas.

## Si vas a extenderlo

Algo pertenece aquí cuando **todos los nodos tienen que hacerlo de forma
idéntica para que el sistema funcione**: el juicio del watchdog es tan bueno
como la uniformidad de lo que vigila; el panel de eventos lee por igual las
líneas de todos los nodos; ambos extremos de un tópico de estado piden el mismo
perfil; los nodos nombran archivos dentro de un solo árbol y convierten los
mismos ángulos en la misma rotación.

Una comodidad compartida entre dos nodos no califica. Eso es una biblioteca, y
este paquete no lo es. Mantenlo lo bastante pequeño para que leerlo entero sea
rápido.
