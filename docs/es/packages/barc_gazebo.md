> English version: [../../en/packages/barc_gazebo.md](../../en/packages/barc_gazebo.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_gazebo

La capa de simulador del brazo: Gazebo Harmonic con `gz_ros2_control`. Gazebo
aporta la física que usan los estudios dinámicos y ocupa el lugar del brazo
real: la misma acción `FollowJointTrajectory` y los mismos `/joint_states` que
`barc_arm_control` sirve en los puertos reales los sirven aquí
`joint_trajectory_controller` y `joint_state_broadcaster`. El paquete es
exclusivo del simulador. El brazo real reutiliza el modelo compartido
`barc_description` con su firmware y `arm_control`, y no tiene motor de física.

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_gazebo/`. Contiene
solo datos y archivos de lanzamiento; el único módulo Python,
`launch/sim_arm.py`, lo importan dos archivos de lanzamiento.

## Archivos

| Archivo | Qué es |
|------|------------|
| [`urdf/arm.gazebo.xacro`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/arm.gazebo.xacro) | El ensamble de simulación: incluye el modelo compartido de `barc_description`, la herramienta montada, la capa `ros2_control`, y pinta el brazo de naranja solo para el simulador. |
| [`urdf/arm.ros2_control.xacro`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/arm.ros2_control.xacro) | El sistema `ros2_control` (`GazeboSimSystem`), el ancla fija `world`, y el plugin `gz_ros2_control` con su remapeo a `/sim_description/robot_description`. |
| [`urdf/no_tool.urdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/no_tool.urdf) | El sustituto vacío que se incluye cuando la herramienta montada no tiene modelo. |
| [`config/controllers.yaml`](../../../projects/barc/ros2_ws/src/barc_gazebo/config/controllers.yaml) | `controller_manager` a 200 Hz, `joint_state_broadcaster` y `arm_controller` (`JointTrajectoryController`). |
| [`config/gui.config`](../../../projects/barc/ros2_ws/src/barc_gazebo/config/gui.config) | La disposición de la ventana de Gazebo: la de fábrica, con la luz ambiental de la vista 3D en 0.15. |
| [`worlds/arm_world.sdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/worlds/arm_world.sdf) | El mundo predeterminado: la física y los plugins del `empty.sdf` de fábrica, iluminación bajo nuestro control, un paso de 4 ms. |
| [`worlds/cube_stacking.sdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/worlds/cube_stacking.sdf) | El ejemplo de pick-and-place: `arm_world.sdf` más tres cubos y un cuadrado, con un paso de 2 ms. |
| [`models/red_cube/`](../../../projects/barc/ros2_ws/src/barc_gazebo/models/red_cube/) | Un objeto que un mundo incluye como `model://red_cube` (100 mm, 0.2 kg). |
| [`launch/gazebo.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/gazebo.launch.py) | Gazebo, `robot_state_publisher`, el puente de `/clock`, el brazo y sus controladores. Nada más. |
| [`launch/sim_moveit.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_moveit.launch.py) | Lo anterior más `move_group` de MoveIt y, opcionalmente, RViz. `sim_stack.sh` inicia este cuando `link_manager` abre el puerto SIM. |
| [`launch/sim_respawn.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_respawn.launch.py) | Genera el brazo de nuevo tras un cambio de herramienta, conservando el mundo. |
| [`launch/sim_arm.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_arm.py) | Compartido por los dos anteriores: `sim_description`, la generación, los spawners de controladores en orden, y `read_joints`. No es un archivo de lanzamiento. |
| [`test/test_respawn_posture.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/test/test_respawn_posture.py) | Prueba que las juntas del brazo viejo pasan al modelo del nuevo. |

## Ejecutar

Simulador completo, física y planificación juntas:

```
ros2 launch barc_gazebo sim_moveit.launch.py                       # Gazebo window + RViz
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1"                                          # headless
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" world:=my_world.sdf                      # another world
```

El mundo es su propio argumento, `world` (por defecto `arm_world.sdf`), que
`gazebo.launch.py` agrega después de `gz_args`; `gz_args` no lo nombra. Un
nombre solo se busca en `worlds/` de este paquete y luego en
`~/.local/share/barc/worlds/`, los mundos propios del operador, fuera de git,
que el archivo de lanzamiento crea si falta. Sin ventana es la forma habitual:
`sim_stack.sh up` ejecuta la segunda forma salvo que se le dé `--window`, y la
escena se puede abrir después con `projects/barc/scripts/gazebo_gui.sh`, un
cliente cuyo cierre no detiene la simulación.

El reloj simulado parte en `initial_sim_time` segundos (por defecto `0`, el
inicio propio de Gazebo). `gazebo.launch.py` lo agrega a `gz_args` como
`--initial-sim-time`, y `sim_moveit.launch.py` lo pasa hacia abajo como `world`.
`sim_stack.sh up` pasa la hora de pared de ese momento (`date +%s`), de modo que
cada Gazebo estampa más tarde que el anterior. Los nodos que sobreviven al
puerto (la GUI, `mode_manager`) conservan buffers de tf entre conexiones; un
reloj que reiniciara desde cero estamparía cada transformación nueva como más
antigua que la última que tenían, y tf2 las descartaría.

```
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" initial_sim_time:=$(date +%s)            # as sim_stack.sh
```

Gazebo solo, sin MoveIt:

```
ros2 launch barc_gazebo gazebo.launch.py                           # Gazebo window
ros2 launch barc_gazebo gazebo.launch.py gz_rviz:=true             # + RViz
ros2 launch barc_gazebo gazebo.launch.py gz_args:="-s -r -v1"      # headless
```

### Comandar una postura, sin nada sobre Gazebo

```
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
'{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6],
  points: [{positions: [0.8,0.5,0.6,0.0,0.7,0.0], time_from_start: {sec: 3}}]}'
```

Esto entrega una trayectoria directo al `JointTrajectoryController`: el camino
más corto para saber si el modelo, los controladores y la física están vivos.
Úsalo solo mientras nada más comande el brazo. Con la capa de aplicación arriba
(`launch_barc.sh`), `motion_controller` es el único que tiene un cliente de
`FollowJointTrajectory` y `mode_manager` decide si se permite el movimiento;
esta publicación pasa por fuera de ambos, así que el brazo se mueve con el
sistema en IDLE y con el paro de emergencia enganchado. Nada en este paquete
sabe del paro (`grep -rni estop urdf/ launch/ config/ worlds/` no devuelve nada),
ya que la seguridad vive en la capa superior. Con todo el sistema arriba, la
entrada es `input_router`; las llamadas a servicios están en
[`projects/barc/README.md`](../../../projects/barc/README.md) y el razonamiento
detrás de la puerta en [`architecture.md`](../barc/architecture.md).

## El argumento de RViz es `gz_rviz`, y no es un error de tipeo

`sim_moveit.launch.py` declara un argumento llamado `rviz` e incluye
`gazebo.launch.py`. Un archivo de lanzamiento incluido hereda las configuraciones
de lanzamiento del padre, así que si el argumento del hijo también se llamara
`rviz`, pedir RViz al padre llegaría también al hijo y abriría una segunda
ventana idéntica. El del hijo se llama por eso `gz_rviz`.

`ros2 launch` acepta un argumento que ningún archivo de lanzamiento declara: no
avisa, lo ignora y sale con 0. Así que `gazebo.launch.py rviz:=true` inicia
Gazebo sin RViz y reporta éxito. `--show-args` lista lo que un archivo de
lanzamiento realmente acepta:

```
ros2 launch barc_gazebo gazebo.launch.py --show-args
```

`gz_rviz` aparece también en `sim_moveit.launch.py --show-args`, porque launch
introspecciona el include, y pasarlo ahí sigue abriendo una segunda ventana. El
nombre distinto elimina el accidente, no la posibilidad.

## La herramienta montada está en el simulador

Gazebo recibe el brazo con la herramienta montada cuando la herramienta tiene un
modelo 3D (el `model` de su ficha). `tool_manager` escribe la herramienta para
el simulador junto a `fitted_tool.yaml` (`fitted_tool.sim.urdf`,
`.sim_control.urdf`, `.sim_controllers.yaml`; `barc_utils.fitted`), y los
archivos de lanzamiento lo leen cuando se abre el puerto (`sim_model()`,
llamado desde `sim_arm.arm_actions`).

- **Dos copias del modelo.** `robot_state_publisher` guarda el brazo desnudo en
  `/robot_description`, que es lo que lee el resto del sistema; la herramienta
  la dibuja en RViz `tool_manager`, como con el brazo real. La copia de Gazebo,
  con la herramienta, la guarda un nodo propio, `sim_description`, en
  `/sim_description/robot_description`. La generación lee de ahí, y también el
  gestor de controladores (un remapeo en `arm.ros2_control.xacro`).
- **Las juntas de la herramienta se manejan como un servo.** Cada una toma un
  esfuerzo a través de un PID: `tool_controller`, un `JointTrajectoryController`
  con ganancias. Empuja hacia donde se le envía, tan fuerte como el límite de
  esfuerzo de la junta en el URDF y no más, de modo que una mordaza se detiene
  sobre una pieza y la aprieta. (No se usa un comando de posición:
  `gz_ros2_control` lo convierte en un comando de velocidad, y las mordazas se
  quedan donde están.)
- **Las ganancias salen de lo que mueve la junta** (`ToolModel.sim_gains` en
  `barc_utils/tool_model.py`). El controlador escribe un esfuerzo una vez por
  periodo (`SIM_CONTROL_PERIOD`, 5 ms, que coincide con `update_rate` 200 en
  `config/controllers.yaml`) y Gazebo lo mantiene hasta el siguiente, así que el
  lazo es estable solo bien por debajo de esa frecuencia. Las ganancias ponen su
  frecuencia natural en `SIM_OMEGA_T / SIM_CONTROL_PERIOD` = 100 rad/s,
  críticamente amortiguada (`SIM_ZETA` 1): `p = m w^2`, `d = 2 m w`, con `m` la
  masa (prismática) o la inercia respecto del eje (de revolución) del hijo de la
  junta y de todo lo que cuelga de él, según el `<inertial>` del URDF. Los links
  móviles necesitan sus masas. Una junta y sus mimics comparten las ganancias de
  la más liviana de ellos, de modo que dos mordazas aprietan igual y sostienen
  una pieza centrada; la más liviana, porque el amortiguamiento se queda sin
  margen primero y las ganancias de la mordaza más pesada pondrían a la más
  liviana cerca de ese límite. Una ganancia fija muy por encima de esto, como p
  2000 y d 10 en una mordaza de 12.7 g, pone el lazo en 400 rad/s, dos radianes
  por periodo, y las mordazas vibran.
- **La integral es el apriete.** Un lazo tan lento es un resorte blando: `p`
  sola empuja con `p` veces lo que le falta a la mordaza para llegar adonde se
  la envió, y los cubos se escapan. Así que el PID tiene una integral,
  `SIM_I_SLOWER` (5) veces más lenta que el lazo: mientras una pieza retiene una
  mordaza empuja más fuerte, como lo hace un servo, hasta `SIM_SQUEEZE` (2 N para
  una junta prismática, 0.1 N m para una de revolución) o el límite de esfuerzo
  de la junta si es menor. El tope es `i_clamp_max`/`i_clamp_min` con
  `antiwindup_strategy: legacy`, que acota el propio término integral, en
  unidades de esfuerzo. Una mordaza que se mueve libremente sigue de cerca su
  punto, así que la integral apenas se acumula ahí.
- **Nunca se envía sobre un límite.** `tool_manager` envía cada junta
  `SIM_LIMIT_MARGIN` (1 %) de su recorrido dentro de sus límites
  (`ToolModel.sim_target`). Enviada exactamente sobre el tope, una mordaza que se
  atrasó en un movimiento largo llega con su integral cargada y no puede
  descargarla, ya que su objetivo es el propio tope; empuja contra el tope para
  siempre, y en la física eso hizo que la muñeca (joint_6) oscilara unos 50
  grados a cada lado cada dos segundos con la pinza abierta (medido el
  2026-11-26).
- Cambiar `update_rate` significa cambiar `SIM_CONTROL_PERIOD` con él.
- **Una acción termina cuando las mordazas están en reposo** en Gazebo, llegadas
  o detenidas sobre una pieza, y no solo tras el tiempo que da la velocidad de
  la ficha: siguen a través del PID un poco atrás, y una rutina que siguiera
  adelante levantaría antes del agarre.
- **El camino es el del brazo real.** `motion_controller` decide cuándo,
  `tool_manager` qué: convierte los valores de las salidas (a la velocidad de la
  ficha) en posiciones de junta mediante el `joint` de las salidas y las envía a
  `/tool_controller/joint_trajectory`, mimics incluidos (Gazebo no sigue los
  mimics). Adónde llegan las juntas vuelve por
  `/tool_state_broadcaster/joint_states`, y eso es lo que dibuja la vista 3D.
- **`/joint_states` sigue siendo las seis juntas del brazo**:
  `joint_state_broadcaster` las lista en `config/controllers.yaml`. Los nodos que
  lo leen (la lista de juntas de la GUI, `arm_control`) esperan el brazo y nada
  más.
- **Cambiar de herramienta con el simulador abierto genera el brazo de nuevo.**
  Gazebo registra con qué herramienta se generó el brazo (`fitted.gazebo_model`).
  Cuando la herramienta cambia y el planificador se relanza (TOOL_CHANGE),
  `link_manager` compara eso con la herramienta montada
  (`stack_sim.body_differs`) y, si difieren, detiene `sim_description` y ejecuta
  `sim_respawn.launch.py`: el brazo viejo sale del mundo (su gestor de
  controladores y todo controlador con él, el de la herramienta vieja incluido)
  y se genera uno nuevo con la herramienta montada y sus controladores
  (`sim_arm.py`, compartido con `gazebo.launch.py`). El mundo se conserva. El
  brazo vuelve donde estaba, como el brazo real no se mueve cuando se cambia su
  herramienta: `sim_arm.read_joints` toma las juntas del brazo viejo de
  `/joint_states` antes de que se retire, y el nuevo parte con ellas
  (`initial_value` de cada junta, el argumento de xacro `initial_joints`). Si no
  se puede leer ninguna, parte en sus ceros y lo dice en
  `/tmp/arm_link_manager.log`. Un brazo en sus ceros tiene la muñeca recta, que
  es singular, y BARC igual lo tomaría por armado y con HOME hecho, de modo que
  el siguiente jog cartesiano no encontraría IK (-31). TOOL_CHANGE se mantiene
  hasta que se vuelven a oír las juntas del brazo nuevo (`LinkState.reloading`).
  Un Gazebo abierto con archivos más viejos que la herramienta montada (el
  primer arranque tras un cambio) se corrige de la misma manera.

## El mundo de cubos: un ejemplo de pick-and-place

`worlds/cube_stacking.sdf` es `arm_world.sdf` más tres cubos de 20 mm (rojo,
verde, azul) en fila en y -0.15 (x 0.25, 0.30, 0.35) y un cuadrado gris en
(0.30, 0.12) donde va la pila; base_link, metros. Las rutinas
`config/examples/routines/stack_cubes.yaml` y `unstack_cubes.yaml` los apilan
con `ar4_gripper` (pinza apuntando hacia abajo, `grip` 20 mm sobre un cubo de
20 mm) y los devuelven. Abre el simulador con él desde la lista de mundos del
puerto (`link_manager` copia los mundos incluidos a la carpeta de datos), o con
`barc_headless.sh sim cube_stacking.sdf`.

- **Dos maneras de volver al inicio.** La rutina que los desapila, o
  **Utilidades → Reponer el mundo** (el `reset_world` de la puerta), que funciona
  con cualquier mundo (ver más abajo). Se rechaza mientras el brazo se mueve.
- **El paso de la física es de 2 ms aquí**, no los 4 ms de `arm_world.sdf`: una
  pinza que se cierra sobre una pieza lo necesita, y un paso más grueso deja que
  un cubo agarrado se resbale. Los cubos son de 10 g con fricción 1.5, como una
  cara impresa contra las almohadillas impresas de la pinza.
- **Las rutinas empiezan y terminan en `ready`**, una postura en juntas con la
  muñeca doblada. La IK de cada punto parte de la del anterior, y desde la
  muñeca recta de la postura cero "pinza hacia abajo" puede salir con la muñeca
  girada media vuelta, joint_4 al final de su recorrido.
- **Para el brazo real**, los cubos tienen que estar en los mismos lugares desde
  la base del brazo: una placa con los cuadrados marcados, medida una vez contra
  él.

## Rendimiento

Medido el 2026-11-26. Gazebo sin ventana con el mundo de cubos, `ar4_gripper`
montada, sin GUI ni mando (`barc_headless.sh sim cube_stacking.sdf`), en el
portátil de 8 hilos en que se desarrolla BARC. El factor de tiempo real de
Gazebo se leyó de `/world/cube_stacking/stats`, las mordazas de
`/tool_state_broadcaster/joint_states`, la CPU con `top` durante 10 s (% de un
núcleo). `stack_cubes` corrió cinco veces en una sesión con `reset_world` entre
ellas; una pila cuenta como buena cuando cada cubo está a menos de 10 mm de su
lugar y a su altura.

| Medida | Valor |
|---|---|
| Mordazas a medio recorrido, nada entre ellas | quietas, 0 mm/s |
| Mordazas sosteniendo un cubo | 0.6-1.7 mm/s rms |
| Factor de tiempo real al agarrar (promedio, peor) | 0.99, 0.59 |
| Factor de tiempo real en `stack_cubes`, cinco corridas | 0.996-0.998 |
| Pilas buenas | 5 de 5, a menos de 0.3 mm |
| Duración de `stack_cubes` | unos 50 s |
| CPU en reposo: `gz sim`, `motion_controller`, `tool_manager` | 79, 95, 87 % |

En qué se apoyan estas cifras, como razones de diseño:

- Las ganancias salen de las masas con una integral para el apriete (ver la
  herramienta montada arriba). Ambas mordazas toman las ganancias de la más
  liviana: las de la más pesada ponían a la mordaza liviana cerca de su límite
  de amortiguamiento y vibraba.
- Las mordazas son cajas de colisión, no sus mallas. Agarrar con una malla
  contra un cubo cuesta factor de tiempo real al simulador; una caja no.
- El paso de 2 ms es necesario. Con 4 ms un cubo se escapó de la pinza. El
  detector de colisiones `bullet` de DART fue peor (factor de tiempo real bajó a
  0.09).

En reposo, sin nada en movimiento, `gz sim` toma cerca del 80 % de un núcleo y
los dos nodos con tiempo simulado 95 y 87 %, porque el paso de 2 ms pone
`/clock` a 500 Hz ([`architecture.md`](../barc/architecture.md), "The two
clocks"). Las caídas del factor de tiempo real (0.5-0.7 por un momento) vienen
con toda la máquina ocupada y aparecen también sin nada agarrado. Lo que esto
cuesta, y lo que queda por estudiar, está en [`not_done.md`](../barc/not_done.md).

## Reponer cualquier mundo (`reset_world`)

El mundo que está abierto vuelve a ser lo que dice su archivo, con el simulador
corriendo (`link_manager`, `barc_link_manager/world_file.py` y `stack_sim.py`):

1. Se le pregunta a Gazebo qué modelos tiene.
2. Se quita cada uno salvo el brazo y los modelos estáticos del archivo: los
   objetos sueltos del archivo, y todo lo que se agregó mientras corría, a mano
   o desde la ventana de Gazebo (el registro de eventos nombra esos).
3. Los objetos del archivo se crean de nuevo donde el archivo los pone, en una
   sola llamada. Los estáticos que siguen ahí solo se devuelven a su lugar.

Se quitan y se crean, no se mueven: `set_pose` deja a un modelo con la
velocidad que tenía, y uno nuevo parte en reposo. También trae de vuelta un
objeto borrado a mano.

El archivo se lee como lo lee Gazebo:

- Los `<model>` escritos en el mundo, modelos anidados incluidos (vienen con el
  modelo que los contiene), y los `<include>`: `model://NAME`, una ruta relativa
  a la carpeta del mundo, una carpeta de modelo (`model.config`, si no
  `model.sdf`), o una URL de Fuel.
- La pose de un include, si no la pose en el propio archivo del modelo. Poses
  `relative_to` un `<frame>` (cuya propia pose es relativa a `attached_to`) o a
  otro modelo de nivel superior; `degrees="true"`; `rotation_format="quat_xyzw"`.
- No se sigue: una pose relativa a un marco dentro de un modelo (`table::top`);
  ese objeto se reporta y se deja como está. Tampoco `<placement_frame>`, ni los
  `<plugin>` propios de un include: el objeto se crea como lo tiene su archivo.

**Objetos para tus mundos** van en `~/.local/share/barc/models/NAME/`
(`model.sdf`, y opcionalmente `model.config`), junto a `worlds/`. Esa carpeta y
el `models/` de este paquete están ambos en `GZ_SIM_RESOURCE_PATH`, así que un
mundo incluye uno como

```xml
<include>
  <uri>model://red_cube</uri>
  <pose>0.50 -0.30 0.05 0 0 0</pose>
</include>
```

o como `../models/red_cube`. `red_cube` (100 mm, 0.2 kg) viene incluido aquí. Un
mundo con un include cuyo archivo no se encuentra aparece en gris en la lista
del puerto, con el include nombrado, y abrirlo se rechaza: Gazebo no carga un
mundo así (error 14, "Unable to find uri").

## Números que son decisiones, no valores por defecto

| Ajuste | Dónde | Por qué no es un valor por defecto |
|---------|-------|-------------------------|
| paso de física de 4 ms | `worlds/arm_world.sdf` | fija la frecuencia de `/clock`, que paga todo nodo con tiempo simulado |
| iluminación de la escena | `worlds/arm_world.sdf` | el ambiente brillante del mundo de fábrica le quita al brazo el 40 % de la saturación |
| color del brazo | `urdf/arm.gazebo.xacro` | Gazebo quiere RGB **lineal**; los mismos números escritos como sRGB salen crema |
| lazo de controlador a 200 Hz | `config/controllers.yaml` | el mismo argumento de CPU que el tamaño del paso |

Cada uno se argumenta donde vive, en el archivo que lo contiene. Cambiar
cualquiera de ellos es una decisión sobre cuánto de la máquina puede usar el
simulador, o sobre si el estudio sigue pareciéndose a aquel con el que se
comparó.

## Si el brazo aparece sin geometría

`gazebo.launch.py` fija `GZ_SIM_RESOURCE_PATH` al padre del directorio share de
`barc_description`, y esa es la única razón por la que Gazebo resuelve las URI
`package://` de mallas del modelo. Visual y colisión apuntan a los mismos
archivos STL, así que una rutina que se salta este archivo de lanzamiento,
generando en un `gz sim` iniciado a mano o en un mundo que incrusta el modelo,
obtiene un brazo sin ninguna geometría en lugar de uno degradado.

La misma variable lleva también los directorios `models/` y `worlds/` de este
paquete y sus gemelos en `~/.local/share/barc/` (la lista es
`barc_utils.paths.gz_resource_dirs`), que es la razón por la que un mundo incluye
`model://red_cube` y `world` puede ser un simple `arm_world.sdf` en lugar de una
ruta. Sin este archivo de lanzamiento el nombre de mundo simple tampoco se
resuelve. Una variable exportada antes de lanzar se conserva: el archivo de
lanzamiento agrega sus propias entradas en lugar de reemplazarla.
