> English version: [../../en/packages/barc_moveit_config.md](../../en/packages/barc_moveit_config.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_moveit_config

La configuración de MoveIt del brazo: el grupo de planificación `arm`, la matriz
de colisiones, los límites de junta y cartesianos, el modelo del planificador
con el TCP de la herramienta, y el controlador al que van los planes. Fue
generada por el MoveIt Setup Assistant y corregida a mano. Las correcciones son
la razón de que exista esta página: regenerar el paquete con el Assistant las
revierte, y los síntomas son lentos y confusos. Lee esta página antes de volver
a ejecutar el Assistant.

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_moveit_config/`. No
tiene nodo. `move_group` lo inician `sim_moveit.launch.py` de `barc_gazebo` y
`sim_move_group.launch.py` y `real_stack.launch.py` de `barc_link_manager`, que
leen este paquete mediante `MoveItConfigsBuilder`.

## Archivos

| Archivo | Responsabilidad | Origen |
|------|----------------|--------|
| `config/arm.urdf.xacro` | El modelo del planificador: el brazo plano de `barc_description`, el enlace `tcp`, el modelo de la herramienta, la inclusión de ros2_control. | Editado a mano |
| `config/arm.srdf` | El grupo `arm` (cadena `base_link` a `tcp`), el estado `home`, 18 pares de colisión deshabilitados, la junta virtual, los pares de la herramienta. | Assistant, luego editado a mano |
| `config/joint_limits.yaml` | Límites de velocidad y aceleración por junta, factores de escalado por defecto. | Assistant, luego editado a mano |
| `config/pilz_cartesian_limits.yaml` | Límites cartesianos para LIN y CIRC de Pilz. | A mano |
| `config/arm.ros2_control.xacro`, `config/initial_positions.yaml` | El sistema ros2_control simulado que usa la demo de MoveIt. | Assistant |
| `config/moveit_controllers.yaml` | El gestor de controladores: `arm_controller`, `FollowJointTrajectory`, las seis juntas. | Assistant |
| `config/kinematics.yaml` | Solucionador KDL para el grupo `arm`. | Assistant |
| `config/moveit.rviz` | Vista MotionPlanning de RViz. | Assistant |
| `config/no_tool.urdf`, `config/no_tool.srdf` | Sustitutos vacíos del modelo y los pares de la herramienta. | A mano |
| `launch/*.launch.py`, `.setup_assistant` | Los archivos de lanzamiento y el archivo de estado del Assistant. | Assistant |
| `CMakeLists.txt`, `package.xml` | Compilación del paquete (ament_cmake). | |

## El perfil de aceleración no es el predeterminado del Assistant

`config/joint_limits.yaml` lleva las aceleraciones de diseño del brazo, no los
2.0 rad/s^2 planos que el Assistant escribe para cada junta:

| Junta | `max_acceleration` [rad/s^2] | Motivo |
|-------|------------------------------|--------|
| `joint_1` | 0.5 | La cintura oscila sobre su correa después de un movimiento. |
| `joint_2` | 0.35 | Con 1.0 sobrepasa un paso de 5 grados en 14-17 %, con 0.25 en 0-2 %; un empalme hacia un CIRC aún excede 0.3. |
| `joint_3` | 1.0 | El codo, frenado a propósito. |
| `joint_4` | 2.0 | |
| `joint_5` | 2.0 | |
| `joint_6` | 2.0 | |

Las velocidades son 2.0944 rad/s para toda junta salvo `joint_4` (2.1061
rad/s), los límites de `barc_description`. Los factores de escalado por defecto
son 0.1 tanto para velocidad como para aceleración; se aplican a una solicitud
que no nombra ninguno. `motion_controller` nombra los suyos, 0.2 (sus
parámetros `default_velocity_scaling` y `default_acceleration_scaling`).

Estos son límites de la máquina, de modo que a MoveIt se le dice lo que el
brazo puede hacer, no se ajusta. Subirlos no hace al brazo más rápido; hace que
MoveIt planifique movimientos que el brazo no puede realizar, y la falla cae en
la ejecución y no en la planificación.

`motion_controller` corre con escalado 0.2 por estos límites, no por cautela.
El empalme suma desaceleración encima del movimiento, y medido contra Gazebo
con 0.3 Pilz rechaza una rutina simple de tres puntos (`joint deceleration
limit of joint_5 violated`, 2.11 contra un límite de 2.0). Ese rechazo es la
forma más barata de ver que estos números sostienen la carga: cambia uno y
ejecuta una rutina empalmada.

### La tabla del firmware

El firmware del brazo guarda su propia tabla de aceleraciones, compilada en `projects/barc/firmware/central/config/arm_default.h`:
`ARM_JOINT_MAX_ACCEL` es `{ 2.0, 1.0, 1.0, 2.0, 2.25, 2.0 }`. El frenado de un
STOP de trayectoria es el 90 % de esa tabla y el frenado del paro de emergencia
es el 100 % de ella. Son valores por omisión compilados: la configuración
guardada de la placa (`arm_config.c`, `config_store.c`, fijada desde su consola)
los reemplaza sin recompilar. El encabezado dice que `joint_limits.yaml` se
mantiene en o por debajo de su tabla. Las cifras de arriba están por debajo de
ella para `joint_1`, `joint_2` y `joint_5` e iguales a ella para las otras tres.

### De dónde salen estos números

El estudio de dimensionamiento del brazo vive fuera del espacio de trabajo de
ROS, en el trabajo en MATLAB del proyecto (`arm_config.m`, en
`projects/matlab_sizing/model/` en la raíz del repositorio). Su `cfg.jointAccel`
es `[2.0 1.0 1.0 2.0 2.25 2.0]`, igual a la tabla del firmware. Las cifras de
`joint_limits.yaml` son menores para `joint_1`, `joint_2` y `joint_5`, por las
razones que da su propio comentario: la cintura oscila sobre su correa, el
hombro se pasa de largo y J5 guarda margen para el empalme. La placa es la
referencia: donde dos cifras no coinciden vale la de la placa, y el
planificador se mantiene en ella o por debajo. `joint_2` es la excepción: el
brazo trabaja con 0.35 rad/s^2, la cifra del planificador, y el límite guardado
en la placa para ella se fija en lo mismo. Para dar escala, el comentario de
`joint_limits.yaml` registra que el perfil plano del Assistant cuesta capacidad
de carga (0.500 kg contra 0.570 kg, medido sobre 100000 poses), con J5 como
limitante.

## Límites cartesianos para Pilz

`config/pilz_cartesian_limits.yaml` no es del Assistant. Pilz reparte la
aceleración de la punta entre las juntas y luego verifica los límites de cada
junta, de modo que un límite cartesiano demasiado alto se convierte en un
rechazo en una junta. El archivo contiene:

| Clave | Valor | Unidad | Motivo |
|-----|-------|------|--------|
| `max_trans_vel` | 1.0 | m/s | Por debajo de los 2.0944 rad/s de J2 por los 0.533 m de alcance (1.12 m/s). |
| `max_trans_acc` | 0.53 | m/s^2 | El 1.0 rad/s^2 de J2 por los 0.533 m de alcance, el peor caso. |
| `max_trans_dec` | -0.53 | m/s^2 | Frenar también es acelerar. |
| `max_rot_vel` | 1.57 | rad/s | El valor del Assistant. |

Este es un primer filtro, no la red de seguridad: Pilz luego verifica junta por
junta y rechaza lo que no encaja. En una curva también está la aceleración
centrípeta, que depende de la velocidad y el radio y no de estos números; un
arco mayor de 60 mm de radio midió a J3 frenando a -1.38 rad/s^2 contra un
límite de -1. El escalado de una solicitud no cambia el límite de
desaceleración. Nota que `joint_limits.yaml` mantiene a J2 en 0.35 rad/s^2, más
estricto que el 1.0 detrás de `max_trans_acc`, de modo que la verificación de
Pilz junta por junta rechaza antes que esta cota.

`sequence_move_group` planifica las rutinas como secuencias empalmadas, que es
lo que evita que el brazo se detenga en cada punto enseñado, y
`motion_controller` pide el pipeline `pilz_industrial_motion_planner`. El
último elemento de una secuencia debe tener radio de empalme cero, porque no hay
movimiento siguiente en el que empalmar y Pilz rechaza la secuencia de otro
modo. `motion_controller` lo fuerza; esta configuración no puede expresarlo.

## La matriz de colisiones fue verificada

`config/arm.srdf` deshabilita 18 pares. La matriz se verificó de forma
independiente contra el URDF en lugar de regenerarse: 20 000 poses aleatorias
dentro de los límites de junta dieron cero colisiones reales. Los tres pares que
el Assistant dejó habilitados, `base_link` contra `forearm`, `wrist` y
`end_efector`, son los tres que más se acercan sin tocarse. Una prueba ingenua
de contención de puntos sobre las mallas informa una tasa de colisión de 2.1 %
que es un artefacto, porque `base_link` y `shoulder` no son estancos; la
intersección triángulo-triángulo dio la respuesta real.

## La cadena termina en la herramienta, no en la brida

`config/arm.urdf.xacro` agrega un enlace `tcp`, fijo a la brida `end_efector`
mediante `tcp_joint`, cuyo origen viene de los argumentos de xacro `tcp_xyz` y
`tcp_rpy` (metros y radianes, ambos `0 0 0` por defecto: una brida desnuda). La
cadena del grupo `arm` en `arm.srdf` termina en `tcp`. Así, las metas, LIN y
CIRC de Pilz y la IK son todos para el punto de trabajo de la herramienta: una
línea recta es recta en la punta de la herramienta, no en la brida.

Los archivos de lanzamiento que inician `move_group` llenan los argumentos
desde `barc_utils.fitted.planner_model()`, que lee la herramienta que
`tool_manager` montó por última vez. El modelo se construye una vez, cuando
`move_group` arranca, de modo que un cambio de herramienta requiere relanzar
`move_group`; `link_manager` lo hace cuando `motion_controller` informa que el
TCP del planificador es distinto del de la herramienta.

El modelo 3D de la herramienta llega de la misma manera. `arm.urdf.xacro`
incluye el archivo nombrado por el argumento `tool_urdf`, y `arm.srdf` (también
leído a través de xacro) el nombrado por `tool_srdf`; por defecto ambos son los
vacíos `config/no_tool.urdf` y `config/no_tool.srdf`. Cuando la herramienta
montada tiene un modelo, `barc_utils.fitted.planner_model()` pasa la herramienta
congelada abierta y unida a `end_efector`, con sus pares que nunca se verifican
(sus enlaces entre sí y con `end_efector`). `move_group` recibe además el
parámetro `barc_tool_model`, la huella de lo que se le dio, que
`motion_controller` compara con la de la herramienta montada para relanzarlo
cuando solo difiere el modelo.

## Si regeneras el paquete

El Assistant sobrescribe todo lo de aquí. Después, restaura en este orden:

1. `joint_limits.yaml`: las aceleraciones de arriba, que el Assistant aplana a
   2.0.
2. `arm.srdf`: compara los pares deshabilitados con los verificados. Una matriz
   recién generada es una conjetura a partir de muestreo.
3. `pilz_cartesian_limits.yaml`: no es del Assistant; verifica que siga ahí.
4. El enlace `tcp`: los argumentos `tcp_xyz` y `tcp_rpy` y `tcp_joint` en
   `arm.urdf.xacro`, y `tip_link="tcp"` en la cadena del SRDF. Sin ellos el
   planificador trabaja hacia la brida mientras TF y la GUI trabajan hacia la
   herramienta.
5. La inclusión `tool_srdf` al inicio de `arm.srdf` y la inclusión `tool_urdf`
   en `arm.urdf.xacro`.

Luego ejecuta una rutina con empalme antes de creer nada de esto: el modo de
falla de equivocarse aquí es un plan que se ve bien y es rechazado en la
ejecución.
