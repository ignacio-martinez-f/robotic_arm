# arm_description

Shared, hardware-agnostic description of the 6-DOF arm (Usach prototype): the
URDF/xacro model, meshes, inertials and real joint limits. This is the **single
shared model** used by both the simulator (Gazebo) and the real arm
(`projects/arm_control`, encoder-driven RViz2 visualization). It carries **no
Gazebo or ros2_control** content — the Gazebo layer lives in
`projects/simulator/.../sim_gazebo`.

## Contents
- `urdf/arm.urdf.xacro` — the model: links (visual + collision meshes, inertials)
  and the 6 revolute joints with the real drivetrain limits.
- `urdf/arm_no_tool.urdf` — flat URDF generated from the xacro (e.g. for MATLAB
  `importrobot`). Regenerate with:
  `xacro urdf/arm.urdf.xacro > urdf/arm_no_tool.urdf`.
- `meshes/visual/` — STL meshes (mm, scaled 0.001 in the URDF), exported from the
  final CAD (`Ensamble_Simplificado_2`).
- `rviz/arm.rviz`, `launch/display.launch.py` — RViz visualization of the model.

## Frame convention
The model is built from the CAD export by **translation only**, so every mesh keeps
its exact place in the assembly:

- The `base_link` origin sits **on the J1 axis**, so `joint_1` is at XY = (0, 0).
  The CAD assembly origin is ~2.9 mm off that axis; that offset is absorbed into
  the `base_link` visual origin.
- **Every joint origin has Y = 0.** The exporter emits Y offsets on J2/J3/J5, but
  those run along each joint's own rotation axis and therefore carry no kinematic
  meaning.
- Joint axes follow the **project convention**. The exporter emits J3, J4 and J5
  inverted; using those would flip the meaning of the position limits.

## Joint limits (from arm_config.m)
`effort = motor_op_torque * reduction * efficiency`, `velocity = op_rpm / reduction`.

| Joint | reduction | effort [N·m] | velocity [rad/s] | position [rad] | position [°] |
|-------|-----------|--------------|------------------|----------------|--------------|
| joint_1 | 3     | 5.13  | 2.094 | ±3.141593 | ±180 |
| joint_2 | 20    | 28.58 | 2.094 | [-0.610865, 1.570796] | [-35, +90] |
| joint_3 | 20    | 13.40 | 2.094 | [-0.506145, 1.169371] | [-29, +67] |
| joint_4 | 26.85 | 6.44  | 2.106 | ±3.141593 | ±180 |
| joint_5 | 2     | 1.90  | 2.094 | ±2.007129 | ±115 |
| joint_6 | 1     | 0.49  | 2.094 | ±3.141593 | ±180 |

J3's upper limit is the mechanical travel allowed by the final CAD geometry
(previously 1.221730 rad / 70°).

## Inertials
Masses are the prototype ones (structure + drivetrain hardware, **16.947 kg**
total). Center of mass and inertia tensors come from the CAD (structure only),
each tensor scaled by the mass ratio. The CAD does not model the motors, so the
center of mass does not account for them.

| Link | mass [kg] |
|------|-----------|
| base_link | 5.1790 |
| shoulder | 3.8090 |
| upper_arm | 3.3260 |
| elbow | 1.5420 |
| forearm | 1.5790 |
| wrist | 1.4914 |
| end_efector | 0.0206 |

## Usage
RViz (model check, no physics):
```
ros2 launch arm_description display.launch.py
```
For the Gazebo digital twin see `sim_gazebo` in `projects/simulator`.
## Hasta dónde llega el brazo: resolución y paso mínimo

**Estimación temprana, no una medida.** No hay brazo físico que calibrar, así que
esto sale de la cadena de transmisión declarada en `arm_config.m` y de la
geometría del URDF. Sirve para no ofrecer en pantalla pasos que la máquina no
puede dar; **no** sirve para declarar una repetibilidad en el informe.

### De dónde salen los números

Reducción total = reductora × correa, de `arm_config.m`:

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| reductora | — | 20 | 20 | 26.85 | — | — |
| correa | 3 | — | — | — | 2 | — |
| **total** | **3** | **20** | **20** | **26.85** | **2** | **1** |

Motor de **1.8°/paso** (los cuatro modelos del BOM lo son) y **1/8 de
microstepping**. Ese 1/8 es una **suposición**: `arm_config.m` no lo declara
—es un ajuste del driver, no de la mecánica— y los DM542 llegan a 1/128. Con
otro valor, todo lo de abajo escala en proporción.

La palanca es la distancia perpendicular del TCP al eje de cada junta, medida
por cinemática directa en la postura de home.

### Resolución

| | reducción | paso de junta (1/8) | palanca | paso del TCP |
|---|---|---|---|---|
| J1 | 3 | 0.0750° | 344.1 mm | **0.450 mm** |
| J2 | 20 | 0.0112° | 400.0 mm | 0.079 mm |
| J3 | 20 | 0.0112° | 339.4 mm | 0.067 mm |
| J4 | 26.85 | 0.0084° | 0 mm | 0 mm |
| J5 | 2 | 0.1125° | 124.6 mm | 0.245 mm |
| J6 | 1 | **0.2250°** | 0 mm | 0 mm |

Peor caso, con todas las contribuciones en fase: **0.84 mm** a 1/8, **0.42 mm**
a 1/16.

### Lo que estos números dicen

**Manda J1, y no por donde uno miraría.** Tiene la reducción más baja de todas
—3:1 por correa, sin reductora— y a la vez la palanca más larga. Un micropaso
suyo mueve la punta 0.45 mm, cinco veces más que J2 y J3 juntas, que tienen la
misma palanca pero 20:1. Si algún día hay que afinar la resolución lineal, es
ahí donde se gana.

**J4 y J6 no mueven la punta, la orientan.** En home el TCP está *sobre* sus
ejes, así que su resolución no aparece en milímetros. La de J6 es la peor en
ángulo —0.225° por micropaso, sin reducción ninguna— y ésa sí se nota al pedir
una orientación.

**El paso lineal útil empieza en medio milímetro.** Por debajo se está pidiendo
un desplazamiento más fino que un micropaso de la muñeca; la cinemática inversa
lo resolverá, y el brazo no se moverá o se moverá otra cosa.

### Backlash

Sólo hay una holgura declarada que **no** se puede corregir:

- **J2 y J3**: 20′ (0.33°) de la reductora, pero el encoder está en la salida,
  así que el lazo la ve y la compensa.
- **J4**: 180′ = **3° del PG27, con el encoder en el eje del motor**. El lazo es
  ciego a ella. En home no mueve la punta —está sobre el eje— pero es un error
  de orientación de tres grados, y en otras posturas sí desplaza.
- **J1, J5, J6**: sin reductora. El juego de las correas **no está
  caracterizado** en `arm_config.m`, y J1 es justo la que manda en resolución:
  es el hueco más grande de esta estimación.

### Qué falta para convertir esto en un dato

1. Fijar el microstepping de los DM542 y anotarlo en `arm_config.m`.
2. Caracterizar el juego de las correas de J1 y J5.
3. Medir sobre el brazo montado: resolución, repetibilidad unidireccional y
   bidireccional. Son tres cosas distintas y esto sólo estima la primera.
