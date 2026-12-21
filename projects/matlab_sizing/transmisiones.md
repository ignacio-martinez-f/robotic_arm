# Transmisiones definitivas del manipulador (referencia única)

Fijadas a partir del Capítulo 4.6 de la memoria (avance 04) y de las piezas
compradas en el BOM (cotización dePaquete.cl del 30/08/2026). Son las relaciones
**finales** del prototipo. Todo desarrollo (firmware, `joint_limits.yaml`, URDF,
memoria de cálculo, estudios de MATLAB) parte de esta tabla.

**Convención: las correas se declaran con su relación NOMINAL 1,5**, el mismo número que usan el Capítulo 4.6 y el Anexo B,
para que todos los documentos y el estudio citen una sola cifra. La relación
exacta por dientes (44/30 = 1,467) difiere en un 2 a 3 % y no cambia ninguna
conclusión.

| Junta | Motor | Reductora | Poleas (motriz → conducida) | Relación correa | Reducción total | Notas |
|---|---|---|---|---|---|---|
| J1 (hombro, giro) | 23HE30-2804S (NEMA 23) | — | HTD 3M W10, 30T → 44T | **1,5** nominal (44/30 = 1,467) | **1,5** | correa 3M L633 W10 |
| J2 (brazo) | 24HS34-3008D (NEMA 24) | EG23-G20-D8, 20:1 | HTD 5M W25, 44T → 44T | 1 | **20** | correa 5M L395 W25 |
| J3 (codo) | 23HS22-2804D (NEMA 23) | EG23-G20-D8, 20:1 | HTD 5M W15, 32T → 32T | 1 | **20** | correa 5M L425 W15 |
| J4 (antebrazo, giro) | 17HS15-1684S-PG27 (NEMA 17) | PG27 integrada, exacta 26,85 | — | 1 | **26,85** | comercial "27:1"; encoder en el eje del motor |
| J5 (muñeca) | 23HS22-1504S (NEMA 23) | — | HTD 3M W10, 30T → 44T | **1,5** nominal (44/30 = 1,467) | **1,5** | correa 3M L420 W10 |
| J6 (herramienta, giro) | 17HS24-2104S (NEMA 17) | — | — | 1 | **1** | directo |

## Modelo de J1 y punto de operación

El motor de J1 es el **23HE30-2804S** (placa del motor), el mismo modelo que
declara `model/arm_config.m`. Su punto de operación en `arm_config.m` es
1,80 N·m a 30 rpm de motor. En el banco de pruebas, con el DM542 a 2,69 A RMS y
36 V, cumplió el perfil de diseño (30 rpm, 28,6 rpm/s de motor) y llegó al 195 %
de ese perfil sin perder pasos. El ensayo fue sin carga: confirma la velocidad y
la aceleración del punto de operación, pero no mide su torque.

## Consecuencias de la reducción 1,5

- **Torque disponible en la junta** (`opTorque × reducción × eficiencia`):
  J1 **2,57 N·m**; J2 28,58; J3 13,40; J4 6,44; J5 **1,43**; J6 0,49.
- **Velocidad de junta**: el criterio es 20 rpm en la junta, así que el punto de
  operación del motor de J1 y J5 es 30 rpm (20 × 1,5).
- **Resolución angular por micropaso** (motor de 1,8°, microstepping 1/8):
  J1 y J5 **0,15°**; el paso mínimo del TCP en home es ~0,90 mm por J1 (palanca
  344 mm) y ~0,33 mm por J5 (124,6 mm).
- **Pasos por vuelta de junta** (`200 × microsteps × reducción`), a 1/8:
  J1 2 400; J2 32 000; J3 32 000; J4 42 960; J5 2 400; J6 1 600. Con otro
  microstepping escalar en proporción. Estos son los valores que debe cargar el
  firmware del controlador (`gear_ratio` por junta).
- **J5 es la junta crítica**: su torque disponible fija la capacidad de carga
  (ver "Carga de trabajo segura"). Una polea conducida de 44T con motriz de 22T
  daría 2:1 en J5 y más capacidad, a costa de una polea y una correa nuevas.

## Dónde está reflejado

- `projects/matlab_sizing/model/arm_config.m` (fuente única del estudio) y
  `projects/matlab_sizing/model/ROS2_URDF/arm_no_tool.urdf`.
- `projects/barc/ros2_ws/src/barc_description/urdf/arm.urdf.xacro` (límites
  `effort` y `velocity` por junta, derivados de la transmisión).
- Memoria: Capítulo 4.6 (Tablas 4.5, 4.6, 4.13, 4.14) y Anexo B (B.6, B.14,
  B.16, B.19).

## Carga de trabajo segura

La carga de trabajo segura (SWL) declarada es **0,30 kg**: la masa TOTAL
admisible en la brida, carga más herramienta futura, evaluada a 50 mm de la
brida. No hay reserva de herramienta (`toolMass = 0` en `model/arm_config.m`).

Con la transmisión definitiva (correa 1,5 en J1 y J5), a la SWL de 0,30 kg:

- Junta crítica: **J5**, con 1,25 N·m requeridos frente a 1,43 N·m disponibles.
- Factor de seguridad de torque **1,14** y factor de carga **1,30**.
- Capacidad absoluta: **0,389 kg** a 50 mm de la brida y 0,556 kg en la brida
  (el valor en la brida es el comentario de `swl` en `arm_config.m`).

El factor de torque se calcula donde vive la física y el de carga es su
equivalente en el lenguaje de la SWL; no son el mismo número y el de carga es
siempre más optimista (relación en el registro de la Fase 3).

Registros en [`logs/`](logs/), con la corrida de la Fase 2 y la de la Fase 3 de
cada caso:

- `fase2_swl300_2026-09-09.log` y `fase3_swl300_2026-09-09.log`: SWL 0,30 kg,
  herramienta 0 g. Son los registros de la SWL declarada.
- `fase2_sin_reserva_2026-09-09.log` y `fase3_sin_reserva_2026-09-09.log`:
  herramienta 0 g con SWL 0,25 kg (FS de torque 1,24).
- `fase2_transmision_final_swl250_2026-09-05.log` y
  `fase3_transmision_final_swl250_2026-09-05.log`: herramienta de 76 g a 15 mm,
  SWL 0,25 kg (FS de torque 1,12, FS de carga 1,32, capacidad 0,329 kg a 50 mm).
- `fase3_transmision_final_2026-09-05.log`: herramienta de 76 g, SWL 0,45 kg;
  a esa carga el FS de torque es 0,86 y la capacidad a 50 mm es 0,329 kg.
