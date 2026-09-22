# Transmisiones definitivas del manipulador (referencia única)

Fijadas el 2026-09-05 a partir del Capítulo 4.6 de la memoria (avance 04) y de
las piezas compradas en el BOM (cotización dePaquete.cl del 30/08/2026). Son las
relaciones **finales** del prototipo. Cualquier desarrollo posterior (firmware,
`joint_limits.yaml`, URDF, memoria de cálculo, estudios de MATLAB) debe partir
de esta tabla y no de valores anteriores.

**Convención (decisión de Nacho, 2026-09-05): las correas se declaran con su
relación NOMINAL 1,5**, el mismo número que usan el Capítulo 4.6 y el Anexo B,
para que todos los documentos y el estudio citen una sola cifra. La relación
exacta por dientes (44/30 = 1,467) difiere en un 2 a 3 % y no cambia ninguna
conclusión.

| Junta | Motor | Reductora | Poleas (motriz → conducida) | Relación correa | Reducción total | Notas |
|---|---|---|---|---|---|---|
| J1 (hombro, giro) | 23HS30-2804S (NEMA 23) | — | HTD 3M W10, 30T → 44T | **1,5** nominal (44/30 = 1,467) | **1,5** | correa 3M L633 W10 |
| J2 (brazo) | 24HS34-3008D (NEMA 24) | EG23-G20-D8, 20:1 | HTD 5M W25, 44T → 44T | 1 | **20** | correa 5M L395 W25 |
| J3 (codo) | 23HS22-2804D (NEMA 23) | EG23-G20-D8, 20:1 | HTD 5M W15, 32T → 32T | 1 | **20** | correa 5M L425 W15 |
| J4 (antebrazo, giro) | 17HS15-1684S-PG27 (NEMA 17) | PG27 integrada, exacta 26,85 | — | 1 | **26,85** | comercial "27:1"; encoder en el eje del motor |
| J5 (muñeca) | 23HS22-1504S (NEMA 23) | — | HTD 3M W10, 30T → 44T | **1,5** nominal (44/30 = 1,467) | **1,5** | correa 3M L420 W10 |
| J6 (herramienta, giro) | 17HS24-2104S (NEMA 17) | — | — | 1 | **1** | directo |

## Qué cambió y por qué importa

Hasta esta fecha `arm_config.m` (estudio de dimensionamiento en MATLAB) llevaba
**3:1 en J1 y 2:1 en J5**, intenciones de diseño que nunca llegaron al BOM.
Consecuencias de pasar a 1,5:

- **Torque disponible en la junta** (`opTorque × reducción × eficiencia`):
  J1 pasa de 5,13 a **2,57 N·m**; J5 de 1,90 a **1,43 N·m**. El resto no cambia
  (J2 28,58; J3 13,40; J4 6,44; J6 0,49).
- **Velocidad de junta**: se mantiene el criterio de 20 rpm en la junta, así que
  el punto de operación del motor de J1 y J5 pasa a 30 rpm (20 × 1,5).
- **Capacidad de carga y factores de seguridad** de la Sección 7.2 de la memoria
  (Figuras 7.10 a 7.12, Tabla 7.4) se calcularon con las relaciones antiguas y
  deben regenerarse con `arm_config.m` actualizado. Con 1,5, J5 sigue siendo la
  junta crítica: a 0,45 kg su factor de torque queda en 0,86 y la capacidad a
  50 mm de la brida en 0,33 kg (registro en `fase3_transmision_final_2026-09-05.log`).
  **Decisión (Nacho, 2026-09-05): la SWL declarada baja de 0,45 a 0,25 kg**,
  con FS de torque 1,12 y FS de carga 1,32 (`fase3_transmision_final_swl250_2026-09-05.log`).
  Capacidad absoluta: 0,47 kg sobre la brida, 0,33 kg a 50 mm, 0,32 kg a 55 mm.
  Alternativa descartada por ahora: polea conducida de J5 de 44T (con la motriz
  de 22T daría 2:1 y devolvería los 0,45 kg).
- **Resolución angular por micropaso** (motor de 1,8°, microstepping 1/8):
  J1 y J5 pasan de 0,075° y 0,1125° a **0,15°**; el paso mínimo del TCP en home
  sube a ~0,90 mm por J1 (palanca 344 mm) y ~0,33 mm por J5 (124,6 mm).
- **Pasos por vuelta de junta** (`200 × microsteps × reducción`), a 1/8:
  J1 2 400; J2 32 000; J3 32 000; J4 42 960; J5 2 400; J6 1 600. Con otro
  microstepping escalar en proporción. Estos son los valores que debe cargar el
  firmware del controlador (`gear_ratio` por junta).

## Dónde está reflejado

- `Simulaciones Matlab/matlab_en/arm_config.m` (fuente única del estudio) y su
  copia en `robotic_arm/docs/matlab_sizing/`.
- `Simulaciones Matlab/matlab_en/ROS2_URDF/arm_no_tool.urdf` y
  `robotic_arm/projects/barc/ros2_ws/src/arm_description/urdf/` (límites `effort` de J1 y J5).
- `robotic_arm/projects/barc/ros2_ws/src/arm_description/README.md` (tablas de reducción y resolución).
- Memoria: Capítulo 4.6 (Tablas 4.5, 4.6, 4.13, 4.14) y Anexo B (B.6, B.14,
  B.16, B.19). Pendiente del compañero: los torques de motor de M1 y M5 del
  Anexo B siguen calculados con 1/2 y 1/1,2, y las filas de velocidad de las
  Tablas 4.5 y 4.13 implican relación 2.

## Carga de trabajo segura (2026-09-09)

**Decisión (Nacho, 2026-09-09): se elimina la reserva de herramienta** de 76 g
a 15 mm de la brida que llevaba `arm_config.m` (`toolMass = 0`). La SWL
declarada pasa a ser la masa TOTAL admisible en la brida, carga más herramienta
futura, evaluada a 50 mm de la brida.

- **SWL declarada: 0,30 kg.** Con la transmisión definitiva (correa 1,5 en J1 y
  J5): factor de seguridad de torque 1,14 (junta crítica J5, 1,25 N·m requeridos
  frente a 1,43 N·m disponibles), factor de carga 1,30, capacidad absoluta
  0,389 kg a 50 mm y 0,556 kg en la brida.
- **Historial:** 0,45 kg con correa 2:1 en J5; 0,25 kg con reserva de
  herramienta de 76 g (FS de torque 1,12) entre el 2026-09-05 y el 2026-09-09.
- **Logs** (en `docs/matlab_sizing/logs/`): `fase2_sin_reserva_2026-09-09.log`,
  `fase3_sin_reserva_2026-09-09.log`, `fase2_swl300_2026-09-09.log` y
  `fase3_swl300_2026-09-09.log`.
