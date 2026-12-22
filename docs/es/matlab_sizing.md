> English version: [../en/matlab_sizing.md](../en/matlab_sizing.md)
> Ambos archivos tienen la misma estructura; cambiarlos juntos.

# Estudio de dimensionamiento en MATLAB

El estudio de [projects/matlab_sizing](../../projects/matlab_sizing/) dimensionó
los motores, las reductoras y las correas del brazo de 6 GDL y declaró su carga
de trabajo segura (SWL): 0,30 kg, masa total que cuelga de la brida, evaluada a
50 mm de ella. Esta página es el manual; cómo correr cada versión está en
[README.es.md](../../projects/matlab_sizing/README.es.md).

## Las tres fases

**Fase 1, espacio de trabajo** (`fase1_espacio_trabajo.m`, `phase1_workspace.m`).
Muestrea configuraciones articulares al azar dentro de los límites (Monte Carlo,
semilla `cfg.study.rngSeed`) y calcula la nube de alcance, el volumen del espacio
de trabajo y el alcance máximo. Por pose evalúa seis medidas de destreza
(Yoshikawa combinada, lineal y angular, inverso del número de condición, valor
singular mínimo, Asada), un corte radial R-Z por medida y el volumen
operacional: la parte del espacio donde el TCP puede moverse a `cfg.study.v_task`
en la peor dirección. Entradas: `arm_config.m`, el URDF, el número de muestras
`N`. Salidas: la nube de poses `.mat` (su `qall` es la entrada de las fases
siguientes) y un resumen de texto con estadísticas por medida. Los resultados en
español se discuten en [informe_fase1.md](../../projects/matlab_sizing/informe_fase1.md).

**Fase 2, dinámica** (`fase2_dinamica_perfiles.m`, `phase2_dynamics.m`). Arma una
trayectoria de prueba cuya duración respeta a la vez el límite de velocidad y el
perfil de aceleración de diseño (`common/traj_time.m`), calcula el torque de cada
junta a lo largo de ella con dinámica inversa completa (la carga se agrega como
cuerpos rígidos con `common/attach_payload.m`) y lo compara con la envolvente de
peor caso sobre la nube de la Fase 1: la banda de dimensionamiento. También
compara perfiles trapezoidal y en S. Entradas: `arm_config.m` (transmisión, perfil
de aceleración, herramienta, SWL), la nube de la Fase 1 a través de
`common/dynamics_cache.m`, el URDF. Salidas: tablas en consola, figuras y un GIF
animado de la trayectoria.

**Fase 3, selección de componentes** (`fase3_seleccion_componentes.m`,
`phase3_component_selection.m`). Calcula la carga que el brazo puede llevar, el
factor de seguridad de la junta crítica (J5), lo que compra cada perfil de
aceleración en carga, voladizo y tiempo de ciclo, el presupuesto de voladizo, la
envolvente de operación por junta, la verificación de servicio de las cajas y el
límite de corriente que protege cada reductora, el error del TCP por juego
mecánico y la sensibilidad a la región de operación. Usa la matriz de masa
completa en la peor pose con todas las juntas acelerando en contra, una cota
conservadora (`common/torque_worst.m`). Entradas: las de la Fase 2 más los
barridos y perfiles de `cfg.study`. Salida: tablas y figuras en la sesión.

## Estudios laterales

`studies/` contiene scripts en español que forman parte de la memoria.
`estudio_bandas_uso_combinada` y `estudio_bandas_uso_lineal` clasifican el corte
R-Z en cinco bandas de uso por quintiles, con el Jacobiano combinado y el lineal.
`estudio_j2_90` compara el espacio de trabajo con J2 limitada a 45 grados y a 90
grados sin tocar el URDF. `estudio_trayectorias_referencia` calcula un peor caso
dinámico por junta y un círculo en el espacio como trayectorias de referencia para
la Fase 2. `estudio_j5_accel` valora subir la aceleración de J5 de 2,00 a 2,25
rad/s^2. Cada uno guarda un `.mat` en `studies/`; los dos últimos leen la nube de
la Fase 1 en español.

## El modelo y la única configuración

`model/build_robot.m` importa `model/ROS2_URDF/arm_no_tool.urdf` (masas e inercias
de los eslabones, sin herramienta) como `rigidBodyTree`; las mallas vienen del
paquete `barc_description` de BARC y solo se dibujan. La herramienta se declara en
`arm_config.m` como masa puntual a una distancia de la brida
(`common/load_terms.m`).

`model/arm_config.m` es la fuente única de los números: motores, reductoras y
correas, eficiencias, inercias de rotor, perfil de aceleración de diseño,
herramienta, SWL y `cfg.study` con todos los parámetros de estudio. Las masas e
inercias de los eslabones viven en el URDF, no ahí.

## Las dos versiones

La versión en inglés (`en/`) y la versión en español (`es/`) corren sobre la misma
configuración. Difieren solo en el número de muestras `N` de la Fase 1 (3000 para
una demostración rápida, 100000 para la corrida que usa la memoria) y en la
presentación: las figuras en inglés llevan título y las en español no, porque las
leyendas van en LaTeX. Cualquier otro cambio se hace en ambas. Los helpers de
`common/` son compartidos y están en inglés. `mlx/` contiene las fases en español
como Live Scripts, una copia aparte que no lee `cfg.study`; los `.m` son la
referencia.

## Cómo alimentan los resultados a BARC

Los límites de `arm_config.m` se copian a mano en
`projects/barc/ros2_ws/src/barc_description/urdf/arm.urdf.xacro` (esfuerzo y
velocidad por junta, a partir del punto de operación del motor, la reducción y la
eficiencia) y en
`projects/barc/ros2_ws/src/barc_moveit_config/config/joint_limits.yaml`
(aceleraciones que siguen el perfil de diseño). Ambos archivos nombran al estudio
como origen de esos números. La SWL y su regla las cita
`projects/barc/config/tool_ports.yaml`, que apunta a la sección "Carga de trabajo
segura" de [transmisiones.md](../../projects/matlab_sizing/transmisiones.md).

## Dónde están los registros

[`logs/`](../../projects/matlab_sizing/logs/) guarda los registros de las corridas
que cita la memoria: el resumen de la Fase 1 de la corrida con N = 100000 y las
corridas de las Fases 2 y 3 con SWL 0,30 kg y 0,25 kg (con y sin reserva de
herramienta). No se regeneran. Una corrida nueva escribe sus salidas junto a los
scripts, en `cache/` y en `studies/`, todo ignorado por git. La decisión de
transmisión está en [transmisiones.md](../../projects/matlab_sizing/transmisiones.md).

## Límites conocidos

- La Fase 1 (`phase1_workspace.m`, `fase1_espacio_trabajo.m`) escribe el archivo
  de resumen (`phase1_summary.txt`, `resumen_fase1.txt`) antes de agregar el bloque
  del volumen operacional al texto del resumen. El bloque se imprime en la consola
  y sus números se guardan en `oper` dentro del `.mat`, pero el archivo de texto no
  lo contiene.
- La Fase 3 imprime "the N g are the servo alone" bajo la sensibilidad a la masa
  de la pinza (N es `cfg.toolMass`). `cfg.toolMass` es 0, así que la línea dice
  0 g. Lo que se calcula es el brazo sin masa de herramienta (el URDF no tiene
  ninguna) más la carga en `cfg.loadOffset`; las filas del barrido fijan la masa de
  la pinza en cada valor de `cfg.study.massSweep`.
- Los Live Scripts de `mlx/` son una copia aparte de las fases en español. No leen
  `cfg.study`: el de la Fase 2 fija `posePercent = 0.33`, mientras que
  `cfg.study.posePercent` es 0.25. Un cambio en `cfg.study` no les llega.
