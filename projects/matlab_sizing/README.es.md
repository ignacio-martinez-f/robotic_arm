> English version: [README.md](README.md)

# Estudio de dimensionamiento en MATLAB

Con este estudio se dimensionaron los motores, las reductoras y las correas del
brazo de 6 GDL y se declaró su carga de trabajo segura (SWL, 0,30 kg a 50 mm de
la brida). Se hace en tres fases (espacio de trabajo, dinámica, selección de
componentes) y unos estudios laterales. La página del manual es
[docs/es/matlab_sizing.md](../../docs/es/matlab_sizing.md)
([inglés](../../docs/en/matlab_sizing.md)); el registro de las transmisiones es
[transmisiones.md](transmisiones.md) y el informe de la Fase 1 es
[informe_fase1.md](informe_fase1.md).

Requisitos: MATLAB R2025a con Robotics System Toolbox y Statistics and Machine
Learning Toolbox.

## Carpetas

```
model/       el modelo del brazo y la única configuración
               arm_config.m          motores, reducciones, aceleración de diseño, carga y todos
                                     los parámetros de estudio (cfg.study)
               build_robot.m         importa el URDF; las mallas solo se dibujan
               update_urdf_masses.m  mantenimiento: escribe masas medidas en el URDF del estudio
               ROS2_URDF/arm_no_tool.urdf   masas e inercias de los eslabones
common/      los siete helpers compartidos por ambas versiones (en inglés)
en/          versión en inglés: setup_project, phase1_workspace, phase2_dynamics,
             phase3_component_selection
es/          versión en español: setup_proyecto, fase1_espacio_trabajo,
             fase2_dinamica_perfiles, fase3_seleccion_componentes
studies/     estudios laterales; leen la nube de la Fase 1 en español
mlx/         las tres fases en español como Live Scripts
logs/        registros de las corridas que cita la memoria
```

Las mallas vienen de `projects/barc/ros2_ws/src/barc_description` y solo sirven
para dibujar. Las masas y las inercias vienen de `model/ROS2_URDF/arm_no_tool.urdf`.

## Cómo correrlo

Versión en español (la corrida de la memoria, N = 100000). Preparar las rutas
una vez por sesión y correr las fases desde `es/`:

```matlab
>> run es/setup_proyecto.m
>> run es/fase1_espacio_trabajo.m
>> run es/fase2_dinamica_perfiles.m
>> run es/fase3_seleccion_componentes.m
```

Las fases en español se detienen si no se corrió `setup_proyecto`. Los estudios
de `studies/` también lo necesitan, y los que leen la nube de poses
(`estudio_trayectorias_referencia`, `estudio_j5_accel`) necesitan antes la Fase 1
en español.

Versión en inglés (demostración rápida, N = 3000, unos 10 s de muestreo). Cada
fase prepara su propia ruta; correrlas en orden:

```matlab
>> run en/phase1_workspace.m
>> run en/phase2_dynamics.m
>> run en/phase3_component_selection.m
```

## Qué produce cada fase

Todo esto son archivos generados, ignorados por git.

| Paso | Salida | Dónde |
|---|---|---|
| Fase 1 | nube de poses `.mat` (`datos_fase1.mat` en español, `workspace_data.mat` en inglés) y resumen `.txt` (`resumen_fase1.txt`, `phase1_summary.txt`) | junto al script, en `es/` o `en/` |
| Fase 2 | GIF animado de la trayectoria de prueba (`fase2_trayectoria.gif`, `phase2_trajectory.gif`), si `cfg.study.exportGif` es true | junto al script |
| `common/dynamics_cache.m`, llamado por las Fases 2 y 3 | precálculo dinámico sobre la nube de poses, un archivo por nube | `cache/` |
| Estudios | un `.mat` por estudio | `studies/` |

Las Fases 2 y 3 imprimen sus tablas en la consola. Los helpers de `common/` están
en inglés, por lo que una corrida en español imprime en inglés las líneas de
avance del caché dinámico.

## Números compartidos y diferencias entre versiones

Todos los números están en `model/arm_config.m`: la transmisión, los motores, el
perfil de aceleración de diseño, la carga y la SWL, y `cfg.study` (semilla,
velocidad de tarea, límites de junta de prueba, dibujo de la trayectoria,
factores de seguridad objetivo, barridos de masa y de posición, perfiles de
aceleración, percentiles de zona). Ambas versiones los leen de ahí, así que no
pueden diverger.

El único número distinto es la cantidad de muestras `N` de la Fase 1:

| Versión | N | Propósito |
|---|---|---|
| Inglés | 3000 | demostración rápida |
| Español | 100000 | la corrida que usa la memoria; da un conjunto de peor caso más conservador para las Fases 2 y 3 |

La presentación también difiere: las figuras en inglés llevan título; las
figuras en español no, porque sus leyendas se escriben en LaTeX. Los nombres de
los archivos de salida y los textos de consola son de cada idioma.

## Registros en `logs/`

Son los registros de las corridas que cita la memoria. Son datos y nunca se
regeneran.

| Archivo | Qué es |
|---|---|
| `resumen_fase1.txt` | resumen de la Fase 1 de la corrida con N = 100000 (`informe_fase1.md` lo sigue) |
| `fase2_swl300_2026-09-09.log`, `fase3_swl300_2026-09-09.log` | Fases 2 y 3 con la SWL declarada de 0,30 kg, sin reserva de herramienta (pinza 0 g) |
| `fase2_sin_reserva_2026-09-09.log`, `fase3_sin_reserva_2026-09-09.log` | Fases 2 y 3 sin reserva de herramienta (pinza 0 g) con SWL 0,25 kg |
| `fase2_transmision_final_swl250_2026-09-05.log`, `fase3_transmision_final_swl250_2026-09-05.log` | transmisión final, SWL 0,25 kg, reserva de herramienta de 76 g a 15 mm |
| `fase3_transmision_final_2026-09-05.log` | transmisión final, reserva de 76 g, SWL 0,45 kg (FS de J5 bajo 1, capacidad 0,329 kg a 50 mm) |

## Live Scripts

`mlx/` contiene las fases en español como Live Scripts. Son una copia aparte: no
leen `cfg.study` y su Fase 2 dibuja el brazo en `posePercent` 0,33. Los `.m` de
`es/` son la referencia.
