# Estudio de dimensionamiento en MATLAB

Copia de referencia de las FUENTES del proyecto `Simulaciones Matlab`, cuyo
original editable vive en el OneDrive de Nacho. Con él se eligieron las
transmisiones y los motores del brazo, y se declaró su carga de trabajo segura
(ver [`../transmisiones.md`](../transmisiones.md)). No incluye cachés, `.mat`
ni GIF: la Fase 1 debe correrse antes que las Fases 2 y 3 para regenerarlos.

```
setup_proyecto.m          correr una vez por sesión: agrega todo al path
modelo/                   arm_config.m (fuente única de los parámetros del estudio),
                          build_robot.m y ROS2_URDF/arm_no_tool.urdf
comun/                    helpers compartidos de las tres fases
matlab_es/                fase1_espacio_trabajo, fase2_dinamica_perfiles, fase3_seleccion_componentes
mlx/                      las mismas tres fases como Live Scripts
estudios/                 estudios puntuales (bandas de uso, J2 a 90°, trayectorias de referencia)
logs/                     registros de las Fases 2 y 3 con la SWL declarada
informe_fase1.md          resultados de la Fase 1
```

Para correrlo:

```matlab
>> setup_proyecto
>> fase1_espacio_trabajo      % luego fase2_dinamica_perfiles y fase3_seleccion_componentes
```

## Diferencias con el original del OneDrive

Al traerlo al repo se ordenó, sin tocar los cálculos:

- **Un solo idioma.** Queda la versión en español (`matlab_es/`, `comun/`,
  `mlx/`), que es el juego completo; la muestra en inglés (`matlab_en/phase*`,
  `matlab_en/common/`) no se copia.
- **`modelo/`** es lo que en el original está en `matlab_en/`: `arm_config.m`,
  `build_robot.m` y `ROS2_URDF/`.
- **Las mallas (STL) no se copian.** `build_robot.m` las toma de
  `projects/barc/ros2_ws/src/barc_description/meshes/`, las mismas que usa BARC.
  Sólo sirven para dibujar el brazo; masas e inercias vienen del URDF de
  `modelo/ROS2_URDF/`, que es el del estudio y se mantiene aparte.
- Las versiones anteriores de los Live Scripts (`mlx/anteriores/`) están en el
  historial de git, no en el árbol.

Al volver a copiar desde el OneDrive, respetar este orden: `matlab_en/` del
original va a `modelo/` (sin `meshes/`) y la muestra en inglés se omite.

## Historial de la copia

- 2026-09-05: primera copia, con las transmisiones definitivas.
- 2026-09-09: se volvió a copiar `arm_config.m` con la SWL de 0,30 kg sin
  reserva de herramienta (`toolMass = 0`, `swl = 0.30`; ver "Carga de trabajo
  segura" en `../transmisiones.md`) y se añadieron en `logs/` los registros de
  las Fases 2 y 3.
- 2026-10-18: ordenada como se describe arriba.
