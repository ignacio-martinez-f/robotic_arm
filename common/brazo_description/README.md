# brazo_description

Paquete de descripcion URDF del brazo robotico (prototipo Usach) para
visualizacion y validacion en RViz2. Workspace aislado para verificar
que el modelo esta bien ensamblado y se mueve correctamente, antes de
integrarlo al proyecto final.

## Estructura

```
brazo_description/
  urdf/brazo.urdf            <- modelo (placeholder hasta cargar mallas reales)
  meshes/visual/             <- mallas STL/DAE para visualizacion (en metros)
  meshes/collision/          <- mallas simplificadas para colision
  config/physical_properties.csv  <- masa/COM/inercia por link (desde CAD)
  launch/display.launch.py   <- lanza RViz2 + sliders por articulacion
  rviz/brazo.rviz            <- configuracion de RViz2
```

## Flujo de trabajo

1. **Fusion**: asignar materiales, recrear joints, exportar 1 STL por eslabon
   (origen en el eje de junta, unidades en mm) y anotar propiedades fisicas.
2. Copiar STL a `meshes/visual/` y rellenar `config/physical_properties.csv`.
3. Poblar `urdf/brazo.urdf` link por link (lo hace Claude).
4. Compilar y visualizar.

## Compilar y lanzar (en arthos-ix)

```bash
cd ~/pruebas/brazo_urdf_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch brazo_description display.launch.py
```

## Dependencias

```bash
sudo apt install ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro
```
