> English version: [../../en/packages/barc_tool_examples.md](../../en/packages/barc_tool_examples.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_tool_examples

**Herramientas externas para BARC, escritas con `barc_tool_sdk`, para copiar.**

La carpeta del paquete es
[`projects/barc/ros2_ws/src/barc_tool_examples/`](../../../projects/barc/ros2_ws/src/barc_tool_examples/).
La guía para escribir el nodo de una herramienta es [`barc_tool_sdk`](barc_tool_sdk.md).
Nada de aquí se ejecuta a menos que la ficha de una herramienta lo inicie, o se
inicie a mano.

| Ejemplo | Vía | Python | C++ |
|---------|-----|--------|-----|
| Atornillador que se detiene a un torque (hardware simulado) | Desde cero | `scripts/screwdriver.py`, instalado como `screwdriver_py` | `src/screwdriver.cpp`, compilado como `screwdriver_cpp` |
| Pinza sobre el `parallel_gripper_controller` de ros2_control (hardware simulado) | Adaptador | `scripts/gripper_adapter.py`, instalado como `gripper_adapter_py` | `src/gripper_adapter.cpp`, compilado como `gripper_adapter_cpp` |

Las versiones en Python y en C++ de cada ejemplo mantienen el mismo contrato y
comportamiento, y las mismas pruebas someten a ambas a él. El adaptador de la
pinza, cuando el resultado del driver no trae posición y aún no se ha escuchado
ningún estado de junta, responde `0.0` mm en ambos.

## Archivos del paquete

| Ruta | Qué contiene |
|------|---------------|
| `scripts/screwdriver.py`, `src/screwdriver.cpp` | El atornillador, en Python y en C++. |
| `scripts/gripper_adapter.py`, `src/gripper_adapter.cpp` | El adaptador de la pinza, en Python y en C++. |
| `sheets/example_screwdriver.yaml`, `sheets/example_gripper.yaml` | Sus fichas de herramienta. |
| `gripper_driver/gripper_driver.launch.py` | El sustituto del driver de pinza de un fabricante: ros2_control sobre hardware simulado. |
| `gripper_driver/controllers.yaml`, `gripper_driver/gripper.urdf` | Los controladores del driver sustituto y su modelo. |
| `CMakeLists.txt`, `package.xml` | Compilación, instalación de los scripts con los nombres de arriba, de `gripper_driver/` y de `sheets/` en la carpeta share del paquete, y las pruebas. |
| `test/test_contract.py` | Los ejemplos ejecutados contra el contrato, como lo ve BARC. |
| `test/test_generated.py` | Lo que escribe `new_tool`, compilado e iniciado. |
| `test/test_check.py` | `check` sobre las fichas de los ejemplos y sobre herramientas defectuosas. |
| `test/test_flake8.py` | La verificación de flake8 del paquete, solo para defectos. |

## El atornillador

Un atornillador simulado, escrito desde cero. No tiene hardware real: corre solo
con `simulated:=true`, y sin ello fija una falla que lo dice en lugar de
fingir estar listo.

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

Sirve las acciones de `sheets/example_screwdriver.yaml`, en el nodo
`/screwdriver`:

| Acción | Qué hace | Ficha |
|--------|--------------|-------|
| `screw` | Gira hasta que el torque alcanza el valor de la meta [N·m]; 1.0 N·m cuando la meta no trae ninguno. Da retroalimentación mientras gira. | Valor en N·m, rango 0.2 a 2.0, por defecto 1.0; `timeout` 15 s; resultados `torque` (N·m) y `turns`. |
| `unscrew` | Gira de vuelta hasta que no quedan vueltas. Da retroalimentación. | `timeout` 15 s; resultado `turns`. |

La ficha también tiene `toggle: [screw, unscrew]`. El motor simulado gira a 4
vueltas/s; el torque crece, a 2 N·m/s, solo una vez que el tornillo ha asentado,
tras 5 vueltas. El nodo muestra dos valores vivos, `torque` (N·m) y `turns`. La
ficha tiene una sola entrada `start`, el propio nodo, listo cuando aparece
`/screwdriver`, y `ready_timeout` 15 s.

Ante el paro, o cuando se cancela, una acción en curso termina con un error que
dice dónde se detuvo (`stopped at <torque> N·m, <turns> turns`). `on_estop()`
solo fija el estado: el motor simulado gira solo dentro de las acciones, y estas
terminan por sí mismas.

## El adaptador de la pinza

El adaptador necesita su driver. `gripper_driver/gripper_driver.launch.py`
hace las veces del driver ROS 2 de un fabricante: ros2_control con el tipo de
controlador de `gripper_driver/controllers.yaml`
(`parallel_gripper_action_controller/GripperActionController`) sobre hardware
simulado, todo bajo el espacio de nombres `example_gripper` (el argumento de
lanzamiento `namespace`), de modo que sus `joint_states`, `robot_description` y
tf nunca se mezclen con los del brazo. El modelo tiene una junta prismática,
`gripper_finger_joint`, con un recorrido de 0 a 0.04 m: cada dedo recorre la
mitad de la apertura, 80 mm en total, y el modelo comienza totalmente abierto.

```bash
ros2 launch barc_tool_examples gripper_driver.launch.py
ros2 run barc_tool_examples gripper_adapter_py
ros2 action send_goal /gripper_adapter/execute barc_interfaces/action/ToolAction \
  "{action: close_to, has_value: true, value: 30}"
```

El adaptador convierte cada acción de BARC en una meta del
`control_msgs/action/ParallelGripperCommand` del driver, y la respuesta del
driver en los resultados de la acción. Sirve, en el nodo `/gripper_adapter`:

| Acción | Se mueve a | Ficha |
|--------|----------|-------|
| `open` | `max_opening_mm`. | `timeout` 5 s. |
| `close` | 0, o hasta que una pieza detenga los dedos. | `timeout` 5 s. |
| `close_to` | El valor de la meta [mm]. | Valor en mm, rango 0 a 80, por defecto 40; `timeout` 5 s. |

Las tres devuelven `opening` (mm), `gripped` (una pieza detuvo los dedos antes
de la meta) y `reached`. La ficha también tiene `toggle: [close, open]` e
`initial: open`.

Sus parámetros, con el valor que toman cuando la ficha no da ninguno:

| Parámetro | Valor por defecto | Qué |
|-----------|---------|------|
| `gripper_action` | `/example_gripper/gripper_controller/gripper_cmd` | El servidor de acción del driver. |
| `joint` | `gripper_finger_joint` | La junta del dedo, en el driver y en `joint_states`. |
| `joint_states` | `/example_gripper/joint_states` | El tópico de estados de junta del driver. |
| `max_opening_mm` | `80.0` | La apertura total [mm]: el destino de `open`. |
| `max_effort` | `20.0` | El esfuerzo que el driver puede usar (N para una junta prismática). |

El adaptador está listo solo mientras el servidor de acción del driver está
activo y sus estados de junta siguen llegando (más de 1 s sin ellos y da al
driver por ausente); de lo contrario su estado es "waiting for the driver
(<action name>)" y sus acciones se rechazan. Muestra el valor vivo `opening`
(mm), leído de los estados de junta. Ante el paro cancela la meta del driver que
está en curso; no envía ningún otro comando a la pinza. Si la pinza es real o
simulada es asunto del driver: el `start` de la ficha lo lanza de una forma o de
otra.

## Las fichas

`sheets/` se instala bajo la carpeta share del paquete. `example_screwdriver.yaml`
tiene una entrada `start` (el nodo). `example_gripper.yaml` tiene dos: el
archivo de lanzamiento del driver (listo cuando aparece la acción del driver),
luego el adaptador (listo cuando aparece `/gripper_adapter`), con
`ready_timeout` 30 s. `check` inicia una herramienta desde su ficha:

```bash
ros2 run barc_tool_sdk check $(ros2 pkg prefix barc_tool_examples)/share/barc_tool_examples/sheets/example_screwdriver.yaml
```

Las fichas nombran los ejecutables de Python (`screwdriver_py`,
`gripper_adapter_py`). Para ejecutar los de C++, cambia `_py` por `_cpp` en la
copia de la ficha, como hace `test_check.py`.

## Pruebas

```
colcon test --packages-select barc_tool_examples
```

- `test_contract.py` representa a BARC frente a los ejemplos, iniciados como
  BARC inicia una herramienta, en un dominio ROS propio. Para el atornillador,
  en ambos lenguajes: el estado, que vuelve a llegar mientras nada cambia, una
  acción con sus resultados y avance, una acción desconocida, una acción a la
  vez, la cancelación, el paro sin que BARC cancele (con el rechazo mientras
  está enclavado y la recuperación una vez liberado), y el nodo sin su
  hardware. Para el adaptador, en ambos lenguajes: que espera a su driver, que
  maneja la pinza a través de él, y que nota que el driver se fue. Las mismas
  pruebas sobre ambos lenguajes son la prueba de que ambos SDK mantienen un solo
  contrato.
- `test_generated.py` compila los cuatro tipos de paquete que escribe
  `new_tool` (Python y C++, desde cero y adaptador) en un espacio de trabajo
  propio, e inicia cada nodo.
- `test_check.py` ejecuta `check` sobre ambas fichas en ambos lenguajes, sobre
  una ficha que pide una acción que el nodo no sirve, y sobre un nodo que nunca
  llega.
- `test_flake8.py` es la verificación de flake8 para defectos.
