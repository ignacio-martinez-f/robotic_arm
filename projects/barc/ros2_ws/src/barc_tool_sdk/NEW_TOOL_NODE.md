# Escribir el nodo de una herramienta externa

Guía para quien programa una herramienta con lógica propia para BARC: un
atornillador que controla el torque, una cámara que busca piezas, una pinza
comercial con su propio driver. El diseño completo, del lado de la ficha, está
en [`config/tools/README.md`](../../../config/tools/README.md), sección
"External tools".

La idea: **BARC no sabe nada de tu hardware y tu hardware no sabe nada de
BARC.** Entre los dos hay un contrato fijo, y `barc_tool_sdk` lo escribe por
ti. Tú escribes la herramienta.

## Antes de los comandos: el entorno

Los comandos de esta guía (`ros2 run barc_tool_sdk ...`, `ros2 run
barc_tool_examples ...`) necesitan el espacio de trabajo de BARC cargado en
la terminal. Los scripts de BARC (`launch_barc.sh`, `barc_cmd.sh`) lo cargan
solos; una terminal nueva, no:

```bash
source /opt/ros/jazzy/setup.bash
source ~/tesis_robotic_arm/robotic_arm/projects/barc/ros2_ws/install/setup.bash
```

Sin la segunda línea, ROS responde `Package 'barc_tool_sdk' not found`. Para
no repetirla, va al final de `~/.bashrc`, después de la de `/opt/ros/jazzy`.

**Otros entornos de Python.** ROS usa el Python del sistema
(`/usr/bin/python3`), con sus paquetes (numpy entre ellos). Un entorno que
pone otro `python3` primero en el PATH -- un venv activado, o el de ESP-IDF
(`. ~/esp/esp-idf/export.sh`) -- hace fallar a todo script que empiece con
`#!/usr/bin/env python3`, con errores como `No module named 'numpy'`. Los
nodos y comandos de BARC empiezan con `#!/usr/bin/python3` y no se ven
afectados; un nodo tuyo instalado como `console_scripts` (lo que escribe
`new_tool`) tampoco, porque ROS le pone el mismo. Si escribes un script suelto,
usa `#!/usr/bin/python3`.

## 0. Empezar en un minuto: `new_tool`

El generador escribe el paquete completo, con la parte de BARC ya puesta y un
método vacío por acción:

```bash
cd ~/mi_ws/src            # o ros2_ws/src de BARC
ros2 run barc_tool_sdk new_tool mi_herramienta                       # Python, desde cero
ros2 run barc_tool_sdk new_tool mi_herramienta --lang cpp            # C++
ros2 run barc_tool_sdk new_tool mi_pinza --adapter                   # un adaptador
cd .. && colcon build --packages-select mi_herramienta
ros2 run mi_herramienta mi_herramienta_node --ros-args -p simulated:=true
```

| Opción | Qué hace |
|---|---|
| `NAME` | el nombre del paquete y del nodo (minúsculas, dígitos y `_`); el ejecutable es `NAME_node` |
| `--lang python` / `--lang cpp` | el lenguaje (por defecto, Python) |
| `--adapter` | un adaptador: trae un cliente de un servicio `std_srvs/Trigger` que hace de "driver", para reemplazarlo por la acción, topic o servicio del driver real, y espera a que el driver esté arriba antes de decir que está listo |
| `--sheet FICHA` | las acciones salen de esa ficha |
| *(sin `--sheet`)* | si la biblioteca de BARC ya tiene `NAME.yaml`, las acciones salen de ahí |
| `--actions a,b,c` | las acciones, cuando no hay ficha (sin ficha ni `--actions`: una acción `run`) |
| `--dest CARPETA` | dónde escribir el paquete (por defecto, la carpeta actual) |
| `--no-sheet` | no escribir el borrador de ficha |

Lo que escribe:
- **El paquete**: `package.xml`, `setup.py` o `CMakeLists.txt`, el nodo y un
  README con la tabla de acciones. Compila y arranca tal cual.
- **Un método por acción**: si la acción viene de una ficha, el comentario del
  método dice su valor (unidad, rango y valor por defecto) y los `results`
  que la ficha espera. Desde cero, cada método responde "is not written yet"
  hasta que lo completes; en un adaptador, ya llama al driver.
- **El borrador de ficha** en la biblioteca (`NAME.yaml`), si no existía: con
  `driver: external`, el `node` y la lista `start` ya apuntando al paquete
  (para un adaptador, con la entrada del driver primero), y las acciones.
  Quedan `TODO` por llenar: la descripción, la tensión, el montaje, los
  `timeout`.

No sobrescribe nada: si el paquete ya existe, se detiene; si la ficha ya
existe, la lee y no la toca. Las acciones `toggle` de una ficha (listas de
otras acciones) y la entrada `initial` (la acción que BARC hace sola al
conectar y al montar, para partir de un estado conocido) no generan método,
porque nombran a las demás. Si el nombre
de una acción choca con una palabra del lenguaje o un nombre de `BarcTool`,
el método se llama `<acción>_action`.

## 1. Primero: ¿driver propio o adaptador?

| Camino | Cuándo | Qué escribes |
|---|---|---|
| **Adaptador** | la herramienta ya tiene un driver de ROS 2 (del fabricante o de la comunidad: Robotiq, OnRobot, Schunk, pinzas con `parallel_gripper_controller`, cámaras RealSense u Orbbec...) | un nodo corto que traduce cada acción de BARC a una acción, topic o servicio del driver, y su respuesta a un resultado |
| **Driver desde cero** | no existe nada | un nodo que habla con el hardware: puerto serial, USB, la biblioteca del fabricante |

**Busca primero un driver.** Un adaptador es corto, el driver ya está probado
por otros, y sigue sirviendo fuera de BARC. Las dos formas usan la misma
plantilla y, para BARC, son lo mismo.

Ejemplos funcionando, en `barc_tool_examples`:

| Ejemplo | Camino | Python | C++ |
|---|---|---|---|
| atornillador con torque (hardware simulado) | desde cero | `scripts/screwdriver.py` | `src/screwdriver.cpp` |
| pinza sobre `parallel_gripper_controller` (driver de ros2_control con hardware simulado) | adaptador | `scripts/gripper_adapter.py` | `src/gripper_adapter.cpp` |

### Cómo es un adaptador

El ejemplo de la pinza muestra el patrón completo. El "driver del fabricante"
es `parallel_gripper_controller` de ros2_control, la misma interfaz que usan
Robotiq, la mano de Franka y muchas otras pinzas. Aquí corre sobre hardware
simulado (`gripper_driver/gripper_driver.launch.py`), así funciona en
cualquier máquina. El driver no sabe nada de BARC; el adaptador:

- **traduce cada acción a una del driver**: `open`, `close` y `close_to`
  pasan a ser un goal de `control_msgs/action/ParallelGripperCommand`, y la
  respuesta del driver (`reached_goal`, `stalled`, la posición) pasa a ser
  el resultado: `opening` (mm), `gripped` (se detuvo antes por una pieza) y
  `reached`;
- **traduce el estado del driver al de BARC**: lee `joint_states` del
  driver y publica la apertura en vivo con `set_value`;
- **solo está listo con el driver arriba**: si el driver no responde, o se
  cae, pasa a "waiting for the driver" y se rechazan sus acciones. Ojo: para
  saber si el driver sigue vivo no basta con preguntarle al grafo de ROS si
  su acción existe. Cuando un proceso muere de golpe, DDS puede tardar unos
  20 s en notarlo. El adaptador mira además algo que el driver publica todo
  el tiempo (aquí, `joint_states`): más de 1 s sin eso y lo da por caído;
- **con el paro, cancela el goal del driver**: la pinza se detiene donde está
  y no suelta lo que tiene;
- **recibe por parámetros dónde está el driver** (`gripper_action`, `joint`,
  `joint_states`, `max_opening_mm`, `max_effort`): la ficha los fija con
  `params` en cada instalación, sin tocar el código;
- **deja la simulación al driver**: que la pinza sea real o simulada lo
  decide cómo se lanza el driver, no el adaptador.

Lo que cambia de un adaptador a otro es solo la traducción: el tipo de
acción, topic o servicio del driver, y cómo se convierten las unidades.

## 2. La plantilla

Las líneas marcadas `BARC` son el vínculo con BARC: son iguales en todas las
herramientas. Todo lo demás es tuyo.

### Python

```python
#!/usr/bin/env python3
from barc_tool_sdk import BarcTool, ToolError, run      # BARC

# Tus importaciones: lo que tu herramienta necesite
import serial


class MyTool(BarcTool):

    def __init__(self):
        super().__init__("my_tool")                  # BARC: el driver.node de la ficha
        # Tuyo: conectar con el hardware
        self.port = serial.Serial("/dev/ttyUSB0", 115200)
        self.set_ready(True)                         # BARC: ya puede recibir acciones

    @BarcTool.action("grip")                         # BARC: un método por acción de la ficha
    def grip(self, goal):
        ...                                          # tuyo
        if goal.stopped:                             # paro, E-stop, timeout o cancelación
            raise ToolError("stopped")               # el texto llega al operador
        goal.feedback(0.5, "closing")                # progreso 0..1
        return {"force": (12.5, "N"), "gripped": True}   # los `results` de la ficha

    def on_estop(self):                              # BARC: obligatorio
        self.port.write(b"STOP\n")                   # tuyo: dejarla segura, YA


def main():
    run(MyTool)                                      # BARC
```

### C++

```cpp
#include <barc_tool_sdk/barc_tool.hpp>               // BARC

class MyTool : public barc_tool_sdk::BarcTool
{
public:
  MyTool() : BarcTool("my_tool")                      // BARC: el driver.node de la ficha
  {
    // Tuyo: conectar con el hardware
    register_action("grip", [this](Goal & g) {return grip(g);});   // BARC
    set_ready(true);                                  // BARC
  }
  void on_estop() override { /* tuyo: dejarla segura, YA */ }      // BARC: obligatorio

private:
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  Result grip(Goal & goal)
  {
    if (goal.stopped()) {return Result::fail("stopped");}
    goal.feedback(0.5, "closing");
    return Result::ok({{"force", 12.5, "N"}, {"gripped", true}});
  }
};

int main(int argc, char ** argv) {return barc_tool_sdk::run<MyTool>(argc, argv);}   // BARC
```

## 3. Lo que te da el SDK

Los mismos nombres en los dos lenguajes:

| Python | C++ | Qué es |
|---|---|---|
| `@BarcTool.action("name")` | `register_action("name", handler)` | registra el método de una acción de la ficha |
| `goal.action`, `goal.value`, `goal.has_value` | `goal.action`, `goal.value`, `goal.has_value` | qué se pidió; `value` ya viene revisado contra el `arg` de la ficha (unidad y rango). En Python, `value` es `None` si no se dio |
| `goal.timeout` | `goal.timeout` | [s] cuándo BARC la va a cancelar; 0 = sin límite |
| `goal.stopped` | `goal.stopped()` | si la acción debe terminar ya: cancelación, paro, timeout o cierre |
| `goal.wait(s)` | `goal.wait(s)` | duerme, pero despierta apenas se detiene: `False` si se detuvo. Úsalo en vez de `sleep` |
| `goal.feedback(p, status)` | `goal.feedback(p, status)` | progreso 0..1 (negativo: no se sabe) y qué está haciendo |
| devolver un `dict` | `Result::ok({...})` | terminó bien, con sus valores con nombre |
| `raise ToolError("...")` | `Result::fail("...")` | no pudo; el texto, en inglés, es para el operador |
| `set_ready(bool)` | `set_ready(bool)` | si puede recibir acciones (hardware encontrado, en cero...) |
| `set_status("...")` | `set_status("...")` | una línea corta para el operador |
| `set_value(name, v, unit)` | `set_value(name, v, unit)` | una lectura en vivo para la pestaña Herramienta: número, bool o texto |
| `set_fault("...")` / `set_fault("")` | igual | por qué no puede funcionar; mientras haya falla, se rechazan las acciones |
| `self.simulated` | `simulated()` | `true` en el simulador: tu nodo simula su hardware |
| `self.tool_name` | `tool_name()` | la ficha que implementa |
| `self.estop` | `estop()` | si el paro está enclavado ahora |
| `on_estop()` | `on_estop()` | **obligatorio**: se llama cada vez que se enclava el paro |
| `on_shutdown()` | `on_shutdown()` | opcional: el nodo se cierra (BARC bajó la herramienta, o Ctrl+C) |

Los valores con nombre de un resultado pueden ser:
- **en Python:** un número o un bool (`1` / `0`), un par `(número, "unidad")`, o un texto;
- **en C++:** `{"name", 1.2, "N·m"}`, `{"name", true}` o `{"name", "text"}`.

## 4. Lo que hace el SDK por ti

| | Nombre | Lo hace |
|---|---|---|
| Recibir acciones | acción `~/execute` (`barc_interfaces/action/ToolAction`) | cada acción en su propio hilo, así tus métodos pueden bloquear. Rechaza con el motivo una acción desconocida, una mientras otra corre, con el paro enclavado, con una falla o antes de `set_ready` |
| Informar el estado | `~/state` (`barc_interfaces/msg/ExternalToolState`, latched) | al cambiar algo y cada 0,5 s: BARC toma más de 1 s de silencio como nodo caído |
| El paro | se suscribe a `/system_state` | al enclavarse: `goal.stopped` pasa a verdadero y llama a `on_estop()`, sin esperar a que BARC cancele |
| La simulación | parámetro `simulated` | `self.simulated` / `simulated()` |
| La ficha | parámetro `tool` | `self.tool_name` / `tool_name()` |

`~` es el nombre del nodo: con `super().__init__("my_tool")`, BARC le habla a
`/my_tool/execute` y lee `/my_tool/state`. Es el `node` del bloque `driver` de
la ficha.

## 5. Lo que es libre

Todo lo demás:
- tus importaciones y bibliotecas;
- cómo hablas con el hardware;
- tus propios topics, servicios, parámetros, timers e hilos;
- otros nodos tuyos;
- un launcher que levante varias piezas.

El SDK no se mete en nada de eso.

**Las únicas reglas:**
1. El nodo **nunca mueve el brazo**. Lo mueve la rutina, a través de BARC.
2. `on_estop()` deja la herramienta segura **de inmediato**: corta motores,
   suelta presión, apaga la herramienta. No espera, ni pregunta.
3. Una acción larga mira `goal.stopped` (o usa `goal.wait()`) en cada vuelta,
   y termina con un error si se detuvo.
4. Una acción es un gesto: hace una cosa y termina. Las decisiones (reintentar
   o elegir otro camino) van en la rutina, que lee el resultado.

## 6. Simulación

BARC lanza tu nodo con `simulated:=true` en el simulador. Tu nodo decide qué
significa eso:
- simular el hardware, como el atornillador de ejemplo;
- o hablar con su modelo en Gazebo, si lo tiene;
- o decir con `set_fault(...)` que no sabe simularse.

Sin el hardware ni la simulación, lo correcto es avisar con `set_fault` (el
ejemplo lo hace) y no fingir que está listo.

## 7. Tu paquete

**Python** (`ament_python`). En `package.xml`:

```xml
<exec_depend>rclpy</exec_depend>
<exec_depend>barc_tool_sdk</exec_depend>
```

y el nodo como `console_scripts` en `setup.py`, como cualquier nodo de ROS 2.

**C++** (`ament_cmake`). En `package.xml`:

```xml
<depend>barc_tool_sdk</depend>
```

y en `CMakeLists.txt`:

```cmake
find_package(barc_tool_sdk REQUIRED)
add_executable(my_tool src/my_tool.cpp)
target_link_libraries(my_tool barc_tool_sdk::barc_tool_sdk)
install(TARGETS my_tool DESTINATION lib/${PROJECT_NAME})
```

El paquete va en el espacio de trabajo de BARC (`ros2_ws/src/`) o en otro
espacio de trabajo cargado encima del de BARC.

## 8. Cómo lo lanza BARC

En la ficha, `driver.start` es la lista de lo que tu herramienta necesita
corriendo. Cada entrada puede ser:

| Entrada | Para |
|---|---|
| `run: {package, executable}` | tu nodo, o cualquier nodo de ROS 2 |
| `launch: {package, file}` | un launcher, que puede levantar varias piezas (el driver del fabricante con sus controladores) |
| `command: [...]` | cualquier programa que no sea de ROS 2: un script, un puente serial, un servidor |

Cada entrada puede llevar:
- `args`, `params` o `env`;
- `ready`: cómo sabe BARC que esa pieza está arriba. Puede ser que aparezca un `node`, una `action`, un `topic` o un `service`, o `alive: <s>` (sigue viva después de esos segundos; es lo que se usa si no se pone `ready`).

**Lo que BARC le pasa a cada entrada**, para que sepa si corre en el
simulador y para qué ficha:

| Entrada | Cómo |
|---|---|
| `run` | los parámetros `simulated` (true/false) y `tool` (el nombre de la ficha): el SDK los lee por ti |
| `launch` | los argumentos `simulated:=` y `tool:=`; un launcher que no los declara los ignora, y uno que sí puede elegir, por ejemplo, el hardware simulado |
| todas, también `command` | las variables de entorno `BARC_SIMULATED` (1/0) y `BARC_TOOL` |

Cada entrada corre en su propio grupo de procesos: al detenerla, la señal
llega a todo lo que lanzó (el nodo detrás de `ros2 run`, cada nodo de un
launcher).

**El orden de BARC:**
- **Al montar:** las lanza en orden, cada una cuando la anterior está lista, y espera que tu estado diga `ready`.
- **Al desmontar** (siempre en IDLE): cancela lo que corre y las detiene en orden inverso: SIGINT al grupo, como un Ctrl+C (por eso `run()` cierra limpio y llama a `on_shutdown()`); si a los 10 s sigue, SIGTERM, y 3 s después, SIGKILL.
- **Si algo ya corría antes de montar**, BARC lo usa y no lo detiene.
- **Sin `start`**, BARC no lanza nada: tú levantas el nodo y BARC lo espera.

BARC (tool_manager) las lanza con el mismo código que `check`. Espera a
conocer el puerto antes de lanzarlas, porque `simulated` depende de él; si el
puerto cambia entre el simulador y el brazo real, las baja y las vuelve a
lanzar con el valor nuevo. Si tool_manager muere de golpe, lo que lanzó no
queda huérfano: `stop.sh`, o el siguiente tool_manager al arrancar, lo baja.

## 9. Probarlo

### Con `check`: como lo hará BARC

```bash
ros2 run barc_tool_sdk check mi_herramienta          # la ficha de la biblioteca
ros2 run barc_tool_sdk check ruta/a/la_ficha.yaml
```

`check` hace con tu herramienta lo mismo que BARC, en un dominio de ROS propio
(así su paro de prueba nunca llega a un BARC que esté corriendo), y escribe un
informe: ✓ como debe, ! funciona pero revísalo, ✗ BARC no podría trabajar con
ella. Termina con código 1 si hay algún ✗. En orden:

1. **La ficha**: el bloque `driver` y las acciones, con cada error dicho dónde.
2. **El arranque**: las entradas de `start`, en orden, cada una cuando la
   anterior está lista. La salida de cada una queda en un archivo, para leerla
   si algo no levanta.
3. **El estado**: que llegue, que vuelva antes de 1 s, que diga el nombre de la
   ficha y que quede listo dentro de `ready_timeout`, sin falla.
4. **Las acciones**: que el nodo sirva todas las de la ficha (si sirve una que
   la ficha no tiene, es un !).
5. **Una acción que no existe**: que se rechace con un motivo.
6. **Correr las acciones**: en el simulador, todas las de la ficha en su
   orden, con su valor por defecto (o el medio del rango). Cada una tiene que
   terminar dentro de su `timeout` y devolver los `results` de la ficha, con
   sus unidades.
7. **El paro y la cancelación**: enclava el paro durante la acción más larga
   (tiene que terminar en menos de 1 s), comprueba que con el paro se
   rechacen las acciones y que vuelvan a funcionar al soltarlo, y cancela una.
8. **El cierre**: detiene las entradas en orden inverso con SIGINT; cada una
   tiene que terminar sola en menos de 10 s, sin dejar procesos sueltos.

| Opción | Qué hace |
|---|---|
| `--real` | `simulated:=false`, con el hardware de verdad: no corre ninguna acción salvo las que pidas con `--action` |
| `--action NOMBRE[=VALOR]` | corre esa acción (se puede repetir); sin ninguna, en el simulador corre todas |
| `--no-start` | la herramienta ya está corriendo (la levantaste tú): no lanza nada y usa el dominio actual. **Ojo**: su paro de prueba se publica en ese dominio; no lo uses con BARC corriendo |
| `--domain N` | el dominio de ROS donde lanzarla |
| `--logs CARPETA` | dónde dejar la salida de cada entrada |

Con las fichas de los ejemplos:

```bash
ros2 run barc_tool_sdk check $(ros2 pkg prefix barc_tool_examples)/share/barc_tool_examples/sheets/example_gripper.yaml
```

### A mano, sin BARC, como cualquier nodo

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 topic echo /screwdriver/state
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

Los tests de `barc_tool_examples/test/test_contract.py` hacen de BARC con los
dos ejemplos:
- leen el estado;
- piden acciones y comprueban el rechazo de una desconocida;
- verifican que corra una acción a la vez;
- cancelan;
- prueban el paro sin que BARC cancele;
- prueban el nodo sin hardware;
- con el adaptador: que espera a su driver, que mueve la pinza con él, y que
  nota cuando el driver se cae.

Copia ese archivo para probar tu herramienta. El test lanza el driver como lo
hará BARC con una entrada `launch` de `start`: en su propio grupo de procesos,
y lo detiene con SIGINT al grupo completo, para que no quede ningún nodo
suelto.

`barc_tool_examples/test/test_check.py` corre `check` sobre las fichas de los
ejemplos, en los dos lenguajes, y sobre herramientas rotas (una acción que el
nodo no sirve, un nodo que nunca aparece): sirve de modelo para un test de tu
herramienta.
