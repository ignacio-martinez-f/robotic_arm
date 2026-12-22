> English version: [../../en/packages/barc_tool_sdk.md](../../en/packages/barc_tool_sdk.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_tool_sdk

**La parte de BARC del nodo de una herramienta externa, escrita una sola vez,
en Python y en C++ con los mismos nombres.**

La carpeta del paquete es
[`projects/barc/ros2_ws/src/barc_tool_sdk/`](../../../projects/barc/ros2_ws/src/barc_tool_sdk/).
Esta página es la guía para quien escribe el nodo de una herramienta con lógica
propia: un destornillador que controla su torque, una cámara que busca piezas,
una pinza comercial con su propio driver. El diseño visto desde la ficha de la
herramienta está en
[`projects/barc/config/tools/README.md`](../../../projects/barc/config/tools/README.md),
sección "External tools".

**BARC no sabe nada de tu hardware, y tu hardware no sabe nada de BARC.** Entre
los dos hay un contrato fijo, y este paquete escribe la mitad de BARC. Tú
escribes la herramienta: heredas de `BarcTool`, registras un método por cada
acción de la ficha de la herramienta y terminas `main()` con `run()`.

Los ejemplos funcionales, sujetos al contrato por sus pruebas, están en
[`barc_tool_examples`](barc_tool_examples.md): un driver desde cero y un
adaptador a un driver de ROS 2 existente.

## Archivos del paquete

| Ruta | Qué contiene |
|------|--------------|
| `barc_tool_sdk/barc_tool.py` | Python: `BarcTool`, `Goal`, `ToolError`, `run`. |
| `barc_tool_sdk/__init__.py` | Exporta `BarcTool`, `Goal`, `ToolError` y `run`. |
| `include/barc_tool_sdk/barc_tool.hpp`, `src/barc_tool.cpp` | C++: `BarcTool`, `Goal`, `Result`, `Value`, `run<T>`. Se compila como la biblioteca `barc_tool_sdk::barc_tool_sdk`. |
| `barc_tool_sdk/sheet.py` | El bloque `driver` y las acciones de una ficha externa, leídos y verificados. El validador de `barc_tool_manager` también lo usa. |
| `barc_tool_sdk/processes.py` | Las entradas `start` que se levantan en orden y se bajan en orden inverso, cada una en su propio grupo de procesos. `barc_tool_manager` también lo usa. |
| `barc_tool_sdk/check.py` | El verificador: `ros2 run barc_tool_sdk check SHEET ...`. |
| `barc_tool_sdk/new_tool.py` | El generador: `ros2 run barc_tool_sdk new_tool NAME ...`. |
| `scripts/check`, `scripts/new_tool` | Los puntos de entrada de los dos comandos. |
| `CMakeLists.txt`, `package.xml` | Compilación de la biblioteca C++, instalación del módulo Python y de los dos comandos, las pruebas. |
| `NEW_TOOL_NODE.md` | Un puntero a esta página. |
| `test/test_python_sdk.py` | Lo que el SDK de Python exige a una herramienta, y en qué convierte los resultados. |
| `test/test_new_tool.py` | Lo que escribe el generador, leído. |
| `test/test_sheet.py` | Las verificaciones de la ficha, y el comando que ejecuta cada entrada. |
| `test/test_flake8.py` | La verificación flake8 del paquete, solo por defectos (`F,E9`). |

## Antes de los comandos: el entorno

Los comandos de esta página (`ros2 run barc_tool_sdk ...`,
`ros2 run barc_tool_examples ...`) necesitan el espacio de trabajo de BARC
cargado en la terminal. Los scripts de BARC (`launch_barc.sh`, `barc_cmd.sh`)
lo cargan solos; una terminal propia no:

```bash
source /opt/ros/jazzy/setup.bash
source <repo>/projects/barc/ros2_ws/install/setup.bash
```

Sin la segunda línea ROS responde `Package 'barc_tool_sdk' not found`. Para no
escribirlas cada vez, pon las dos líneas al final de `~/.bashrc`, en ese orden.

**Otros entornos de Python.** Los comandos de BARC y los ejemplos empiezan con
`#!/usr/bin/python3`, el Python del sistema. Un entorno que pone otro `python3`
primero en el `PATH` (un entorno virtual activado, o el script de configuración
de otro entorno, como el de exportación de ESP-IDF) cambia el intérprete con el
que corre un script que empieza con `#!/usr/bin/env python3`. En un script
suelto, usa `#!/usr/bin/python3`.

## Empieza en un minuto: `new_tool`

El generador escribe el paquete completo, con la parte de BARC ya puesta y un
método vacío por cada acción:

```bash
cd <workspace>/src        # or BARC's ros2_ws/src
ros2 run barc_tool_sdk new_tool my_tool                       # Python, from scratch
ros2 run barc_tool_sdk new_tool my_tool --lang cpp            # C++
ros2 run barc_tool_sdk new_tool my_gripper --adapter          # an adapter
cd .. && colcon build --packages-select my_tool
ros2 run my_tool my_tool_node --ros-args -p simulated:=true
```

| Opción | Qué hace |
|--------|----------|
| `NAME` | El nombre del paquete y del nodo: letras minúsculas, dígitos y `_`, empezando con una letra. El ejecutable es `NAME_node`. |
| `--lang python` / `--lang cpp` | El lenguaje (por defecto: Python). |
| `--adapter` | Un adaptador: el nodo lleva un cliente de un servicio `std_srvs/Trigger` que representa al driver, para reemplazarlo por la acción, el tópico o el servicio del driver real, y queda listo solo mientras ese driver está arriba. |
| `--sheet FILE` | Las acciones salen de esa ficha. |
| *(sin `--sheet`)* | Cuando la biblioteca de herramientas de BARC tiene `NAME.yaml`, las acciones salen de él. |
| `--actions a,b,c` | Las acciones, cuando no hay ficha. Sin ficha y sin `--actions`: una acción, `run`. Se ignora (y se avisa) cuando se usa una ficha. |
| `--dest DIR` | Dónde escribir el paquete (por defecto: la carpeta actual). |
| `--no-sheet` | No escribe una ficha borrador en la biblioteca. |

La biblioteca es la carpeta `tools` de la carpeta de datos de BARC:
`$BARC_DATA_DIR` cuando está definida, si no `$XDG_DATA_HOME/barc`, si no
`~/.local/share/barc`.

Lo que escribe:

- **El paquete.** `package.xml`, `setup.py`, `setup.cfg` y la marca `resource`
  (Python) o `CMakeLists.txt` (C++), el nodo `NAME_node.py` o
  `src/NAME_node.cpp`, y un `README.md` con una tabla de las acciones. Compila
  y arranca tal como queda.
- **Un método por acción.** Cuando la acción viene de una ficha, el comentario
  del método da su valor (unidad, rango y valor por defecto) y los `results`
  que la ficha espera. Desde cero, cada método responde "is not written yet"
  hasta que lo completes. En un adaptador, cada método ya llama al driver (el
  sustituto `Trigger`).
- **Una ficha borrador** en la biblioteca (`NAME.yaml`), cuando no hay ninguna
  y no se da `--no-sheet`: `driver: external`, el `node` y una lista `start`
  que ya apuntan al paquete (para un adaptador, con la entrada del driver
  primero), y las acciones. La descripción, el voltaje de alimentación, el
  montaje y los `timeout` quedan como `TODO`.

No sobrescribe nada: cuando la carpeta del paquete existe, se detiene; cuando
la ficha existe, la lee y la deja intacta. Las acciones `toggle` de una ficha
(listas de otras acciones) y su entrada `initial` (la acción que BARC hace por
su cuenta al conectar y al montar) no reciben método, porque nombran a las
otras acciones. Cuando el nombre de una acción choca con una palabra del
lenguaje o con un nombre de `BarcTool` o del nodo de ROS 2, el método se llama
`<action>_action`.

## Primero: ¿driver propio o adaptador?

| Camino | Cuándo | Qué escribes |
|--------|--------|--------------|
| **Adaptador** | La herramienta ya tiene un driver de ROS 2, de su fabricante o de la comunidad. | Un nodo corto que traduce cada acción de BARC a una acción, tópico o servicio del driver, y la respuesta del driver a un resultado. |
| **Driver desde cero** | No existe nada. | Un nodo que habla con el hardware: un puerto serial, USB, la biblioteca del fabricante. |

**Busca primero un driver.** Un adaptador es corto, el driver ha sido probado
por otros y sigue sirviendo fuera de BARC. Ambos caminos usan la misma
plantilla y, para BARC, son lo mismo.

Ejemplos funcionales, en `barc_tool_examples`:

| Ejemplo | Camino | Python | C++ |
|---------|--------|--------|-----|
| Destornillador con torque (hardware simulado) | Desde cero | `scripts/screwdriver.py` | `src/screwdriver.cpp` |
| Pinza sobre `parallel_gripper_controller` (driver de ros2_control sobre hardware simulado, mock) | Adaptador | `scripts/gripper_adapter.py` | `src/gripper_adapter.cpp` |

### Qué es un adaptador

El ejemplo de la pinza muestra el patrón completo. El "driver del fabricante"
es el `parallel_gripper_controller` de ros2_control, que aquí corre sobre
hardware simulado (`gripper_driver/gripper_driver.launch.py`), así que funciona
en cualquier máquina. El driver no sabe nada de BARC. El adaptador:

- **Traduce cada acción a una del driver.** `open`, `close` y `close_to` se
  convierten en una meta de `control_msgs/action/ParallelGripperCommand`, y la
  respuesta del driver (`reached_goal`, `stalled`, la posición) se convierte en
  el resultado: `opening` (mm), `gripped` (una pieza la detuvo antes de la
  meta) y `reached`.
- **Traduce el estado del driver al de BARC.** Lee los `joint_states` del driver
  y publica la apertura en vivo con `set_value`.
- **Está listo solo con el driver arriba.** Cuando el driver no responde o
  desaparece, el estado pasa a "waiting for the driver" y sus acciones se
  rechazan. Preguntar al grafo de ROS si existe la acción del driver no basta
  para saber que el driver está vivo: el grafo puede tardar mucho más en notar
  un proceso que murió. El adaptador también vigila algo que el driver publica
  todo el tiempo (aquí `joint_states`), y con más de 1 s sin eso da al driver
  por desaparecido.
- **En el paro, cancela la meta del driver.** La pinza se detiene donde está;
  el adaptador no le envía ningún otro comando.
- **Toma como parámetros dónde está el driver** (`gripper_action`, `joint`,
  `joint_states`, `max_opening_mm`, `max_effort`): la ficha los fija con
  `params` en cada instalación, sin tocar el código.
- **Deja la simulación al driver.** Que la pinza sea real o simulada lo decide
  cómo se lanza el driver, no el adaptador.

Lo que cambia de un adaptador a otro es solo la traducción: el tipo de la
acción, el tópico o el servicio del driver, y cómo se convierten las unidades.

## La plantilla

Las líneas marcadas `BARC` son el enlace con BARC y son iguales en toda
herramienta. Todo lo demás es tuyo.

### Python

```python
#!/usr/bin/python3
from barc_tool_sdk import BarcTool, ToolError, run      # BARC

# Your imports: whatever the tool needs
import serial


class MyTool(BarcTool):

    def __init__(self):
        super().__init__("my_tool")                  # BARC: the sheet's driver.node
        # Yours: connect to the hardware
        self.port = serial.Serial("/dev/ttyUSB0", 115200)
        self.set_ready(True)                         # BARC: actions may come now

    @BarcTool.action("grip")                         # BARC: one method per sheet action
    def grip(self, goal):
        ...                                          # yours
        if goal.stopped:                             # cancelled, the stop or shutdown
            raise ToolError("stopped")               # the text reaches the operator
        goal.feedback(0.5, "closing")                # progress 0..1
        return {"force": (12.5, "N"), "gripped": True}   # the sheet's `results`

    def on_estop(self):                              # BARC: mandatory
        self.port.write(b"STOP\n")                   # yours: make it safe, AT ONCE


def main():
    run(MyTool)                                      # BARC
```

### C++

```cpp
#include <barc_tool_sdk/barc_tool.hpp>               // BARC

class MyTool : public barc_tool_sdk::BarcTool
{
public:
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  MyTool() : BarcTool("my_tool")                      // BARC: the sheet's driver.node
  {
    // Yours: connect to the hardware
    register_action("grip", [this](Goal & g) {return grip(g);});   // BARC
    set_ready(true);                                  // BARC
  }
  void on_estop() override { /* yours: make it safe, AT ONCE */ }  // BARC: mandatory

private:
  Result grip(Goal & goal)
  {
    if (goal.stopped()) {return Result::fail("stopped");}
    goal.feedback(0.5, "closing");
    return Result::ok({{"force", 12.5, "N"}, {"gripped", true}});
  }
};

int main(int argc, char ** argv) {return barc_tool_sdk::run<MyTool>(argc, argv);}   // BARC
```

## La API

Los mismos nombres en ambos lenguajes:

| Python | C++ | Qué es |
|--------|-----|--------|
| `@BarcTool.action("name")` | `register_action("name", handler)` | Registra el método de una acción de la ficha. En C++ el manejador es una `std::function<Result(Goal &)>`. |
| `goal.action`, `goal.value`, `goal.has_value` | `goal.action`, `goal.value`, `goal.has_value` | Lo que se pidió. `value` está en la unidad de la ficha, ya verificado contra el rango de la ficha. En Python `value` es `None` cuando no se dio ninguno; en C++ es `0.0` y `has_value` es falso. |
| `goal.timeout` | `goal.timeout` | [s] en que BARC cancelará la acción; 0 significa sin límite. |
| `goal.stopped` | `goal.stopped()` | Si la acción debe terminar ya: fue cancelada (BARC también cancela al llegar al timeout), el paro está enclavado, o el nodo se está cerrando. |
| `goal.wait(s)` | `goal.wait(s)` | Duerme, pero despierta en cuanto `stopped` es verdadero: devuelve `False` / `false` cuando fue detenida, `True` / `true` cuando pasó el tiempo. Úsalo en lugar de `sleep`. |
| `goal.feedback(p, status)` | `goal.feedback(p, status)` | Avance 0..1 (negativo: no se puede saber) y lo que está haciendo. |
| devolver un `dict` | `Result::ok({...})` | Terminó, con sus valores con nombre. C++ también admite un mensaje: `Result::ok(values, message)`. |
| `raise ToolError("...")` | `Result::fail("...")` | No pudo. El texto, en inglés, es para el operador. |
| `set_ready(bool)` | `set_ready(bool)` | Si puede recibir acciones (hardware encontrado, HOME hecho...). |
| `set_status("...")` | `set_status("...")` | Una línea corta para el operador. |
| `set_value(name, v, unit)` | `set_value(name, v, unit)` | Una lectura en vivo para la pestaña Herramienta: un número, un bool o un texto. La primera vez que se fija un nombre se fija su lugar en la lista. |
| `clear_value(name)` | `clear_value(name)` | Deja de mostrar una lectura en vivo. |
| `set_fault("...")` / `set_fault("")` | lo mismo | Por qué no puede funcionar, en inglés; `""` cuando vuelve a estar bien. Mientras hay una falla, las acciones se rechazan y el estado dice que no está listo. |
| `self.simulated` | `simulated()` | `true` en el simulador: el nodo simula su hardware. |
| `self.tool_name` | `tool_name()` | La ficha que implementa. |
| `self.estop` | `estop()` | Si el paro está enclavado ahora. |
| `self.context.ok()` (el propio de rclpy) | `running()` | Si ROS sigue arriba para este nodo; falso mientras se cierra. |
| `on_estop()` | `on_estop()` | **Obligatorio.** Se llama cada vez que el paro se enclava. |
| `on_shutdown()` | `on_shutdown()` | Opcional. El nodo se está cerrando (BARC quitó la herramienta, o Ctrl+C). |
| `run(MyTool)` | `run<MyTool>(argc, argv)` | El final de `main()`: levanta el nodo y lo hace girar hasta que se cierra. |

Un nodo que no define `on_estop()` no arranca: en Python el constructor lanza
`TypeError`, en C++ la clase no compila (el método es virtual puro).

Los valores con nombre de un resultado pueden ser:

- **En Python:** un número o un bool (`1` / `0`), un par `(number, "unit")`, o
  un texto.
- **En C++:** `{"name", 1.2, "N·m"}`, `{"name", true}` o `{"name", "text"}`.

Python y C++ mantienen el mismo contrato, y las mismas pruebas sujetan a ambos
(`barc_tool_examples/test/test_contract.py`).

## Lo que el SDK hace por ti

| | Nombre | Qué hace |
|---|--------|----------|
| Recibir acciones | Acción `~/execute` (`barc_interfaces/action/ToolAction`) | Toda meta se acepta, y un rechazo es una meta abortada cuyo resultado lleva el motivo (una meta rechazada llegaría al cliente sin mensaje). El método corre mientras los demás siguen: en Python como callback del servidor de acciones en un grupo reentrante sobre un ejecutor multihilo, en C++ en un hilo iniciado para la meta; por eso tus métodos pueden bloquear. |
| Informar el estado | `~/state` (`barc_interfaces/msg/ExternalToolState`, enclavado) | En cada cambio y cada 0.5 s: BARC toma más de 1 s de silencio como un nodo que desapareció. Lleva el nombre de la ficha (`tool`), las acciones atendidas (ordenadas), `ready`, `busy`, `simulated`, `status`, los valores en vivo y el `fault`. `ready` es verdadero solo mientras dijiste que estaba listo y no hay falla. |
| El paro | Se suscribe a `/system_state` | Cuando `estop_latched` pasa a verdadero: `goal.stopped` pasa a verdadero y se llama a `on_estop()` una vez, sin esperar a que BARC cancele (por si BARC es la parte que falló). El SDK no interrumpe un método en ejecución: el método tiene que terminar por sí mismo. |
| La simulación | Parámetro `simulated` (por defecto false) | `self.simulated` / `simulated()`. |
| La ficha | Parámetro `tool` (por defecto vacío) | `self.tool_name` / `tool_name()`. |

`~` es el nombre del nodo: con `super().__init__("my_tool")`, BARC habla con
`/my_tool/execute` y lee `/my_tool/state`. Ese es el `node` del bloque `driver`
de la ficha.

**Cuando se rechaza una acción**, en este orden, con el mensaje en el
resultado:

| Motivo | Mensaje |
|--------|---------|
| La acción no es una que el nodo registró | `'<action>' is not an action of this tool: <the actions, comma separated>` |
| El paro está enclavado | `the stop is latched` |
| Hay una falla | `the tool has a fault: <fault>` |
| No se llamó a `set_ready(true)`, o se retiró | `the tool is not ready` |
| Otra acción está en ejecución | `another action is running` |

**Cómo termina una acción.** Cuando tu método retorna, la meta tiene éxito con
sus valores. `ToolError` (o `Result::fail`) la termina abortada, con el texto
como mensaje. Cualquier otra excepción en tu método se registra, termina la
meta abortada con el mensaje `'<action>' failed: <the error>`, y el nodo sigue
arriba; una excepción en `on_estop()` también se registra y el nodo sigue
arriba. Cuando se pidió una cancelación, la meta termina cancelada con
`success` en falso, y el mensaje `cancelled` salvo que tu método diera uno.

## Lo que es libre

Todo lo demás:

- tus imports y bibliotecas;
- cómo hablas con el hardware;
- tus propios tópicos, servicios, parámetros, temporizadores e hilos;
- otros nodos tuyos;
- un archivo de lanzamiento que levanta varias piezas.

El SDK no se mete en nada de eso.

**Las únicas reglas:**

1. El nodo **nunca mueve el brazo**. Lo mueve la rutina, a través de BARC.
2. `on_estop()` deja la herramienta segura **de inmediato**: corta motores,
   libera presión, apaga la herramienta. No espera y no pregunta.
3. Una acción larga revisa `goal.stopped` (o usa `goal.wait()`) en cada vuelta
   de su ciclo, y termina con un error cuando fue detenida.
4. Una acción es un gesto: hace una cosa y termina. Las decisiones (reintentar,
   o elegir otro camino) corresponden a la rutina, que lee el resultado.

## Simulación

BARC lanza tu nodo con `simulated:=true` en el simulador. Tu nodo decide qué
significa eso:

- simular el hardware, como el destornillador de ejemplo;
- o hablar con su modelo en Gazebo, si lo tiene;
- o decir con `set_fault(...)` que no puede simularse.

Sin el hardware y sin una simulación, lo correcto es decirlo con `set_fault`
(como hace el destornillador de ejemplo) y no fingir estar listo.

## Tu paquete

**Python** (`ament_python`). En `package.xml`:

```xml
<exec_depend>rclpy</exec_depend>
<exec_depend>barc_tool_sdk</exec_depend>
```

y el nodo como entrada `console_scripts` en `setup.py`, como cualquier nodo de
ROS 2.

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
espacio de trabajo cargado sobre el de BARC.

## Cómo lo inicia BARC

En la ficha, `driver.start` es la lista de lo que tu herramienta necesita en
ejecución. Cada entrada es una de:

| Entrada | Para |
|---------|------|
| `run: {package, executable}` | Tu nodo, o cualquier nodo de ROS 2. |
| `launch: {package, file}` | Un archivo de lanzamiento, que puede levantar varias piezas (el driver del fabricante con sus controladores). |
| `command: [...]` | Cualquier programa que no es ROS 2: un script, un puente serial, un servidor. |

Cada entrada puede llevar:

- `name`, una etiqueta (por defecto: el ejecutable, el archivo de lanzamiento,
  o `commandN`); los nombres deben ser distintos dentro de una ficha;
- `args`, `params` o `env`: para `run`, `args` es una lista de argumentos de
  línea de comandos y `params` fija parámetros del nodo; para `launch`, `args`
  es un mapa de argumentos de lanzamiento y no hay `params`; un `command` lleva
  sus argumentos en el propio `command`;
- `ready`: cómo sabe BARC que esa pieza está arriba. Uno de `node`, `action`,
  `topic` o `service` (un nombre completo que aparece en el grafo de ROS), o
  `alive: <s>` (el proceso sigue en ejecución pasados esos segundos). Sin
  `ready`, es `alive: 1.0`.

El bloque también tiene `ready_timeout` [s], por defecto 15: el tiempo para que
todo se levante y para que el nodo diga que está listo.

**Lo que BARC pasa a cada entrada**, para que sepa si corre en el simulador y
para qué ficha:

| Entrada | Cómo |
|---------|------|
| `run` | Los parámetros `simulated` (`true` / `false`) y `tool` (el nombre de la ficha), después de los `args` de la entrada y antes de sus `params`. El SDK los lee por ti. |
| `launch` | Los argumentos `simulated:=` y `tool:=`. Un archivo de lanzamiento que no los declara los ignora; uno que los declara puede elegir, por ejemplo, hardware simulado. |
| Todas, `command` también | Las variables de entorno `BARC_SIMULATED` (`1` / `0`) y `BARC_TOOL`. |

Cada entrada corre en su propio grupo de procesos: cuando se detiene, la señal
llega a todo lo que lanzó (el nodo detrás de `ros2 run`, cada nodo de un
archivo de lanzamiento).

**El orden de BARC:**

- **Al montar**, lanza las entradas en orden, cada una cuando la anterior está
  lista, luego espera a que el estado de tu nodo diga `ready` y verifica que el
  nodo atienda todas las acciones de la ficha. Lo hace en un hilo, así que el
  montaje responde de inmediato y el estado dice "starting" hasta que la
  herramienta está arriba. Lo que no se levanta deja la herramienta montada y
  no lista, y sus acciones se rechazan con el motivo.
- **Al quitarla**, cancela lo que está en ejecución y detiene las entradas en
  orden inverso: SIGINT al grupo, como un Ctrl+C (así `run()` se cierra limpio
  y llama a `on_shutdown()`); cuando sigue ahí tras 10 s, SIGTERM; y 3 s
  después, SIGKILL. Una herramienta se cambia solo con el brazo en IDLE o
  DISABLED, con el paro liberado y sin ninguna acción de la herramienta en
  ejecución; de lo contrario el cambio se rechaza.
- **Si algo ya estaba en ejecución** (una entrada cuyo `ready` ya se cumple
  antes de iniciarla, que no sea `alive`), BARC lo usa y no lo detiene.
- **Sin `start`**, BARC no lanza nada: tú levantas el nodo y BARC lo espera.

`barc_tool_manager` lanza las entradas con el mismo código que usa `check`.
Espera a conocer el puerto del brazo antes de lanzarlas, porque `simulated`
depende de él; cuando el puerto cambia entre el simulador y el brazo real, las
detiene y las lanza de nuevo con el otro valor. Mientras corren, anota sus
grupos de procesos en `barc_tool_groups_<uid>` en la carpeta temporal; si
`barc_tool_manager` muere de forma abrupta, `stop.sh`, o el siguiente
`barc_tool_manager` al arrancar, las baja (SIGINT, y SIGKILL tras 3 s).

## Probarla

### Con `check`: como lo hará BARC

```bash
ros2 run barc_tool_sdk check my_tool          # the sheet in the library
ros2 run barc_tool_sdk check path/to/the_sheet.yaml
```

`check` hace con tu herramienta lo que hace BARC, en un dominio de ROS propio
(para que su paro de prueba nunca llegue a un BARC en ejecución), y escribe un
informe: `✓` como debe ser, `!` funciona pero revísalo, `✗` BARC no podría
trabajar con ella. Termina con 1 cuando hay algún `✗`, y con 2 cuando no se
encuentra la ficha. En orden:

1. **La ficha:** el bloque `driver` y las acciones, con cada error dicho donde
   está. Avisa cuando la ficha no tiene `info` o no tiene `mount`.
2. **El inicio:** las entradas `start` en orden, cada una cuando la anterior
   está lista. La salida de cada una va a un archivo (`<entry name>.log`), para
   leerlo cuando algo no se levanta.
3. **El estado:** que llega, que vuelve a llegar dentro de 1 s, que dice el
   nombre de la ficha, y que está listo, sin falla, dentro de `ready_timeout`.
4. **Las acciones:** que el nodo atiende todas las acciones de la ficha
   (atender una que la ficha no tiene es un `!`).
5. **Una acción que no existe:** que se rechaza con un motivo.
6. **Ejecutar las acciones:** en el simulador, todas las acciones de la ficha
   en su orden, con su valor por defecto (o la mitad de su rango). Cada una
   debe terminar dentro de su `timeout` y devolver los `results` de la ficha,
   con sus unidades.
7. **El paro y la cancelación:** cuando una acción duró al menos 0.4 s, se
   enclava el paro en medio de la más larga, que debe terminar en menos de 1 s
   (esa misma acción se cancela después, y debe terminar cancelada). Cuando
   alguna acción se ejecutó, también verifica que con el paro enclavado una
   acción se rechaza, y que las acciones vuelven a funcionar una vez liberado.
8. **El cierre:** detiene las entradas en orden inverso con SIGINT; cada una
   debe terminar por sí misma en menos de 10 s, sin dejar procesos sueltos.

| Opción | Qué hace |
|--------|----------|
| `--real` | `simulated:=false`, con el hardware real: no se ejecuta ninguna acción salvo las que pidas con `--action`. |
| `--action NAME[=VALUE]` | Ejecuta esa acción (se puede repetir). Sin ninguna, en el simulador ejecuta todas. |
| `--no-start` | La herramienta ya está en ejecución (la levantaste tú): no lanza nada y usa el dominio actual. **Su paro de prueba se publica en ese dominio: no lo uses con BARC en ejecución.** |
| `--domain N` | El dominio de ROS en que lanzarla (por defecto: el primero libre de 120 a 199; cada verificación retiene su dominio con un archivo de bloqueo en la carpeta temporal, así que verificaciones simultáneas nunca comparten uno). |
| `--logs DIR` | Dónde dejar la salida de cada entrada (por defecto: una carpeta temporal). |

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

Las pruebas de `barc_tool_examples/test/test_contract.py` hacen el papel de BARC
con los dos ejemplos, en ambos lenguajes. Para el destornillador:

- leen el estado y que vuelve a llegar mientras nada cambia;
- piden acciones, y verifican que una desconocida se rechaza con su motivo;
- verifican que se ejecuta una acción a la vez;
- cancelan;
- prueban el paro sin que BARC cancele, el rechazo mientras está enclavado y la
  recuperación una vez liberado;
- prueban el nodo sin su hardware.

Para el adaptador verifican que espera a su driver, que mueve la pinza a través
de él, y que nota cuando el driver desaparece.

Copia ese archivo para probar tu herramienta. La prueba lanza el driver como lo
hará BARC con una entrada `launch` de `start`: en su propio grupo de procesos,
y lo detiene con SIGINT a todo el grupo, así que no queda ningún nodo suelto.

`barc_tool_examples/test/test_check.py` ejecuta `check` sobre las fichas de los
ejemplos, en ambos lenguajes, y sobre herramientas rotas (una acción que el
nodo no atiende, un nodo que nunca aparece): sirve como modelo para una prueba
de tu herramienta.

## Pruebas del paquete

```
colcon test --packages-select barc_tool_sdk
```

Las pruebas son `test_python_sdk.py`, `test_new_tool.py`, `test_sheet.py` y
`test_flake8.py`. Que lo que escribe `new_tool` compile y corra se prueba en
`barc_tool_examples` (`test_generated.py`), donde el SDK está instalado.
