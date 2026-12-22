> English version: [../../en/packages/barc_routine_logic.md](../../en/packages/barc_routine_logic.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_routine_logic

La lógica de las rutinas, compartida por el nodo que las carga (`routine_manager`)
y el nodo que las ejecuta (`motion_controller`): el lenguaje de expresiones, el
lugar del valor de una señal dentro de su mensaje, y el compilador que convierte
un archivo de rutina en la lista plana de pasos que se ejecuta. El paquete no
tiene nodo ni grafo de ROS 2. Contiene solo lo que ambos lados deben leer de la
misma manera.

Lo que una rutina puede escribir, visto desde el operador, está en
[`barc_routine_manager.md`](barc_routine_manager.md). Esta página describe el
código.

## Quién lo usa

| Paquete | Qué toma |
|---------|---------------|
| `barc_routine_manager` | `compile_routine`, `uses_logic`, `HEADER_KEYS` (de `program`), y `expr` |
| `barc_motion_controller` | `expr` (`E`, `EvalError`, `UNKNOWN`), `fields`, `show`, y `forbidden_pub` (de `program`) |
| `barc_signal_examples` (pruebas) | `compile_routine` |

`program.py` exporta `compile_routine`, `uses_logic`, `forbidden_pub`,
`Compiled`, `HEADER_KEYS` y las tres tuplas `FORBIDDEN_PUB_*`. Los demás módulos
son internos a la compilación.

## Módulos

Todas las rutas están bajo `barc_routine_logic/barc_routine_logic/`.

| Módulo | Responsabilidad |
|--------|----------------|
| `program.py` | La entrada. `compile_routine(doc, joint_names, home, resolve_type)` entrega un `Compiled`; `uses_logic(doc)` dice si un archivo usa algo del paquete. Fija el orden de una compilación: encabezado, luego los puntos, luego las subrutinas y los pasos de las vigilancias. |
| `language.py` | Las palabras del archivo de rutina compartidas por el encabezado y los pasos: las claves de lógica y sus claves extra (`LOGIC_KEYS`), las claves de guarda, las tablas de lo que una versión posterior puede traer (vacías), los números de un punto que pueden ser expresiones, la regla de un nombre y la forma de un paso compilado. |
| `header.py` | La lectura del encabezado: `signals:`, `variables:` y `subroutines:`, los nombres de pose que declaran `read_pose` y `capture`, el rechazo de la recursión y `forbidden_pub`. |
| `steps.py` | Los pasos: una sola clase, `_Ctx`, que emite la lista plana con sus saltos. Una sola clase porque sus emisores comparten el estado de una compilación (la lista, los nombres en alcance, los bucles abiertos, las llamadas por parchar). |
| `expr.py` | El lenguaje de expresiones: tokenizador, analizador sintáctico, verificador de tipos y evaluador, en un solo archivo porque comparten un solo tipo de árbol y otros paquetes lo usan como un único espacio de nombres. |
| `fields.py` | Dónde está el valor de una señal dentro de su mensaje: hallar el tipo de un campo, leerlo de un mensaje, escribirlo en uno nuevo, y poses completas. |
| `show.py` | `show(value)`: un valor como texto para quien observa la rutina en ejecución. |

## El lenguaje de expresiones

### No es Python

`expr.py` analiza su propia gramática pequeña y recorre el árbol por sí mismo.
Nada llega a `eval`. Una expresión lee señales, variables, poses y el tiempo y
calcula un valor. No puede llamar, importar ni escribir nada. Las funciones son
una tabla fija, `FUNCTIONS`, con 23 entradas: `known`, `abs`, `floor`, `ceil`,
`sqrt`, `round`, `min`, `max`, `clamp`, `pow`, `hypot`, `sin`, `cos`, `tan`,
`asin`, `acos`, `atan2`, `deg`, `rad`, `str`, `contains`, `startswith` y
`time`. Las funciones de ángulo trabajan en grados (`sin`, `cos`, `tan`, `deg`,
`rad`; `asin`, `acos` y `atan2` devuelven grados). `round` redondea las mitades
alejándose de cero.

Hay cuatro tipos: `boolean`, `number`, `string` y `pose`. Una pose tiene 14
campos (`POSE_FIELDS`): `x`, `y`, `z`, `roll`, `pitch`, `yaw`, `j1` a `j6`,
`stamp` y `hit`; `hit` es el único booleano. Las palabras que un nombre no puede
tomar (señales, variables, poses, subrutinas, parámetros) están en `RESERVED`:
las palabras clave, las funciones y las claves del formato de rutina.

El trabajo se hace en tres pasos, en momentos distintos:

| Paso | Cuándo | Resultado |
|------|------|--------|
| `parse(text)` | al cargar | un árbol, o `ExprError` |
| `check(tree, env)` | al cargar | su tipo, o `ExprError`. `env` asigna a cada nombre un `Symbol(type, sub)`; `sub` marca una señal que la rutina lee, a la que se aplica `known()`. `compile_expr(text, env, want, where)` hace ambos y exige el tipo `want`. |
| `evaluate(tree, lookup, unknowns)` | durante la ejecución | un valor, `UNKNOWN`, o `EvalError` |

`condition(tree, lookup)` evalúa una decisión, y `value(tree, lookup)` evalúa
un valor que la rutina necesita. `literal(v)` convierte un valor YAML en el
texto de expresión que lo devuelve.

### Valores desconocidos

Quien llama proporciona `lookup`; este devuelve `UNKNOWN` para una señal que
aún no tiene mensaje o cuyo último mensaje es más antiguo que el `stale` de la
señal (lo hace `signals.py` de `motion_controller`). `UNKNOWN` no es un tercer
valor de verdad. La comparación o referencia booleana en que aparece es falsa
justo donde aparece (`_truth`), de modo que `not deadman` es verdadero cuando
se pierde la señal del hombre muerto, y una vigilancia sobre ella se dispara.
Las reglas, tal como las aplica `evaluate`:

- Una comparación con un lado `UNKNOWN` es falsa. `and`, `or` y `not` toman
  `UNKNOWN` como falso.
- La aritmética y las llamadas a función con un argumento `UNKNOWN` dan
  `UNKNOWN`. Las excepciones son `contains` y `startswith`, que dan falso, y
  `known`, que lo prueba.
- `condition` convierte un `UNKNOWN` en la cima en falso.
- Donde se necesita un valor (para publicar, para asignar), `value` lanza
  `EvalError` nombrando las señales que eran desconocidas.
- `UNKNOWN` no tiene valor de verdad propio: `bool(UNKNOWN)` lanza
  `TypeError`, de modo que no puede usarse como uno por accidente.

La división y el resto por cero, y los argumentos fuera del dominio de una
función (`sqrt` de un número negativo, `asin` o `acos` fuera de [-1, 1]),
lanzan `EvalError`.

## Campos y poses

`fields.py` lee la descripción propia de las clases de mensaje
(`get_fields_and_field_types`), de modo que sirve cualquier tipo de mensaje
instalado, no una lista de conocidos. Una señal da un tipo (`pkg/msg/Name`) y
una ruta de campo (`ranges[0]`, `pose.position.z`).

| Función | Qué |
|----------|------|
| `load_type(name)` | la clase del mensaje, o `FieldError` |
| `parse_path(path)`, `field_type(cls, path)` | la ruta leída en segmentos y el tipo de rutina de su campo |
| `extract(msg, path)`, `build(cls, path, value)` | leer un mensaje recibido, construir un mensaje para publicar |
| `value_type(type, field)` | el tipo de rutina de una señal |
| `default_field(type, field)` | el campo que lee o escribe una señal: el dado, `data` por defecto, y vacío para una pose completa |
| `pose_of(...)`, `pose_msg(...)` | una pose completa a partir de un mensaje, y hacia él |
| `quat_to_rpy_deg`, `rpy_deg_to_quat`, `empty_pose` | auxiliares de las funciones de pose |

Tres tipos se leen y escriben completos como una pose cuando la señal no da
campo (`POSE_TYPES`): `geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped`
y `sensor_msgs/msg/JointState` (las seis juntas, por los nombres de junta del
modelo). Para los demás tipos `value_type` necesita un campo, salvo los tipos
`std_msgs`, que por defecto usan `data`.

`show(value)` devuelve `(text, known)`. Desconocido es `("", False)`. No
convierte unidades: el texto está en las unidades que usan las expresiones,
metros para `x`, `y`, `z` de una pose y grados para sus ángulos y juntas, de
modo que lo que se lee en pantalla es lo que compara una condición.

## El encabezado

`compile_routine` lee, en este orden: `signals:`, `variables:`,
`subroutines:`, los nombres de pose (`read_pose` y `capture` declaran una
variable de pose al escribirse) y la verificación de recursión; el encabezado
`watch:` se lee junto con los pasos. Todo problema se
encuentra al cargar y se dice con el paso en que está, de modo que una rutina
que no puede ejecutarse se rechaza antes de que se mueva.

- Señales: `sub` o `pub` (una de las dos), `type`, `field`, `stale` [s] (solo
  para una señal que lee) y `qos` (`reliable`, `best_effort` o `latched`;
  `reliable` por defecto). Un nombre son letras minúsculas, dígitos y `_`,
  comienza con una letra y no está reservado.
- La escritura está limitada por `forbidden_pub(topic, type)`: rechaza los tipos
  de mensaje que comienzan con `barc_interfaces/` o `arm_interfaces/`, los
  tópicos de `FORBIDDEN_PUB_TOPICS` y los que comienzan con uno de
  `FORBIDDEN_PUB_PREFIXES` (`/arm_`, `/ui/`, `/barc/`), de modo que ninguna
  señal arma el brazo, libera un paro ni cambia un modo.
- Variables: el valor inicial es un número, `true`/`false` o texto, y eso fija
  el tipo.
- Subrutinas: claves `params`, `locals`, `returns`, `steps`, `description`;
  `returns` es uno de `number`, `boolean`, `string`, `pose`. Sus parámetros y
  locales pasan a las variables con la subrutina como alcance. Una subrutina
  puede llamar a otras, nunca a sí misma, directamente ni a través de otra
  (`_check_recursion`), de modo que la pila de llamadas nunca es más profunda
  que el número de subrutinas.
- Vigilancias: claves `when`, `do`, `then`, `resume_when`, `description`.

`LATER_STEPS`, `LATER_POINT_KEYS` y `LATER_HEADER` son tablas de palabras
reconocidas pero rechazadas con la versión que las traería. Las tres están
vacías, de modo que ninguna palabra se rechaza por ellas.

## Los pasos compilados

`compile_routine` devuelve un `Compiled`:

| Campo | Qué |
|-------|------|
| `signals` | un dict por señal: `name`, `dir` (`sub` o `pub`), `topic`, `type`, `field` (resuelto por `default_field`), `stale`, `qos`, `value_type` |
| `variables` | un dict por variable: `name`, `type`, `initial`, `scope`, `param`. Las del encabezado, cada pose declarada por `read_pose` o `capture`, y los parámetros y locales de cada subrutina |
| `steps` | la lista plana que se ejecuta |
| `header_problems` | lo que está mal fuera de los pasos |
| `step_problems` | `(index into steps, reason)` |
| `one_to_one` | si `steps[i]` es el `points[i]` del archivo; falso una vez que se aplanó un bloque, una subrutina o los pasos de una vigilancia |
| `watches` | un dict por vigilancia: `when`, `action` (`pause`, `stop` o `steps`), `resume_when`, `resume`, `entry` |

Un paso es un dict con `kind` (`move`, `tool` o `logic`), `op`, `condition`,
`seconds`, `has_timeout`, `names`, `exprs`, `jump_to`, `text`, `label`,
`depth`, `src`, `scope` (la subrutina; vacío para los puntos), `motion`,
`stop_when` y `capture`. El `op` de un paso de lógica es uno de `WAIT`,
`WAIT_UNTIL`, `SET`, `PUBLISH`, `END`, `FAIL`, `READ_POSE`, `JUMP`, `BRANCH`,
`LOOP`, `CALL`, `RETURN`, `MOVE_BY`, `PAUSE` o `NONE` (un paso que no se pudo
compilar; su problema está en `step_problems`).

Los bloques se convierten en saltos. `wait_until` con `on_timeout`:

```
i    WAIT_UNTIL cond, timeout -> i+2
i+1  JUMP -> after
i+2  ...the on_timeout steps (depth + 1)...
after
```

`if`, `while`, `break`, `continue`:

```
i    BRANCH cond -> B          (jumps when cond is false or unknown)
     ...then (depth + 1)...
     JUMP -> after             (only with an else)
B    ...else (depth + 1)...
after

head LOOP cond, [max_passes] -> after   (out when false, or at max_passes,
     ...do (depth + 1)...                as a break: the routine goes on)
     JUMP -> head              (break: JUMP -> after; continue: JUMP -> head)
after
```

Con subrutinas o vigilancias que tienen pasos, los puntos terminan con un
`JUMP` que las salta, que es el final de la vuelta. Cada subrutina sigue,
terminando en un `RETURN`, y luego los pasos de cada `watch` con pasos, cada uno
terminando en un `RETURN` etiquetado "(end of watch k)". `CALL` lleva sus
argumentos en `names`/`exprs` (calculados con los nombres del llamador), la
variable que recibe el resultado en `text`, y el primer paso de la subrutina en
`jump_to`. `break` y `continue` pertenecen al `while` más interno de la misma
subrutina.

Otras reglas de la compilación:

- Todo número de un punto puede ser una expresión (`POINT_NUMBERS`, los grupos
  `position`, `orientation_rpy` y `aux_position`), y un punto puede tomar `at:`
  una pose. El punto es un movimiento cuyos `names`/`exprs` llevan lo que es
  una expresión, con 0 en su lugar en `src`. Un punto calculado es cartesiano.
- `move_by` es un paso `MOVE_BY`: sus magnitudes en `names`/`exprs`, el marco
  (`base` o `tool`) en `text`, el movimiento (`LIN` o `PTP`) en `motion`.
- `wait`, `timeout` y `max_passes` pueden ser una expresión, que va en
  `exprs[0]`. Un `wait` o `timeout` literal va en `seconds`.
- Un punto o un `move_by` con `stop_when` lo lleva, y su `capture`, en el paso.
  `capture` necesita `stop_when`.
- `pause` es un paso `PAUSE`.
- `home` se compila en un movimiento `PTP` a las juntas que se pasan a
  `compile_routine` como `home`.
- Un valor en `set` o `publish`: para un destino de tipo cadena una cadena YAML
  es texto literal; en otro caso es una expresión; `{expr: ...}` siempre lo es.
  Todo viaja como texto de expresión, y el ejecutor lo analiza de nuevo con el
  mismo módulo.
- `set` escribe solo variables de la rutina; `publish` escribe solo señales
  `pub`; ninguno escribe `tcp` ni una señal que la rutina lee.

## Pruebas

`colcon test --packages-select barc_routine_logic` ejecuta 31 pruebas:

| Archivo | Pruebas | Qué |
|------|-------|------|
| `test/test_expr.py` | 13 | gramática y precedencia, tipos al cargar, las reglas de valores desconocidos, cadenas, funciones, errores de ejecución, campos de pose, palabras reservadas |
| `test/test_program.py` | 15 | el compilador sobre una rutina de ejemplo y sobre cada rechazo: problemas de encabezado, problemas de pasos, saltos, subrutinas, puntos calculados y `move_by`, vigilancias y movimientos con guarda, `forbidden_pub`, y la lectura, construcción e ida y vuelta de campos y poses |
| `test/test_show.py` | 2 | `show` de valores y de una pose |
| `test/test_flake8.py` | 1 | flake8, reglas `F` y `E9`, sobre el paquete |

Se leen tipos de mensaje reales (`std_msgs`, `sensor_msgs`, `geometry_msgs`), de
modo que las pruebas necesitan un ROS 2 con el entorno cargado.
