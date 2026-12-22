> English version: [../../en/barc/routines_guide.md](../../en/barc/routines_guide.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Escribir rutinas: una guía

Cómo escribir a mano una rutina de BARC, desde un primer archivo con tres
puntos hasta rutinas que leen sensores, deciden, repiten, llaman subrutinas y
reaccionan mientras el brazo se mueve. Enseña en orden: cada sección usa solo lo
que explicaron las anteriores. Cada función, paso y clave del lenguaje está
listada en la referencia del final, así que esta página también se puede leer
como un manual.

Esta página es una guía práctica. Las reglas exactas del formato y del lenguaje
están en las páginas de los paquetes:
[barc_routine_manager](../packages/barc_routine_manager.md) ("The format" y
"Signals and logic") y [barc_routine_logic](../packages/barc_routine_logic.md)
(el código del lenguaje). Lo que el lenguaje no hace está en
[not_done.md](not_done.md). La entrada a todas las páginas del manual es
[el índice](../index.md).

Contenido:

1. [Qué es una rutina](#1-what-a-routine-is)
2. [Una primera rutina](#2-a-first-routine)
3. [El archivo, clave por clave](#3-the-file-key-by-key)
4. [Movimientos](#4-moves)
5. [Pasos de herramienta](#5-tool-steps)
6. [Lógica: la idea](#6-logic-the-idea)
7. [Señales: hablar con otros nodos](#7-signals-talking-to-other-nodes)
8. [Variables](#8-variables)
9. [Expresiones](#9-expressions)
10. [Los pasos de lógica](#10-the-logic-steps)
11. [Bloques: `if` y `while`](#11-blocks-if-and-while)
12. [Puntos calculados y `move_by`](#12-computed-points-and-move_by)
13. [Dónde está el brazo: `tcp` y `read_pose`](#13-where-the-arm-is-tcp-and-read_pose)
14. [Subrutinas](#14-subroutines)
15. [Reaccionar mientras el brazo se mueve](#15-reacting-while-the-arm-moves)
16. [Terminar, fallar y qué ve el operador](#16-ending-failing-and-what-the-operator-sees)
17. [Tres rutinas completas](#17-three-complete-routines)
18. [Errores que el cargador detecta, y dos que no](#18-mistakes-the-loader-catches-and-two-it-cannot)
19. [Lo que una rutina no puede hacer](#19-what-a-routine-cannot-do)
20. [Referencia: cada palabra](#20-reference-every-word)

---

<a id="1-what-a-routine-is"></a>
## 1. Qué es una rutina

Una rutina es un **archivo YAML**: una lista de pasos que el brazo ejecuta en
orden. Un paso es una de tres cosas:

| Tipo | Qué hace | Ejemplo |
|---|---|---|
| un **movimiento** | lleva la punta de la herramienta (el TCP) a un punto | `- name: above` con una `position` |
| un **paso de herramienta** | le pide a la herramienta montada una de sus acciones | `- action: open` |
| un **paso de lógica** | espera, decide, repite, calcula, habla con otros nodos | `- wait_until: part_ready` |

**Dónde viven los archivos.** En la carpeta `routines/` de la carpeta de datos
de BARC (fuera de git; `~/.local/share/barc/routines/` en una instalación
habitual). La variable de entorno `BARC_DATA_DIR` mueve la carpeta de datos, y
`BARC_ROUTINES_DIR` mueve solo la biblioteca. Una rutina por archivo, y **el
archivo se llama como la rutina**: `name: pick` vive en `pick.yaml`. El botón
*Carpeta...* de la pestaña Rutinas abre la carpeta; la biblioteca se vuelve a
leer sola cada 2 s.

**Cómo ejecutar una.** Desde la pestaña Rutinas (se elige y luego Reproducir), o
desde una terminal (ver [terminal.md](terminal.md)):

```sh
./barc_cmd.sh run_routine pick              # once
./barc_cmd.sh run_routine pick:loop         # again and again, until stopped
./barc_cmd.sh run_routine pick:once:0:0.3   # once, from step 0, at speed 0.3
./barc_cmd.sh status                        # where it is, what it waits for, its values
./barc_cmd.sh pause                         # also: play, stop
```

El brazo debe estar armado y la herramienta de la rutina, montada (sección 3).
Una rutina se ejecuta en AUTO, bajo el botón de paro y el paro de emergencia,
diga lo que diga.

**Unidades, en todo el archivo:** metros para las posiciones, **grados** para
todo ángulo que una persona escribe (orientaciones, giros de `move_by`,
`sin`/`cos`), segundos para los tiempos. La única excepción es
`joint_positions`, en radianes, porque la enseñanza los escribe y nadie los
teclea.

**Un archivo se revisa completo al cargarlo**, antes de que el brazo se mueva:
un error de tecleo, un nombre desconocido, un tipo que no coincide o un tópico
prohibido aparece en la pestaña Rutinas (la rutina marcada con una advertencia y
el motivo) en lugar de a mitad de una ejecución. Un archivo que ni siquiera es
YAML válido queda en la lista con el motivo y la línea.

**Fragmentos.** Un fragmento de esta guía que usa una variable o una señal
muestra su declaración junto a él, de modo que carga tal como está escrito una
vez que está dentro de un archivo con un `name` y una lista `points`.

---

<a id="2-a-first-routine"></a>
## 2. Una primera rutina

```yaml
name: first_steps
description: three points and back
tool: ar4_gripper
velocity_scaling: 0.2
points:
  - name: above
    position: {x: 0.30, y: 0.00, z: 0.25}
    orientation_rpy: {roll: 0, pitch: 90, yaw: 0}
  - name: down
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.15}
  - action: close
  - name: up
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.25}
  - home
```

Léela de arriba abajo:

- `name` es la rutina y el nombre de su archivo; `description` es texto libre
  que se muestra en la pestaña Rutinas.
- `tool: ar4_gripper` dice para la ficha de qué herramienta se hizo la rutina.
  BARC la ejecuta **solo con esa herramienta montada** (una rutina son
  distancias a la punta de la herramienta; con otra herramienta caen en un lugar
  que nadie comprobó).
- `velocity_scaling: 0.2`: 20 % de la velocidad máxima del brazo, para todo
  punto que no indique la suya.
- `above` es un punto: una `position` (x, y, z en metros, desde la base del
  brazo, `base_link`) y una `orientation_rpy` (roll, pitch, yaw en grados).
- `down` omite la orientación: **hereda** la del punto anterior. `motion: LIN`
  va en línea recta; sin ella el movimiento es `PTP` (cada junta por el camino
  más corto, la trayectoria no es una recta).
- `- action: close` ejecuta la acción `close` de la pinza y espera a que termine.
- `- home` va a la postura HOME de BARC.

Esa es una rutina completa. Todo lo demás en esta guía se agrega a esta forma.

**Puntos enseñados.** Un punto enseñado en el brazo (Rutinas, Enseñar) se
escribe con valores de junta en lugar de una posición:

```yaml
  - name: P1
    joint_positions: [-0.004, 0.297, 0.202, 0.003, -0.400, -0.0001]
    taught_at: '2026-08-27T15:39:44'
```

Los puntos enseñados y los tecleados se mezclan libremente en una rutina. Una
rutina con lógica (sección 6 en adelante) se escribe en su archivo: la pantalla
la muestra, la ejecuta y puede renombrarla o borrarla, pero no enseña dentro de
ella ni edita sus pasos.

---

<a id="3-the-file-key-by-key"></a>
## 3. El archivo, clave por clave

Toda clave que un archivo de rutina puede tener en su nivel superior:

| Clave | Obligatoria | Qué es |
|---|---|---|
| `name` | sí | la rutina; el archivo es `<name>.yaml` |
| `description` | no | texto libre, se muestra en la pestaña Rutinas |
| `tool` | para ejecutar | la ficha de herramienta para la que se hizo, o `none` (hecha sin herramienta en el brazo). Un archivo sin ella no se ejecuta hasta que se declara su herramienta una vez (pestaña Rutinas) |
| `velocity_scaling` | no | 0..1, la velocidad de los puntos que no fijan ninguna (sección 4, "Velocidad") |
| `acceleration_scaling` | no | 0..1, lo mismo para la aceleración |
| `recorded_at` | no | cuándo se guardó por primera vez; lo escribe la enseñanza, solo lo leen las personas |
| `work_zeros` | no | ceros de espacio de trabajo que la rutina fija al empezar (abajo) |
| `signals` | no | los tópicos que lee y escribe (sección 7) |
| `variables` | no | sus variables y sus valores iniciales (sección 8) |
| `subroutines` | no | sus bloques de pasos con nombre (sección 14) |
| `watch` | no | reacciones armadas durante toda la ejecución (sección 15) |
| `points` | sí | los pasos, en orden |

**`work_zeros`** marca espacios de trabajo cuando la rutina empieza, a partir de
números en `base_link` (metros; ángulos en grados, opcionales). El espacio es un
número de 1 a 3; `x`, `y` y `z` son obligatorios, `roll`, `pitch` y `yaw` son
opcionales, y cualquier otra clave hace el archivo ilegible:

```yaml
work_zeros:
  1: {x: 0.35, y: 0.0, z: 0.10}
  2: {x: 0.30, y: -0.15, z: 0.05, yaw: 90}
```

Un punto se puede escribir entonces en ese espacio con `work_frame: work_1`
(sección 4).

**El orden de las claves del encabezado no importa**; el orden de `points` sí:
es el orden en que el brazo los ejecuta.

**La herramienta.** Una rutina se ejecuta solo con la herramienta que nombra
montada: `tool:
ar4_gripper` necesita esa herramienta, `tool: none` no necesita
ninguna herramienta en el brazo. La pestaña Rutinas dice por qué una rutina no
puede ejecutarse (herramienta sin declarar, otra herramienta montada). Qué es
una herramienta y cómo se escribe su ficha: [tools.md](tools.md).

---

<a id="4-moves"></a>
## 4. Movimientos

Un movimiento es un elemento de lista con una pose (`position`,
`orientation_rpy`, o ambas), valores de junta, o `at:` (sección 12).

| Clave | Por defecto | Significado |
|---|---|---|
| `name` | ninguno | el nombre del punto: se muestra en pantalla y se usa en los mensajes. Dale uno a cada punto |
| `description` | `""` | texto libre |
| `motion` | `PTP` | `PTP`: espacio de juntas, la trayectoria no es una recta. `LIN`: una línea recta. `CIRC`: un arco, que pasa por `aux_position`. Cualquier otro texto se lee como `PTP` |
| `position` | heredada | `{x, y, z}` [m] |
| `orientation_rpy` | heredada | `{roll, pitch, yaw}` [deg] |
| `coordinates` | `CARTESIAN` | el único sistema que vuela; `CYLINDRICAL` y `SPHERICAL` se rechazan |
| `work_frame` | `base_link` | el marco en que se escribe la pose: `base_link`, `work_1`, `work_2`, ... (un espacio de trabajo debe estar marcado) |
| `aux_position` | ninguna | `{x, y, z}`, el punto por el que pasa un arco `CIRC` (un arco no tiene por dónde pasar sin ella) |
| `joint_positions` | ninguna | seis valores de junta [rad]: un punto enseñado |
| `velocity_scaling` | 0 = tomar la siguiente fuente | 0..1, solo este punto |
| `acceleration_scaling` | 0 = tomar la siguiente fuente | 0..1, solo este punto |
| `blend_radius` | 0 | [m] a qué distancia del punto puede el brazo redondear la esquina hacia el siguiente movimiento; 0 se detiene en el punto |
| `blend_percent` | 0 | un empalme como porcentaje del camino hacia el punto vecino más cercano (máximo 45); se toma en lugar de `blend_radius` cuando se dan ambos |
| `dwell_time` | 0 | [s] espera al llegar |
| `stop_when` | ninguna | una condición que detiene este movimiento antes de tiempo (sección 15) |
| `capture` | ninguna | con `stop_when`: dónde se detuvo (sección 15) |
| `at` | ninguna | una variable de pose completa como destino (sección 12) |

**Herencia.** Un punto puede omitir su posición o su orientación (no ambas):
toma la de la pose programada anterior. El primer movimiento toma lo que omite
de donde está el brazo cuando la rutina empieza. Un punto enseñado
(`joint_positions`) no alimenta la herencia: después de uno, escribe la
siguiente pose completa.

**Velocidad.** Gana la primera de estas que no sea 0: el `velocity_scaling`
propio del punto, la velocidad escrita al iniciar la rutina
(`run_routine pick:once:0:0.3`), el `velocity_scaling` de la rutina, y el valor
por defecto del controlador de movimiento, 0.2. La aceleración sigue el mismo
orden.

**Los movimientos se vuelan en tramos.** Los movimientos consecutivos se
planifican juntos como una sola trayectoria, así que los empalmes funcionan
entre ellos. Un paso de herramienta o un paso de lógica **corta el tramo**: el
brazo se detiene ahí, el paso se ejecuta y empieza el tramo siguiente. Tenlo en
cuenta al empalmar: un `wait` entre dos puntos significa que el brazo se detiene
en el primero diga lo que diga su `blend_radius`. Un punto con `stop_when` es un
tramo por sí solo.

---

<a id="5-tool-steps"></a>
## 5. Pasos de herramienta

```yaml
  - action: open            # an action of the fitted tool's sheet
  - action: grip
    value: 20               # for an action that takes an argument (`arg` in the sheet)
  - action: open
    wait: false             # do not wait for it to finish (default: true)
```

La acción debe existir en la ficha nombrada por `tool:`; el valor debe estar
dentro de lo que permite el `arg` de la ficha (para `grip` de la ficha de la
pinza, de 2 a 27.7 mm, 20 si se omite). Ambas cosas se revisan al cargar la
rutina. Qué hace una acción (salidas, tiempos, sensores) está escrito en la
ficha de la herramienta, no en la rutina: ver [tools.md](tools.md).

---

<a id="6-logic-the-idea"></a>
## 6. Lógica: la idea

Todo lo anterior se ejecuta igual cada vez. La lógica permite que una rutina
**mire la celda y decida**:

- las **señales** la conectan con el resto de la celda, como tópicos de ROS 2:
  un botón, un sensor, un nodo de cámara, una lámpara;
- las **variables** le permiten contar y recordar;
- las **expresiones** calculan con ambas (`count < 5 and part_ready`);
- los **pasos de lógica** esperan, asignan, publican, terminan o fallan;
- los **bloques** (`if`, `while`, subrutinas) eligen y repiten grupos de pasos;
- las **reacciones** (`watch`, `stop_when`) actúan *durante* un movimiento, no
  solo entre movimientos.

Una rutina con lógica sigue siendo una lista de pasos; un bloque es un paso que
contiene otros pasos, con sangría debajo de él:

```yaml
variables: {count: 0}
points:
  - while: count < 3          # a block: holds the steps under `do`
    do:
      - name: left
        position: {x: 0.30, y: 0.10, z: 0.20}
      - name: right
        position: {x: 0.30, y: -0.10, z: 0.20}
      - set: {count: count + 1}
  - home                      # after the block
```

La sangría es la estructura, como en Python: `do:` pertenece al `while`, y los
tres pasos debajo son los del ciclo. Un paso en la sangría exterior va después
del bloque.

**Qué pasa con los bloques al cargar la rutina.** BARC los compila en una lista
plana de pasos con saltos (`if` se vuelve "saltar si es falso", `while` "saltar
hacia atrás"). Esa lista es la que muestra la pestaña Rutinas, con sangría según
la profundidad, y la que cuentan sus números de paso. También es la razón por la
que la pantalla no puede editar una rutina con lógica: el número de un paso en
esa lista no es su lugar en el archivo.

---

<a id="7-signals-talking-to-other-nodes"></a>
## 7. Señales: hablar con otros nodos

Una señal es un **tópico de ROS 2 que la rutina lee (`sub`) o escribe (`pub`)**,
declarado en su encabezado y con un nombre corto que usan las expresiones:

```yaml
signals:
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  part:    {sub: /cell/part_ready, type: std_msgs/msg/Bool}
  front:   {sub: /lidar/front, type: sensor_msgs/msg/LaserScan, field: "ranges[0]"}
  lamp:    {pub: /cell/lamp, type: std_msgs/msg/Bool}
  status:  {pub: /cell/status, type: std_msgs/msg/String}
  height:  {pub: /cell/height, type: std_msgs/msg/Float32}
```

| Clave | Obligatoria | Significado |
|---|---|---|
| `sub: <topic>` o `pub: <topic>` | una de las dos | leer o escribir ese tópico. Un nombre absoluto de letras, dígitos, `_` y `/` |
| `type` | sí | el tipo de mensaje completo, `pkg/msg/Name`: cualquier tipo instalado en la máquina |
| `field` | para tipos que no son `std_msgs` | la ruta al valor dentro del mensaje: `range`, `ranges[0]`, `pose.position.z`. Por defecto `data`, correcto para todo escalar de `std_msgs` |
| `stale` | no | [s], no negativo, solo `sub`: si no llega ningún mensaje en este tiempo, el valor es **desconocido**. Sin ella, el último valor se mantiene para siempre |
| `qos` | no | `reliable` (por defecto), `best_effort` (flujos de sensores), `latched` (transient-local, profundidad 1: un suscriptor tardío aún recibe el último mensaje) |

**El tipo de una señal en las expresiones** viene de su campo: un `bool` es un
*booleano*, cualquier entero o flotante un *número*, un `string` una *cadena*.
Un campo que es un arreglo, un mensaje completo o un byte crudo se rechaza (elige
un elemento con `[n]`). La excepción es una pose completa (sección 13): una señal
de tipo `geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` o
`sensor_msgs/msg/JointState` sin `field`.

**Desconocido.** Una señal `sub` es desconocida antes de su primer mensaje, y
después de `stale` segundos sin uno. La sección 9 dice qué hace un valor
desconocido en una expresión; es la regla más importante del lenguaje.

**`stale` para todo lo que deba estar vivo.** Un hombre muerto (dead-man), un
palpador, una cortina de seguridad leída como señal: dale un `stale` un poco
mayor que el tiempo entre sus mensajes (un nodo que publica a 20 Hz:
`stale: 0.2`). Sin él, un nodo que muere deja su último valor vigente.

**Qué tópicos puede escribir una rutina.** Cualquiera, salvo los propios de
BARC. Un `pub` se rechaza al cargar cuando su tipo empieza con
`barc_interfaces/` o `arm_interfaces/`, cuando su tópico es `/estop_button`,
`/jog_step`, `/joint_states`, `/robot_description`, `/clock`, `/tf` o
`/tf_static`, o cuando empieza con `/arm_`, `/ui/` o `/barc/`. Cuando la rutina
empieza, también se rechaza si el tópico es uno que escucha un nodo de BARC, o
ya está publicado con otro tipo. Una rutina puede encender una lámpara; no puede
pulsar un botón de BARC.

**Quién publica las señales.** Cualquier nodo: el driver de un sensor, un nodo
de visión, el mando (su opción `signal_buttons` publica botones elegidos como
`std_msgs/Bool`, ver [barc_gamepad_driver](../packages/barc_gamepad_driver.md)),
o una placa pequeña a través del puente serial de
[barc_signal_examples](../packages/barc_signal_examples.md) (los pines de un
Arduino Uno o ESP32-S3 como tópicos, con una placa simulada para probar rutinas
sin ningún cable).

**Para observarlas**: `./barc_cmd.sh status` imprime las señales y variables de
la rutina mientras se ejecuta, y la pestaña Rutinas las muestra bajo la barra de
reproducción (un valor desconocido es un `?` gris).

---

<a id="8-variables"></a>
## 8. Variables

```yaml
variables: {count: 0, done: false, note: "", x0: 0.25}
```

- **El valor inicial fija el tipo**: `0` un número, `false` un booleano, `""` una
  cadena. `set` no puede cambiar el tipo de una variable.
- Empiezan con esos valores cada vez que la rutina empieza, y **una rutina
  cíclica las reinicia al comienzo de cada vuelta**. Lo que deba sobrevivir a una
  vuelta sale por una señal `pub`.
- Los números son un solo tipo: `0` y `0.25` son ambos *número* (no hay un
  entero aparte).
- Las señales, las variables y las subrutinas comparten **un solo conjunto de
  nombres**: un nombre usado dos veces se rechaza, y también un nombre de
  `read_pose` o `capture` que ya es una señal o una variable de otro tipo. Dentro
  de una subrutina se busca primero un parámetro o un local (sección 14). Un
  nombre son letras minúsculas, dígitos y `_`, empieza con una letra o `_`, y no
  es una palabra reservada (sección 20).

Una **variable de pose** (sección 13) no se declara aquí: la crea el `read_pose`
o el `capture` que la llena.

---

<a id="9-expressions"></a>
## 9. Expresiones

Dondequiera que un paso toma una condición o un valor, toma una **expresión**: un
lenguaje pequeño que lee señales, variables, poses y el tiempo, y calcula un
valor. No es Python y nada en ella ejecuta código; se revisa al cargar.

### Tipos

| Tipo | Se escribe | Viene de |
|---|---|---|
| booleano | `true`, `false` | señales `Bool`, comparaciones, `and`/`or`/`not` |
| número | `3`, `0.25`, `1e-3` | señales numéricas, aritmética, funciones |
| cadena | `"text"` o `'text'` (`\"`, `\'` y `\\` escapan) | señales `String`, `str()`, `+` sobre cadenas |
| pose | (sin literal) | `tcp`, `read_pose`, `capture`; se lee por sus campos, nunca se compara entera |

Toda expresión tiene un tipo, conocido al cargar. Un desajuste se rechaza,
nombrando el paso: no existe la "veracidad" (`fan > 0`, no `fan`) y `+` no mezcla
tipos (`"z=" + str(z)`, no `"z=" + z`). Las condiciones (`if`, `while`,
`wait_until`, `when`, `resume_when`, `stop_when`) deben ser booleanas.

### Operadores

De menor a mayor precedencia (`or` es el que liga al final):

| Operador | Toma | Da |
|---|---|---|
| `or` | booleanos | booleano; se detiene en el primer verdadero |
| `and` | booleanos | booleano; se detiene en el primer falso |
| `not` | booleano | booleano |
| `==` `!=` | dos del mismo tipo, no poses | booleano (en números, exacto) |
| `<` `<=` `>` `>=` | dos números | booleano. No se encadenan: `0 < x and x < 1`, no `0 < x < 1` |
| `+` `-` | números | número |
| `+` | dos cadenas | cadena, unidas |
| `*` `/` | números | número. Dividir entre cero hace fallar la rutina |
| `%` | números | el resto, con el signo del divisor (`count % 3 == 0`: cada tercero). Un divisor cero hace fallar la rutina |
| `-` unario | número | número |
| `( )` | | agrupación |

### Funciones

| Función | Toma | Da |
|---|---|---|
| `known(sig)` | el nombre de una señal `sub` | booleano: si tiene un valor ahora (no es desconocida) |
| `abs(n)` | número | valor absoluto |
| `floor(n)` `ceil(n)` | número | redondeado hacia abajo / hacia arriba |
| `round(n)` `round(n, d)` | número, decimales | redondeado (a `d` decimales); las mitades se alejan de cero |
| `sqrt(n)` | número >= 0 | raíz cuadrada (`sqrt(-1)` hace fallar la rutina) |
| `pow(a, b)` | números | `a` elevado a `b` |
| `hypot(a, b)` | números | la raíz cuadrada de `a^2 + b^2` |
| `min(a, b, ...)` `max(a, b, ...)` | dos o más números | el menor / el mayor |
| `clamp(n, lo, hi)` | números | `n` mantenido entre `lo` y `hi` |
| `sin(a)` `cos(a)` `tan(a)` | un ángulo en **grados** | número |
| `asin(n)` `acos(n)` | número en -1..1 (fuera de ese rango hace fallar la rutina) | un ángulo en **grados** |
| `atan2(y, x)` | números | un ángulo en **grados** |
| `deg(r)` `rad(d)` | número | radianes a grados / grados a radianes (los valores de junta son radianes) |
| `str(n)` `str(n, d)` `str(b)` | número (con `d` decimales) o booleano | cadena, para mensajes |
| `contains(s, "t")` | dos cadenas | booleano: `t` está dentro de `s` |
| `startswith(s, "t")` | dos cadenas | booleano |
| `time()` | nada | segundos desde que la rutina empezó |

`pi` es una constante (3.14159...).

```text
count + 1
x0 + row * 0.040
abs(z - 0.100) < 0.001                  # compare measurements with a margin
part and not (front < 0.30)
"surface at " + str(hit.z * 1000, 1) + " mm"
time() - t0 > 5                         # a timer: set t0 to time() first
contains(label, "red")
clamp(speed, 0.05, 0.5)
```

### Valores desconocidos: la regla que hay que recordar

Una señal desconocida (todavía sin mensaje, o stale) hace **falsa la
comparación o el booleano en que aparece, justo donde aparece**:

| Con `deadman` y `front` desconocidos | Valor |
|---|---|
| `deadman` | falso |
| `not deadman` | **verdadero** |
| `front < 0.5` | falso |
| `not (front < 0.5)` | **verdadero** |
| `known(deadman)` | falso |

Así que un hombre muerto perdido se lee como *soltado*, tanto en `if: deadman`
como en `when: not deadman`, que es lo que debe hacer un hombre muerto. Pero
nota la segunda y la cuarta líneas: **`not` de un desconocido es verdadero**. Una
condición escrita como "esperar hasta que no esté tocando" pasa de inmediato
cuando el sensor está en silencio. Cuando "apagado" y "perdido" deben
distinguirse, dilo con `known`:

```yaml
signals:
  probe: {sub: /probe/contact, type: std_msgs/msg/Bool, stale: 0.2}
points:
  - wait_until: known(probe) and not probe     # answering, and not touching
```

La aritmética y las funciones con un argumento desconocido dan desconocido, que
sigue siendo desconocido hasta que llega a una comparación o a una condición
(falso ahí). Una señal desconocida dentro de un **valor que la rutina necesita**
(una coordenada, un tiempo, un número para `set` o `publish`) hace fallar la
rutina: no hay un falso al que recurrir para una posición. Protégelo antes con
`wait_until: known(tx)`.

### Escribir expresiones en YAML

Una expresión es una cadena YAML, normalmente sin comillas:

```yaml
signals:
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
variables: {count: 0}
points:
  - while: deadman and count < 5
    do:
      - set: {count: count + 1}
```

Ponla entre comillas (con `'...'`) cuando empieza con una comilla, `- `, `[`,
`{`, `!`, `*`, `&`, `?`, `|`, `>` o `%`, o contiene `: ` o ` #`:

```yaml
signals:
  label: {sub: /cell/label, type: std_msgs/msg/String}
variables: {x: 1.0, neg: 0.0}
points:
  - if: 'label == "red"'
    then:
      - set: {neg: '-x'}      # unquoted `- x` would be a YAML list
```

Un `true`, `false` o número de YAML donde se espera una expresión es ese valor.

**Texto en `set` y `publish`.** Para una variable o señal de tipo cadena, una
cadena YAML es **texto literal**: `status: "touched"` escribe la palabra
*touched*. Para calcular texto, envuelve la expresión: `status: {expr: "'n=' + str(count)"}`. Para destinos booleanos y numéricos, una cadena YAML siempre es
una expresión, y un número YAML o `true`/`false` del tipo equivocado se rechaza.

---

<a id="10-the-logic-steps"></a>
## 10. Los pasos de lógica

Un paso de lógica es un elemento de lista con una clave reservada (y
opcionalmente `description`). Un paso con dos claves reservadas se rechaza (`one
step does one thing`), y también uno con una clave que el paso no admite. Los
desnudos se escriben como una palabra simple: `- end`. Seis palabras se aceptan
desnudas, `end`, `home`, `break`, `continue`, `return` y `pause`; cualquier otro
texto donde va un paso se rechaza.

| Paso | Ejemplo | Hace |
|---|---|---|
| `wait: <s>` | `- wait: 1.5` | se queda quieto ese tiempo, no negativo (se admite una expresión: `wait: "t * 2"`) |
| `wait_until: <cond>` | `- wait_until: part` | se queda quieto hasta que la condición sea verdadera |
| ... `timeout: <s>` | `timeout: 10` | mayor que 0; se rinde tras ese tiempo: la rutina **falla**, a menos que... |
| ... `on_timeout: [steps]` | `on_timeout: [{publish: {lamp: true}}, end]` | ...estos pasos se ejecuten en su lugar y la rutina siga después de ellos. Necesita un `timeout` |
| `set: {var: <expr>, ...}` | `- set: {count: count + 1, done: true}` | asigna variables de la rutina, en el orden escrito |
| `publish: {sig: <expr>, ...}` | `- publish: {lamp: true, status: "ready"}` | envía un mensaje por cada señal `pub` nombrada |
| `read_pose: <name>` | `- read_pose: here` | guarda dónde está el brazo ahora (sección 13) |
| `home` | `- home` | va a la postura HOME de BARC, como un punto |
| `pause` | `- pause` | pausa, como el botón Pausa; Reproducir reanuda |
| `end` | `- end` | termina la rutina ahora, como un éxito |
| `fail: "<why>"` | `- fail: "no part"` | la termina como un fallo, con una alarma que dice por qué. El motivo es texto literal y no está vacío |
| `if` / `while` | sección 11 | bloques |
| `break` / `continue` | sección 11 | salir de / reiniciar el `while` más interno |
| `call` / `return` | sección 14 | subrutinas |
| `move_by` | sección 12 | un movimiento incremental |

`set` escribe solo variables de la rutina: no una señal que lee, ni `tcp`.
`publish` escribe solo señales `pub`.

**`wait` son dos cosas distintas.** En un paso de herramienta, `wait: true/false` dice si se espera a la acción. Un paso con `wait:` y **sin**
`action:` es el paso de lógica, y su valor son segundos.

**`wait_until` es el paso para "quedarse quieto hasta que algo ocurra"**: revisa
la condición cada 20 ms y deja actuar a los watch. No lo construyas con un
`while` que solo revisa.

---

<a id="11-blocks-if-and-while"></a>
## 11. Bloques: `if` y `while`

### `if`

```yaml
tool: ar4_gripper
signals:
  part:   {sub: /cell/part_ready, type: std_msgs/msg/Bool}
  status: {pub: /cell/status, type: std_msgs/msg/String}
variables: {done: false}
points:
  - if: part and not done
    then:
      - action: grip
        value: 20
      - set: {done: true}
    else:
      - publish: {status: "no part"}
```

`then:` es obligatorio, `else:` opcional. No hay `elif`: pon un `if` dentro del
`else`:

```yaml
signals:
  size:   {sub: /cell/size, type: std_msgs/msg/Float32}
  status: {pub: /cell/status, type: std_msgs/msg/String}
points:
  - if: size > 30
    then:
      - publish: {status: "large"}
    else:
      - if: size > 15
        then:
          - publish: {status: "medium"}
        else:
          - publish: {status: "small"}
```

### `while`

```yaml
variables: {count: 0}
points:
  - while: count < 5
    max_passes: 100            # optional: a ceiling
    do:
      - name: left
        position: {x: 0.30, y: 0.10, z: 0.20}
      - name: right
        position: {x: 0.30, y: -0.10, z: 0.20}
      - set: {count: count + 1}
```

- La condición se revisa **antes de cada pasada**, así que un ciclo cuya
  condición es falsa al inicio se ejecuta cero veces.
- **`max_passes`** es un número entero desde 1 (o una expresión). Cuando se
  alcanza, termina el ciclo **como lo haría un `break`**, y la rutina sigue con
  el paso posterior al ciclo (el registro lo dice). No es un fallo: lo que
  mantiene verdadera una condición puede ser la celda, no la rutina. Si agotar
  las pasadas es un error para ti, revisa después del ciclo: `- if: count < 5` y
  luego `then: [{fail: "..."}]`.
- **`break`** sale del ciclo más interno; **`continue`** vuelve a su revisión.
  Ambos se rechazan fuera de un `while` (y fuera del `while` de la misma
  subrutina).
- Una pasada que ni se mueve ni espera toma al menos 10 ms: un ciclo que solo
  calcula no puede congelar el nodo. Eso es un piso, no un temporizador.

### Cuándo se miran las condiciones

`if`, `while` y `wait_until` se evalúan **entre movimientos**, con el brazo
quieto (un paso de lógica corta el tramo de movimientos, sección 4). Para
reaccionar *durante* un movimiento, usa `stop_when` o `watch` (sección 15).

### Anidamiento

Los bloques contienen cualquier paso, bloques incluidos, a cualquier
profundidad:

```yaml
variables: {row: 0, col: 0}
points:
  - while: row < 3
    do:
      - set: {col: 0}
      - while: col < 4
        do:
          - if: col == 2 and row == 1
            then:
              - set: {col: col + 1}
              - continue          # skip that slot
          - name: slot
            position: {x: "0.25 + col * 0.04", y: "0.10 - row * 0.04", z: 0.15}
          - set: {col: col + 1}
      - set: {row: row + 1}
```

---

<a id="12-computed-points-and-move_by"></a>
## 12. Puntos calculados y `move_by`

### Cualquier número de un punto puede ser una expresión

```yaml
variables: {x0: 0.25, col: 0, pitch: 0.04, z_top: 0.15, speed: 0.2}
points:
  - name: slot
    position: {x: "x0 + col * pitch", y: 0.10, z: "z_top + 0.02"}
    velocity_scaling: "clamp(speed, 0.05, 0.5)"
```

- Un número YAML es un literal, una cadena YAML una expresión; ambos pueden
  mezclarse en un mismo punto. Lo mismo vale para `orientation_rpy`,
  `aux_position`, los escalamientos, `blend_radius`, `blend_percent` y
  `dwell_time`; y para `wait`, `timeout` y `max_passes`. Toda expresión ahí debe
  dar un número. Un escalamiento que sale fuera del rango mayor que 0 hasta 1
  hace fallar la rutina.
- **Unidades como en todas partes: metros.** `x: "5 + 7"` son doce metros; los
  milímetros se escriben `/ 1000`.
- Un punto calculado es cartesiano, y sus valores de junta nunca son
  expresiones.
- Se calcula **cuando se planifica su tramo de movimientos**, con los valores de
  ese momento, y se verifica entonces (límites de junta, alcance, colisiones).
  Un punto que falla detiene la rutina antes de que ese tramo se mueva,
  nombrando el punto y el motivo.

### `at:` una pose completa

```yaml
points:
  - read_pose: start          # a pose variable (read_pose or capture)
  # ... other moves ...
  - name: back_to_start
    at: start                 # back there, position and orientation
    motion: LIN
```

`at` se rechaza junto a `position`, `orientation_rpy`, `joint_positions`,
`work_frame` o `coordinates`.

### `move_by`: desde donde está la punta ahora

```yaml
points:
  - move_by: {z: -0.05}                       # 5 cm down, in a straight line
  - move_by: {x: 0.01, yaw: 15}               # 1 cm along x and turn 15 deg
  - move_by: {z: 0.02}
    frame: tool                               # along the tool's own z
    velocity_scaling: 0.05
```

| Clave | Significado |
|---|---|
| `x` `y` `z` | [m], las omitidas valen 0; se admiten expresiones. Se requiere al menos una clave |
| `roll` `pitch` `yaw` | [deg], un giro de la punta sobre su propio punto |
| `frame` | `base` (por defecto): a lo largo de los ejes de la base. `tool`: a lo largo de los propios del TCP |
| `motion` | `LIN` (por defecto) o `PTP` |
| `velocity_scaling`, `acceleration_scaling` | mayor que 0 hasta 1, se admiten expresiones |
| `stop_when`, `capture` | como en un punto |

"Ahora" es donde está el brazo cuando el paso empieza: un `move_by` es un tramo
por sí solo, nada se empalma con él.

**Los movimientos muy cortos pueden necesitar una velocidad baja.** Un `LIN` de
unos pocos milímetros a una velocidad ordinaria puede fallar al planificarse: la
rutina falla con `cannot be planned` y el motivo del planificador. Dale a ese
movimiento su propio `velocity_scaling` y `acceleration_scaling` en lugar de
bajar toda la rutina (el ejemplo del palpador de la sección 17 usa 0.05 y 0.005
para sus movimientos protegidos).

---

<a id="13-where-the-arm-is-tcp-and-read_pose"></a>
## 13. Dónde está el brazo: `tcp` y `read_pose`

**`tcp`** siempre está ahí, es de solo lectura y siempre está actualizado: dónde
está la punta en el instante en que se evalúa la expresión. **`read_pose: here`**
congela eso en una variable de pose `here`, desconocida hasta que el paso se
ejecuta. Un **`capture`** (sección 15) también es una variable de pose.

Campos de una pose:

| Campo | Valor |
|---|---|
| `.x` `.y` `.z` | la posición de la punta [m], en `base_link` |
| `.roll` `.pitch` `.yaw` | su orientación [deg] |
| `.j1` ... `.j6` | las juntas [rad] |
| `.stamp` | cuándo se leyó [s] |
| `.hit` | solo en capturas: si la condición se disparó |

```yaml
signals:
  status: {pub: /cell/status, type: std_msgs/msg/String}
points:
  - read_pose: start
  - move_by: {z: -0.03}
  - if: tcp.z < start.z - 0.025
    then:
      - publish: {status: "went down"}
```

**Publicar una pose.** Entera, a una señal `pub` de tipo
`geometry_msgs/msg/Pose`, `geometry_msgs/msg/PoseStamped` o
`sensor_msgs/msg/JointState` (sin `field`): `publish: {last_touch: here}`. O
campo por campo a señales numéricas: `publish: {height: here.z}`.

---

<a id="14-subroutines"></a>
## 14. Subrutinas

Una subrutina es un bloque de pasos con nombre, con parámetros, sus propias
variables locales y, si quiere, un valor que devuelve. Se declara en el
encabezado y se ejecuta con `call`:

```yaml
signals:
  height: {pub: /cell/height, type: std_msgs/msg/Float32}

subroutines:
  visit:                       # go above (x, y), go down, come back up
    params: {x: 0.0, y: 0.0}   # the defaults fix the types
    locals: {tries: 0}         # optional
    returns: number            # optional: number | boolean | string | pose
    steps:
      - name: above
        position: {x: x, y: y, z: 0.20}
      - move_by: {z: -0.05}
      - read_pose: low
      - move_by: {z: 0.05}
      - return: low.z

variables: {z1: 0, z2: 0}      # where the results go

points:
  - call: visit
    args: {x: 0.30, y: 0.00}
    result: z1                 # a number variable
  - call: visit
    args: {x: 0.30, y: 0.05}
    result: z2
  - publish: {height: "(z2 - z1) * 1000"}
```

- Una subrutina admite las claves `params`, `locals`, `returns`, `steps`
  (obligatoria) y `description`.
- **Nombres dentro**: primero un parámetro o un local, luego las variables y
  señales de la rutina. Los parámetros y locales empiezan de nuevo en cada
  llamada; `set` sobre una variable de la rutina escribe la de la rutina.
- Los **`args`** omitidos toman el valor por defecto del parámetro; un argumento
  que no es un parámetro, o de otro tipo, se rechaza. `result:` necesita
  `returns`, y su variable debe ser una variable de la rutina de ese tipo.
- **`return`** sale de la subrutina (`return: <expr>` con un valor, cuando
  declara `returns`). Se rechaza fuera de una subrutina.
- Una subrutina puede llamar a otras, pero **no a sí misma**, directamente ni a
  través de otra: la recursión se rechaza al cargar.
- Puede contener cualquier paso: movimientos, pasos de herramienta, lógica,
  `wait_until`. `end` y `fail` dentro de una subrutina terminan **toda la
  rutina**.

---

<a id="15-reacting-while-the-arm-moves"></a>
## 15. Reaccionar mientras el brazo se mueve

Los pasos de lógica se ejecutan entre movimientos. Dos cosas se ejecutan
*durante* ellos.

### `stop_when` en un movimiento: un movimiento protegido

```yaml
signals:
  probe: {sub: /probe/contact, type: std_msgs/msg/Bool, stale: 0.2}
points:
  - name: approach
    motion: LIN
    position: {x: 0.30, y: 0.00, z: 0.05}
    velocity_scaling: 0.02
    stop_when: probe            # stop this move as soon as it is true
    capture: hit                # and remember where
  - if: not hit.hit
    then:
      - fail: "nothing touched"
```

- La condición se vigila **solo durante ese movimiento**. Cuando se vuelve
  verdadera, el movimiento se detiene a lo largo de su trayectoria (el paro del
  botón de paro) y la rutina sigue con el paso siguiente.
- Una condición que ya es verdadera cuando el movimiento empieza lo detiene
  antes de que se mueva.
- **`capture: <name>`** (solo con `stop_when`) es una variable de pose: dónde
  estaba el brazo en el instante en que llegó el mensaje que la disparó, más
  `.hit`: `true` si se disparó, `false` si el movimiento llegó sin ella (entonces
  la pose es donde llegó). También se publica en `/routine_capture`.
- Funciona también en `move_by`. Un movimiento protegido es un tramo por sí solo.
- Para un toque preciso, **toca dos veces**: rápido para encontrarlo, retrocede,
  despacio para medir (sección 17, el palpador).

### `watch:` reacciones para toda la ejecución

```yaml
signals:
  deadman:   {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  door_open: {sub: /cell/door_open, type: std_msgs/msg/Bool}
  new_order: {sub: /cell/new_order, type: std_msgs/msg/Bool}
  tx:        {sub: /cell/target_x, type: std_msgs/msg/Float32}
  ty:        {sub: /cell/target_y, type: std_msgs/msg/Float32}
  status:    {pub: /cell/status, type: std_msgs/msg/String}
watch:
  - when: not deadman           # the dead-man let go (or lost)
    do: [pause]
    resume_when: deadman        # held again: go on by itself
  - when: door_open
    do: [stop]                  # stop the routine
  - when: new_order
    do:                         # leave the current move, run these steps
      - publish: {status: "re-planning"}
      - name: to_order
        position: {x: tx, y: ty, z: 0.20}
    then: resume                # optional: then go back to the interrupted target
points:
  - name: work
    position: {x: 0.30, y: 0.00, z: 0.20}
```

| Clave | Significado |
|---|---|
| `when: <cond>` | obligatoria. Se dispara cuando la condición **se vuelve** verdadera (su flanco de subida). Una que ya es verdadera al inicio se dispara de inmediato |
| `do: [pause]` | pausa (el movimiento se detiene a lo largo de su trayectoria); Reproducir reanuda, o... |
| `resume_when: <cond>` | ...solo con `pause`: reanuda por sí sola cuando esto se vuelve verdadero. Mientras espera, la pantalla y `status` dicen `waiting: <cond>` |
| `do: [stop]` | detiene la rutina, como el botón de paro |
| `do: [steps...]` | detiene el movimiento y ejecuta estos pasos. El destino interrumpido se **descarta**: la rutina sigue con el paso posterior al interrumpido |
| `then: resume` | solo con pasos: después, volver al destino interrumpido (planificado desde donde está el brazo) y continuar |
| `description` | texto libre |

- Se revisa en cada mensaje de las señales de la rutina y cada 20 ms, desde el
  inicio de la rutina hasta su final, también entre movimientos.
- Los pasos de un solo watch a la vez: un watch que se dispara mientras se
  ejecutan los pasos de otro se deja pasar.
- Un watch no corta un paso de herramienta; sí corta un `wait` o un
  `wait_until`.
- Los pasos de un watch pueden contener cualquier paso, `end` incluido.
  `return` se rechaza ahí.

La rutina **nunca cambia un destino en movimiento**: un movimiento se detiene, y
el siguiente se planifica desde donde el brazo se detuvo, de modo que cada
movimiento sigue siendo uno que el planificador verificó.

---

<a id="16-ending-failing-and-what-the-operator-sees"></a>
## 16. Terminar, fallar y qué ve el operador

| Cómo termina | Qué pasa |
|---|---|
| el último paso, o `- end` | un éxito; una rutina cíclica no empieza otra vuelta |
| `- fail: "why"` | un **fallo** |
| un `wait_until` con `timeout` y sin `on_timeout` | un fallo |
| dividir entre cero, `sqrt(-1)`, `asin(2)` | un fallo |
| una señal desconocida en un valor que la rutina necesita | un fallo |
| un punto calculado o `move_by` que no se puede alcanzar o planificar | un fallo, antes de que ese tramo se mueva |
| una subrutina que termina sin valor cuando quien la llama espera uno | un fallo |
| el botón de paro, el paro de emergencia, un `watch` con `do: [stop]` | detenida, como cualquier rutina |

**Un fallo es un paro con una alarma**: el brazo se detiene a lo largo de su
trayectoria, con la energía conservada, y se levanta una alarma con la rutina, el
paso y el motivo:

```text
routine 'probe_example', step 'fail: no surface within 5 cm': no surface within 5 cm
```

Se borra como cualquier alarma; alguien en la celda la ve primero.

**Lo que una rutina publicó sigue publicado.** Una lámpara que encendió sigue
encendida cuando termina, falla o se detiene. Una rutina que deba dejar una
salida apagada la escribe antes de `end`, y en los pasos de un `watch` que la
publican y luego terminan.

---

<a id="17-three-complete-routines"></a>
## 17. Tres rutinas completas

### Una cuadrícula de paletizado

Pone piezas desde un lugar de recogida en una cuadrícula de 3 x 2, contando con
dos variables y calculando cada posición.

```yaml
name: grid_demo
description: one pick place to a 3 x 2 grid
tool: ar4_gripper
velocity_scaling: 0.3
variables: {row: 0, col: 0, x0: 0.25, y0: 0.08, pitch: 0.04}
points:
  - home
  - while: row < 2
    do:
      - set: {col: 0}
      - while: col < 3
        do:
          - name: above_pick
            position: {x: 0.30, y: -0.15, z: 0.20}
            orientation_rpy: {roll: 0, pitch: 90, yaw: 0}
          - name: pick
            motion: LIN
            position: {x: 0.30, y: -0.15, z: 0.12}
          - action: grip
            value: 20
          - name: lift
            motion: LIN
            position: {x: 0.30, y: -0.15, z: 0.20}
          - name: above_slot
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.20}
          - name: place
            motion: LIN
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.12}
          - action: open
          - name: leave
            motion: LIN
            position: {x: "x0 + col * pitch", y: "y0 + row * pitch", z: 0.20}
          - set: {col: col + 1}
      - set: {row: row + 1}
  - home
```

### Un hombre muerto (dead-man)

[`deadman_example.yaml`](../../../projects/barc/ros2_ws/src/barc_signal_examples/routines/deadman_example.yaml):
se mueve entre dos posturas de junta tres veces, solo mientras se mantiene
pulsado un botón. Un `watch` pausa cuando se suelta (o se pierde: `stale`) y
reanuda cuando se vuelve a mantener; un `while` cuenta las vueltas; una señal de
lámpara es verdadera mientras se ejecuta. La rutina empieza en pausa hasta que
se mantiene el dead-man. Pruébala sin hardware: ejecuta el puente serial en su
modo simulado con el archivo de pines de ejemplo (ver
[barc_signal_examples](../packages/barc_signal_examples.md)), y mantén el botón
con

```sh
ros2 topic pub --once /serial_bridge/simulate std_msgs/msg/String "{data: 'deadman=0'}"
```

El valor es el nivel del pin: el dead-man del ejemplo es un interruptor a tierra
(`in_pullup` con `invert: true`), así que `0` es mantenido y `1` es soltado.

### Un palpador de contacto, doble toque

[`probe_example.yaml`](../../../projects/barc/ros2_ws/src/barc_signal_examples/routines/probe_example.yaml):
comprueba que el palpador responde (`known(probe_z) and not probe_z`), baja
rápido con `move_by` + `stop_when` + `capture`, falla si no se tocó nada,
retrocede 3 mm, vuelve a tocar despacio, y publica la altura de la superficie
como número y como texto. Lee el palpador de contacto de la torre palpadora
([probe_tower.md](../probe_tower.md)). Su `tool: none` significa que no hay
herramienta en el brazo; los comentarios del archivo dicen qué nombrar en
`tool:` para trabajar desde la punta del palpador.

---

<a id="18-mistakes-the-loader-catches-and-two-it-cannot"></a>
## 18. Errores que el cargador detecta, y dos que no

Se rechazan al cargar, con el paso y el motivo, antes de que algo se mueva:

| Error | Solución |
|---|---|
| un nombre no declarado (`count` usado, nunca en `variables:`) | declararlo |
| un tipo que no coincide (`if: count`, `"n=" + count`) | `count > 0`; `"n=" + str(count)` |
| `0 < x < 1` (`comparisons do not chain`) | `0 < x and x < 1` |
| un nombre que es una palabra reservada o una función (`time`, `home`, `capture`) | otro nombre |
| el mismo nombre dos veces (una variable y una señal) | un nombre cada una |
| `field` ausente en un tipo que no es `std_msgs`, o que apunta a una lista o a un mensaje completo | `field: "ranges[0]"` |
| un tipo de mensaje que no está instalado | instalar su paquete, o corregir la ortografía |
| un `pub` en uno de los tópicos o tipos de BARC | otro tópico |
| `break` fuera de un `while`, `return` fuera de una subrutina | moverlo |
| una subrutina que se llama a sí misma (`recursion is not allowed`) | escribirla como un `while` |
| `result:` en una subrutina sin `returns` | agregar `returns` |
| `capture` sin `stop_when` | agregar el `stop_when`, o quitar el `capture` |
| `on_timeout` sin `timeout` | agregar el `timeout` |
| dos claves de lógica en un paso (`one step does one thing`) | un paso cada una |
| una acción de herramienta que no está en la ficha, o un valor fuera de su `arg` | revisar la ficha de la herramienta |

Dos que no puede detectar, porque el archivo es correcto y el significado no:

1. **`not` de un desconocido es verdadero** (sección 9). `wait_until: not probe`
   pasa de inmediato cuando el palpador está en silencio. Escribe
   `known(probe) and not probe`.
2. **Una señal sin `stale` nunca pasa a desconocida.** Si su nodo muere, el
   último valor se mantiene para siempre. Dale un `stale` a toda señal que deba
   estar viva.

---

<a id="19-what-a-routine-cannot-do"></a>
## 19. Lo que una rutina no puede hacer

- **No puede armar el brazo, liberar un paro ni cambiar un modo.** Habla solo a
  través de los tópicos de su encabezado, y los tópicos propios de BARC se
  rechazan. No tiene ningún paso que llame a un servicio. Se ejecuta en AUTO,
  bajo el botón de paro y el paro de emergencia, que actúan sobre ella como sobre
  cualquier rutina.
- **No es una función de seguridad.** Una señal es un tópico: tardía, perdida o
  equivocada. Un dead-man leído como señal pausa una rutina; no protege a una
  persona. La seguridad de la celda es el botón de paro y el paro de emergencia.
- **No puede ir a ningún lugar adonde no podría ir un punto tecleado**: los
  puntos calculados se verifican contra los límites, el alcance y el modelo de
  colisiones antes de moverse.
- **No puede cambiar un destino mientras el brazo vuela hacia él**: detiene el
  movimiento y planifica el siguiente.
- **El lenguaje no tiene listas, ni `elif`, ni subrutinas guardadas en otro
  archivo, ni un paso que ejecute otra rutina completa.** Lo que falta y puede
  llegar está en [not_done.md](not_done.md).

---

<a id="20-reference-every-word"></a>
## 20. Referencia: cada palabra

### Pasos

| Palabra | Tipo | Sección |
|---|---|---|
| un punto (`name`, `position`, ...) | movimiento | 4 |
| `action` (`value`, `wait`) | herramienta | 5 |
| `move_by` (`frame`, `motion`) | movimiento | 12 |
| `home` | movimiento | 10 |
| `wait`, `wait_until` (`timeout`, `on_timeout`) | lógica | 10 |
| `set`, `publish` | lógica | 10 |
| `read_pose` | lógica | 13 |
| `pause`, `end`, `fail` | lógica | 10, 16 |
| `if` (`then`, `else`) | bloque | 11 |
| `while` (`do`, `max_passes`), `break`, `continue` | bloque | 11 |
| `call` (`args`, `result`), `return` | bloque | 14 |

### Claves de un movimiento

`name`, `description`, `motion`, `position`, `orientation_rpy`, `coordinates`,
`work_frame`, `aux_position`, `joint_positions`, `velocity_scaling`,
`acceleration_scaling`, `blend_radius`, `blend_percent`, `dwell_time`, `at`,
`stop_when`, `capture`.

### Encabezado

`name`, `description`, `tool`, `velocity_scaling`, `acceleration_scaling`,
`recorded_at`, `work_zeros`, `signals` (`sub`, `pub`, `type`, `field`, `stale`,
`qos`), `variables`, `subroutines` (`params`, `locals`, `returns`, `steps`,
`description`), `watch` (`when`, `do`, `resume_when`, `then`, `description`),
`points`.

### Funciones

`known`, `abs`, `min`, `max`, `clamp`, `round`, `floor`, `ceil`, `sqrt`, `pow`,
`sin`, `cos`, `tan`, `asin`, `acos`, `atan2`, `hypot`, `deg`, `rad`, `str`,
`contains`, `startswith`, `time`; la constante `pi`.

### Palabras reservadas

Ninguna señal, variable, captura, pose ni subrutina puede llamarse:

`if then else elif while do max_passes break continue wait wait_until timeout
on_timeout set publish home end fail pause call args result return subroutines
params locals returns move_by frame read_pose at tcp watch when resume_when
stop_when capture and or not true false pi expr signals variables`, ni el
nombre de ninguna función.
