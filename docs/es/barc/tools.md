> English version: [../../en/barc/tools.md](../../en/barc/tools.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Herramientas

Cómo describirle una herramienta a BARC: una pinza, una ventosa, un sensor, o
cualquier combinación, siempre que trabaje con las señales que ofrece la muñeca.
El nodo de herramientas que lee estas fichas se describe en
[`barc_tool_manager`](../packages/barc_tool_manager.md); cómo escribir un nodo
para una herramienta con lógica propia está en
[`barc_tool_sdk`](../packages/barc_tool_sdk.md). El índice de todo el manual es
[`../index.md`](../index.md).

Una herramienta es **un archivo YAML**, su *ficha*. El nombre del archivo es el
nombre de la herramienta: `ar4_gripper.yaml` es la herramienta `ar4_gripper`. La
biblioteca es la carpeta de fichas, `~/.local/share/barc/tools/`. Las fichas de
[`projects/barc/config/tools/`](../../../projects/barc/config/tools/) son los
ejemplos con que arranca una instalación nueva.

En BARC no hay que cambiar nada para agregar una herramienta: ni código ni
firmware. Escribe la ficha (o copia una y cámbiala), y ya está en la biblioteca:
BARC vuelve a leer la carpeta por sí solo, revisa cada ficha, y la pestaña
Herramienta lista en rojo una que esté mal, con qué está mal y dónde. El botón
**Carpeta...** de la pestaña abre la carpeta de la biblioteca.

## Los dos archivos

| Archivo | De quién | Qué dice |
|---|---|---|
| `projects/barc/config/tool_ports.yaml` | del **brazo** | qué puertos tiene el conector de la muñeca, las alimentaciones que puede tomar una herramienta y cuánto puede cargar el brazo |
| `~/.local/share/barc/tools/<name>.yaml` | de la **herramienta** | qué es la herramienta, dónde va, qué mueve, qué mide y qué se le puede pedir que haga |

Una ficha solo nombra puertos del primer archivo. Otro brazo, u otra placa,
describe sus propios puertos ahí, y las fichas siguen igual.

## Los puertos

El conector de herramienta del brazo es el nodo RP2040 de la cintura, pines GP6 a
GP15, al que se llega desde el ESP32-P4 por CAN. La mitad son salidas, la mitad
entradas. `tool_ports.yaml` las lista:

| Puerto | Pin | Par PWM | Puede |
|---|---|---|---|
| `output1` | GP6 | A | servo, PWM, encendido/apagado |
| `output2` | GP7 | A | servo, PWM, encendido/apagado |
| `output3` | GP8 | B | servo, PWM, encendido/apagado |
| `output4` | GP9 | B | servo, PWM, encendido/apagado |
| `output5` | GP10 | C | servo, PWM, encendido/apagado |
| `input1` | GP11 | - | solo encendido/apagado (su slice maneja output5) |
| `input2` | GP12 | - | encendido/apagado |
| `input3` | GP13 | - | encendido/apagado, **o medir** un PWM o una frecuencia |
| `input4` | GP14 | - | encendido/apagado |
| `input5` | GP15 | - | encendido/apagado, **o medir** un PWM o una frecuencia |

El archivo también da `supply_v` (una herramienta puede alimentarse a 3.3 V o
5.0 V) y `payload_kg` (0.30 kg: la carga de trabajo segura en la brida, herramienta
incluida).

- **Las salidas de un mismo par comparten su frecuencia.** Un servo (siempre a
  50 Hz) en `output1` deja `output2` a 50 Hz: otro servo, o encendido/apagado.
  Dos servos en un par es el uso natural de un par. Una ficha que le pide a dos
  salidas de un mismo par frecuencias distintas es un error. Una salida digital
  no tiene frecuencia propia, así que va con cualquier cosa.
- **Las señales de los pines son de 3.3 V.** Un servo alimentado a 5 V acepta
  bien una señal de 3.3 V. Una bomba, una válvula o un imán necesitan un
  controlador (un MOSFET) entre el pin y la carga.
- **El RP2040 no tolera 5 V en una entrada.** La salida de un sensor de 5 V
  necesita el cambio de nivel que traen las entradas del nodo.
- **Un servo consume corriente.** La alimentación y el cable a través del brazo
  tienen que dar lo que el servo toma cuando se atasca.
- **No hay entradas analógicas** entre estos puertos. Un sensor analógico pasa
  por una entrada de medición (un sensor con salida PWM o de frecuencia).

## Una ficha

Una ficha tiene hasta nueve bloques. BARC los escribe en este orden, y cada uno
significa siempre lo mismo. Solo `info` y `mount` son obligatorios.

```yaml
info:        # what it is, and what it is powered with
mount:       # where it sits on the flange: working point, mass, centre of mass
model:       # optional: its 3D model, a URDF beside the sheets
driver:      # a tool with a node of its own (type: external), see "External tools"
outputs:     # what it MOVES or SWITCHES: one entry per port used
inputs:      # what it MEASURES or DETECTS: one entry per port used
safe_mode:   # optional: what the outputs do when the node runs the tool's safe mode
streams:     # sensors with a ROS driver of their own (cameras...)
actions:     # what the menu's buttons and a routine can ask of it
```

Cada campo lleva su unidad en el nombre (`tcp_mm`, `mass_kg`) o junto a él. Un
campo o un bloque que no es de los que el formato conoce es un **error**, no algo
que se ignore: una ficha se escribe copiando bloques, y un campo mal escrito que
se copiara en silencio haría que la herramienta hiciera algo distinto de lo que
lee su autor. El formato se define, y se revisa, en
`barc_tool_manager/barc_tool_manager/tool_schema.py`.

El nombre de una herramienta son letras, dígitos, `-` y `_`.

### `info`

```yaml
info:
  description: AR4 gripper, DS3218MG servo
  supply_v: 5.0               # [V] one of tool_ports.yaml's supply_v: 3.3 or 5.0
```

### `mount`

```yaml
mount:
  tcp_mm: [100.0, 0.0, 0.0]   # [mm] the working point, from the flange
  rpy_deg: [0.0, 0.0, 0.0]    # [deg] the working point's orientation
  mass_kg: 0.150              # [kg] the whole tool
  com_mm: [40.0, 0.0, 0.0]    # [mm] its centre of mass, from the flange
```

Los cuatro campos son obligatorios, cada vector de tres números. El TCP es
aquello contra lo que se enseña toda rutina y en torno a lo que gira el jog en
el marco de la herramienta: **cambiar de herramienta cambia el significado de
todo punto enseñado**, por lo que montar pregunta primero. La masa no puede ser
mayor que el `payload_kg` del brazo; lo que sobra es lo que la herramienta puede
cargar.

### `model`

Opcional: el modelo 3D de la herramienta, un URDF junto a las fichas.

```yaml
model:
  urdf: ar4_gripper/ar4_gripper.urdf    # from the library folder
  xyz_mm: [0.0, 0.0, 0.0]           # optional: where its root sits on the flange
  rpy_deg: [0.0, 0.0, 0.0]          # optional
```

`urdf` es obligatorio y nombra un archivo `.urdf`, relativo a la carpeta de la
biblioteca. El URDF tiene los eslabones y las juntas de la herramienta y nada del
brazo: su raíz es la cara de la brida, +x hacia afuera de ella, y **no tiene
eslabón `tcp`** (el TCP es el de `mount`). Sus mallas son archivos junto a él,
nombrados en relación con él (sin `package://`). Los nombres de sus eslabones no
pueden ser los del brazo, ni `tcp` ni `world`: antepón el nombre de la
herramienta. Las juntas son `fixed`, `prismatic`, `revolute` o `continuous`;
`mimic` se respeta. BARC revisa todo esto al leer la ficha: un modelo que no
puede usar es un error de la ficha, y la herramienta no se puede montar.

Qué hace BARC con él:

- **MoveIt** recibe la herramienta en su modelo de colisiones, unida a
  `end_efector`, con cada junta móvil **congelada en su límite superior**: escribe
  el URDF de modo que el superior sea el más ancho (lo abierto de una pinza). Una
  trayectoria libre para la pinza abierta es libre para la cerrada. Los eslabones
  de la herramienta nunca colisionan entre sí ni con la brida.
- **La vista 3D** la dibuja tal como está: cada junta manejada por el `joint` de
  una salida (abajo) está donde está esa salida.
- **Gazebo** la recibe en su física, con sus juntas móviles libres y cada una
  manejada por un servo simulado: un PID sobre el esfuerzo de la junta cuyas
  ganancias se calculan a partir del `<inertial>` de lo que la junta mueve, así
  que dale masa a los eslabones móviles. Una mordaza frenada por una pieza la
  aprieta cada vez más fuerte, hasta 2 N (0.1 N m para una junta de revolución) o
  el límite `effort` de la junta si es menor. Detalles:
  [`barc_gazebo`](../packages/barc_gazebo.md), "The fitted tool is in the
  simulator".
- **Colisiones: primitivas donde la herramienta toca el trabajo.** MoveIt y
  Gazebo usan ambos el `<collision>` del URDF. Se permite una malla, pero un
  contacto con una malla le cuesta más al simulador que uno con una caja, un
  cilindro o una esfera (ver [`barc_gazebo`](../packages/barc_gazebo.md),
  "Performance"). Dale a las partes que sujetan, empujan o tocan una pieza una
  primitiva -- una caja que la contenga entera, para que MoveIt no planifique más
  cerca que con la malla -- y deja las mallas, si acaso, para el cuerpo, que no
  toca nada.

Una ficha sin `model` es una herramienta con solo un TCP, invisible. El
planificador compara su modelo y su TCP con los de la herramienta montada, y
`move_group` se vuelve a lanzar cuando difieren, así que montar una herramienta
con otro modelo lo hace igual que otro TCP. Un URDF editado a mano se vuelve a
leer cuando se guarda su ficha o se vuelve a montar la herramienta.

### `outputs` y `inputs`

Una entrada por canal, con el nombre con que lo mostrará el menú. Cada entrada
empieza con `port` y `signal`; el resto depende de la señal. **Un puerto por
entrada**: una pinza con dos servos tiene dos entradas. Un puerto lo usa una sola
entrada.

**Crudo y físico.** El firmware solo envía y lee valores *crudos* -- un pulso en
us, un ciclo de trabajo en %, una frecuencia en Hz, un bit -- y nunca sabe qué
herramienta está puesta. Lo que un valor crudo *significa* lo dice la ficha:
`calibration` es una lista de puntos `[raw, physical]`, unidos por rectas, y el
menú, las acciones y las rutinas solo hablan el valor físico. Una calibración
necesita al menos dos puntos, y el valor físico debe subir a lo largo de toda
ella, o bajar a lo largo de toda ella. Dos puntos hacen una recta; más puntos
siguen una curva. Más allá del primer y el último punto el valor se mantiene. Un
servo en espejo simplemente tiene su calibración al revés:
`[[1900, 0], [1050, 40]]`. El lado crudo debe estar dentro del rango crudo de la
señal: de 500 a 2500 us para un servo (y dentro de su `pulse_us`), de 0 a 100 %
para `pwm` y `pwm_in`, de 0 a 100000 Hz para `frequency`. `range` es `[min, max]`
con min < max, y queda dentro de lo que cubre la calibración.

#### Salidas

| `signal` | Crudo | Campos |
|---|---|---|
| `servo` | pulso [us], a 50 Hz | `pulse_us`, `unit`, `calibration`, `range`, `speed`, `on_estop`, `on_can_loss`, `joint` |
| `pwm` | ciclo de trabajo [%] | `freq_hz`, `unit`, `calibration`, `range`, `on_estop`, `on_can_loss`, `joint` |
| `digital` | 0 / 1 | `when_active`, `when_inactive`, `on_estop`, `on_can_loss` |

Toda salida también admite `port`, `signal` y `description`; `servo` y `pwm`
admiten además `if`.

```yaml
outputs:
  jaw:
    port: output1
    signal: servo
    pulse_us: [500, 2500]       # [us] the firmware never sends beyond this
    unit: mm
    calibration: [[1050, 0.0], [1900, 40.0]]   # [pulse us, mm]
    range: [0, 40]              # what can be asked, inside the calibration
    speed: 70                   # [unit/s] how fast it goes: how long a move takes
    on_estop: hold

  pump:
    port: output3
    signal: pwm
    freq_hz: 20000              # [Hz] shared with output4 (pair B)
    unit: "%"
    calibration: [[0, 0], [100, 100]]          # [duty %, %]
    range: [0, 100]
    on_estop: hold

  light:
    port: output5
    signal: digital
    when_active: lit            # what the menu says for 1
    when_inactive: dark         # and for 0
    on_estop: off
```

- `pulse_us` (servo) es `[min, max]` dentro de 500 a 2500 us, y 500 a 2500 si se
  omite. Es un límite duro: pida lo que pida la calibración o un error, el servo
  nunca se maneja más allá. Encuentra los extremos reales de un servo antes de
  escribir su calibración, y mantén `pulse_us` dentro de ellos.
- `freq_hz` (pwm) es un número de 1 a 40000 Hz.
- `speed` (servo, opcional, 0 o más) está en la unidad del canal por segundo. Un
  movimiento dura lo que dura su distancia a `speed`.
- `if` (opcional, cualquier canal salvo uno digital) le da al menú un texto en
  ciertos valores: donde está el canal, o adonde se envió, se lee
  `40.00 mm - max limit`. Solo DICE; no mueve nada ni decide nada. Cada valor
  está dentro del `range` del canal.

  ```yaml
      if:
        0: closed
        40: max limit
  ```

  Un valor cuenta como alcanzado dentro de medio por ciento del rango a cada
  lado.
- `on_estop` es lo que hace el canal cuando se enclava el paro de emergencia:
  `hold` (quedarse como está: una pinza conserva su pieza), `off` (sin pulso, 0 %,
  inactivo) o un valor en su unidad. Un paro que suelta lo que la herramienta
  sostiene puede ser peor que el movimiento que detuvo: elige por herramienta.
  (YAML lee `off` y `on` como falso y verdadero; ambas formas funcionan aquí.) Si
  no se dice, es `hold`.
- `on_can_loss` (opcional, por defecto `hold`) es lo que hace el canal cuando el
  nodo del brazo pierde la central (el bus CAN en silencio): los mismos valores
  que `on_estop`. El nodo lo hace por su cuenta, sin nadie a quien preguntar.
  `hold` mantiene la pieza de una pinza donde una caída podría lastimar (ver
  [`can_protocol.md`](../firmware/can_protocol.md), "The tool").
- `joint` (opcional, necesita `model`) es la junta del modelo que mueve la
  salida, y cuánto por unidad del canal: `q = value x per_unit +
  offset` (`offset` opcional), en metros para una junta prismática y radianes para una de
  revolución. `per_unit` no puede ser 0. Una pinza cuyas dos mordazas mueven cada
  una la mitad de la apertura, en mm:

  ```yaml
      joint: {name: ar4_gripper_jaw_1_joint, per_unit: 0.0005}
  ```

  La junta debe moverse por sí sola (ni `fixed` ni un `mimic`), y ninguna junta es
  movida por dos salidas; la mordaza que la refleja la sigue por su `mimic`. Solo
  dibuja: el planificador ve la herramienta congelada abierta diga lo que diga la
  salida.

#### Entradas

| `signal` | Crudo | Campos | Puertos |
|---|---|---|---|
| `digital` | 0 / 1 | `pull`, `active`, `when_active`, `when_inactive` | cualquier entrada |
| `pwm_in` | ciclo de trabajo [%] | `unit`, `calibration`, `range`, `if` | input3, input5 |
| `frequency` | [Hz] | `unit`, `calibration`, `range`, `if` | input3, input5 |

Toda entrada también admite `port`, `signal` y `description`. Los puertos que
miden son los que tienen `measure: true` en `tool_ports.yaml`.

```yaml
inputs:
  part_present:
    port: input2
    signal: digital
    pull: up                    # up | down | none: the pin's resistor
    active: low                 # high | low: which level means "active"
    when_active: part held
    when_inactive: empty

  distance:
    port: input3
    signal: pwm_in
    unit: mm
    calibration: [[10, 20], [90, 400]]          # [duty %, mm]
    range: [20, 400]
```

`pull` es `none` y `active` es `high` cuando se omiten. `pull` se revisa en la
ficha y no se envía a la placa (ver
[`barc_tool_manager`](../packages/barc_tool_manager.md), "The firmware driver").

### `safe_mode`

Opcional. Lo que hacen las salidas cuando el nodo del brazo ejecuta el **modo
seguro** de la herramienta: sus botones E1+E6 mantenidos 1 s mientras el bus CAN
está caído, para que la herramienta pueda dejarse segura a mano con BARC sin
poder alcanzarla -- una pinza se abre para soltar su pieza antes de rearmar el
brazo (ver [`can_protocol.md`](../firmware/can_protocol.md), "The tool"). Cada
salida que nombra pasa a `hold`, `off` o un valor en su unidad; una salida que no
nombra se mantiene. Una ficha sin él no tiene modo seguro: E1+E6 entonces no
cambia nada. No es para herramientas externas (sus salidas no están en los
puertos del nodo). Un bloque vacío es un error, y también lo es un nombre que no
sea una de las salidas de la herramienta.

```yaml
safe_mode:
  jaw: 27.7      # open (ar4_gripper)
```

BARC lo envía al nodo junto con el resto de la configuración de los puertos
cuando se monta la herramienta, cuando se arma el brazo y cuando se abre una
sesión (ver [`barc_tool_manager`](../packages/barc_tool_manager.md), "The
firmware driver").

### `streams`

Un sensor demasiado rico para un pin -- una cámara, un lidar, un sensor de fuerza
-- viene con un driver de ROS propio que publica un tópico. La ficha dice cuál, y
el menú de la herramienta lo muestra. BARC no lo procesa. Cada flujo necesita
`topic` y `type`.

```yaml
streams:
  camera:
    topic: /wrist_cam/image_raw
    type: sensor_msgs/Image
```

### `actions`

Lo que piden los botones del menú, la tecla de herramienta del mando y los pasos
de herramienta de una rutina. Cada acción es una línea, hecha de hasta cinco
partes que se ejecutan en este orden. Una acción necesita al menos `set`, `wait`
o `until`.

| Parte | Qué hace |
|---|---|
| `set: {channel: value, ...}` | pone salidas en valores físicos, **todas a la vez** (un solo comando: dos servos arrancan juntos) |
| `then: {channel: value, ...}` | cuando el `set` ha llegado, un segundo: bajar y volver a subir, para llegar a un lugar siempre desde el mismo lado. Necesita un `set` |
| `squeeze_us: {servo: us, ...}` | al final, cada servo nombrado se empuja desde donde lo dejaron `set`/`then` esa cantidad de us de pulso, nunca más allá de `pulse_us`: una pinza enviada al ancho de la pieza y apretada más allá |
| `until: {input: condition, ...}` | espera hasta que las entradas lo digan: `true`/`false` para una entrada digital, `"< 40"`, `"> 12.5"` para una medida (`<`, `<=`, `>`, `>=`, `==`). Si pasa antes `timeout` [s] (2 s si no se da), la acción **falla** |
| `wait: s` | luego espera ese tiempo |

`wait` y `timeout` son números de 0 a 60 s.

```yaml
actions:
  open:  {set: {jaw: 40}}
  close: {set: {jaw: 0}}
  grab:  {set: {jaw: 0}, until: {part_present: true}, timeout: 1.5}
  release_and_wait: {set: {jaw: 40}, wait: 0.5}
  toggle: [close, open]
  initial: open          # optional: done on connecting and on fitting
```

- `saved: true` (opcional) marca una acción agregada después con **Guardar como
  acción…**, que la escribe: más específica que las propias de la ficha, por lo
  que la pestaña Herramienta la muestra debajo de ellas y con menos peso. Sin él
  (o con `false`) la acción es una de las propias de la ficha. No cambia nada en
  cómo se ejecuta la acción; quítalo a mano para promover una acción guardada,
  ponlo para degradar una.
- Un `set` tarda lo que necesite su servo más lento a su `speed`, y nunca menos
  de 0.1 s.
- `then` y `squeeze_us` son para servos de los que no se puede confiar que lleguen
  a un pulso desde ambos lados, y para sujetar. Un tren de engranes con holgura
  termina más ancho al cerrar hasta un pulso que al abrir hasta él: `close:
  {set: {jaw: 0}, then: {jaw: 2}}` baja hasta el final y vuelve a subir, de modo
  que las mordazas siempre se detienen del mismo modo. Un servo enviado
  exactamente adonde están las caras de la pieza no la sujeta; `squeeze_us` lo
  envía más allá de ellas por un número de us (crudos, como los cuenta el servo,
  no 0, dentro de +-2000), y una pieza más delgada que el apriete deja el pulso en
  el extremo de `pulse_us`. El servo debe ser uno de los que fija la acción.
  `then` puede tomar `arg` como `set`; el apriete es en us y no toma ninguno. El
  toggle lee dónde TERMINA la acción.

  ```yaml
  close: {set: {jaw: 0}, then: {jaw: 2.0}}
  grip:
    arg: {unit: mm, range: [2, 27.7], default: 20}   # the part's width
    set: {jaw: arg}
    squeeze_us: {jaw: -166}
  ```
- `until` es cómo una acción sabe que funcionó: una pinza que cierra sobre nada
  falla en lugar de informar éxito, y una rutina se detiene ahí. Toda entrada que
  nombra debe ser una de la herramienta, y una entrada que sigue desconocida
  cuenta como falsa.
- `toggle` nombra las dos acciones entre las que alterna la tecla de herramienta.
  Cuál hace una pulsación se lee de dónde están las salidas: la segunda cuando la
  primera no cambiaría nada (toda salida que fija ya está ahí, un `arg` en su
  valor por defecto), la primera en caso contrario. Una salida nunca fijada está
  en el extremo bajo de su `range`, así que escribe el par de modo que el extremo
  bajo sea lo que deshace la primera: `[close, open]` con `0` cerrado. Una pinza
  entonces empieza cerrada -- como la hace aparecer Gazebo y la dibuja la vista --
  y la primera pulsación la abre; una mordaza fijada a mano o por otra acción
  también cuenta. Las salidas de una herramienta externa son de su nodo: ahí la
  tecla va por la última acción que hizo, la primera desde el reposo. Sin
  `toggle`, una herramienta con una sola acción hace esa. Una acción del par que
  toma un valor necesita un valor por defecto, ya que la tecla de herramienta no
  da ninguno.
- `initial` (opcional) nombra la acción que BARC hace por sí solo para que él y la
  herramienta partan del mismo estado conocido: `initial: open` para una pinza.
  BARC no puede leer dónde está un servo -- solo le envía pulsos, y hasta que
  envía uno cuenta una salida en el extremo bajo de su rango, que no tiene por qué
  ser donde está la herramienta. Así que la acción se hace cada vez que los dos
  pudieron separarse: cuando el brazo se **habilita** (el protocolo de encendido
  descrito en [`architecture.md`](architecture.md): motores encendidos, HOME,
  luego esto), cuando se monta la herramienta, y cuando el simulador devuelve el
  brazo tras un cambio de herramienta (sus juntas aparecen otra vez en 0) --
  siempre con el brazo habilitado: una herramienta montada en un brazo
  DESHABILITADO espera a la habilitación. Espera a que el puerto esté arriba y no
  recargando, el paro liberado y la herramienta libre (una externa, lista), se
  ejecuta como cualquier acción y queda registrada. **Una pieza en la herramienta
  se suelta**: ese es el precio de partir de un estado conocido, y el brazo está
  en reposo entonces. Una acción que toma un valor necesita un valor por defecto.
  `toggle` e `initial` van al final de `actions`; guardar una acción desde la
  pestaña Herramienta los mantiene ahí. La ficha de una herramienta externa
  también admite `initial`, enviado a su nodo una vez que está listo.
- Una acción puede tener un `description` para el menú.

#### Una acción que toma un valor: `arg`

Una acción puede tomar **un valor** de quien la ejecuta: cuánto cerrar, qué
porcentaje. Lo declara en `arg`, y escribe `arg` donde iría un número en `set`:

```yaml
actions:
  close_to:                                   # close to an opening
    arg: {unit: mm, range: [0, 29], default: 20}
    set: {jaw: arg}
  close_pct:                                  # the same, as a percentage
    arg: {unit: "%", default: 70}
    set: {jaw: arg}
  grab:                                       # close and check there is a part
    arg: {unit: mm, default: 20}
    set: {jaw: arg}
    until: {part_present: true}
    timeout: 1.5
```

- `unit` es la unidad de las salidas que lo toman (`mm` aquí), o `"%"`. Con `%`, de
  0 a 100 se reparte sobre el rango de cada salida que lo toma: para una mordaza
  de 0-29 mm, 70 % son 20.3 mm.
- `range` es lo que se puede pedir; sin él, el rango de las salidas (0-100 para
  `%`). No puede ir más allá de lo que aceptan las salidas.
- `default` es el valor cuando no se da ninguno, dentro del rango. Sin él siempre
  hay que dar un valor, y la acción no puede estar en `toggle` ni ser la acción
  `initial` (ni la tecla de herramienta ni BARC dan uno).
- Varias salidas de un mismo `set` pueden tomar `arg`: una pinza de dos servos
  cierra ambos dedos al mismo valor.
- Una salida digital no puede tomarlo.

Quién da el valor:

- un paso de rutina, `value` en la unidad de la acción (sin él, el valor por
  defecto);
- la pestaña Herramienta, en la casilla junto al botón de la acción;
- la puerta y el mando: `tool close_to:22`, `teach_tool close_to:22`.

Un paso que da un valor a una acción que no toma ninguno, o uno fuera de su rango,
deja la rutina inutilizable antes de ejecutarla, con el motivo. Un valor de `0.0`
en una acción que no toma ninguno no es un valor y se ignora. Las rutinas se
escriben como dice [`routines_guide.md`](routines_guide.md).

Una pinza de dos servos, cada dedo por su cuenta:

```yaml
outputs:
  left_finger:
    port: output1
    signal: servo
    pulse_us: [500, 2500]
    unit: mm
    calibration: [[1050, 0.0], [1900, 20.0]]
    range: [0, 20]
    speed: 40
    on_estop: hold
  right_finger:
    port: output2               # same pair as output1: both at 50 Hz
    signal: servo
    pulse_us: [500, 2500]
    unit: mm
    calibration: [[1900, 0.0], [1050, 20.0]]   # mounted mirrored
    range: [0, 20]
    speed: 40
    on_estop: hold

actions:
  open:  {set: {left_finger: 20, right_finger: 20}}
  close: {set: {left_finger: 0, right_finger: 0}}
  close_to:
    arg: {unit: mm, default: 10}
    set: {left_finger: arg, right_finger: arg}
```

## Buen uso: qué va en una herramienta, qué va en una rutina

Una ficha puede describir mucho; que pueda no significa que deba. El brazo y la
herramienta trabajan juntos, y el lugar donde se coordinan es la **rutina**, no
la herramienta.

**Una acción de herramienta es un gesto**: abrir, cerrar, tomar, soltar,
encender. Es corta, termina por sí sola y hace una sola cosa: envía salidas
(`set`), espera a un sensor (`until`, siempre con un `timeout`) y da tiempo
(`wait`). No repite ni se bifurca. Si una acción necesita decidir entre dos
caminos, la decisión pertenece a la rutina que la llamó: "cerrar; si no se sintió
ninguna pieza, abrir y volver a intentar" es una rutina que lee el resultado de
`grab`, no un `grab` más listo.

**Una rutina decide.** Mueve el brazo, llama a las acciones de la herramienta
como pasos y lee si funcionaron; ahí viven los reintentos, las alarmas y el orden
de las cosas, a la vista de todo el proceso.

**Una herramienta que necesita lógica propia no es una herramienta simple.** Una
cámara que encuentra piezas, un atornillador que controla su par, un cambiador de
herramientas: su lógica corre en su PROPIO nodo, y BARC habla con ellas por un
protocolo (ver "Herramientas externas" abajo) -- les pide sus acciones y lee sus
resultados, como hace con los de una herramienta simple. No reconstruyas esa
lógica con `set` y `until` en una ficha.

**Toda acción de herramienta está abierta al resto de ROS 2**:
`/tool_manager/command` la ejecuta, `/tool_state` dice cómo salió. Un programa
tuyo puede usar la herramienta sin el menú.

En resumen:

| | Herramienta simple (una ficha) | Rutina | Herramienta compleja (nodo propio) |
|---|---|---|---|
| Qué contiene | gestos: set, until, wait | el proceso: movimientos del brazo, pasos de herramienta, decisiones | su propia lógica |
| Bifurcaciones, ciclos | no | sí | asunto suyo |
| Quién la ejecuta | tool_manager | motion_controller | su nodo |

<a id="external-tools-a-node-of-their-own"></a>
## Herramientas externas: un nodo propio

Una herramienta cuya lógica es propia corre en su propio nodo de ROS 2, y la
ficha dice `driver: external` en lugar de listar pines. Todo lo demás sigue como
con una herramienta simple: la ficha en la biblioteca, el montaje con
confirmación, el TCP y el modelo, la pestaña Herramienta, `tool:` y los pasos de
herramienta en las rutinas, `/tool_manager/command`.

### Dos maneras de obtener el nodo

- **Un adaptador a un driver que ya existe.** Busca esto primero: muchas
  herramientas ya tienen un driver de ROS 2 de su fabricante o de la comunidad
  (pinzas Robotiq, OnRobot, Schunk, cualquier pinza sobre el
  `parallel_gripper_controller` / `gripper_controllers` de ros2_control, cámaras
  RealSense u Orbbec). El driver se queda como está; un nodo corto traduce las
  acciones de BARC a las acciones, tópicos o servicios del driver y sus
  respuestas de vuelta a resultados. El driver no conoce BARC, y puede usarse en
  otros lugares.
- **Un driver desde cero.** Cuando no existe nada, el nodo habla con el hardware
  directamente: un puerto serial, USB, una biblioteca del fabricante.

Ambos se escriben a partir de la misma plantilla (`barc_tool_sdk`, Python o C++;
su guía es [`barc_tool_sdk`](../packages/barc_tool_sdk.md)), y hay ejemplos
funcionales en [`barc_tool_examples`](../packages/barc_tool_examples.md): un
atornillador desde cero, y un adaptador a una pinza sobre el
`parallel_gripper_controller` de ros2_control. La clase base del SDK hace el lado
de BARC -- el servidor de acciones, el estado, el paro, la cancelación, el
parámetro `simulated` -- y el programador escribe solo la herramienta. Dentro del
nodo todo es libre: cómo llega al hardware, sus propios tópicos, servicios,
parámetros e hilos. La única regla: nunca mueve el brazo; lo hace la rutina, a
través de BARC.

### La ficha

```yaml
driver:
  type: external
  node: /gripper_adapter            # BARC talks to <node>/execute and <node>/state
  start:                            # what this tool needs running, in order
    - name: driver
      launch: {package: robotiq_driver, file: robotiq_gripper.launch.py}
      args: {com_port: /dev/ttyUSB0}
      ready: {action: /robotiq_gripper_controller/gripper_cmd}
    - name: adapter
      run: {package: my_gripper_tool, executable: gripper_adapter}
      params: {gripper_action: /robotiq_gripper_controller/gripper_cmd}
  ready_timeout: 15                 # [s] all of it up and the node ready

actions:
  close_to:
    arg: {unit: mm, range: [0, 85], default: 20}
    timeout: 5                      # [s] mandatory: BARC cancels it after this
    results: {opening: mm, gripped: ""}
    description: close to an opening
```

- Una ficha externa no tiene `outputs`, `inputs`, `streams` ni `safe_mode`, y sus
  acciones no tienen `set`, `then`, `squeeze_us`, `until` ni `wait`: eso lo hace
  el nodo. Necesita al menos una acción. El bloque `driver` admite `type`
  (`external`), `node` (el nombre completo del nodo, como `/gripper_adapter`),
  `start` y `ready_timeout` (segundos mayores que 0, 15 si se omite). Una acción
  admite `arg`, `timeout` (obligatorio, segundos mayores que 0), `results` y
  `description`. `arg` funciona como en una herramienta simple (unidad, rango,
  valor por defecto, `%`) y se revisa antes de enviarse; aquí `range` es
  obligatorio a menos que la unidad sea `%`. `results` nombra lo que devuelve la
  acción, como `name: unit` (`""` si no tiene), para mostrarlo y registrarlo.
  `toggle` (una lista de otras dos acciones) e `initial` funcionan como en una
  herramienta simple.
- **`start` es la lista de lo que la herramienta necesita**, y cada entrada puede
  ser cualquiera de estas:

  | Entrada | Para | Ejemplo |
  |---|---|---|
  | `run: {package, executable}` | un nodo de ROS 2: un driver propio, un adaptador | `run: {package: my_tool, executable: screwdriver_node}` |
  | `launch: {package, file}` | un archivo de lanzamiento, que puede levantar varios nodos | `launch: {package: robotiq_driver, file: gripper.launch.py}` |
  | `command: [...]` | cualquier programa que no sea ROS 2: un puente serial, un servidor de cámara, un script | `command: [python3, ~/tools/cam_server.py, --port, "5000"]` |

  Cada entrada lleva exactamente una de estas, y puede tener además un `name` (una
  etiqueta; por defecto su ejecutable o archivo, o `command<N>`), `env` (un mapa
  de variables de entorno) y `ready`. Para `run`, `args` es una lista de
  argumentos de línea de comandos y `params` un mapa de parámetros del nodo; para
  `launch`, `args` es un mapa de argumentos de lanzamiento y no hay `params`; un
  `command` lleva sus argumentos en el propio comando. `ready` es lo que le dice a
  BARC que la entrada está arriba: un `node`, una `action`, un `topic` o un
  `service` (un nombre completo) que aparece, o `alive: <s>` (sigue ejecutándose
  tras ese tiempo). Una entrada sin `ready` cuenta como arriba cuando sigue
  ejecutándose después de 1 s. Una herramienta desde cero tiene una entrada; un
  adaptador, dos o más. Para BARC es lo mismo.
- **Lo que BARC pasa a cada entrada**, para que cada pieza sepa si corre en el
  simulador y para qué ficha:

  | Entrada | Cómo |
  |---|---|
  | `run` | los parámetros `simulated` (true/false) y `tool` (el nombre de la ficha) |
  | `launch` | los argumentos de lanzamiento `simulated:=` y `tool:=` (un archivo de lanzamiento que no los declara los ignora) |
  | todas, `command` también | las variables de entorno `BARC_SIMULATED` (1/0) y `BARC_TOOL` |

  Cada entrada corre en un grupo de procesos propio, de modo que detenerla
  alcanza a todo proceso que inició (el nodo detrás de `ros2 run`, cada nodo de un
  archivo de lanzamiento).
- **Cuando se monta la herramienta**, BARC inicia las entradas en orden, cada una
  cuando la anterior está lista, luego espera a que el estado del nodo diga
  `ready` y comprueba que atiende las acciones de la ficha. No antes de que BARC
  conozca el puerto (simulador o brazo real), ya que `simulated` va a cada
  entrada; cuando el puerto cambia entre los dos, las baja y las vuelve a subir
  con el valor nuevo. Si algo no sube, lo que se inició se baja de nuevo y la
  herramienta queda montada pero marcada *node not answering*: sus acciones se
  rechazan y las rutinas que la usan no arrancan.
- **Cuando se retira** (en IDLE o DISABLED), BARC cancela lo que está corriendo y
  detiene las entradas en orden inverso, el adaptador antes que su driver: SIGINT
  al grupo de la entrada (un Ctrl+C, los nodos cierran limpiamente), SIGTERM tras
  10 s, SIGKILL 3 s después.
- **Lo que ya estaba corriendo** cuando se montó la herramienta (un driver que
  iniciaste a mano) BARC lo usa, y lo deja corriendo: solo detiene lo que él
  inició.
- **`start` es opcional**: sin él, BARC no inicia nada y solo espera al nodo.
- Como `command` ejecuta cualquier programa, la confirmación de montaje lista todo
  lo que la ficha iniciará, en orden, y la línea de la biblioteca para la ficha
  también lo dice. Monta fichas en las que confíes.
- **Antes de montarla, compruébala**: `ros2 run barc_tool_sdk check SHEET` inicia
  la herramienta exactamente así, en un dominio de ROS propio, y la sujeta al
  contrato y a su ficha (ver [`barc_tool_sdk`](../packages/barc_tool_sdk.md),
  "Testing it"). Las fichas de ejemplo están en `barc_tool_examples/sheets/`.

### El contrato

Lo escribe el SDK; un nodo escrito sin él debe mantener lo mismo
(`barc_tool_examples/test/test_contract.py` lo comprueba):

| | Nombre | Tipo |
|---|---|---|
| Las acciones | `<node>/execute` | acción `barc_interfaces/action/ToolAction`: la acción y su valor; progreso mientras trabaja; éxito, un mensaje y valores con nombre |
| Su estado | `<node>/state` | `barc_interfaces/msg/ExternalToolState`, latched, de nuevo al menos cada 0.5 s: listo, ocupado, sus acciones, valores en vivo, falla |
| El paro | `/system_state` | el nodo se detiene por sí solo cuando `estop_latched`, sin esperar la cancelación de BARC |
| Simulación | parámetro `simulated` | true en el simulador: el nodo simula su hardware |

BARC (tool_manager) cancela una acción en un paro de emergencia, pasado su
`timeout` (con una gracia de 2 s), o cuando se retira la herramienta. Un estado
en silencio por más de 1 s mientras está montada marca la herramienta como no
lista, y lo dice una vez en el registro (y de nuevo cuando responde).

## En la pestaña Herramienta

- Cada salida es un control en su unidad física. Un servo o un PWM es un número
  enviado con **Ir**, y un botón **min/max** que lo lleva a un extremo de su
  `range` o al otro; una salida digital es un interruptor. Moverla a mano se
  permite en cualquier modo salvo AUTO (en reposo, en jog, enseñando) y mientras
  la herramienta no esté ocupada.
- La lectura de una salida es su objetivo: adonde se envió. Dónde ESTÁ un servo se
  muestra con las entradas, como una *posición estimada*: un servo simple no la
  informa, así que se calcula a partir de su `speed`, confiando en que va adonde
  se le envía. Se mueve paso a paso, y dice adónde va mientras viaja. Un `speed`
  equivocado hace que la pantalla y el brazo discrepen: mídelo.
- Cada entrada muestra su valor con su significado. En el simulador no hay sensor
  real: la pestaña permite forzar una entrada a mano, para probar el `until` de
  una acción. En el brazo real las entradas se leen, nunca se fuerzan.
- Cada acción es un botón, en dos bloques, cada uno de tres columnas del mismo
  ancho:

  | Bloque | Qué acciones | Cómo se ven |
  |---|---|---|
  | las propias de la ficha, arriba | toda acción sin `saved: true` | botones más altos, en negrita |
  | **Guardadas**, abajo | las que tienen `saved: true` (escritas por **Guardar como acción…**) | botones simples |

  Dentro de cada bloque:

  | Lugar | Qué acciones |
  |---|---|
  | primero (solo el bloque de la ficha) | el par de `toggle`, en su orden: los dos de todos los días de la tecla de herramienta |
  | luego | toda otra acción sin valor, en el orden de la ficha |
  | al final, una fila cada una | una acción que toma un valor (`arg`): su botón a lo ancho de dos columnas, la casilla del valor en la tercera |

  Una ficha sin `toggle` conserva su propio orden. Para mover un botón, mueve su
  acción en la ficha; para moverlo entre bloques, su `saved`.
- **Guardar como acción…** toma las salidas como están ahora y las agrega a la
  ficha como una acción nueva: las posiciones se hacen moviendo los deslizadores,
  no tecleando.
- **Una herramienta externa** muestra su nodo en lugar de canales: cómo está
  (verde cuando está lista, rojo con el motivo cuando no: arrancando, sin
  responder, una falla...), lo que lee ahora (sus `values`), una barra con el
  progreso de la acción en curso y lo que está haciendo, y los resultados de la
  última acción. Sus botones de acción funcionan solo mientras su nodo está
  listo, y no hay **Guardar como acción…**: sus acciones son de su nodo.
- La biblioteca es una lista desplegable de las fichas, con **Carpeta...** para
  abrir la carpeta de la biblioteca: las herramientas se escriben, copian y borran
  ahí, en sus archivos. **Montar** y **Retirar** preguntan primero, diciendo cómo
  cambian el TCP y la carga útil, y solo con el brazo en IDLE o DISABLED, el paro
  liberado y la herramienta no ocupada.

## Qué puede y qué no puede manejar BARC

Una herramienta puede no declarar ninguna entrada: una pinza con un servo simple,
como la del AR4, no puede saber si sostiene una pieza, así que declara una salida
y acciones que envían las mordazas y hacen `wait`. `until` es para herramientas
con un sensor.

Dentro: todo lo hecho de hasta cinco salidas (servo, PWM, encendido/apagado) y
cinco entradas (encendido/apagado, PWM o frecuencia en dos de ellas), más
cualquier número de tópicos de ROS; acciones que fijan, esperan y comprueban.

Fuera, por ahora (ver también [`not_done.md`](not_done.md)):

- **Cerrar un lazo entre un sensor y el movimiento del brazo** (control de fuerza,
  seguir lo que ve una cámara). Las acciones son pasos discretos.
- **Procesar un flujo.** La pestaña muestra que está ahí; nada lo lee.
- **Sensores en un bus** (I2C, SPI, UART): cada uno necesita su propio driver en el
  firmware. Entran uno por uno, o por un driver de ROS como un flujo.
- **Cambiar de herramienta automáticamente.** Se monta una herramienta a la vez.

## Dónde está el resto

- El formato, revisado: `barc_tool_manager/barc_tool_manager/tool_schema.py`
  (fichas externas: `barc_tool_sdk/barc_tool_sdk/sheet.py`).
- El nodo que posee la biblioteca y ejecuta las acciones:
  [`barc_tool_manager`](../packages/barc_tool_manager.md).
- Instalación y primer arranque: [`getting_started.md`](getting_started.md).
- Las licencias de una herramienta derivada del diseño de otro van en el `NOTICE`
  del repositorio (la pinza AR4 es CC BY, y su adaptación sigue siendo CC BY).
