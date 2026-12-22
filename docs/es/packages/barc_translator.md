> English version: [../../en/packages/barc_translator.md](../../en/packages/barc_translator.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_translator

**Traduce los mensajes propios del sistema para quien los muestra.** Los nodos
publican su texto ya escrito, en inglés. Una interfaz que quiere otro idioma
envía ese texto aquí y lo recibe de vuelta en el idioma que pidió. Ningún nodo
sabe que este existe.

Es un periférico de las interfaces, no una parte del control. Si no está en
ejecución, una interfaz muestra el original en inglés y nada más cambia; mover
el brazo nunca lo espera. `scripts/launch_barc.sh` lo lista entre los nodos
opcionales y lo inicia solo cuando se quiere la GUI.

## Por qué un nodo, y por qué compara texto terminado

Las alternativas eran un código por mensaje, que cada nodo y las definiciones
de mensajes tendrían que cargar, o un parámetro de idioma por nodo, lo que obliga
a relanzar el sistema para cambiar de idioma. Aquí el costo cae en un solo
lugar, y un tercer idioma es una clave de entrada más en las tablas (ver
"Cómo agregar un idioma"). Al ser un servicio, también atiende a cualquier interfaz:
una pantalla, un panel remoto o un puente HTTP piden lo mismo.

El precio de comparar sobre texto terminado: si se reescribe un mensaje en su
nodo, su entrada deja de coincidir. Nada se rompe. Se muestra el inglés,
`known` es falso para ese texto y el nodo lo registra (ver "Qué pasa con un
texto desconocido").

## Qué sirve

`~/translate` (`/barc_translator/translate`), tipo `barc_interfaces/Translate`
(`barc_interfaces/srv/Translate.srv`):

| Dirección | Campo | Significado |
|-----------|-------|-------------|
| solicitud | `string[] texts` | textos terminados, exactamente como los escribió el nodo emisor |
| solicitud | `string language` | código de idioma; el nodo acepta los códigos de `LANGUAGES` en `catalog.py` (`es`, `en`) |
| respuesta | `string[] texts` | misma longitud y orden que la solicitud |
| respuesta | `bool[] known` | falso donde el original volvió sin cambios |

La entrada es un lote por el momento en que el operador cambia de idioma, cuando
se vuelve a dibujar todo el historial de una vez. En régimen estable, un
llamador que guarda en caché lo que ya preguntó no cuesta nada. La GUI lo hace:
`barc_gui/src/bridge.cpp` mantiene una caché indexada por (texto, idioma), reúne
los textos que le faltan y los envía en una sola solicitud cada 200 ms
(`flushTranslations`).

Un texto sin entrada no es un error. La llamada tiene éxito, el texto vuelve
como entró y `known` lo indica. El llamador muestra el original, que es lo que
mostraría sin ningún traductor.

## Qué publica

- `/node_heartbeat`, mediante `barc_utils.heartbeat.Heartbeat`.
- `/ui/event_log`, mediante `barc_utils.eventlog.EventLogger`: una línea al
  iniciar, `barc_translator ready; <n> entries, languages: es, en`.

No lee ningún tópico. Al iniciar ejecuta `check()` y registra cada problema como
un error `catalog: ...` en el registro del nodo; el nodo arranca de todos modos.

## Parámetro y lanzamiento

| Parámetro | Valor por defecto | Significado |
|-----------|-------------------|-------------|
| `report_unknown` | `true` | registra, una vez, cada texto que llega y no está en el catálogo |

`launch/barc_translator.launch.py` inicia el nodo (`name="barc_translator"`) y
expone `report_unknown` como argumento de lanzamiento con el mismo valor por
defecto. Los scripts lo inician con `ros2 run barc_translator barc_translator`.

## Cómo se compara un texto

El código está en `barc_translator/matcher.py`, clase `Translator`, construida
una sola vez a partir de `ENTRIES` de `catalog.py`. Una llamada es
`Translator()(text, language)` y devuelve `(translated text, recognised)`.

1. **Entradas exactas** (clave sin `{}`) van en un diccionario y se resuelven
   con una sola búsqueda. Son casi todo el tráfico.
2. **Entradas con `{}`** se vuelven expresiones regulares ancladas en ambos
   extremos: cada `{}` es un hueco no vacío (`(.+?)`) y el resto de la clave se
   compara literalmente. Los patrones de las tablas del firmware
   (`FIRMWARE_ENTRIES` en `catalog.py`) se prueban primero, luego todos los
   demás. Dentro de cada grupo se prueban desde el que tiene más texto fijo
   (largo de la clave menos dos por hueco) hasta el que tiene menos. Sin anclar,
   o en otro orden, `routine '{}' started` se tragaría
   `routine 'x' started, cycling` y respondería uno por otro.
3. **Primero el firmware.** Una línea del firmware se escribe en su tabla
   exactamente como la construye el firmware, así que debe llegar a su propia
   entrada incluso donde el patrón general de un nodo también la reconoce:
   `node: J3 zero refused: unknown reason` coincide también con
   `{} refused: {}` (`tables/link_manager.py`). Ningún patrón del firmware
   coincide con una línea de otra tabla, así que el orden no le quita nada a los
   nodos. `test_firmware_patterns_first` en `test/test_catalog.py` comprueba
   ambas cosas.
4. **Empates.** Dos patrones del mismo grupo con la misma cantidad de texto fijo
   se prueban en el orden de `ENTRIES`, porque la ordenación es estable. Ese
   orden es el de las tablas en `catalog.py`, así que el orden de esa lista
   importa para los empates.
5. **Los huecos se traducen a su vez.** Cada valor capturado por un hueco se
   busca también en el catálogo; si es un texto del catálogo vuelve traducido, y
   si no vuelve como estaba (los nombres de rutinas, de juntas y los números no
   están en el catálogo). Esto es lo que permite que un nodo cite la frase de
   otro: `connecting over SIM: waiting for /clock` sale completo en español. El
   anidamiento llega a `MAX_DEPTH = 2` niveles de profundidad; el límite evita
   que un texto patológico recurra sin fin.
6. **Un texto desconocido** vuelve sin cambios con `known = false`. Un idioma sin
   columna en una entrada que coincide también vuelve sin cambios con
   `known = false`.

Lo que se deja intacto a propósito, y se reconoce para que no llene la lista de
lo que falta:

- **El vocabulario de la máquina**, `MACHINE_WORDS` en `catalog.py` (`IDLE`,
  `JOG`, `MOVE`, `ARRIVED`, `UNREACHABLE`, `AUTO`, `ESTOP`, `ALARM`, `TEACH`,
  `NO_PORT`, `DISCONNECTED`, `TOOL_CHANGE`). Para cada palabra el catálogo recibe
  `WORD`, `WORD -> {}` y `WORD: {}`, idénticas en todos los idiomas.
- **Los nombres de nodos**, `BEATING_NODES` en `catalog.py`. Para cada uno,
  `<node>: {}` conserva el nombre y traduce el detalle del hueco (la alarma de
  nodo degradado del watchdog es `<node>: <detail the node put in its heartbeat>`).
- Los nombres propios que eligió el operador (rutinas, puntos), los marcos y los
  puertos no están en el catálogo. Vuelven como entraron y, como un llamador no
  puede saber que un texto es un nombre, aparecen en la lista de desconocidos.
  Eso es lo esperado. Los nombres no se agregan al catálogo.

### Qué pasa con un texto desconocido

Con `report_unknown` verdadero, la primera vez que un texto no se reconoce el
nodo registra `untranslated: '<text>'` a nivel info en su propio registro (una
vez por texto, en el registro del nodo, no en `/ui/event_log`). Usar el sistema
produce así la lista de lo que falta traducir. Un idioma desconocido se registra
una vez como advertencia (`unknown language '<code>'; the original text goes
back. Available: ...`); todos los textos de esa solicitud vuelven con
`known = false`.

Los textos reportados y los códigos de idioma reportados se guardan en dos
conjuntos separados, de modo que un texto igual a un código de idioma ya
reportado se reporta igualmente una vez.

## El catálogo

```
barc_translator/
  catalog.py        LANGUAGES, ENTRIES, MACHINE_WORDS, BEATING_NODES, check()
  tables/entry.py   _e(): how one entry is written
  tables/<node>.py  the texts of one node: ENTRIES = [_e(...), ...]
  tables/central_firmware.py  the lines the central firmware sends unasked
```

Una entrada es `(key, {language: text})`. En una tabla se escribe con `_e`:

```python
_e("J{} zero refused: {}", "cero de J{} rechazado: {}")
```

El primer texto es la clave y el inglés; el segundo es el español. `_e`
devuelve `(key, {"es": es, "en": key})`.

`check()` devuelve una lista de problemas, vacía cuando todo está bien. Informa,
por entrada: una clave repetida, un idioma que falta, un texto vacío, una
cantidad de `{}` distinta de la de la clave, un texto que no es ASCII simple. Un
hueco que existe en un idioma y no en otro no fallaría donde se escribe; fallaría
al sustituir, frente al operador. El texto es ASCII (sin acentos ni eñe) como el
resto del código.

Las tablas se unen en `catalog.py` en este orden: central_firmware (como
`FIRMWARE_ENTRIES`), mode_manager, motion_controller, input_router,
gamepad_driver, link_manager, system_watchdog, routine_manager, tool_manager,
arm_control, translator; luego se agregan las palabras de la máquina y los
nombres de nodos. La tabla `tables/translator.py` contiene la línea de arranque
del propio nodo. Al momento de escribir, `ENTRIES` tiene 1200 entradas
(`python -I -c "import sys; sys.path.insert(0, '.'); from barc_translator import
catalog; print(len(catalog.ENTRIES))"` desde la carpeta del paquete).

### Las líneas del firmware

La consola del firmware está en inglés y es un canal de depuración. Lo que le
dice al operador se traduce aquí, en el PC, en una tabla por firmware, de modo
que un firmware distinto necesita una tabla, no español dentro del firmware. Las
líneas que llegan al operador son las líneas `seq 0` de la placa central:
arm_control escribe cada una en `/ui/event_log` a medida que llega
(`firmware_session.py`, `_on_console_out`), y el registro de la GUI la pide aquí.
Son las líneas de `tell()` en `firmware/central/main/arm_hw.c` y los eventos de
la placa nodo, que viajan por CAN como códigos y que la central redacta en
`node_words()` (`node_words.c`). Ambas están en `tables/central_firmware.py`.
Las respuestas a comandos de consola (`seq` del comando) van solo a
`/arm_console_out`, que la GUI no muestra, y no están en el catálogo.

La clave es la línea tal como la construye el firmware: un número o un valor
libre es un `{}`, y una palabra que el firmware elige de un conjunto fijo
(`pressed` o `released`, un motivo de rechazo, un tipo de prueba) se escribe
completa, una entrada por palabra. `test/test_firmware_lines.py` lee `arm_hw.c` y
`node_words.c` en el repositorio, expande cada cadena de formato de la misma
manera y exige que las claves de la tabla sean exactamente ese conjunto; lista a
mano la única expansión que el firmware no puede enviar
(`calibration: ? test on J{} ({} s)`), y se omite cuando la carpeta del firmware
no está. Un cambio de redacción en el firmware, por lo tanto, hace fallar esta
prueba hasta que la tabla lo siga.

## Cómo agregar una entrada

1. Encuentra el texto exacto en inglés que escribe el nodo. La línea del
   registro del nodo, o la línea `untranslated: '...'` que registró el
   traductor, es la fuente. Cópiala carácter por carácter: la clave se compara
   con el texto completo.
2. Abre `barc_translator/tables/<that node>.py`. Por cada valor que inserta el
   nodo (un número, un nombre, una frase entre comillas) escribe `{}` en la
   clave.
3. Agrega `_e("<English with {}>", "<Spanish with the same number of {}>")`, en
   ASCII simple, cerca de las entradas de la misma área. Una clave no debe
   repetirse.
4. Ejecuta la prueba: `colcon test --packages-select barc_translator`.
   `test_catalog_is_consistent` falla con el problema exacto si un idioma, un
   hueco o la regla ASCII están mal.

Una clave con más texto fijo gana sobre una general. Úsalo para darle a un caso
especial su propia redacción sin tocar la entrada general. Un ejemplo en
`tables/arm_control.py`: `link_manager.py` tiene la general `{} refused: {}`
(`{} rechazado: {}`). El comando de cero del brazo se rechaza con
`J2 zero refused: the arm is moving`, que la entrada general también atraparía,
pero `J{} zero refused: {}` tiene más texto fijo y gana, dando
`cero de J2 rechazado: el brazo se esta moviendo`. La misma entrada existe junto
a `J{} zero {}` para los demás resultados, y `control mode refused: {}` se
escribe completa por la misma razón. Si una entrada nueva no gana, compara
cuánto texto fijo tiene cada candidata y escribe completa la específica.

Agrega una línea de prueba a `test/test_catalog.py`
(`tr(text, "es") == (expected, True)`) cuando la entrada dependa de las reglas
de coincidencia (anidamiento, una entrada general que compite).

Una línea del firmware central va en `tables/central_firmware.py`, escrita como
la construye el firmware; `test_firmware_lines.py` dice qué línea falta. Un
**firmware nuevo** recibe su propia tabla, agregada a `FIRMWARE_ENTRIES` en
`catalog.py`.

Un **nodo nuevo** recibe un módulo nuevo: crea `tables/<node>.py` como los demás
(`from barc_translator.tables.entry import _e`, `ENTRIES = [...]`), agrega el
módulo a la lista `from barc_translator.tables import (...)` de `catalog.py`, y
agrega `<node>.ENTRIES +` a `ENTRIES` en el lugar donde sus entradas deban
quedar entre los empates. Si el nodo publica un latido, agrega también su nombre
a `BEATING_NODES`.

## Cómo agregar un idioma

Cambios en `barc_translator`:

1. `LANGUAGES` en `catalog.py`: agrega el código (por ejemplo `"fr"`). El nodo
   acepta una solicitud solo para un código de esa tupla, y `check()` informa
   cada entrada que no lo tiene.
2. Cada entrada necesita la nueva clave. `_e` en `tables/entry.py` construye solo
   `"es"` y `"en"`, así que debe recibir el nuevo texto (un parámetro extra) o las
   entradas deben escribirse como tuplas `(key, {...})`. Mientras no todas la
   tengan, `check()` lista `missing fr` por cada una, y el nodo las registra al
   iniciar.
3. Los dos bucles de `catalog.py` que construyen las entradas de `MACHINE_WORDS` y
   `BEATING_NODES` escriben `{"es": ..., "en": ...}` a mano: agrega el nuevo
   código en ambos. Sus textos son los mismos en todos los idiomas.

No se toca ningún nodo ni se regenera ningún mensaje. La GUI necesita más,
porque la lista de idiomas está fija en ella (al propio nodo traductor no se le
puede pedir un código que la GUI nunca envía):

- `barc_gui/include/barc_gui/texts.hpp`: `enum class Language {ES = 0, EN = 1}`
  y `kNumLanguages = 2`; `Entry` es `std::array<QString, kNumLanguages>`.
- `barc_gui/src/translator.cpp`: los códigos `kCodes` y los nombres del menú
  `kNames`, ambos con una posición por idioma.
- `barc_gui/src/texts.cpp`: cada entrada de la tabla propia de la GUI lista sus
  dos cadenas; cada una necesita una tercera. `check()` en `translator.cpp`
  compara los marcadores entre idiomas.
- `barc_gui/src/bridge.cpp`: el parámetro `language` se lee solo como `en` o `es`
  (cualquier otro valor registra `unknown language` y vuelve a `es`), y
  `flushTranslations` construye el código de la solicitud como
  `(language == Language::EN) ? "en" : "es"`; ambos necesitan el nuevo código.
- `barc_gui/src/commands.cpp` (`entry()`) lee una clave por código de idioma del
  YAML de comandos, así que ese archivo también necesita la nueva clave. El menú
  de idiomas en `window.cpp` recorre `kNumLanguages` y no necesita cambios.

## Archivos

Consulta el README del paquete para la lista; las responsabilidades son:

| Archivo | Responsabilidad |
|---------|-----------------|
| `translator_node.py` | El nodo: encabezado, conexiones (`report_unknown`, el servicio, el latido), `~/translate`, `main` |
| `matcher.py` | Lógica pura, sin ROS: `Translator` y `MAX_DEPTH` |
| `catalog.py` | `LANGUAGES`, `FIRMWARE_ENTRIES`, `ENTRIES` unidas desde las tablas, palabras de la máquina, nombres de nodos, `check()` |
| `tables/entry.py` | `_e`, cómo se escribe una entrada |
| `tables/central_firmware.py` | Las líneas `seq 0` del firmware central, las propias y los eventos de la placa nodo |
| `tables/<node>.py` | Los textos de un nodo (`arm_control`, `gamepad_driver`, `input_router`, `link_manager`, `mode_manager`, `motion_controller`, `routine_manager`, `system_watchdog`, `tool_manager`, `translator`) |
| `launch/barc_translator.launch.py` | Inicia el nodo; argumento `report_unknown` |

## Pruebas

```
colcon test --packages-select barc_translator
```

`test/test_catalog.py` tiene diez pruebas: `test_catalog_is_consistent` (llama a
`check()`), `test_matching` (entrada exacta, inglés pedido e inglés devuelto, el
patrón más largo que gana, una frase del catálogo anidada en un hueco, palabras
de la máquina, la alarma de nombre de nodo del watchdog, un texto desconocido),
`test_refusal`, `test_motion_refusals`, `test_arm_stop`, `test_pad_detection` y
`test_arm_readiness` (frases de rechazo, detección del mando y disponibilidad del
brazo, cuyos motivos van anidados en las frases externas),
`test_base_correction_nested`, `test_firmware_patterns_first` (los patrones del
firmware probados primero, cada línea del firmware traducida por su propia
entrada, ningún patrón del firmware coincide con la línea de otra tabla) y
`test_tool_reload` (la línea de recarga de herramienta de link_manager, ambas
variantes, con el detalle de motion_controller anidado).
`test/test_firmware_lines.py` compara `tables/central_firmware.py` con las
fuentes del firmware (ver "Las líneas del firmware"). `test/test_reported.py`
comprueba los conjuntos de textos e idiomas reportados del nodo.
`test/test_flake8.py` es la verificación de estilo.
