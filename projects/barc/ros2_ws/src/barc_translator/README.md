# barc_translator

Translates the system's own messages into the language an interface is showing.

Traduce los mensajes del propio sistema al idioma que muestra una interfaz.

**Nothing in the system takes part in this.** The nodes publish their text in
English and none of them knows this node exists. An interface that wants
another language asks here; one that does not, does not. If this node is
absent, interfaces show the English original: the same screen as without it,
so its absence is not a fault and is not alarmed on.

**Nada del sistema participa en esto.** Los nodos publican su texto en inglés y
ninguno sabe que este nodo existe. Una interfaz que quiere otro idioma pregunta
aquí; la que no, no. Si este nodo no está, las interfaces muestran el original
en inglés: la misma pantalla que sin él, así que su ausencia no es un fallo y
no se alarma.

## What it offers

## Qué ofrece

| Service | Type | Does |
|---|---|---|
| `~/translate` | `barc_interfaces/Translate` | a batch of finished texts in, the same batch out |

| Servicio | Tipo | Hace |
|---|---|---|
| `~/translate` | `barc_interfaces/Translate` | un lote de textos terminados entra y el mismo lote sale |

```
string[] texts      exactly as they arrived from the emitting node
string language     'es' or 'en'
---
string[] texts      same length, same order
bool[] known        false where the original was passed straight through
```

The batch exists for the one moment that is not steady: an operator switching
language, when the whole backlog is redrawn at once. The rest of the time a
caller that caches what it has already asked costs nothing.

El lote existe para el único momento que no es estable: un operador que cambia
de idioma, cuando se repinta de golpe todo lo acumulado. El resto del tiempo,
quien guarda lo que ya ha preguntado no cuesta nada.

## Only text comes here

## Aquí solo llega texto

The fields that carry words are `SystemState.status_message`, `.alarm_detail`,
`.alarm_action`, `EventLog.text`, and the `message` and `detail` of service and
action answers. Everything else a screen draws (the mode, the severity, the
permissions, joint positions, whether the stop is latched) is a number or a
bool with a meaning fixed in the message definition, and the interface renders
those from its own strings. So numbers never reach this node.

Los campos que llevan palabras son `SystemState.status_message`,
`.alarm_detail`, `.alarm_action`, `EventLog.text`, y el `message` y el `detail`
de las respuestas de servicios y acciones. Todo lo demás que pinta una pantalla
(el modo, la severidad, los permisos, las posiciones de junta, si el paro está
enclavado) es un número o un bool con un significado fijado en la definición
del mensaje, y la interfaz lo pinta con sus propios textos. Así que aquí nunca
llegan números.

## How a text is matched

## Cómo se casa un texto

The key of each entry is the English text exactly as the node writes it, with
`{}` where the node drops a value in. A code per message would be tidier to
look up, but every node and two message definitions would carry a concern that
has nothing to do with driving an arm. Matching on what the nodes already say
asks nothing of them, and the whole cost lands in one file.

La clave de cada entrada es el texto en inglés tal y como lo escribe el nodo,
con `{}` donde el nodo mete un valor. Un código por mensaje sería más limpio de
buscar, pero todos los nodos y dos definiciones de mensaje cargarían con algo
que no tiene nada que ver con mover un brazo. Casar contra lo que los nodos ya
dicen no les pide nada, y todo el coste cae en un fichero.

Entries without `{}` resolve through a dict. The ones with `{}` are anchored
end to end and tried from the one with the most fixed text to the one with the
least: unanchored, or in another order, `routine '{}' started` would swallow
`routine 'x' started, cycling` and answer one for the other.

Las entradas sin `{}` se resuelven con un diccionario. Las que llevan `{}` van
ancladas de principio a fin y se prueban de la que tiene más texto fijo a la
que tiene menos: sin anclar, o en otro orden, `routine '{}' started` se comería
`routine 'x' started, cycling` y diría una cosa por otra.

A value in a hole comes back untouched (routine names, joint names and numbers
are not translated) unless it is itself a text of the catalog. Then it is
translated too, two levels deep at most. That is what makes
`connecting over SIM: waiting for /clock`, where mode_manager quotes
link_manager's detail, come out whole in Spanish.

El valor de un hueco sale intacto (los nombres de rutina y de junta y los números
no se traducen) salvo que sea a su vez un texto del catálogo. Entonces también
se traduce, con dos niveles como mucho. Eso es lo que hace que
`connecting over SIM: waiting for /clock`, donde mode_manager cita el detalle de
link_manager, salga entero en castellano.

**The price**: reword a message in its node and its entry stops matching. So
`known` reports it per text, and the node logs every unrecognised text
**once** as `untranslated: '...'`. What is left to translate falls out of using
the system instead of re-reading every node.

**El precio**: si se reescribe un mensaje en su nodo, su entrada deja de casar.
Por eso `known` lo dice por texto, y el nodo registra cada texto que no
reconoce **una vez** como `untranslated: '...'`. Lo que falta por traducir sale
de usar el sistema en vez de releer todos los nodos.

That list will include proper names, and that is expected: a routine called
`demo` can arrive whole in a detail, the caller cannot know it is a name, and
this node cannot translate it. Names are not added to the catalog.

Esa lista incluirá nombres propios, y es lo esperado: una rutina que se llama
`demo` puede llegar entera en un detalle, quien pregunta no puede saber que es
un nombre, y este nodo no puede traducirlo. Los nombres no se añaden al
catálogo.

**A miss is never an error.** It is not a failed call, it does not block, and
it does not warn the operator. The caller shows the original.

**Un texto sin entrada nunca es un error.** No es una llamada fallida, no
bloquea y no avisa al operador. Quien pregunta muestra el original.

## The table

## La tabla

`catalog.py`, one entry per message, grouped by the node that says it:

`catalog.py`, una entrada por mensaje, agrupadas por el nodo que lo dice:

```python
_e("stopped responding: {}", "dejo de responder: {}")
```

The first text is the key and the English; the second is the Spanish. `check()`
verifies that every entry has every language, the same number of holes in
each, and plain ASCII; `test/test_catalog.py` calls it. A hole that exists in
one language and not in another does not fail where it is written: it fails at
substitution time, in that language, in front of whoever chose it.

El primer texto es la clave y el inglés; el segundo es el castellano. `check()`
comprueba que cada entrada tenga todos los idiomas, el mismo número de huecos
en cada uno, y solo ASCII; `test/test_catalog.py` lo llama. Un hueco que existe
en un idioma y no en otro no falla donde se escribe: falla al sustituir, en ese
idioma, delante de quien lo eligió.

## What is deliberately left alone

## Lo que se deja igual a propósito

**The machine's vocabulary**: `IDLE`, `JOG`, `MOVE`, `ARRIVED`, `UNREACHABLE`,
`AUTO`, `ESTOP`, `ALARM`, `TEACH`, `NO_PORT`, `DISCONNECTED`, `TOOL_CHANGE`. A CNC says `Idle`
and `Run` in every language, an interface's own header already gives the words,
and translating them would split the vocabulary the documentation and the tests
are written in. They are in the table anyway, identical in both languages, so
they are recognised and do not fill the untranslated list.

**El vocabulario de la máquina**: `IDLE`, `JOG`, `MOVE`, `ARRIVED`,
`UNREACHABLE`, `AUTO`, `ESTOP`, `ALARM`, `TEACH`, `NO_PORT`, `DISCONNECTED`,
`TOOL_CHANGE`. Una CNC dice `Idle` y `Run` en cualquier idioma, la cabecera de una interfaz ya
da las palabras, y traducirlos partiría en dos el vocabulario de la
documentación y de los tests. Están en la tabla de todos modos, iguales en los
dos idiomas, para que se reconozcan y no llenen la lista de lo no traducido.

**Names**: nodes, frames, ports (SIM, USB, WiFi), and the routines and points the
operator named.

**Los nombres**: nodos, marcos, puertos (SIM, USB, WiFi), y las rutinas y puntos
que ha nombrado el operador.

## Adding a language

## Añadir un idioma

One more key in each entry and its code in `LANGUAGES`. No node is affected, no
message is regenerated, nothing is relaunched but this node.

Una clave más en cada entrada y su código en `LANGUAGES`. No se toca ningún
nodo, no se regenera ningún mensaje y no se relanza nada salvo este nodo.

## Parameters

## Parámetros

| Name | Default | Notes |
|------|---------|-------|
| `report_unknown` | true | Log each unrecognised text once |

| Nombre | Por defecto | Notas |
|--------|-------------|-------|
| `report_unknown` | true | Registra una vez cada texto no reconocido |

## If you are extending this

## Si vas a ampliarlo

**A message shows up untranslated**: it is in the log as `untranslated: '...'`.
Copy that text into `catalog.py` as the key, with `{}` where the value goes, in
the section of the node that says it.

**Un mensaje sale sin traducir**: está en el log como `untranslated: '...'`.
Copia ese texto en `catalog.py` como clave, con `{}` donde va el valor, en la
sección del nodo que lo dice.

**Do not translate names or the machine's vocabulary.** It is a choice, not an
omission.

**No traduzcas nombres ni el vocabulario de la máquina.** Es una elección, no
un olvido.

**Do not make anything wait on this node.** It exists so a screen reads better.
Nothing about moving an arm may depend on a translation arriving.

**No hagas que nada espere a este nodo.** Existe para que una pantalla se lea
mejor. Nada de mover un brazo puede depender de que llegue una traducción.
