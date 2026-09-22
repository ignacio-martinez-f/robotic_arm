# barc_translator

Translates the system's own messages into the language an interface is showing.

**Nothing in the system takes part in this.** The nodes publish their text the
way they always have — already written, each in whatever language it was written
in — and none of them knows this node exists. An interface that wants another
language asks here. One that does not, does not.

If this node is absent, interfaces show the original text. That is the same
screen you would have had without it, so its absence is not a fault and is not
alarmed on.

## What it offers

| | |
|---|---|
| `~/translate` | `barc_interfaces/Translate` — a batch of finished strings in, the same batch out |

```
string[] texts      exactly as they arrived from the emitting node
string language     'es' or 'en'
---
string[] texts      same length, same order
bool[] known        false where the original was passed straight through
```

## Only text comes here

Four fields in the whole system carry words: `SystemState.status_message`,
`.alarm_detail`, `.alarm_action`, and `EventLog.text`. Everything else a screen
draws — the mode, the severity, the permissions, joint positions, whether the
stop is latched — is an integer or a bool with a meaning fixed in the message
definition, and the interface already renders those from its own strings.

So numbers never reach this node. That is what keeps it cheap: `/system_state`
republishes on a heartbeat, but it republishes **the same handful of sentences**,
and a caller that caches what it has already asked costs nothing in the steady
state. The batch exists for the one moment that is not steady — an operator
switching language, when the whole backlog is redrawn at once.

## Why it matches on finished text instead of a code

A code per message would be tidier to look up. It would also mean editing two
message definitions and 118 call sites across seven nodes, and every node would
carry a concern that has nothing to do with driving an arm.

Matching on what they already say asks nothing of anybody. The whole cost lands
in one table, in one file.

**The price**: reword a message in its node and its entry silently stops
matching. So `known` reports it per line, and the node logs every unrecognised
string **once**, which turns "what is left to translate" into something that
falls out of using the system rather than something you get by re-reading seven
files.

**El informe incluira nombres propios, y eso es normal.** Una ruta se llama
`demo` y llega aqui dentro de `ExecutionState.detail`; el que pregunta no puede
saber que es un nombre, y este nodo no puede traducirlo. Sale en la lista de
"sin traducir" y ahi se queda: no se anaden nombres al catalogo.

**A miss is never an error.** It is not a failed call, it does not block, and it
does not warn the operator. The caller shows the original — exactly what it
would have shown anyway.

## The table

`catalogo.py`, one entry per message:

```python
_e("dejo de responder: {}",
   "dejo de responder: {}", "stopped responding: {}")
```

`{}` is where the emitting node dropped a value in. Whatever it put there comes
back **untouched** — those are route names, joint names and numbers, and
translating them would be inventing them.

Entries without `{}` are resolved through a dict, which is nearly all the
traffic. The ones with `{}` are tried in file order and are **anchored end to
end**: unanchored, `ruta '{}' lanzada` would swallow `ruta 'x' lanzada en ciclo`
and answer one for the other.

`comprobar()` checks every entry has all the languages and the same number of
holes in each — a hole that exists in one language and not another does not fail
where it is written, it fails at substitution time, in that language, in front of
whoever selected it.

## What is deliberately left alone

**The machine's vocabulary**: `IDLE`, `JOG`, `MOVE`, `AUTO`, `ESTOP`, `ALARM`,
`TEACH`. A CNC says `Idle` and `Run` in every language, an interface's own header
already gives the phrase version, and translating them would split the vocabulary
that the documentation and the tests are written in.

**Names**: nodes, frames, and the routes and points the operator named.

## Adding a language

One more key in each entry and the code in `IDIOMAS`. No node is affected, no
message is regenerated, nothing is relaunched.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `report_unknown` | true | Log each unrecognised string once. |

## If you are extending this

**A message shows up untranslated**: it is in the log as `sin traducir: '...'`.
Copy that string into `catalogo.py` as the pattern, with `{}` where the value
goes.

**Do not translate names or the state vocabulary.** See above — it is a choice,
not an omission.

**Do not make anything wait on this node.** It exists so a screen can read
better. Nothing about moving an arm may depend on a translation arriving.
