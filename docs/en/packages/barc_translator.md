> Spanish version: [../../es/packages/barc_translator.md](../../es/packages/barc_translator.md)
> Both files have the same structure; change them together.

# barc_translator

**Translates the system's own messages for whoever is showing them.** Nodes
publish their text already written, in English. An interface that wants another
language sends that text here and gets it back in the language it asked for.
No node knows this one exists.

It is a peripheral of the interfaces, not a part of the control. If it is not
running, an interface shows the English original and nothing else changes; moving
the arm never waits on it. `scripts/launch_barc.sh` lists it among the optional
nodes and starts it only when the GUI is wanted.

## Why a node, and why it matches on finished text

The alternatives were a code per message, which every node and the message
definitions would carry, or a language parameter per node, which means
relaunching the system to change language. Here the cost lands in one place,
and a third language is one more entry key in the tables (see "How to add a language"). Being a service, it also serves any interface: a screen, a remote
panel or an HTTP bridge ask the same thing.

The price of matching on finished text: reword a message in its node and its
entry stops matching. Nothing breaks. The English is shown, `known` is false for
that text, and the node logs it (see "What happens to an unknown text").

## What it serves

`~/translate` (`/barc_translator/translate`), type `barc_interfaces/Translate`
(`barc_interfaces/srv/Translate.srv`):

| Direction | Field | Meaning |
|-----------|-------|---------|
| request | `string[] texts` | finished texts, exactly as the emitting node wrote them |
| request | `string language` | language code; the node accepts the codes in `LANGUAGES` of `catalog.py` (`es`, `en`) |
| response | `string[] texts` | same length and order as the request |
| response | `bool[] known` | false where the original went back unchanged |

The input is a batch because of the moment the operator switches language, when
the whole backlog is redrawn at once. In steady state a caller that caches what
it already asked costs nothing. The GUI does this: `barc_gui/src/bridge.cpp`
keeps a cache keyed by (text, language), collects the texts it lacks and sends
them in one request every 200 ms (`flushTranslations`).

A text with no entry is not an error. The call succeeds, the text comes back as
it went in, and `known` says so. The caller shows the original, which is what it
would show with no translator at all.

## What it publishes

- `/node_heartbeat`, through `barc_utils.heartbeat.Heartbeat`.
- `/ui/event_log`, through `barc_utils.eventlog.EventLogger`: one line at start,
  `barc_translator ready; <n> entries, languages: es, en`.

It reads no topic. At start it runs `check()` and logs each problem as an error
`catalog: ...` in the node log; the node still starts.

## Parameter and launch

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `report_unknown` | `true` | log each text that arrives and is not in the catalog, once |

`launch/barc_translator.launch.py` starts the node (`name="barc_translator"`)
and exposes `report_unknown` as a launch argument with the same default. The
scripts start it with `ros2 run barc_translator barc_translator`.

## How a text is matched

The code is `barc_translator/matcher.py`, class `Translator`, built once from
`ENTRIES` of `catalog.py`. A call is `Translator()(text, language)` and returns
`(translated text, recognised)`.

1. **Exact entries** (key without `{}`) go in a dict and resolve in one lookup.
   They are nearly all the traffic.
2. **Entries with `{}`** become regular expressions anchored at both ends: each
   `{}` is a non-empty hole (`(.+?)`) and the rest of the key is matched
   literally. The patterns of the firmware tables (`FIRMWARE_ENTRIES` in
   `catalog.py`) are tried first, then all the others. Within each group they
   are tried from the one with the most fixed text (key length minus two per
   hole) to the one with the least. Unanchored, or in another order,
   `routine '{}' started` would swallow `routine 'x' started, cycling` and
   answer one for the other.
3. **Firmware first.** A firmware line is written in its table exactly as the
   firmware builds it, so it must reach its own entry even where a node's
   general pattern also matches it: `node: J3 zero refused: unknown reason`
   matches `{} refused: {}` (`tables/link_manager.py`) too. No firmware pattern
   matches a line of another table, so the order takes nothing from the nodes.
   `test_firmware_patterns_first` in `test/test_catalog.py` checks both.
4. **Ties.** Two patterns of the same group with the same amount of fixed text
   are tried in the order of `ENTRIES`, because the sort is stable. That order
   is the order of the tables in `catalog.py`, so the order of that list
   matters for ties.
5. **Holes are translated in turn.** Each value caught by a hole is looked up in
   the catalog too; if it is a text of the catalog it comes back translated, and
   if not it comes back as it was (routine names, joint names and numbers are
   not in the catalog). This is what lets a node quote another node's sentence:
   `connecting over SIM: waiting for /clock` comes out whole in Spanish. The
   nesting goes `MAX_DEPTH = 2` levels deep; the limit keeps a pathological text
   from recursing without end.
6. **Unknown text** goes back unchanged with `known = false`. A language with no
   column in a matching entry also goes back unchanged with `known = false`.

What is deliberately left alone, and recognised so it does not fill the list of
what is missing:

- **The machine's vocabulary**, `MACHINE_WORDS` in `catalog.py` (`IDLE`, `JOG`,
  `MOVE`, `ARRIVED`, `UNREACHABLE`, `AUTO`, `ESTOP`, `ALARM`, `TEACH`,
  `NO_PORT`, `DISCONNECTED`, `TOOL_CHANGE`). For each word the catalog gets
  `WORD`, `WORD -> {}` and `WORD: {}`, identical in every language.
- **Node names**, `BEATING_NODES` in `catalog.py`. For each, `<node>: {}` keeps
  the name and translates the detail in the hole (the watchdog's
  degraded-node alarm is `<node>: <detail the node put in its heartbeat>`).
- Proper names the operator chose (routines, points), frames and ports are not
  in the catalog at all. They come back as they went in, and because a caller
  cannot know that a text is a name, they show up in the unknown list. That is
  expected. Names are not added to the catalog.

### What happens to an unknown text

With `report_unknown` true, the first time a text is not recognised the node
logs `untranslated: '<text>'` at info level in its own log (once per text, in
the node log, not on `/ui/event_log`). Using the system therefore produces the
list of what is left to translate. An unknown language is logged once as a
warning (`unknown language '<code>'; the original text goes back. Available:
...`); every text of that request goes back with `known = false`.

Reported texts and reported language codes are kept in two separate sets, so a
text that equals a reported language code is still reported once.

## The catalog

```
barc_translator/
  catalog.py        LANGUAGES, ENTRIES, MACHINE_WORDS, BEATING_NODES, check()
  tables/entry.py   _e(): how one entry is written
  tables/<node>.py  the texts of one node: ENTRIES = [_e(...), ...]
  tables/central_firmware.py  the lines the central firmware sends unasked
```

An entry is `(key, {language: text})`. In a table it is written with `_e`:

```python
_e("J{} zero refused: {}", "cero de J{} rechazado: {}")
```

The first text is the key and the English; the second is the Spanish. `_e`
returns `(key, {"es": es, "en": key})`.

`check()` returns a list of problems, empty when all is well. It reports, per
entry: a key repeated, a language missing, a text empty, a different number of
`{}` than the key, a text that is not plain ASCII. A hole that exists in one
language and not in another would not fail where it is written; it would fail at
substitution time, in front of the operator. Text is ASCII (no accents, no
enye) like the rest of the code.

The tables are joined in `catalog.py` in this order: central_firmware (as
`FIRMWARE_ENTRIES`), mode_manager,
motion_controller, input_router, gamepad_driver, link_manager, system_watchdog,
routine_manager, tool_manager, arm_control, translator; then the machine words
and the node names are appended. The table `tables/translator.py` holds the
node's own start-up line. As of writing, `ENTRIES` holds 1200 entries
(`python -I -c "import sys; sys.path.insert(0, '.'); from barc_translator import
catalog; print(len(catalog.ENTRIES))"` from the package folder).

### The firmware's lines

The firmware's console is English and is a debugging channel. What it says to
the operator is translated here, on the PC, in one table per firmware, so a
different firmware needs a table, not Spanish in the firmware. The lines that
reach the operator are the central board's `seq 0` lines: arm_control writes
each to `/ui/event_log` as it comes (`firmware_session.py`, `_on_console_out`),
and the GUI's log asks for it here. They are the lines of `tell()` in
`firmware/central/main/arm_hw.c` and the node board's events, which travel over
CAN as codes and which the central words in `node_words()` (`node_words.c`).
Both are in `tables/central_firmware.py`. The answers to console commands
(`seq` of the command) go only to `/arm_console_out`, which the GUI does not
show, and are not in the catalog.

The key is the line as the firmware builds it: a number or a free value is a
`{}`, and a word the firmware picks from a fixed set (`pressed` or `released`,
a refusal reason, a test kind) is written out, one entry per word.
`test/test_firmware_lines.py` reads `arm_hw.c` and `node_words.c` in the
repository, expands every format string the same way and requires the table's
keys to be exactly that set; it lists by hand the one expansion the firmware
cannot send (`calibration: ? test on J{} ({} s)`), and is skipped when the
firmware folder is not there. A change of wording in the firmware therefore
fails this test until the table follows.

## How to add an entry

1. Find the exact English text the node writes. The node's log line, or the
   `untranslated: '...'` line the translator logged, is the source. Copy it
   character for character: the key is matched against the whole text.
2. Open `barc_translator/tables/<that node>.py`. For each value the node inserts
   (a number, a name, a quoted sentence) write `{}` in the key.
3. Add `_e("<English with {}>", "<Spanish with the same number of {}>")`, plain
   ASCII, near the entries of the same area. A key must not repeat.
4. Run the test: `colcon test --packages-select barc_translator`.
   `test_catalog_is_consistent` fails with the exact problem if a language, a
   hole or the ASCII rule is wrong.

A key with more fixed text wins over a general one. Use that to give a special
case its own wording without touching the general entry. An example in
`tables/arm_control.py`: `link_manager.py` has the general `{} refused: {}`
(`{} rechazado: {}`). The arm's zero command refuses with
`J2 zero refused: the arm is moving`, which the general entry would also catch,
but `J{} zero refused: {}` has more fixed text and wins, giving
`cero de J2 rechazado: el brazo se esta moviendo`. The same entry exists next to
`J{} zero {}` for the other outcomes, and `control mode refused: {}` is written
out for the same reason. If a new entry does not win, compare how much fixed
text each candidate has, and write the specific one out in full.

Add a test line to `test/test_catalog.py` (`tr(text, "es") == (expected, True)`)
when the entry depends on matching rules (nesting, a competing general entry).

A line of the central firmware goes in `tables/central_firmware.py`, written as
the firmware builds it; `test_firmware_lines.py` says which line is missing. A
**new firmware** gets its own table, added to `FIRMWARE_ENTRIES` in
`catalog.py`.

A **new node** gets a new module: create `tables/<node>.py` like the others
(`from barc_translator.tables.entry import _e`, `ENTRIES = [...]`), add the
module to the `from barc_translator.tables import (...)` list in `catalog.py`,
and add `<node>.ENTRIES +` to `ENTRIES` in the place where its entries should
rank among ties. If the node publishes a heartbeat, add its name to
`BEATING_NODES` too.

## How to add a language

Changes in `barc_translator`:

1. `LANGUAGES` in `catalog.py`: add the code (for example `"fr"`). The node
   accepts a request only for a code in that tuple, and `check()` reports every
   entry that lacks it.
2. Every entry needs the new key. `_e` in `tables/entry.py` builds only `"es"`
   and `"en"`, so it must take the new text (an extra parameter) or the entries
   must be written as `(key, {...})` tuples. Until every entry has it, `check()`
   lists `missing fr` for each one, and the node logs them at start.
3. The two loops in `catalog.py` that build `MACHINE_WORDS` and `BEATING_NODES`
   entries write `{"es": ..., "en": ...}` by hand: add the new code in both.
   Their texts are the same in every language.

No node is touched and no message is regenerated. The GUI needs more, because
the language list is fixed in it (the translator node itself cannot be asked for
a code the GUI never sends):

- `barc_gui/include/barc_gui/texts.hpp`: `enum class Language {ES = 0, EN = 1}`
  and `kNumLanguages = 2`; `Entry` is `std::array<QString, kNumLanguages>`.
- `barc_gui/src/translator.cpp`: the codes `kCodes` and the menu names `kNames`,
  both with one slot per language.
- `barc_gui/src/texts.cpp`: every entry of the GUI's own table lists its two
  strings; each needs a third. `check()` in `translator.cpp` compares
  placeholders across languages.
- `barc_gui/src/bridge.cpp`: the `language` parameter is read as `en` or `es`
  only (anything else logs `unknown language` and falls back to `es`), and
  `flushTranslations` builds the request code as `(language == Language::EN) ?
  "en" : "es"`; both need the new code.
- `barc_gui/src/commands.cpp` (`entry()`) reads a key per language code from the
  commands YAML, so that file needs the new key too. The language menu in
  `window.cpp` loops over `kNumLanguages` and needs no edit.

## Files

See the README of the package for the list; the responsibilities are:

| File | Responsibility |
|------|----------------|
| `translator_node.py` | The node: header, wiring (`report_unknown`, the service, the heartbeat), `~/translate`, `main` |
| `matcher.py` | Pure logic, no ROS: `Translator` and `MAX_DEPTH` |
| `catalog.py` | `LANGUAGES`, `FIRMWARE_ENTRIES`, `ENTRIES` joined from the tables, machine words, node names, `check()` |
| `tables/entry.py` | `_e`, how one entry is written |
| `tables/central_firmware.py` | The central firmware's `seq 0` lines, its own and the node board's events |
| `tables/<node>.py` | The texts of one node (`arm_control`, `gamepad_driver`, `input_router`, `link_manager`, `mode_manager`, `motion_controller`, `routine_manager`, `system_watchdog`, `tool_manager`, `translator`) |
| `launch/barc_translator.launch.py` | Starts the node; argument `report_unknown` |

## Tests

```
colcon test --packages-select barc_translator
```

`test/test_catalog.py` has ten tests: `test_catalog_is_consistent` (calls
`check()`), `test_matching` (exact entry, English asked and English back, the
longer pattern winning, a catalog sentence nested in a hole, machine words, the
watchdog's node-name alarm, an unknown text), `test_refusal`,
`test_motion_refusals`, `test_arm_stop`, `test_pad_detection` and
`test_arm_readiness` (refusal sentences, pad detection and arm readiness, whose
reasons are nested in the outer sentences), `test_base_correction_nested`,
`test_firmware_patterns_first` (the firmware's patterns tried first, each
firmware line translated by its own entry, no firmware pattern matching another
table's line) and `test_tool_reload` (link_manager's tool reload line, both
variants, with motion_controller's detail nested). `test/test_firmware_lines.py`
compares `tables/central_firmware.py` with the firmware sources (see "The
firmware's lines"). `test/test_reported.py` checks the node's sets of reported
texts and languages. `test/test_flake8.py` is the style check.
