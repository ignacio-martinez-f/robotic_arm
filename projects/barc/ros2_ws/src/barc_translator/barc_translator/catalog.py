# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the system says, in each language.

This is the one place in the project where the nodes' messages are
translated. The nodes take no part: they publish their text in English, and
none of them knows this table exists.

THE CATALOG IS NOT COMPLETE IN THE TABLES
  The texts live in `tables/`, one module per node whose messages they hold,
  and one per firmware whose lines reach the operator (`central_firmware`).
  `ENTRIES` joins them in a fixed order, and the loops further down append the
  machine words and the node-name entries. Without those the catalog is not
  whole. The order matters: patterns with the same amount of fixed text are
  tried in catalog order.

HOW A LINE IS MATCHED
  The key is the English text exactly as the node writes it, with `{}` where
  the node drops a value in. Matching on finished text instead of a code is
  what leaves the nodes untouched, and it has a price: reword a message in
  its node and its entry stops matching. Nothing breaks, the English is shown,
  and `Translate` reports it in `known` so the gap is visible.

  Entries with `{}` are tried after the exact ones: first those of
  FIRMWARE_ENTRIES, then the rest, each group the most specific first (the
  one with the most fixed text); at equal fixed text, catalog order decides
  (see matcher.py). A firmware line is the firmware's exact text, so no
  general pattern of a node takes it before its own entry.

WHAT IS NOT TRANSLATED, AND WHY
  The machine's vocabulary (MACHINE_WORDS) stays as it is in every language.
  Those are states, not sentences: a CNC says Idle and Run in any language,
  and the GUI banner already gives the words. Translating them would also
  split the vocabulary the documentation and the tests are written in.

  Proper names neither: nodes (`routine_manager`), frames (`base_link`), ports
  (SIM, USB, WiFi), and the routines and points the operator named.

ADDING A LANGUAGE
  `_e` (tables/entry.py) builds only "es" and "en", so a third language means
  changing `_e` and every entry to carry it, and adding its code to LANGUAGES.
  `check()` reports every entry that lacks it. No node is touched and no
  message is regenerated.
"""

from barc_translator.tables import (
    arm_control,
    central_firmware,
    gamepad_driver,
    input_router,
    link_manager,
    mode_manager,
    motion_controller,
    routine_manager,
    system_watchdog,
    tool_manager,
    translator,
)

LANGUAGES = ("es", "en")

# The firmware tables: their patterns are tried before every other one.
FIRMWARE_ENTRIES = central_firmware.ENTRIES

ENTRIES = (
    FIRMWARE_ENTRIES +
    mode_manager.ENTRIES +
    motion_controller.ENTRIES +
    input_router.ENTRIES +
    gamepad_driver.ENTRIES +
    link_manager.ENTRIES +
    system_watchdog.ENTRIES +
    routine_manager.ENTRIES +
    tool_manager.ENTRIES +
    arm_control.ENTRIES +
    translator.ENTRIES
)


# The machine's vocabulary: the same in every language, on purpose.
#
# They are in the table although they do not change, and that is not
# redundant. Without an entry every "IDLE -> JOG" would count as an untranslated
# sentence and fill with noise the very list that says what IS missing. Here
# they say what they have to: recognised, and left as they are.
MACHINE_WORDS = ("IDLE", "JOG", "MOVE", "ARRIVED", "UNREACHABLE", "AUTO", "ESTOP",
                 "ALARM", "TEACH", "NO_PORT", "DISCONNECTED", "TOOL_CHANGE")

for _word in MACHINE_WORDS:
    ENTRIES.append((_word, {"es": _word, "en": _word}))
    # "IDLE -> JOG", the change of mode as mode_manager logs it.
    ENTRIES.append((_word + " -> {}", {"es": _word + " -> {}", "en": _word + " -> {}"}))
    # "JOG: jog", the mode and what keeps it busy.
    ENTRIES.append((_word + ": {}", {"es": _word + ": {}", "en": _word + ": {}"}))

# The nodes that send a heartbeat.
BEATING_NODES = ("link_manager", "mode_manager", "motion_controller", "input_router",
                 "routine_manager", "tool_manager", "gamepad_driver", "barc_gui",
                 "barc_translator", "arm_control")

for _node in BEATING_NODES:
    # "link_manager: move_group closed, relaunching", the detail of the
    # watchdog's degraded-node alarm: the node's name and the detail it put in
    # its own heartbeat. The name stays; the detail is a sentence of that node,
    # already in this catalog, and is translated in its hole.
    ENTRIES.append((_node + ": {}", {"es": _node + ": {}", "en": _node + ": {}"}))


def check():
    """Lists the problems of the catalog; empty when it is sound.

    Every entry has every language, the same holes in each, and plain ASCII.
    Called by the node at startup (it logs each problem) and by the tests.

    A hole too many in one language does not fail where it is written: it
    fails at substitution time, in that language, in front of whoever chose it.
    And the text here reaches every screen, so it keeps to the rule of the rest
    of the code in plain ASCII: no accents, no enye.
    """
    problems = []
    seen = set()
    for key, texts in ENTRIES:
        if key in seen:
            problems.append(f"{key!r}: repeated entry")
        seen.add(key)
        missing = [lang for lang in LANGUAGES if lang not in texts]
        if missing:
            problems.append(f"{key!r}: missing {', '.join(missing)}")
            continue
        holes = key.count("{}")
        for lang, text in texts.items():
            if not text:
                problems.append(f"{key!r}: {lang} is empty")
            if text.count("{}") != holes:
                problems.append(f"{key!r}: {lang} has {text.count('{}')} holes "
                                f"and the key {holes}")
            if not text.isascii():
                problems.append(f"{key!r}: {lang} is not plain ASCII")
    return problems
