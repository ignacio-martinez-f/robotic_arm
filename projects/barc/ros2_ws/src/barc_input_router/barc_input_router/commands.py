# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The command catalogue: what every console shows as its help.

The catalogue is `config/commands.yaml` of this package (its header says what
an entry holds). This module loads it, checks it, and formats it for a
terminal; barc_gui reads the same file with yaml-cpp and formats it for its
log pane. Nothing here is needed to RUN an action: the door dispatches by
method name (`_act_<name>`), and the catalogue only describes those names.

It is also a script, so that barc_cmd.sh can show its help with BARC down and
without sourcing ROS:

    python3 commands.py terminal [topic|command|word] [--es|--en]

prints barc_cmd.sh's help: every command, one topic (a group: its commands),
one command, or what a word finds (search()). Exit code 0, or 2 when the
name is no topic, no command and finds nothing in the sections the terminal
shows.

Only the standard library and PyYAML, for that reason: no rclpy, and
ament_index only if it is there.
"""

import os
import sys
import unicodedata

import yaml

SECTIONS = ("door", "gui", "terminal")
REQUIRED = ("name", "group", "usage", "summary")
FILE_NAME = "commands.yaml"


def default_path():
    """Where commands.yaml is: the installed share/, else the source tree.

    The source tree is tried second for barc_cmd.sh, which runs this file
    straight from src/ before any setup.bash is sourced.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("barc_input_router"),
                            "config", FILE_NAME)
        if os.path.exists(path):
            return path
    except Exception:  # not installed, or no ament_index in this Python
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(os.path.dirname(here), "config", FILE_NAME)


def load(path=None):
    """The catalogue as a dict, read from path (default_path() if None)."""
    with open(path or default_path(), encoding="utf-8") as f:
        return yaml.safe_load(f)


def check(data):
    """Every problem of the catalogue, as a list of lines; empty if none.

    Checked: every section is a list; every entry has the required fields,
    a known group, and a summary in every language; no name twice in a
    section; every group has a title in every language, and no group id is
    also a command's name (a group is a help topic, `help <id>`, and the two
    would answer the same word).
    """
    problems = []
    languages = data.get("languages") or []
    if not languages:
        return ["no languages"]
    groups = {}
    for g in data.get("groups") or []:
        gid = g.get("id")
        title = g.get("title") or {}
        for lang in languages:
            if not str(title.get(lang, "")).strip():
                problems.append(f"group {gid}: no title in {lang}")
        groups[gid] = g
    for section in SECTIONS:
        entries = data.get(section)
        if not isinstance(entries, list):
            problems.append(f"{section}: not a list")
            continue
        seen = set()
        for e in entries:
            name = e.get("name", "?")
            for field in REQUIRED:
                if field not in e:
                    problems.append(f"{section}/{name}: no {field}")
            if name in seen:
                problems.append(f"{section}/{name}: twice")
            seen.add(name)
            if e.get("group") not in groups:
                problems.append(f"{section}/{name}: unknown group {e.get('group')}")
            summary = e.get("summary") or {}
            for lang in languages:
                if not str(summary.get(lang, "")).strip():
                    problems.append(f"{section}/{name}: no summary in {lang}")
    every_name = {n for s in SECTIONS for n in names(data, s)}
    for gid in groups:
        if gid in every_name:
            problems.append(f"group {gid}: also a command's name")
    return problems


def names(data, section):
    """The names of one section, in the order of the file."""
    return [e["name"] for e in data.get(section) or []]


def find(data, sections, name):
    """[(section, entry)] whose name is `name`, in the order of `sections`.

    A leading `/` is ignored, so `/pad` finds the GUI's `pad`. An entry also
    matches its numbered form, `<name>_<number>` or `<name>_all`:
    `clear_point_3` finds `clear_point`, which is how the GUI writes its
    numbered commands. Nothing else is matched by prefix (`gui_off` is not
    `gui`).
    """
    name = name.strip().lower().lstrip("/")
    exact, numbered = [], []
    for section in sections:
        for e in data.get(section) or []:
            if e["name"] == name:
                exact.append((section, e))
            elif name.startswith(e["name"] + "_"):
                rest = name[len(e["name"]) + 1:]
                if rest.isdigit() or rest == "all":
                    numbered.append((section, e))
    return exact or numbered


def topics(data, sections):
    """The group ids that have an entry in `sections`, in the file's order."""
    used = {e["group"] for s in sections for e in data.get(s) or []}
    return [g["id"] for g in data.get("groups") or [] if g["id"] in used]


def in_topic(data, sections, topic):
    """[(section, entry)] of group `topic` in `sections`, in the file's order."""
    return [(s, e) for s in sections for e in data.get(s) or [] if e["group"] == topic]


def fold(text):
    """Lower case without accents: `Enseñar` and `ensenar` compare equal."""
    decomposed = unicodedata.normalize("NFD", str(text).lower())
    return "".join(c for c in decomposed if not unicodedata.combining(c))


def _words(e):
    """Everything a search looks at in an entry, folded: name, keywords, summaries."""
    parts = [e["name"]]
    for kws in (e.get("keywords") or {}).values():
        parts += list(kws)
    parts += list((e.get("summary") or {}).values())
    return fold(" ".join(str(p) for p in parts))


def search(data, sections, text):
    """[(section, entry)] that `text` finds, best first.

    Every word of text must appear in the entry's name, keywords or summaries
    (any language, accents ignored). Ranked: the name starting with the text,
    then the name containing it, then the rest; the file's order within each.
    The same rule as barc_gui's CommandCatalog::search().
    """
    query = fold(text).strip().lstrip("/")
    terms = query.split()
    if not terms:
        return []
    ranked = ([], [], [])
    for s in sections:
        for e in data.get(s) or []:
            words = _words(e)
            if not all(t in words for t in terms):
                continue
            name = fold(e["name"])
            rank = 0 if name.startswith(query) else 1 if query in name else 2
            ranked[rank].append((s, e))
    return ranked[0] + ranked[1] + ranked[2]


# ----------------------------------------------------------------------
# The terminal's help (barc_cmd.sh)
# ----------------------------------------------------------------------
TERMINAL_SECTIONS = ("terminal", "door")

WORDS = {
    "en": {
        "usage": "usage: {} <command> [argument...]",
        "door": "input_router's actions, the same door as the interface:",
        "usage_of": "usage:   {}",
        "example": "example: {}",
        "one": "One topic: {0} help <topic>; one command in full: {0} help <command>;"
               " a search: {0} help <word>   (--es: en castellano)",
        "topics": "Topics: {}",
        "unknown": "{}: no command, topic or word that finds one. `{} help` lists them all.",
        "found": "What '{}' finds:",
    },
    "es": {
        "usage": "uso: {} <orden> [argumento...]",
        "door": "Acciones de input_router, la misma puerta que la interfaz:",
        "usage_of": "uso:     {}",
        "example": "ejemplo: {}",
        "one": "Un tema: {0} help <tema>; una orden completa: {0} help <orden>;"
               " una búsqueda: {0} help <palabra>   (--en: in English)",
        "topics": "Temas: {}",
        "unknown": "{}: no hay orden, tema ni palabra que encuentre una. `{} help` las lista todas.",
        "found": "Lo que encuentra '{}':",
    },
}


def _title(data, gid, lang):
    """The title of group `gid` in `lang`, or the id itself if it has none."""
    for g in data.get("groups") or []:
        if g.get("id") == gid:
            return g["title"][lang]
    return gid


def _shell_example(prog, section, example):
    """The example as typed in a shell: the script first, `;` quoted."""
    if section == "door" and len(example.split(" ", 1)) == 2 and ";" in example:
        action, argument = example.split(" ", 1)
        return f'{prog} {action} "{argument}"'
    return f"{prog} {example}"


def terminal_list(data, prog, lang="en"):
    """barc_cmd.sh's whole help, as lines: its own commands, then the door's."""
    w = WORDS[lang]
    out = [w["usage"].format(prog), ""]
    out.append(_title(data, "terminal", lang) + ":")
    for e in data.get("terminal") or []:
        out += _entry_lines(e, lang)
    out.append("")
    out.append(w["door"])
    # By topic, in the order of `groups`: the entries of one group need not be
    # together in the file.
    for group in topics(data, ("door",)):
        out.append("")
        out.append(f" {_title(data, group, lang)}  ({group})")
        for _, e in in_topic(data, ("door",), group):
            out += _entry_lines(e, lang)
    out.append("")
    out.append(w["topics"].format(", ".join(topics(data, TERMINAL_SECTIONS))))
    out.append(w["one"].format(prog))
    return out


def _entry_lines(e, lang):
    """The two help lines of one entry: its usage, then its summary in `lang`."""
    return [f"  {e['usage']}", f"      {e['summary'][lang]}"]


def terminal_one(data, prog, name, lang="en"):
    """(lines, found) for `help <name>`: a topic's commands, the entry in
    full, or what the name finds as a search (search())."""
    w = WORDS[lang]
    topic = name.strip().lower()
    if topic in topics(data, TERMINAL_SECTIONS):
        out = [_title(data, topic, lang) + ":"]
        for _, e in in_topic(data, TERMINAL_SECTIONS, topic):
            out += _entry_lines(e, lang)
        return out, True
    hits = find(data, TERMINAL_SECTIONS, name)
    if not hits:
        found = search(data, TERMINAL_SECTIONS, name)
        if not found:
            return [w["unknown"].format(name, prog)], False
        out = [w["found"].format(name)]
        for _, e in found:
            out += _entry_lines(e, lang)
        return out, True
    out = []
    for section, e in hits:
        if out:
            out.append("")
        out.append(f"{e['name']}  ({_title(data, e['group'], lang)})")
        out.append("  " + w["usage_of"].format(e["usage"]))
        out.append("  " + e["summary"][lang])
        if e.get("example"):
            out.append("  " + w["example"].format(
                _shell_example(prog, section, e["example"])))
    return out, True


def main(argv=None):
    """`commands.py terminal [topic|command|word] [--es|--en] [--prog name] [--file path]`."""
    args = list(sys.argv[1:] if argv is None else argv)
    lang, prog, path = "en", "barc_cmd.sh", None
    rest = []
    while args:
        a = args.pop(0)
        if a in ("--es", "--en"):
            lang = a[2:]
        elif a == "--prog" and args:
            prog = args.pop(0)
        elif a == "--file" and args:
            path = args.pop(0)
        else:
            rest.append(a)
    if not rest or rest[0] != "terminal" or len(rest) > 2:
        print(main.__doc__)
        return 2
    try:
        data = load(path)
    except OSError as e:
        print(f"the command catalogue could not be read: {e}")
        return 1
    if len(rest) == 1:
        print("\n".join(terminal_list(data, prog, lang)))
        return 0
    lines, found = terminal_one(data, prog, rest[1], lang)
    print("\n".join(lines))
    return 0 if found else 2


if __name__ == "__main__":
    sys.exit(main())
