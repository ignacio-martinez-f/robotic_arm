# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The command catalogue cannot drift from the door, nor the guide from it.

config/commands.yaml is the one source of every console's help. What it says
about the door is checked here against the door itself: one `door` entry per
`_act_<name>` method of InputRouter, and no entry for an action that is not
there. docs/en/barc/terminal.md, the longer guide, must name every door action and every
barc_cmd.sh command. The GUI's own section is checked by barc_gui's
test_commands, against its Window::localCommand.

No node is created: the methods are read from the class.
"""

import pathlib
import re

from barc_input_router import commands
from barc_input_router.input_router_node import InputRouter

HERE = pathlib.Path(__file__).resolve().parent
CATALOGUE = HERE.parent / "config" / "commands.yaml"
TERMINAL_MD = HERE.parents[5] / "docs" / "en" / "barc" / "terminal.md"


def _data():
    return commands.load(str(CATALOGUE))


def _door_actions():
    return sorted(n[len("_act_"):] for n in dir(InputRouter) if n.startswith("_act_"))


def test_the_catalogue_is_well_formed():
    assert commands.check(_data()) == []


def test_every_action_of_the_door_is_in_the_catalogue():
    missing = set(_door_actions()) - set(commands.names(_data(), "door"))
    assert not missing, f"no door entry in commands.yaml for: {sorted(missing)}"


def test_the_catalogue_has_no_action_the_door_lacks():
    extra = set(commands.names(_data(), "door")) - set(_door_actions())
    assert not extra, f"door entries with no _act_ method: {sorted(extra)}"


def test_terminal_md_names_every_door_action_and_terminal_command():
    text = TERMINAL_MD.read_text(encoding="utf-8")
    # A table row that starts with the name in backticks: `| `name` |`.
    rows = set(re.findall(r"^\| `([a-z_0-9]+)", text, flags=re.M))
    data = _data()
    wanted = set(commands.names(data, "door")) | set(commands.names(data, "terminal"))
    missing = wanted - rows
    assert not missing, f"terminal.md has no row for: {sorted(missing)}"


def test_one_command_is_found_with_or_without_its_slash():
    data = _data()
    assert [e["name"] for _, e in commands.find(data, ("gui",), "/pad")] == ["pad"]
    assert [e["name"] for _, e in commands.find(data, ("gui",), "pad")] == ["pad"]
    # The numbered form finds its entry.
    hits = commands.find(data, ("gui",), "/clear_point_3")
    assert [e["name"] for _, e in hits] == ["clear_point"]
    # An exact name wins over a shorter one it starts with.
    hits = commands.find(data, ("door",), "teach_cursor_next")
    assert [e["name"] for _, e in hits] == ["teach_cursor_next"]


def test_the_terminal_sees_its_own_and_the_door_not_the_gui():
    data = _data()
    lines, found = commands.terminal_one(data, "barc_cmd.sh", "gui_off")
    assert not found
    lines, found = commands.terminal_one(data, "barc_cmd.sh", "status")
    assert found
    assert lines[0].startswith("status")
    # `status` is the terminal's only: the door has none.
    assert len([ln for ln in lines if ln.startswith("status")]) == 1


def test_help_for_one_command_in_both_languages():
    data = _data()
    en, found = commands.terminal_one(data, "barc_cmd.sh", "tool", "en")
    assert found
    assert "  usage:   tool [action[:value]]" in en
    assert "  example: barc_cmd.sh tool open" in en
    es, _ = commands.terminal_one(data, "barc_cmd.sh", "tool", "es")
    assert "  uso:     tool [action[:value]]" in es
    assert any("herramienta montada" in ln for ln in es)


def test_an_example_with_a_semicolon_is_quoted_for_the_shell():
    lines, _ = commands.terminal_one(_data(), "barc_cmd.sh", "move")
    assert '  example: barc_cmd.sh move "cart:250,0,300;lin"' in lines


def test_a_word_finds_commands_by_keyword_and_without_accents():
    """Search matches keywords, ignores accents and ranks name prefixes first."""
    data = _data()
    found = [e["name"] for _, e in commands.search(data, ("door",), "pinza")]
    assert "tool" in found and "set_tool" in found
    # Accents do not matter, and every word must be found.
    found = [e["name"] for _, e in commands.search(data, ("door",), "ensenar punto")]
    assert "teach_save" in found
    assert "tool" not in found
    # A name that starts with the text comes first.
    found = [e["name"] for _, e in commands.search(data, ("door",), "teach_cur")]
    assert found[:3] == ["teach_cursor", "teach_cursor_next", "teach_cursor_prev"]


def test_help_with_a_word_lists_what_it_finds_one_per_line():
    lines, found = commands.terminal_one(_data(), "barc_cmd.sh", "cero", "es")
    assert found
    assert lines[0] == "Lo que encuentra 'cero':"
    assert "  set_zero [x|y|z|xy...][;rot][;space:N] | at:x,y,z[;rpy:r,p,y][;space:N]" in lines
    lines, found = commands.terminal_one(_data(), "barc_cmd.sh", "qwertyuiop")
    assert not found


def test_a_topic_lists_its_commands():
    data = _data()
    lines, found = commands.terminal_one(data, "barc_cmd.sh", "motion")
    assert found
    assert lines[0] == "Moving:"
    assert "  jog <+|-><axis>[:<amount>]" in lines
    # Every door entry is under exactly one of the topics the terminal lists.
    topics = commands.topics(data, ("door",))
    listed = [e["name"] for t in topics for _, e in commands.in_topic(data, ("door",), t)]
    assert sorted(listed) == sorted(commands.names(data, "door"))


def test_a_group_named_like_a_command_is_refused():
    data = _data()
    data["groups"].append({"id": "home", "title": {"en": "x", "es": "x"}})
    assert "group home: also a command's name" in commands.check(data)


def test_the_whole_list_has_every_door_action_once():
    data = _data()
    out = commands.terminal_list(data, "barc_cmd.sh")
    usages = [e["usage"] for e in data["door"]]
    for u in usages:
        assert out.count(f"  {u}") == 1, u


def test_the_script_exits_2_for_an_unknown_command(capsys):
    assert commands.main(["terminal", "no_such", "--file", str(CATALOGUE)]) == 2
    assert commands.main(["terminal", "home", "--es", "--file", str(CATALOGUE)]) == 0
    assert "va a la postura de reposo" in capsys.readouterr().out


def test_the_script_takes_one_word_after_help():
    # Several words go together in quotes: two are refused, a flag is not a word.
    assert commands.main(["terminal", "home", "arm", "--file", str(CATALOGUE)]) == 2
    assert commands.main(["terminal", "--es", "home", "--en", "--file", str(CATALOGUE)]) == 0
