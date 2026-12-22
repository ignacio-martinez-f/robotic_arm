# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The central firmware's table holds exactly the lines the firmware can send.

The lines that reach the operator are the central's `seq 0` lines: `tell()` in
`arm_hw.c`, which also carries the node's events as `node_words.c` words them
(`snprintf(out, size, ...)` in `node_words()`). This test reads those sources
in the repository and expands each format string into the catalog's form: a
number becomes `{}`, and a `%s` becomes each text it can take when the source
names them (string literals in the argument, the `return "..."` of a word
function it calls, the literals assigned to a field it reads), or `{}` when the
value is free. The set it gets must equal the keys of
`tables/central_firmware.py`: a line the firmware can send with no entry, or an
entry the firmware no longer sends, fails here instead of reaching the screen
untranslated.
"""

from pathlib import Path
import re

import pytest

from barc_translator.tables import central_firmware

# projects/barc/firmware/central/main, from projects/barc/ros2_ws/src/barc_translator/test.
FIRMWARE = Path(__file__).resolve().parents[4] / "firmware" / "central" / "main"

# Lines the expansion produces that the firmware cannot send, with the reason.
UNREACHABLE = {
    # cal_kind_name()'s "?" is for a kind cal_parse() never makes.
    "calibration: ? test on J{} ({} s)",
}

# A format whose only hole is another line, checked from its own source:
# tell("%s", text) in on_event() relays a node_words() line.
RELAYS = {"{}"}

_TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])\'|/\*.*?\*/|//[^\n]*', re.S)
_LITERAL = re.compile(r'"((?:\\.|[^"\\])*)"')
_SPEC = re.compile(r"%[-+ #0]*\d*(?:\.\d+)?(?:hh|h|ll|l|z)?([diuxXfgsc%])")
_WORDS_FUNC = re.compile(r"const\s+char\s*\*\s*(\w+)\s*\([^)]*\)\s*\{(.*?)\n\}", re.S)


def _source(name):
    """The C file with its comments blanked and its strings kept."""
    text = (FIRMWARE / name).read_text(encoding="utf-8")
    return _TOKEN.sub(lambda m: m.group(0) if m.group(0)[0] in "\"'" else " ", text)


def _literals(text):
    return [bytes(s, "utf-8").decode("unicode_escape") for s in _LITERAL.findall(text)]


def _calls(src, func):
    """The argument lists of every call of `func`, split at top-level commas."""
    for m in re.finditer(r"\b%s\(" % func, src):
        depth, args, start, i = 1, [], m.end(), m.end()
        while depth:
            c = src[i]
            if c == '"':
                i = _LITERAL.match(src, i).end()
                continue
            if c in "([{":
                depth += 1
            elif c in ")]}":
                depth -= 1
            elif c == "," and depth == 1:
                args.append(src[start:i].strip())
                start = i + 1
            i += 1
        args.append(src[start:i - 1].strip())
        yield args


def _word_functions():
    """Every `const char *f(...)` of the firmware whose returns are literals."""
    words = {}
    for path in FIRMWARE.glob("*.c"):
        for name, body in _WORDS_FUNC.findall(_source(path.name)):
            found = _literals(" ".join(re.findall(r'return\s+"(?:\\.|[^"\\])*"', body)))
            if found:
                words[name] = found
    return words


def _choices(arg, src, words):
    """The texts a `%s` argument can take, empty when the value is free."""
    out = list(_literals(arg))
    code = _LITERAL.sub(" ", arg)
    for name in re.findall(r"\b(\w+)\s*\(", code):
        out += words.get(name, [])
    for name in set(re.findall(r"\b\w+(?:\.\w+)+\b", code)):
        out += _literals(" ".join(
            re.findall(re.escape(name) + r'\s*=\s*"(?:\\.|[^"\\])*"', src)))
    return out


def _formats(arg):
    """The format strings of a first argument: each branch of a `?:`, or the
    adjacent literals joined."""
    if "?" in _LITERAL.sub(" ", arg):
        return _literals(arg)
    return ["".join(_literals(arg))]


def _expand(fmt, args, src, words):
    lines = [""]
    pos = 0
    holes = iter(args)
    for m in _SPEC.finditer(fmt):
        fixed = fmt[pos:m.start()]
        pos = m.end()
        if m.group(1) == "%":
            lines = [s + fixed + "%" for s in lines]
            continue
        arg = next(holes)
        options = _choices(arg, src, words) if m.group(1) == "s" else []
        options = options or ["{}"]
        lines = [s + fixed + o for s in lines for o in options]
    return {s + fmt[pos:] for s in lines}


def _firmware_lines():
    words = _word_functions()
    lines = set()
    arm_hw = _source("arm_hw.c")
    for args in _calls(arm_hw, "tell"):
        if not _literals(args[0]):
            continue                          # the definition, not a call
        for fmt in _formats(args[0]):
            lines |= _expand(fmt, args[1:], arm_hw, words)
    node_words = _source("node_words.c")
    for args in _calls(node_words, "snprintf"):
        if args[:2] != ["out", "size"]:
            continue                          # combo() writing the buttons, not a line
        for fmt in _formats(args[2]):
            lines |= _expand(fmt, args[3:], node_words, words)
    return lines - RELAYS


@pytest.mark.skipif(not FIRMWARE.is_dir(),
                    reason=f"the central firmware's sources are not here ({FIRMWARE})")
def test_table_equals_the_firmware_lines():
    sent = _firmware_lines()
    keys = {key for key, _ in central_firmware.ENTRIES}
    missing = sorted(sent - UNREACHABLE - keys)
    stale = sorted(keys - sent)
    assert not missing, "lines the firmware sends with no entry:\n" + "\n".join(missing)
    assert not stale, "entries the firmware does not send:\n" + "\n".join(stale)
    # The extraction found the lines at all (a change of style in the C would
    # otherwise make both sets small and equal).
    assert len(sent) >= 40
