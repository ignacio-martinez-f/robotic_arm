# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The bridge's pin file: which pin is which topic."""

import re

from barc_signal_examples.boards import pin_problem
from barc_signal_examples.protocol import MODES

# What a topic and a pin name may look like.
TOPIC = re.compile(r"^/[A-Za-z0-9_/]+$")
NAME = re.compile(r"^[a-z_][a-z0-9_]*$")
# Never BARC's own: a bridge is a producer of signals, not a way into BARC.
FORBIDDEN_PREFIXES = ("/arm_", "/ui/", "/barc/")
FORBIDDEN_TOPICS = ("/estop_button", "/jog_step", "/joint_states")
# The keys a pin entry may have, and the modes that read from the board.
KEYS = {"name", "pin", "mode", "topic", "invert"}
INPUTS = ("IN", "IN_PULLUP", "ANALOG")


def read_pins(doc, board):
    """The YAML's `pins:` -> ([pin dicts], [problems]). A pin dict has name,
    pin, mode (upper case), topic and invert."""
    out, problems = [], []
    raw = doc.get("pins") if isinstance(doc, dict) else None
    if not isinstance(raw, list) or not raw:
        return [], ["'pins:' is a list of {name, pin, mode, topic}"]
    names, pins, topics = set(), set(), set()
    for k, p in enumerate(raw):
        where = f"pin entry {k}"
        if not isinstance(p, dict):
            problems.append(f"{where}: write it as {{name, pin, mode, topic}}")
            continue
        extra = set(p) - KEYS
        if extra:
            problems.append(f"{where}: unknown key(s) {', '.join(sorted(map(str, extra)))}")
            continue
        name, pin = p.get("name"), p.get("pin")
        mode = str(p.get("mode", "")).upper()
        topic = p.get("topic")
        where = f"pin '{name}'"
        if not isinstance(name, str) or not NAME.match(name):
            problems.append(f"{where}: a name is lowercase letters, digits and '_'")
        elif mode not in MODES:
            problems.append(f"{where}: mode is one of {', '.join(m.lower() for m in MODES)}")
        elif not isinstance(topic, str) or not TOPIC.match(topic):
            problems.append(f"{where}: '{topic}' is not an absolute topic")
        elif topic in FORBIDDEN_TOPICS or topic.startswith(FORBIDDEN_PREFIXES):
            problems.append(f"{where}: {topic} is one of BARC's own topics")
        elif p.get("invert") and mode not in ("IN", "IN_PULLUP", "OUT"):
            problems.append(f"{where}: 'invert' is for digital pins")
        elif name in names or pin in pins or topic in topics:
            problems.append(f"{where}: its name, pin or topic is already used")
        else:
            why = pin_problem(board, pin, mode)
            if why:
                problems.append(f"{where}: {why}")
                continue
            names.add(name)
            pins.add(pin)
            topics.add(topic)
            out.append({"name": name, "pin": pin, "mode": mode, "topic": topic,
                        "invert": bool(p.get("invert", False))})
    return out, problems


def port_problem(port):
    """The bridge opens a board by its stable name only: /dev/ttyACM0 may be
    the arm's own board after a reconnection."""
    if not isinstance(port, str) or not port.startswith("/dev/serial/by-id/"):
        return (f"port '{port}': give it as /dev/serial/by-id/... (never /dev/ttyACM*: "
                "that name may be the arm's board)")
    return ""
