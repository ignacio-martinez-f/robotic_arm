# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Buttons published as signals a routine can read.

Holds the rules a signal topic must meet and `parse_signal_buttons`, which
checks the `signal_buttons` parameter against them. No ROS here.
"""

import re


# BUTTONS AS SIGNALS (`signal_buttons`): topics a routine may read, never
# BARC's own (barc_routine_logic.header.FORBIDDEN_PUB_TOPICS and _PREFIXES,
# re-exported by program.py), plus the pad's own namespace. The copy is kept by
# hand, since the pad does not depend on the routine logic at run time;
# test_signal_forbidden.py fails when the routine logic's lists are not
# contained in these.
SIGNAL_TOPIC = re.compile(r"^/[A-Za-z0-9_/]+$")
SIGNAL_FORBIDDEN_PREFIXES = ("/arm_", "/ui/", "/barc/", "/gamepad_driver/")
SIGNAL_FORBIDDEN_TOPICS = ("/estop_button", "/jog_step", "/joint_states",
                           "/robot_description", "/clock", "/tf", "/tf_static", "/joy")


def parse_signal_buttons(entries, buttons):
    """Parse the `signal_buttons` entries: `["L1=/pad/deadman", ...]` -> ({control: topic}, [problems]).

    A control is a button of the canonical order (`buttons`); a topic an
    absolute name outside BARC's own."""
    out, problems = {}, []
    for entry in entries or []:
        control, sep, topic = str(entry).partition("=")
        control, topic = control.strip(), topic.strip()
        if not sep or not control or not topic:
            problems.append(f"signal button '{entry}': write it as CONTROL=/topic")
        elif control not in buttons:
            problems.append(f"signal button '{entry}': '{control}' is not a button "
                            f"({', '.join(sorted(buttons))})")
        elif not SIGNAL_TOPIC.match(topic):
            problems.append(f"signal button '{entry}': '{topic}' is not an absolute topic")
        elif topic in SIGNAL_FORBIDDEN_TOPICS or topic.startswith(SIGNAL_FORBIDDEN_PREFIXES):
            problems.append(f"signal button '{entry}': {topic} is one of BARC's own topics")
        elif control in out:
            problems.append(f"signal button '{entry}': {control} is given twice")
        else:
            out[control] = topic
    return out, problems
