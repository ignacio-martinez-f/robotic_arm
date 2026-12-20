# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The serial bridge's line protocol, the host's side of it.

One message per line, ASCII, in the NMEA manner: `$` + fields joined by `,`
+ `*` + the XOR of every byte between `$` and `*`, as two hex digits + `\n`.
A line whose checksum does not match is dropped, and counted: a noisy cable
shows as dropped lines, never as a wrong value.

Host to board:
    $HELLO                          who are you? (the board answers READY)
    $CFG,<pin>,<mode>               mode: IN, IN_PULLUP, OUT, PWM, ANALOG
    $SET,<pin>,<value>              OUT: 0/1; PWM: 0..255
Board to host:
    $READY,<board>,<protocol>,<analog max>
    $IN,<pin>,<value>               an input: on every change (debounced on
                                    the board) and every 50 ms for all of them
    $ERR,<text>

The board drops every output to 0 after 1 s without a line from the host (the
host refreshes them every `refresh` s), so a host that dies leaves nothing on.
"""

PROTOCOL = 1
MODES = ("IN", "IN_PULLUP", "OUT", "PWM", "ANALOG")


def checksum(body):
    c = 0
    for b in body.encode("ascii"):
        c ^= b
    return f"{c:02X}"


def encode(*fields):
    """`encode("SET", 13, 1)` -> "$SET,13,1*XX\n"."""
    body = ",".join(str(f) for f in fields)
    return f"${body}*{checksum(body)}\n"


def decode(line):
    """A line -> its fields, or None if it is not a whole, valid one."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, given = line[1:].rpartition("*")
    try:
        body.encode("ascii")
    except UnicodeEncodeError:
        return None
    if given.upper() != checksum(body):
        return None
    return body.split(",")
