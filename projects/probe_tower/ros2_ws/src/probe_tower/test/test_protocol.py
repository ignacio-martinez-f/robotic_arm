# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The protocol, and that the sketch writes the same lines the node reads."""
from pathlib import Path
import re

import pytest

from probe_tower import protocol

SKETCH = Path(__file__).resolve().parents[4] / "firmware" / "probe_tower" / "probe_tower.ino"


def test_round_trip():
    for body in ("BARC-PROBE 1 uno 3", "E 12 5 123456", "S 0 7 0"):
        msg = protocol.parse(protocol.frame(body))
        assert msg is not None
    assert protocol.parse(protocol.frame("E 12 5 99")) == protocol.State("E", 12, 5, 99)
    assert protocol.parse(protocol.frame("BARC-PROBE 1 esp32s3 3")) == \
        protocol.Hello(1, "esp32s3", 3)


def test_checksum_known_value():
    # XOR of "E 1 7 12" by hand: the sketch must give the same two digits.
    c = 0
    for ch in b"E 1 7 12":
        c ^= ch
    assert protocol.checksum("E 1 7 12") == f"{c:02X}"


@pytest.mark.parametrize("line", [
    "", "E 1 7 12", "E 1 7 12*00", "X 1 2 3*" + protocol.checksum("X 1 2 3"),
    "E 1 7*" + protocol.checksum("E 1 7"),
    "E 70000 7 1*" + protocol.checksum("E 70000 7 1"),
    "E 1 300 1*" + protocol.checksum("E 1 300 1"),
    "BARC-PROBE 1 uno*" + protocol.checksum("BARC-PROBE 1 uno"),
])
def test_bad_lines(line):
    with pytest.raises(ValueError):
        protocol.parse(line)


def test_lost_lines_wrap():
    assert protocol.lost_between(4, 5) == 0
    assert protocol.lost_between(4, 7) == 2
    assert protocol.lost_between(0xFFFF, 0) == 0
    assert protocol.lost_between(0xFFFE, 1) == 2


def test_sketch_speaks_the_same_protocol():
    s = SKETCH.read_text(encoding="utf-8")
    assert re.search(r'"BARC-PROBE %u %s %u"', s)
    assert re.search(r'"%c %u %u %lu"', s)
    assert re.search(r'"%s\*%02X\\n"', s)
    assert f"VERSION = {protocol.VERSION};" in s
    assert "report('E'" in s and "report('S'" in s
    assert "== '?'" in s
