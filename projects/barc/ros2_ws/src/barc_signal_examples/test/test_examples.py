# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The example routines compile, and read what they say they read."""

from pathlib import Path

import yaml
from barc_routine_logic.program import compile_routine

JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME = [0.0, 0.0, -0.14, 0.0, 0.14, 0.0]
ROUTINES = Path(__file__).resolve().parent.parent / "routines"


def build(name):
    return compile_routine(yaml.safe_load((ROUTINES / name).read_text()), JOINTS, HOME)


def problems(c):
    return c.header_problems + [r for _, r in c.step_problems]


def test_the_deadman_example():
    c = build("deadman_example.yaml")
    assert problems(c) == []
    assert len(c.watches) == 1


def test_the_probe_example_reads_the_probe_node():
    c = build("probe_example.yaml")
    assert problems(c) == []
    guarded = [s for s in c.steps if s.get("stop_when")]
    assert [s["stop_when"] for s in guarded] == ["probe_z", "probe_z"]
    assert [s["capture"] for s in guarded] == ["first", "second"]
