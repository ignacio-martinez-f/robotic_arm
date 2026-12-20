# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A value as the Routines tab and barc_cmd show it."""

from barc_routine_logic.expr import UNKNOWN
from barc_routine_logic.show import show


def test_values():
    assert show(UNKNOWN) == ("", False)
    assert show(None) == ("", False)
    assert show(True) == ("true", True)
    assert show(3) == ("3", True)
    assert show(2.0) == ("2", True)
    assert show(0.293255) == ("0.2933", True)
    assert show(12.5) == ("12.5", True)
    assert show(0.0004567) == ("0.000457", True)
    assert show("piece ok") == ('"piece ok"', True)


def test_a_pose_in_the_routine_units():
    pose = {"x": 0.3, "y": -0.0123, "z": 0.25, "roll": 180.0, "pitch": 0.0, "yaw": 90.0,
            "j1": 10.0, "stamp": 1.0, "hit": True}
    assert show(pose) == (
        "x 0.300 y -0.012 z 0.250 roll 180.0 pitch 0.0 yaw 90.0 hit", True)
    assert show({"x": None, "hit": None}) == ("", False)
    assert show({"x": 0.1, "y": 0.2, "z": 0.3, "hit": False})[0].endswith("no hit")
