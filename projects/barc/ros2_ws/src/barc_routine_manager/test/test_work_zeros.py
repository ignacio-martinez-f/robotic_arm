# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine's work_zeros: block, read and checked whole at load."""

import pytest

from barc_routine_manager.routine_manager_node import Routine, _read_work_zeros


def test_no_block_is_no_zeros():
    assert _read_work_zeros(None) == {}


def test_a_zero_reads_with_its_angles_defaulted():
    got = _read_work_zeros({1: {"x": 0.35, "y": 0.0, "z": 0.1},
                            "2": {"x": 0.3, "y": -0.15, "z": 0.05, "yaw": 90}})
    assert got[1] == {"x": 0.35, "y": 0.0, "z": 0.1,
                      "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
    assert got[2]["yaw"] == 90.0


@pytest.mark.parametrize("raw", [
    [1, 2],                                     # not a mapping
    {"one": {"x": 0, "y": 0, "z": 0}},          # not a space number
    {0: {"x": 0, "y": 0, "z": 0}},              # the absolute space
    {4: {"x": 0, "y": 0, "z": 0}},              # no such space
    {1: {"x": 0, "y": 0}},                      # z missing
    {1: {"x": 0, "y": 0, "z": 0, "w": 1}},      # unknown key
    {1: {"x": "a", "y": 0, "z": 0}},            # not a number
])
def test_a_bad_block_refuses_the_routine(raw):
    with pytest.raises(ValueError):
        _read_work_zeros(raw)


def test_the_block_survives_a_save():
    data = {"name": "r", "work_zeros": {3: {"x": 0.38, "y": 0.05, "z": 0.25,
                                            "pitch": 60}},
            "points": []}
    again = Routine.from_yaml(Routine.from_yaml(data).to_yaml())
    assert again.work_zeros[3]["pitch"] == 60.0
    assert "work_zeros" not in Routine.from_yaml({"name": "r"}).to_yaml()
