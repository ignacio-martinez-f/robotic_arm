# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""barc_utils.rotations: angles, quaternions and matrices agree with each other.

Two properties, and both are what the nodes rely on:

  round trip    angles -> quaternion -> angles gives the same angles away from
                the pitch singularity, so a node that takes an orientation
                down to angles to change one of them gives the other two back
                untouched;
  one rotation  the closed-form rpy_to_quat and the matrix path give the same
                rotation (up to the sign of the quaternion), so the angles an
                operator types at input_router and the ones a taught point
                stores for motion_controller land the arm in the same place.
"""

import itertools
import math
from types import SimpleNamespace

import numpy as np

from barc_utils.rotations import (matrix_to_quat, matrix_to_rpy, quat_to_matrix,
                            quat_to_rpy, rpy_to_matrix, rpy_to_quat)

# Every combination of these, pitch kept off +-90 degrees where roll and yaw
# name the same turn and cannot come back apart.
ROLLS = [-3.0, -1.2, 0.0, 0.4, 2.9]
PITCHES = [-1.5, -0.7, 0.0, 0.3, 1.4]
YAWS = [-3.1, -0.5, 0.0, 1.0, 3.0]

TOL = 1e-9


def _quat(x, y, z, w):
    return SimpleNamespace(x=x, y=y, z=z, w=w)


def _same_angle(a, b):
    return abs(math.remainder(a - b, 2 * math.pi)) < TOL


def test_rpy_quat_round_trip():
    for r, p, y in itertools.product(ROLLS, PITCHES, YAWS):
        back = quat_to_rpy(_quat(*rpy_to_quat(r, p, y)))
        assert all(_same_angle(a, b) for a, b in zip((r, p, y), back)), \
            f"rpy {(r, p, y)} came back as {back}"


def test_rpy_matrix_round_trip():
    for r, p, y in itertools.product(ROLLS, PITCHES, YAWS):
        back = matrix_to_rpy(rpy_to_matrix(r, p, y))
        assert all(_same_angle(a, b) for a, b in zip((r, p, y), back))


def test_closed_form_and_matrix_path_agree():
    for r, p, y in itertools.product(ROLLS, PITCHES, YAWS):
        direct = np.array(rpy_to_quat(r, p, y))
        via_matrix = np.array(matrix_to_quat(rpy_to_matrix(r, p, y)))
        # q and -q are the same rotation.
        assert min(np.abs(direct - via_matrix).max(),
                   np.abs(direct + via_matrix).max()) < TOL
        assert np.abs(quat_to_matrix(_quat(*direct))
                      - rpy_to_matrix(r, p, y)).max() < TOL


def test_singularity_puts_everything_in_yaw():
    r, p, y = 0.3, math.pi / 2, 0.8
    back = matrix_to_rpy(rpy_to_matrix(r, p, y))
    assert back[0] == 0.0
    assert np.abs(rpy_to_matrix(*back) - rpy_to_matrix(r, p, y)).max() < 1e-6


def test_zero_quaternion_is_no_rotation():
    assert np.array_equal(quat_to_matrix(_quat(0.0, 0.0, 0.0, 0.0)), np.eye(3))
