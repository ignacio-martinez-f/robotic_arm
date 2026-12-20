# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Roll/pitch/yaw, quaternions and rotation matrices, in one convention.

Usage::

    from barc_utils.rotations import rpy_to_quat, quat_to_matrix, matrix_to_quat

    qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)       # radians
    R = quat_to_matrix(pose.orientation)                 # 3x3 numpy array

WHY
  The same three angles are written in one node and read in another: an
  operator types rpy:0,90,0 at input_router, a taught point stores
  orientation_rpy that motion_controller turns into a goal, a tool's
  tcp_rotation_rpy becomes tool_manager's TCP frame. They only land the arm in
  the same place if every node turns angles into a rotation the same way. One
  module holds that convention, so no node can drift from it.

  THE CONVENTION: fixed axes X, then Y, then Z (roll about X, pitch about Y,
  yaw about Z, each about the BASE axes), which is R = Rz(yaw) Ry(pitch)
  Rx(roll) -- the convention of rpy="..." in a URDF origin and of the RPY that
  tf2 prints. Quaternions are (x, y, z, w), the order geometry_msgs uses.

WHAT IT OWNS
  rpy_to_quat, quat_to_rpy       angles <-> quaternion
  rpy_to_matrix, matrix_to_rpy   angles <-> matrix
  quat_to_matrix, matrix_to_quat quaternion <-> matrix

WHAT IT DOES NOT DO
  Choose between the two quaternions of one rotation: q and -q are the same
  rotation, and each function returns whichever its formula gives.
  Take degrees. Every angle here is in radians; converting is the caller's.
"""

import math

import numpy as np


def rpy_to_quat(roll, pitch, yaw):
    """Quaternion (x, y, z, w) of roll/pitch/yaw in radians.

    Closed form, without building the matrix: the nodes that only turn angles
    into a message field need nothing else.
    """
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def quat_to_rpy(q):
    """Roll, pitch and yaw of a quaternion with fields x, y, z, w.

    Through the matrix, so the angles come out exactly as matrix_to_rpy gives
    them, singularity included.
    """
    return matrix_to_rpy(quat_to_matrix(q))


def quat_to_matrix(q):
    """Rotation matrix of a quaternion with fields x, y, z, w.

    Normalised first: a quaternion typed by hand or rounded on the way is
    rarely of length one. A zero quaternion is taken as no rotation.
    """
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(m):
    """Quaternion (x, y, z, w) of a rotation matrix.

    Branches on the largest diagonal term so the square root is never taken
    of a number near zero, where it would lose all its precision.
    """
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def matrix_to_rpy(m):
    """Roll, pitch and yaw of a rotation matrix, the inverse of rpy_to_matrix.

    Needed to replace ONE angle and keep the other two: an orientation travels
    as a quaternion, and a quaternion has no "pitch" to change. It is taken
    down to angles, the one angle is changed, and it goes back up.

    At the pitch singularity -- pitch at +-90 degrees -- roll and yaw stop
    being distinguishable and all of it is put in yaw. That is the usual
    convention and there is no better one: there the two angles name the same
    turn.
    """
    sy = -m[2][0]
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(sy) > 0.999999:
        return (0.0, pitch, math.atan2(-m[0][1], m[1][1]))
    return (math.atan2(m[2][1], m[2][2]), pitch, math.atan2(m[1][0], m[0][0]))


def rpy_to_matrix(r, p, y):
    """Rotation matrix of roll/pitch/yaw in radians: Rz(y) Ry(p) Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])
