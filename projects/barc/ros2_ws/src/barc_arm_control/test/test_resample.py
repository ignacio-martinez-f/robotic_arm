# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The resampling the firmware's playback relies on.

The firmware plays whatever samples it is given, joining them with straight
lines at its own clock; a sample in the wrong joint, at the wrong time or
missing at the end is a motion that is not the planned one, and nothing on
the arm would notice. These pin what goes out for the three shapes of goal
the arm receives: a MoveIt trajectory, a jog step and the hold order.
"""

import numpy as np
import pytest

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_arm_control.resample import BadTrajectory, Trajectory

NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]


def point(t, positions, velocities=()):
    p = JointTrajectoryPoint()
    p.positions = [float(x) for x in positions]
    p.velocities = [float(x) for x in velocities]
    p.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
    return p


def trajectory(names, points):
    msg = JointTrajectory()
    msg.joint_names = list(names)
    msg.points = points
    return msg


def test_moveit_trajectory_starts_at_its_first_point():
    # Two points 0.1 s apart, velocities given: 11 samples, the ends exact,
    # the middle on the straight line.
    a, b = np.zeros(6), np.arange(1, 7) * 0.1
    tr = Trajectory(NAMES, trajectory(NAMES, [point(0.0, a, np.zeros(6)),
                                              point(0.1, b, np.ones(6))]))
    pos, vel = tr.samples(np.full(6, 9.0), 0.01)
    assert pos.shape == (11, 6)
    assert np.allclose(pos[0], a) and np.allclose(pos[-1], b)
    assert np.allclose(pos[5], (a + b) / 2)
    assert np.allclose(vel[5], 0.5)


def test_joints_are_reordered():
    # The goal lists the joints backwards; the samples come out in the arm's
    # order.
    names = list(reversed(NAMES))
    q = np.arange(1, 7) * 0.1
    tr = Trajectory(NAMES, trajectory(names, [point(0.0, q[::-1]), point(0.05, q[::-1])]))
    pos, _ = tr.samples(q, 0.01)
    assert np.allclose(pos[-1], q)


def test_jog_step_starts_from_the_arm():
    # One point at 0.2 s, no velocities: reached from where the arm is, with
    # the velocity derived from the positions.
    start, target = np.zeros(6), np.full(6, 0.2)
    tr = Trajectory(NAMES, trajectory(NAMES, [point(0.2, target)]))
    assert not tr.is_hold()
    pos, vel = tr.samples(start, 0.01)
    assert pos.shape == (21, 6)
    assert np.allclose(pos[0], start) and np.allclose(pos[-1], target)
    assert np.allclose(vel[10], 1.0)


def test_hold_order():
    q = np.full(6, 0.3)
    tr = Trajectory(NAMES, trajectory(NAMES, [point(0.05, q, np.zeros(6))]))
    assert tr.is_hold()
    pos, _ = tr.samples(q, 0.01)
    assert np.allclose(pos, q)


def test_an_uneven_end_is_the_last_point():
    q = np.full(6, 1.0)
    tr = Trajectory(NAMES, trajectory(NAMES, [point(0.0, np.zeros(6)), point(0.105, q)]))
    pos, _ = tr.samples(np.zeros(6), 0.01)
    assert len(pos) == 12
    assert np.allclose(pos[-1], q)


@pytest.mark.parametrize("names, points, why", [
    (NAMES[:5], [point(0.1, np.zeros(5))], "the joints are"),
    (NAMES, [], "no points"),
    (NAMES, [point(0.1, np.zeros(5))], "positions for 6 joints"),
    (NAMES, [point(0.1, np.zeros(6)), point(0.1, np.zeros(6))], "do not grow"),
    (NAMES, [point(0.1, [np.nan] * 6)], "not a number"),
])
def test_refusals(names, points, why):
    with pytest.raises(BadTrajectory, match=why):
        Trajectory(NAMES, trajectory(names, points))
