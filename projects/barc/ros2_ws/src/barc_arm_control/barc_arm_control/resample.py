# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A planned trajectory as the arm's firmware plays it: samples at a fixed period.

WHY IT EXISTS
  MoveIt hands over points at uneven times, and motion_controller a single
  point with no start. The firmware computes nothing about a trajectory: it
  advances an index at a fixed period and interpolates between two
  neighbouring samples (arm_interfaces). So the host turns whatever it is
  given into that, here, with no ROS in the way, so the arithmetic can be
  tested on its own.

WHAT IT OWNS
  Trajectory       the goal's points in the arm's joint order, checked
  Trajectory.samples()   position and velocity every period, from t = 0 to
                   the last point

  Positions and velocities are interpolated linearly over time_from_start,
  the way the firmware interpolates between samples. A trajectory without
  velocities has them derived from the resampled positions, so the two agree.

WHAT IT DOES NOT DO
  Shape anything. No spline, no limit, no ramp: the planner shaped the
  motion, and stopping is the firmware's.
"""

import math

import numpy as np


class BadTrajectory(ValueError):
    """The goal cannot be executed as it is; the text says why."""


def _seconds(duration):
    """A builtin_interfaces Duration in seconds [s]."""
    return duration.sec + duration.nanosec * 1e-9


class Trajectory:
    """The points of one goal, in the arm's joint order.

    `names` are the arm's joints in the order the firmware takes them; the
    goal may list them in any order, and is reordered here. Raises
    BadTrajectory with the reason when the goal does not describe one motion
    of exactly those joints.
    """

    def __init__(self, names, trajectory):
        goal_names = list(trajectory.joint_names)
        if sorted(goal_names) != sorted(names) or len(set(goal_names)) != len(goal_names):
            raise BadTrajectory(
                f"the joints are {', '.join(goal_names) or 'none'}, and this arm's "
                f"are {', '.join(names)}")
        if not trajectory.points:
            raise BadTrajectory("the trajectory has no points")
        order = [goal_names.index(n) for n in names]
        count = len(names)
        times, positions, velocities = [], [], []
        with_velocities = True
        for k, point in enumerate(trajectory.points):
            if len(point.positions) != count:
                raise BadTrajectory(
                    f"point {k} has {len(point.positions)} positions for {count} joints")
            if len(point.velocities) not in (0, count):
                raise BadTrajectory(
                    f"point {k} has {len(point.velocities)} velocities for {count} joints")
            t = _seconds(point.time_from_start)
            if times and t <= times[-1]:
                raise BadTrajectory(f"the times do not grow at point {k}")
            times.append(t)
            positions.append([point.positions[i] for i in order])
            if point.velocities:
                velocities.append([point.velocities[i] for i in order])
            else:
                with_velocities = False
        self.times = np.array(times, dtype=float)
        self.positions = np.array(positions, dtype=float)
        # All or nothing: a velocity missing at one point cannot be
        # interpolated, and a guess for it would disagree with its neighbours.
        self.velocities = np.array(velocities, dtype=float) if with_velocities else None
        if not (np.all(np.isfinite(self.times)) and np.all(np.isfinite(self.positions))
                and (self.velocities is None or np.all(np.isfinite(self.velocities)))):
            raise BadTrajectory("the trajectory holds a value that is not a number")

    @property
    def starts_at_zero(self):
        """The first point is the start, at t = 0, as MoveIt plans."""
        return self.times[0] <= 0.0

    def is_hold(self):
        """One point, every velocity given and zero: "stay where you are".

        What motion_controller sends to stop the arm, and what a joint
        trajectory controller holds itself with.
        """
        return (len(self.times) == 1 and self.velocities is not None
                and not np.any(self.velocities[0]))

    def samples(self, start, period):
        """(position, velocity), each (n, joints), one row every `period` s.

        A first point later than t = 0 is reached from `start`, the arm's
        position when the trajectory begins, the way a joint trajectory
        controller starts from its current state; one at t = 0 IS the start.
        The last sample is the last point exactly.
        """
        times, positions, velocities = self.times, self.positions, self.velocities
        if not self.starts_at_zero:
            times = np.concatenate(([0.0], times))
            positions = np.vstack((np.asarray(start, dtype=float), positions))
            if velocities is not None:
                velocities = np.vstack((np.zeros(positions.shape[1]), velocities))
        end = times[-1]
        n = int(math.ceil(end / period - 1e-9)) + 1
        t = np.minimum(np.arange(n) * period, end)
        joints = positions.shape[1]
        pos = np.column_stack([np.interp(t, times, positions[:, j]) for j in range(joints)])
        if velocities is not None:
            vel = np.column_stack([np.interp(t, times, velocities[:, j])
                                   for j in range(joints)])
        elif n > 1:
            vel = np.gradient(pos, period, axis=0)
        else:
            vel = np.zeros_like(pos)
        return pos, vel
