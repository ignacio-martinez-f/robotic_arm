# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A run paused partway goes on from the right move, and an arc on its circle.

  Next move    the first destination the trajectory had not passed where it
               stopped; a blended corner counts as passed once its closest
               sample is behind; a routine that comes back to an earlier point
               is not taken as having got there already.
  Other wrist  a destination written in a posture the trajectory does not
               take, the same pose with the wrist the other way round, is
               not given the closest sample; by where the tool is, it is
               found where it is passed.
  Centre       the centre of the circle through the three points of an arc, in
               any plane; three points in line have none.
  Rest of arc  asked for by its centre while less than MAX_BY_CENTRE is left,
               through a point of the same circle beyond; the centre is the
               original one, also when the arm stopped a little off the
               circle.
"""

import math

import numpy as np
import pytest

from barc_motion_controller.resume import (MAX_BY_CENTRE, NotPassed, circle_centre,
                                      destination_indices, first_pass, next_unreached,
                                      resume_arc)


def _line(a, b, n):
    return [np.asarray(a, float) + (np.asarray(b, float) - np.asarray(a, float)) * t
            for t in np.linspace(0.0, 1.0, n)]


def test_the_next_move_is_the_first_destination_ahead():
    a, b, c, d = [0.0] * 6, [0.5] + [0.0] * 5, [0.5, 0.5] + [0.0] * 4, [0.0, 0.5] + [0.0] * 4
    # a -> b -> c -> d in joint space, the corners at b and c blended: the
    # samples closest to them are not there.
    pts = _line(a, b, 21)[:-3] + _line(b, c, 21)[3:-3] + _line(c, d, 21)[3:]
    idx = destination_indices(pts, [b, c, d])
    assert idx[0] < idx[1] < idx[2] == len(pts) - 1
    # Stopped on the way to b: b is next.
    stop = first_pass(pts, _line(a, b, 21)[8])
    assert next_unreached(idx, stop) == 0
    # Stopped past b's corner, on the way to c: c is next.
    stop = first_pass(pts, pts[idx[0] + 2])
    assert next_unreached(idx, stop) == 1
    # At the corner itself it counts as passed.
    assert next_unreached(idx, idx[0]) == 1
    # At the very end, nothing is left.
    assert next_unreached(idx, len(pts) - 1) == 3


def test_a_routine_back_to_its_start_is_not_taken_as_arrived():
    a, b = [0.0] * 6, [0.6] + [0.0] * 5
    pts = _line(a, b, 31) + _line(b, a, 31)[1:]
    idx = destination_indices(pts, [b, a])
    assert idx == [30, 60]
    # Stopped a third of the way out: the far point is next, not the return.
    stop = first_pass(pts, pts[10])
    assert stop == 10
    assert next_unreached(idx, stop) == 0
    # The same place on the way back, looked for from the pause on.
    stop = first_pass(pts, pts[50], first=40)
    assert stop == 50
    assert next_unreached(idx, stop) == 1


def _other_wrist(q):
    """The same TCP pose with the wrist the other way round."""
    q = list(q)
    q[3] += math.pi if q[3] <= 0.0 else -math.pi
    q[4] = -q[4]
    q[5] += math.pi if q[5] <= 0.0 else -math.pi
    return q


def test_a_destination_in_the_other_wrist_posture_is_not_guessed():
    a = [-0.004, 0.629, 0.884, 0.002, -1.254, -0.004]
    b = [-0.004, 0.621, 0.169, 0.004, -0.548, -0.007]
    c = [0.2, 0.5, 0.3, 0.1, -0.7, 0.1]
    pts = _line(a, b, 21) + _line(b, c, 21)[1:]
    # Where the tool is along it: any curve that passes b's TCP at sample 20.
    tcp = [np.array([0.386, -0.0014, 0.338 - 0.0074 * i]) for i in range(21)]
    tcp += [tcp[20] + np.array([-0.0017, 0.0, 0.0065]) * i for i in range(1, 21)]
    flipped = _other_wrist(b)
    assert np.linalg.norm(np.subtract(flipped, b)) > 4.0
    # In joint space no sample is near: no guess, and the argmin, sample 20
    # or wherever, is not taken for where b is passed.
    with pytest.raises(NotPassed):
        destination_indices(pts, [flipped, c])
    assert first_pass(pts, flipped, closest=False) is None
    # By the TCP it is where it is passed; a stop just past it counts it.
    idx = destination_indices(tcp, [tcp[20], tcp[40]], near=[0.021, 0.001])
    assert idx == [20, 40]
    assert next_unreached(idx, 23) == 1
    # The last destination is the end of the run, whatever posture it is in.
    assert destination_indices(pts, [b, _other_wrist(c)]) == [20, 40]


def _circle(centre, radius, u, v, angle):
    return centre + radius * (math.cos(angle) * u + math.sin(angle) * v)


def _plane(seed):
    rng = np.random.default_rng(seed)
    u = rng.normal(size=3)
    u /= np.linalg.norm(u)
    v = np.cross(u, rng.normal(size=3))
    v /= np.linalg.norm(v)
    return rng.normal(size=3) * 0.3, u, v


@pytest.mark.parametrize("seed", range(5))
def test_the_centre_of_the_circle_through_three_points(seed):
    centre, u, v = _plane(seed)
    pts = [_circle(centre, 0.12, u, v, a) for a in (0.1, 1.3, 2.9)]
    assert np.linalg.norm(circle_centre(*pts) - centre) < 1e-9


def test_three_points_in_line_have_no_centre():
    with pytest.raises(ValueError):
        circle_centre([0, 0, 0], [0.1, 0.1, 0.1], [0.3, 0.3, 0.3])


@pytest.mark.parametrize("seed", range(3))
def test_the_rest_of_a_short_arc_goes_by_its_centre(seed):
    centre, u, v = _plane(seed)
    r = 0.1
    start, via, goal = (_circle(centre, r, u, v, a) for a in (0.0, 0.8, 1.6))
    here = _circle(centre, r, u, v, 0.5)
    kind, point, left = resume_arc(start, via, goal, here)
    assert kind == "center"
    assert np.linalg.norm(point - centre) < 1e-9
    assert abs(left - 1.1) < 1e-9
    # The other way round is the same circle, flown backwards.
    kind, point, left = resume_arc(goal, via, start, _circle(centre, r, u, v, 1.1))
    assert kind == "center" and abs(left - 1.1) < 1e-9


def test_the_rest_of_a_long_arc_goes_through_a_point_of_it():
    centre, u, v = _plane(7)
    r = 0.1
    start, via, goal = (_circle(centre, r, u, v, a) for a in (0.0, 2.0, 4.5))
    here = _circle(centre, r, u, v, 0.3)
    kind, point, left = resume_arc(start, via, goal, here)
    assert left > MAX_BY_CENTRE
    assert kind == "interim"
    assert abs(left - 4.2) < 1e-9
    # Halfway through what is left, on the circle.
    assert np.linalg.norm(point - _circle(centre, r, u, v, 0.3 + 2.1)) < 1e-9


def test_off_the_circle_the_centre_stays_the_original():
    centre, u, v = _plane(3)
    r = 0.15
    start, via, goal = (_circle(centre, r, u, v, a) for a in (0.0, 0.7, 1.4))
    normal = np.cross(u, v)
    # Stopped 1 mm outside the circle and 0.5 mm off its plane, near the end.
    here = centre + (r + 0.001) * (math.cos(1.3) * u + math.sin(1.3) * v) + 0.0005 * normal
    kind, point, left = resume_arc(start, via, goal, here)
    assert kind == "center"
    assert np.linalg.norm(point - centre) < 1e-9
    assert abs(left - 0.1) < 1e-6


def test_at_the_end_of_the_arc_there_is_nothing_to_resume():
    centre, u, v = _plane(1)
    start, via, goal = (_circle(centre, 0.1, u, v, a) for a in (0.0, 0.5, 1.0))
    with pytest.raises(ValueError):
        resume_arc(start, via, goal, goal)
