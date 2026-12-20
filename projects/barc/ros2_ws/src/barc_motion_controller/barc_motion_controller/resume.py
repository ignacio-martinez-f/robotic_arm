# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Where a paused run of moves stands, and how the rest keeps to its path.

WHY
  A routine flies each run of consecutive moves as one blended sequence, planned
  in one piece. Paused partway, the arm is somewhere between two of its points
  and nothing in the plan says which of them are behind it. The plan itself
  answers that: the joint points of the planned trajectory, the destination of
  each move and where the arm came to rest.

  Going on is a new plan from where the arm is. A straight move keeps its line
  by going to the same destination, and a free move just goes there; an arc
  needs its circle, which the original request only gives through three points
  (start, the point it passes and the destination) and which a new arc from
  here through the same passing point would not keep once that point is
  behind. So the circle is worked out and the rest of the arc asked for by its
  centre.

WHAT IT DOES NOT DO
  Talk to ROS. These are the decisions, in plain numpy so they can be tested
  alone; motion_controller feeds them and plans with the answers.
"""

import math

import numpy as np

# How close to a destination the trajectory has to pass for that pass to
# count [rad, the distance in joint space]. A blended corner does not go
# through its point, only near it; a pass further than this is not the point
# being passed but the trajectory going somewhere else.
NEAR = 0.15

# The largest remaining sweep asked for by the centre [rad]. By its centre an
# arc is ambiguous at half a turn and goes the short way round beyond it; from
# here on the rest is asked for through a point it passes instead.
MAX_BY_CENTRE = math.radians(170.0)


class NotPassed(ValueError):
    """No sample of the trajectory comes near a move's destination."""


def first_pass(points, q, first=0, near=NEAR, closest=True):
    """The index where the trajectory first passes closest to `q`, from `first` on.

    The first local minimum of the distance within `near`, not the global
    one: a run that comes back to where it was would otherwise be taken for
    having got there already. The distance is the euclidean one, which has
    no flat stretch along a straight piece of trajectory to be mistaken for
    a minimum. If none is that close, the closest point, or None when
    `closest` is false.
    """
    pts = np.asarray(points, dtype=float)
    if len(pts) == 0:
        raise ValueError("the trajectory has no points")
    first = min(max(int(first), 0), len(pts) - 1)
    d = np.linalg.norm(pts[first:] - np.asarray(q, dtype=float), axis=1)
    for i in range(len(d)):
        if d[i] > near:
            continue
        before = d[i - 1] if i > 0 else math.inf
        after = d[i + 1] if i + 1 < len(d) else math.inf
        if d[i] <= before and d[i] <= after:
            return first + i
    if not closest:
        return None
    return first + int(np.argmin(d))


def destination_indices(points, destinations, near=NEAR):
    """The index where each move's destination is passed, in order.

    Each is looked for from the previous one on, so a routine that returns past
    an earlier point does not confuse the two passes. The last destination is
    the end of the trajectory, where the run stops without blending. `near`
    is one distance for all of them or one for each.

    A destination the trajectory never comes within `near` of raises
    NotPassed instead of taking the closest sample, which is only somewhere
    on the way: counted from it, a run would go back to a point already
    behind it or skip one still ahead. It happens when the destination is
    written in a posture the plan does not take -- the same TCP pose with the
    wrist turned the other way round -- and the caller either compares by
    something both postures share, where the tool is, or gives up.
    """
    if not destinations:
        return []
    nears = (list(near) if np.ndim(near) else [near] * len(destinations))
    out, first = [], 0
    for k, q in enumerate(destinations[:-1]):
        found = first_pass(points, q, first, nears[k], closest=False)
        if found is None:
            raise NotPassed(f"the trajectory does not pass destination {k}")
        first = found
        out.append(first)
    out.append(len(points) - 1)
    return out


def next_unreached(dest_indices, stop_index):
    """The first move whose destination lies ahead of where the trajectory stopped.

    Its position in the run, or the run's length if every destination was
    passed.
    """
    for k, i in enumerate(dest_indices):
        if i > stop_index:
            return k
    return len(dest_indices)


def circle_centre(a, b, c):
    """The centre of the circle through three points."""
    a, b, c = (np.asarray(p, dtype=float) for p in (a, b, c))
    ab, ac = b - a, c - a
    n = np.cross(ab, ac)
    nn = float(np.dot(n, n))
    if nn <= (1e-9 * np.linalg.norm(ab) * np.linalg.norm(ac)) ** 2 or nn == 0.0:
        raise ValueError("the three points of the arc are in line")
    return a + np.cross(n, np.dot(ac, ac) * ab - np.dot(ab, ab) * ac) / (2.0 * nn)


def _normal(start, via, goal):
    """The axis the arc turns about, right-handed in the direction it is flown.

    Three points of a circle taken in the order they are passed make a
    triangle turning the same way as the arc, so its normal is the arc's.
    """
    n = np.cross(via - start, goal - via)
    return n / np.linalg.norm(n)


def _angle(centre, normal, frm, to):
    """The angle from `frm` to `to` about the arc's axis, in [0, 2*pi)."""
    u, v = frm - centre, to - centre
    a = math.atan2(float(np.dot(normal, np.cross(u, v))), float(np.dot(u, v)))
    return a % (2.0 * math.pi)


def _turned(v, axis, angle):
    """`v` turned `angle` about the unit `axis` (Rodrigues)."""
    return (v * math.cos(angle) + np.cross(axis, v) * math.sin(angle)
            + axis * np.dot(axis, v) * (1.0 - math.cos(angle)))


def resume_arc(start, via, goal, here):
    """How to ask for the rest of an arc from `here`, on the same circle.

    `start`, `via` and `goal` are the TCP positions the arc was asked with; the
    arm stopped at `here`, on it. Returns (kind, point, remaining):

      ("center", centre, sweep)   the centre of the circle, for a sweep left
                                  below MAX_BY_CENTRE
      ("interim", point, sweep)   a point of the circle halfway through what
                                  is left, for a longer one

    The centre is the original one, not one fitted to where the arm is. The
    arm stops within its tracking error of the circle, and the planner keeps
    the distance to the centre it starts with: the rest of the arc runs at
    that error from the original circle and no further. A centre moved to be
    as far from here as from the goal would instead move by the error times
    the radius over what is left of the chord, which near the end of an arc
    is a different circle.
    """
    start, via, goal, here = (np.asarray(p, dtype=float) for p in (start, via, goal, here))
    centre = circle_centre(start, via, goal)
    normal = _normal(start, via, goal)
    if np.linalg.norm(goal - here) < 1e-6:
        raise ValueError("the arm is already at the end of the arc")
    left = _angle(centre, normal, here, goal)
    if left < MAX_BY_CENTRE:
        return "center", centre, left
    return "interim", centre + _turned(here - centre, normal, left / 2.0), left
