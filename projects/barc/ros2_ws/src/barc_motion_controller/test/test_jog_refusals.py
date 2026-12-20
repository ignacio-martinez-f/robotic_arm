# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Every jog refusal reaches the log, and near a straight wrist it says what to do.

  Always   a refused step leaves its line every time it is asked for. Two
           presses are two lines, however close; only a stick held against
           the same wall -- the same sentence, asked for again before
           jog_idle_timeout has passed since the last refusal -- is one line.

  Wrist    with the wrist bent less than jog_wrist_near_straight_deg and not
           straight, a step whose answer turns a wrist joint past its bound
           is refused with why and the two ways out; anywhere else the
           general sentence stays.

The real MotionController, without spin: the refusals are asked for by hand
and the geometry is handed in where TF would give it. In a domain of its own,
so a second /motion_controller never shows up in a live graph.
"""

import math

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Pose

from barc_interfaces.msg import JogStep
from barc_motion_controller.motion_controller_node import MotionController


ISOLATED_DOMAIN = 103


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = MotionController()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    node.lines = []
    node._log = lambda level, text: node.lines.append(text)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _ik_fails(node, x):
    def targets(msg):
        node._jog_refused = False
        node._jog_why = f"the IK found no solution (-31) for ({x:.4f}, 0.0000, 0.4000)"
        return None
    node._jog_targets = targets


def test_two_presses_are_two_lines(node):
    # The same refusal twice, the second asked for well after the first: the
    # brake by time would eat the second one.
    _ik_fails(node, 0.3)
    node._run_jog(JogStep(), 0.0)
    node._run_jog(JogStep(), node._jog_refusal_t + node._jog_linger + 0.2)
    assert len(node.lines) == 2
    assert node.lines[0].startswith("could not work out the jog (the IK found no solution")


def test_a_refusal_after_another_is_not_eaten(node):
    node._jog_refuse("jog refused: the arm is already busy", 0.0)
    _ik_fails(node, 0.3)
    node._run_jog(JogStep(), node._jog_refusal_t + node._jog_linger + 0.2)
    assert len(node.lines) == 2


def test_a_stick_held_against_the_same_wall_is_one_line(node):
    _ik_fails(node, 0.3)
    node._run_jog(JogStep(), 0.0)
    # The stick asks again 40 ms after the refusal, and the numbers drift.
    _ik_fails(node, 0.3001)
    node._run_jog(JogStep(), node._jog_refusal_t + 0.04)
    assert len(node.lines) == 1
    # Something else is news at once.
    node._jog_refuse("jog refused: the arm is already busy", node._jog_refusal_t + 0.04)
    assert len(node.lines) == 2


def test_no_ik_with_the_wrist_straight_says_what_to_do(node):
    """A simulated arm spawned at its zeros after a tool change had its wrist
    straight, and a pitch jog came back as a bare 'no solution (-31)'."""
    text = node._straight_wrist_no_ik("joint_5")
    assert text == (
        "jog refused: the wrist is straight (joint_5 at zero) and the IK finds no "
        "way to this step from there; bend the wrist with a jog of joint_5, or go "
        "HOME, and try again")


def _straight_ish(node, bend_deg, j5_deg=None):
    node._wrist_bend = lambda: ("joint_5", math.radians(bend_deg))
    j5 = math.radians(bend_deg if j5_deg is None else j5_deg)
    node._current_positions = lambda: [0.0, 0.0, 0.0, 0.0, j5, 0.0]


def test_nearly_straight_says_why_and_what_to_do(node):
    _straight_ish(node, 5.0)
    text = node._jump_refusal(5, math.radians(38.0), math.radians(28.6), 0.015, 0.0,
                              False)
    assert text == (
        "jog refused: the wrist is nearly straight (joint_5 at 5 degrees) and a "
        "step of 15 mm would turn joint_6 38 degrees, where this step allows 29; "
        "try a shorter step, or move joint_5 further from zero with a joint jog first")
    # A turn is measured in degrees.
    text = node._jump_refusal(3, math.radians(40.0), math.radians(30.0), 0.0,
                              math.radians(5.0), False)
    assert "a step of 5 degrees would turn joint_4 40 degrees" in text


def test_elsewhere_the_general_sentence_stays(node):
    general = "jog refused: the IK moves {} 38 degrees and this step allows 29."
    # Bent enough.
    _straight_ish(node, 15.0)
    assert node._jump_refusal(5, math.radians(38.0), math.radians(28.6), 0.015, 0.0,
                              False).startswith(general.format("joint_6"))
    # Nearly straight, but the joint is not the wrist's.
    _straight_ish(node, 5.0)
    assert node._jump_refusal(1, math.radians(38.0), math.radians(28.6), 0.015, 0.0,
                              False).startswith(general.format("joint_2"))
    # Straight: that case has its own sentences, before this one.
    assert node._jump_refusal(5, math.radians(38.0), math.radians(28.6), 0.015, 0.0,
                              True).startswith(general.format("joint_6"))


def test_the_bend_is_found_from_the_geometry(node):
    """A spherical wrist, J4 along X, J5 about Y, J6 turned by the bend."""
    for bend_deg in (0.0, 5.0, 30.0):
        b = math.radians(bend_deg)
        wrist = np.array([0.45, 0.0, 0.40])
        a6 = np.array([math.cos(b), 0.0, -math.sin(b)])
        lines = {
            "joint_1": (np.array([0.0, 0.0, 1.0]), np.zeros(3)),
            "joint_2": (np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 0.15])),
            "joint_3": (np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 0.40])),
            "joint_4": (np.array([1.0, 0.0, 0.0]), np.array([0.20, 0.0, 0.40])),
            "joint_5": (np.array([0.0, 1.0, 0.0]), wrist),
            "joint_6": (a6, wrist + 0.05 * a6),
        }
        tcp = wrist + 0.125 * a6
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in tcp)
        node._urdf = {"joint_1": {}}
        node._axis_in_base = lines.get
        node._tcp_pose = lambda: pose
        middle, angle = node._wrist_bend()
        assert middle == "joint_5"
        assert abs(math.degrees(angle) - bend_deg) < 1e-6
