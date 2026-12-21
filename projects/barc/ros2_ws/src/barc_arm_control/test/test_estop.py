# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The host's emergency stop: what goes to the firmware, and what the goals get.

The stop is the one order of this node that is about the arm and not about a
trajectory, and every piece of it fails quietly if it is wrong: a repetition
that never goes out is a stop lost with the next session, a seq that does not
grow is an order the firmware ignores, and a goal accepted while the arm is
stopped waits for chunks the firmware drops. These pin each one.

The real ArmControl, no spin: callbacks called by hand, what it publishes and
logs collected in lists, in a domain of its own so as not to show up in the
live graph.
"""

import time

import pytest
import rclpy
from rclpy.action import GoalResponse

from arm_interfaces.msg import Drives, ExecStatus
from barc_interfaces.msg import EventLog
from barc_interfaces.msg import Heartbeat as HeartbeatMsg
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_arm_control.arm_control_node import ArmControl
from barc_arm_control.trajectory import Run
from barc_arm_control.resample import Trajectory

ISOLATED_DOMAIN = 78
NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]


class Sink:
    """Stands in for a publisher: keeps what would have gone out."""

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Handle:
    """Stands in for a goal handle: keeps how the goal ended."""

    def __init__(self, goal):
        self.request = goal
        self.is_cancel_requested = False
        self.ended = None

    def succeed(self):
        self.ended = "succeeded"

    def abort(self):
        self.ended = "aborted"

    def canceled(self):
        self.ended = "canceled"

    def publish_feedback(self, feedback):
        pass


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ArmControl()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    node._estop_pub = Sink()
    node._command_pub = Sink()
    node.logs = []
    node._log = lambda level, text: node.logs.append((level, text))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _goal():
    points = []
    for t in (0.0, 1.0):
        p = JointTrajectoryPoint()
        p.positions = [t * 0.1] * 6
        p.time_from_start = Duration(sec=int(t))
        points.append(p)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = JointTrajectory(joint_names=NAMES, points=points)
    return goal


def _status(node, stop=ExecStatus.STOP_NONE, energised=True,
            state=ExecStatus.STATE_IDLE, error=ExecStatus.ERROR_NONE,
            trajectory_id=0):
    st = ExecStatus()
    st.trajectory_id = trajectory_id
    st.ring_capacity = 400
    st.free_slots = 400
    st.state = state
    st.error = error
    st.stop = stop
    st.drives = Drives.DRIVES_ALL if energised else Drives.DRIVES_NONE
    node._on_status(st)


def _estop(node, engage):
    res = node._srv_estop(SetBool.Request(data=engage), SetBool.Response())
    assert res.success
    return res


def _running(node, trajectory_id=5):
    """A goal on the arm, as _start leaves it once the firmware took it."""
    goal = _goal()
    run = Run(Handle(goal), Trajectory(NAMES, goal.trajectory), time.monotonic())
    run.id = trajectory_id
    run.n = 100
    run.seen = True
    node._run = run
    return run


def _warns(node):
    return [text for level, text in node.logs if level == EventLog.LEVEL_WARN]


def test_engage_goes_out_and_is_repeated_until_released(node):
    sent = node._estop_pub.sent
    _estop(node, True)
    assert len(sent) == 1 and sent[0].engage
    first = sent[0].seq
    # Never below the wall clock in seconds: a restarted node starts above
    # what the one before it sent.
    assert first >= int(time.time()) - 1

    node._repeat_estop()
    node._repeat_estop()
    assert [m.engage for m in sent] == [True, True, True]
    assert {m.seq for m in sent} == {first}, "a repetition is the same order"

    # Engaging again while it holds is the same order too.
    _estop(node, True)
    assert sent[-1].seq == first

    _estop(node, False)
    assert not sent[-1].engage
    assert sent[-1].seq > first, "a release must not be taken for an old order"

    count = len(sent)
    node._repeat_estop()
    assert len(sent) == count, "a release is not repeated"


def test_a_release_goes_out_with_no_stop_held_here(node):
    # A stop left in the firmware by an earlier run of this node goes with
    # the next rearm: the release is sent although this run engaged nothing.
    _estop(node, False)
    assert len(node._estop_pub.sent) == 1
    assert not node._estop_pub.sent[0].engage


def test_goals_are_refused_while_the_arm_is_stopped(node):
    _status(node)
    assert node._on_goal(_goal()) == GoalResponse.ACCEPT

    _estop(node, True)
    assert node._on_goal(_goal()) == GoalResponse.REJECT
    assert "trajectory refused: the arm is stopped: rearm first" in _warns(node)

    # Released here, but the firmware still reports the button.
    _estop(node, False)
    _status(node, stop=ExecStatus.STOP_BUTTON, energised=False)
    assert node._on_goal(_goal()) == GoalResponse.REJECT

    _status(node)
    assert node._on_goal(_goal()) == GoalResponse.ACCEPT


def test_a_silent_status_is_not_a_stop(node):
    # The firmware's word counts only while it is fresh: a link gone quiet is
    # reported as silence by the goal, not as a stop nobody can release.
    _status(node, stop=ExecStatus.STOP_BUTTON, energised=False)
    node._status_at -= node._status_timeout + 1.0
    assert node._stop_why(time.monotonic()) is None


def test_the_host_stop_aborts_the_goal_at_once(node):
    _status(node, state=ExecStatus.STATE_PLAYING, trajectory_id=5)
    run = _running(node)
    _estop(node, True)
    # Before the firmware reports anything: the order itself ends the goal.
    assert run.handle.ended == "aborted"
    assert run.done.result().error_string == "the arm is stopped (host stop)"
    assert "trajectory aborted: the arm is stopped (host stop)" in _warns(node)
    assert node._run is None


@pytest.mark.parametrize("stop, why", [
    (ExecStatus.STOP_BUTTON, "physical button"),
    (ExecStatus.STOP_BOTH, "physical button and host stop"),
])
def test_the_arm_reporting_a_stop_aborts_the_goal(node, stop, why):
    _status(node, state=ExecStatus.STATE_PLAYING, trajectory_id=5)
    run = _running(node)
    _status(node, stop=stop, energised=False, state=ExecStatus.STATE_HOLDING,
            error=ExecStatus.ERROR_ESTOP, trajectory_id=5)
    assert run.handle.ended == "aborted"
    assert run.done.result().error_string == f"the arm is stopped ({why})"


def test_the_heartbeat_and_the_log_follow_the_arm(node):
    _status(node)
    assert node.logs == [], "an arm that is fine is not news"
    assert node._hb._status == HeartbeatMsg.STATUS_OK

    _status(node, stop=ExecStatus.STOP_BOTH, energised=False,
            state=ExecStatus.STATE_HOLDING)
    assert node._hb._status == HeartbeatMsg.STATUS_DEGRADED
    assert node._hb._detail == "the arm is stopped (physical button and host stop)"
    assert _warns(node) == ["the arm is stopped (physical button and host stop)",
                            "the arm's drives are de-energised"]

    # Once per change, not per status.
    _status(node, stop=ExecStatus.STOP_BOTH, energised=False,
            state=ExecStatus.STATE_HOLDING)
    assert len(node.logs) == 2

    _status(node, stop=ExecStatus.STOP_BUTTON, energised=False,
            state=ExecStatus.STATE_HOLDING)
    assert node.logs[-1] == (EventLog.LEVEL_WARN, "the arm is stopped (physical button)")

    # Stop gone, drives still off: still degraded, and it says which.
    _status(node, energised=False)
    assert node.logs[-1] == (EventLog.LEVEL_INFO, "the arm's stop is released")
    assert node._hb._detail == "the arm's drives are de-energised"

    _status(node)
    assert node.logs[-1] == (EventLog.LEVEL_INFO, "the arm's drives are energised")
    assert node._hb._status == HeartbeatMsg.STATUS_OK
