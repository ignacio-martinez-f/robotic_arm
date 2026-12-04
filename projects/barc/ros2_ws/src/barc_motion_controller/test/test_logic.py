"""The routine's logic while it runs (logic.py), against a fake signal manager."""

import pytest

from barc_interfaces.msg import RoutineStep, SignalDecl, VariableDecl
from barc_routine_logic.expr import UNKNOWN

from barc_motion_controller.logic import Logic, LogicError

R = RoutineStep
NUM, BOOL, POSE = (SignalDecl.VALUE_NUMBER, SignalDecl.VALUE_BOOLEAN, SignalDecl.VALUE_POSE)


class FakeSignals:
    def __init__(self):
        self.values = {}
        self.sent = []

    def value(self, name):
        return self.values.get(name, UNKNOWN)

    def publish(self, name, value):
        self.sent.append((name, value))


def logic_step(op, **kw):
    s = RoutineStep(kind=R.KIND_LOGIC, op=op)
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def signal(name, direction, vt):
    return SignalDecl(name=name, direction=direction, value_type=vt,
                      topic=f"/t/{name}", type="std_msgs/msg/Bool", field="data")


STEPS = [
    logic_step(R.OP_SET, names=["count"], exprs=["count + 1"], label="set count"),
    logic_step(R.OP_WAIT_UNTIL, condition="deadman and count > 0"),
    logic_step(R.OP_PUBLISH, names=["fan"], exprs=["count / 2"]),
    logic_step(R.OP_READ_POSE, names=["here"]),
    logic_step(R.OP_PUBLISH, names=["fan"], exprs=["1 / (count - count)"]),
]
SIGNALS = [signal("deadman", SignalDecl.DIR_SUB, BOOL), signal("fan", SignalDecl.DIR_PUB, NUM)]
VARIABLES = [VariableDecl(name="count", type=NUM, initial="0.0"),
             VariableDecl(name="here", type=POSE, initial="")]


def make(tcp=None):
    sig = FakeSignals()
    pose = {"now": tcp}
    lg = Logic(STEPS, SIGNALS, VARIABLES, sig, lambda: pose["now"], clock=lambda: 10.0)
    return lg, sig, pose


def test_steps_run_on_their_variables_and_signals():
    lg, sig, pose = make()
    assert lg.problems == []
    lg.reset()
    lg.do_set(0)
    assert lg.vars["count"] == 1.0
    assert lg.condition(1) == (False, {"deadman"})       # unknown: false, and said
    sig.values["deadman"] = True
    assert lg.condition(1) == (True, set())
    lg.do_publish(2)
    assert sig.sent == [("fan", 0.5)]


def test_read_pose_needs_the_arm():
    lg, sig, pose = make()
    lg.reset()
    with pytest.raises(LogicError, match="cannot be read"):
        lg.do_read_pose(3)
    pose["now"] = {"x": 0.3, "z": 0.1}
    lg.do_read_pose(3)
    assert lg.vars["here"]["z"] == 0.1


def test_each_lap_starts_afresh():
    lg, sig, pose = make({"x": 1.0})
    lg.reset()
    lg.do_set(0)
    lg.do_read_pose(3)
    lg.reset()
    assert lg.vars == {"count": 0.0, "here": None}
    assert lg.lookup("here") is UNKNOWN


def test_a_value_that_cannot_be_computed_fails_the_step():
    lg, sig, pose = make()
    lg.reset()
    with pytest.raises(LogicError, match="division by zero"):
        lg.do_publish(4)


def test_texts_are_checked_again_at_start():
    bad = [logic_step(R.OP_WAIT_UNTIL, condition="count + 1", label="w"),
           logic_step(R.OP_SET, names=["nobody"], exprs=["1"], label="s"),
           logic_step(R.OP_NONE, label="x")]
    lg = Logic(bad, SIGNALS, VARIABLES, FakeSignals(), lambda: None)
    text = "\n".join(lg.problems)
    assert "'w'" in text and "a boolean is needed" in text
    assert "'s'" in text and "not declared" in text
    assert "'x': this step cannot run" in text


def test_time_counts_from_the_start():
    now = [5.0]
    lg = Logic([], [], [], FakeSignals(), lambda: None, clock=lambda: now[0])
    lg.start_clock()
    now[0] = 7.5
    assert lg.lookup("time()") == 2.5
