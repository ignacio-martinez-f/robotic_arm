# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The routine's logic while it runs (logic.py), against a fake signal manager."""

import pytest

from barc_interfaces.msg import RoutineStep, SignalDecl, VariableDecl, WatchDecl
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


# -- stage 2: loops, subroutines, computed numbers ----------------------------
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def var(name, vt, initial, scope="", param=False):
    return VariableDecl(name=name, type=vt, initial=initial, scope=scope, param=param)


def test_a_loop_counts_its_passes_and_ends_at_max_passes():
    steps = [logic_step(R.OP_LOOP, condition="n < 5", exprs=["3.0"], jump_to=3),
             logic_step(R.OP_SET, names=["n"], exprs=["n + 1"]),
             logic_step(R.OP_JUMP, jump_to=0)]
    clock = Clock()
    lg = Logic(steps, [], [var("n", NUM, "0.0")], FakeSignals(), lambda: None, clock=clock)
    assert lg.problems == []
    lg.reset()
    assert lg.loop(0, False, 0) == ("in", 0.0)
    lg.do_set(1)
    # A pass that neither moved nor waited: the 10 ms floor.
    what, sleep = lg.loop(0, True, 0)
    assert what == "in" and abs(sleep - 0.010) < 1e-9
    clock.t = 1.0
    lg.do_set(1)
    assert lg.loop(0, True, 1) == ("in", 0.0)          # it moved: no floor
    lg.do_set(1)
    assert lg.loop(0, True, 2) == ("max", 3)           # ends as a break would
    assert lg.vars["n"] == 3.0
    # Falling into it again starts the count afresh.
    assert lg.loop(0, False, 2)[0] == "in"
    lg.vars["n"] = 9.0
    assert lg.loop(0, True, 3) == ("out", 0)


def test_call_and_return_with_scopes():
    steps = [
        logic_step(R.OP_CALL, names=["x"], exprs=["base + 1"], text="z", jump_to=2),
        logic_step(R.OP_JUMP, jump_to=5),
        logic_step(R.OP_SET, names=["k", "total"], exprs=["x * 2", "total + 1"],
                   scope="twice"),
        logic_step(R.OP_RETURN, exprs=["k + y"], scope="twice"),
        logic_step(R.OP_RETURN, scope="twice"),
    ]
    variables = [var("base", NUM, "1.0"), var("z", NUM, "0.0"), var("total", NUM, "0.0"),
                 var("x", NUM, "0.0", "twice", True), var("y", NUM, "10.0", "twice", True),
                 var("k", NUM, "0.0", "twice")]
    lg = Logic(steps, [], variables, FakeSignals(), lambda: None)
    assert lg.problems == []
    lg.reset()
    assert lg.do_call(0) == 2 and lg.depth == 1
    lg.do_set(2)                       # k is the call's own; total the routine's
    assert lg.lookup("k") == 4.0 and lg.lookup("x") == 2.0 and lg.lookup("y") == 10.0
    assert lg.do_return(3) == 1 and lg.depth == 0
    assert lg.vars["z"] == 14.0 and lg.vars["total"] == 1.0
    assert "k" not in lg.vars and lg.lookup("k") is UNKNOWN
    # Falling off the end with a result to fill is a failure.
    lg.do_call(0)
    with pytest.raises(LogicError, match="ended without 'return <value>'"):
        lg.do_return(4)


def test_computed_numbers():
    steps = [
        RoutineStep(kind=R.KIND_MOVE, names=["position.x", "at"], exprs=["x0 + 0.1", "hit"]),
        logic_step(R.OP_WAIT, exprs=["x0 * 10"]),
        logic_step(R.OP_WAIT_UNTIL, condition="true", has_timeout=True, exprs=["x0 - 1"]),
        logic_step(R.OP_MOVE_BY, names=["z", "velocity_scaling"], exprs=["x0", "2.0"],
                   text="base"),
    ]
    lg = Logic(steps, [], [var("x0", NUM, "0.25"), var("hit", POSE, "")], FakeSignals(),
               lambda: None)
    assert lg.problems == []
    lg.reset()
    with pytest.raises(LogicError, match="hit unknown"):
        lg.point(0)
    lg.vars["hit"] = {"x": 0.3, "y": 0.0, "z": 0.2, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
    vals = lg.point(0)
    assert abs(vals["position.x"] - 0.35) < 1e-12 and vals["at"]["x"] == 0.3
    assert lg.seconds(1, "wait") == 2.5
    with pytest.raises(LogicError, match="'timeout' came out -0.75 s"):
        lg.seconds(2, "timeout")
    with pytest.raises(LogicError, match="'velocity_scaling' came out 2"):
        lg.move_by(3)


def test_a_scoped_step_needs_its_subroutine():
    steps = [logic_step(R.OP_SET, names=["k"], exprs=["1"], scope="ghost")]
    lg = Logic(steps, [], [], FakeSignals(), lambda: None)
    assert "its subroutine 'ghost' is not declared" in lg.problems[0]


# -- stage 3: watches, guarded moves, captures --------------------------------
def test_watches_guards_and_captures():
    steps = [
        RoutineStep(kind=R.KIND_MOVE, stop_when="probe", capture="hit"),
        logic_step(R.OP_PUBLISH, names=["fan"], exprs=["1.0"]),
        logic_step(R.OP_RETURN),
    ]
    sigs = [signal("probe", SignalDecl.DIR_SUB, BOOL), signal("deadman", SignalDecl.DIR_SUB, BOOL),
            signal("fan", SignalDecl.DIR_PUB, NUM)]
    watches = [WatchDecl(when="not deadman", action=WatchDecl.ACTION_PAUSE,
                         resume_when="deadman"),
               WatchDecl(when="probe and hit.hit", action=WatchDecl.ACTION_STEPS, entry=1)]
    fake = FakeSignals()
    lg = Logic(steps, sigs, [var("hit", POSE, "")], fake, lambda: None, watches=watches)
    assert lg.problems == []
    lg.reset()
    assert lg.watch_count == 2
    # Unknown: the dead-man is lost, so `not deadman` holds; nothing to resume.
    assert lg.watch_when(0) and not lg.watch_resume(0)
    assert not lg.guard(0) and not lg.watch_when(1)
    fake.values = {"probe": True, "deadman": True}
    assert lg.guard(0) and lg.watch_resume(0) and not lg.watch_when(0)
    assert not lg.watch_when(1)                    # hit unknown: false where it is
    lg.set_pose("hit", {"x": 0.1, "hit": True})
    assert lg.watch_when(1)
    # A watch's steps run as a call back to where the routine was cut.
    lg.enter_watch(7)
    assert lg.depth == 1
    assert lg.do_return(2) == 7 and lg.left_watch and lg.depth == 0


def test_a_bad_watch_refuses_the_routine():
    watches = [WatchDecl(when="nobody", action=WatchDecl.ACTION_STOP)]
    lg = Logic([], [], [], FakeSignals(), lambda: None, watches=watches)
    assert "watch 0" in lg.problems[0]


def test_an_abort_after_our_own_hold_is_a_preemption():
    """A dead-man let go and pressed again within milliseconds: the hold of
    the pause may end the trajectory after the resume, or the one sent on
    the resume. Either is ours, not a controller fault."""
    from barc_motion_controller.motion_controller_node import HOLD_LOOKBACK, hold_preempted
    assert not hold_preempted(None, 10.0)                       # never held
    assert hold_preempted(10.5, 10.0)                           # held while it ran
    assert hold_preempted(10.0 - HOLD_LOOKBACK / 2, 10.0)       # a late hold from before
    assert not hold_preempted(10.0 - HOLD_LOOKBACK - 0.1, 10.0)  # an old hold: a real abort


def test_the_values_message():
    """/routine_values: signals as declared, then the variables."""
    from barc_interfaces.msg import RoutineValue
    from barc_motion_controller.motion_controller_node import routine_values
    from barc_routine_logic.expr import UNKNOWN
    msg = routine_values("cell", [("deadman", False, True), ("lamp", True, UNKNOWN)],
                         {"laps": 2, "note": "ok"})
    assert msg.routine == "cell"
    got = [(v.kind, v.name, v.text, v.known) for v in msg.values]
    assert got == [(RoutineValue.KIND_IN, "deadman", "true", True),
                   (RoutineValue.KIND_OUT, "lamp", "", False),
                   (RoutineValue.KIND_VARIABLE, "laps", "2", True),
                   (RoutineValue.KIND_VARIABLE, "note", '"ok"', True)]
