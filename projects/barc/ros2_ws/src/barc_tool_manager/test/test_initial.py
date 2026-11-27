"""The sheet's `initial` action: done when the two could have parted.

On connecting (a new session), on fitting, when the simulator gives the arm
back after a tool change -- and only once the port is up, not reloading, the
stop not latched and the tool free.
"""

import threading

from barc_interfaces.msg import LinkState

from barc_tool_manager.tool_manager_node import ToolManager

SPEC = {"outputs": {"jaw": {"signal": "servo", "range": [0, 29]}},
        "actions": {"open": {"set": {"jaw": 29}}, "close": {"set": {"jaw": 0}},
                    "toggle": ["close", "open"], "initial": "open"}}


def manager(spec=SPEC):
    """A ToolManager with only what _try_initial reads; _command recorded."""
    tm = ToolManager.__new__(ToolManager)
    tm._lock = threading.RLock()
    tm._fitted, tm._spec = "g", spec
    tm._initial_due = False
    tm._connected = tm._reloading = tm._estop = tm._busy = False
    tm._session = None
    tm._port_heard = True
    tm._sim = True
    tm._ext = None
    tm.ran = []
    tm.logged = []
    tm._log = lambda level, text: tm.logged.append(text)

    def command(req, res):
        tm.ran.append(req.action)
        res.success, res.action = True, req.action
        return res
    tm._command = command
    tm._on_link_port = lambda msg: None
    return tm


def link(phase=LinkState.PHASE_CONNECTED, session=1, reloading=False):
    m = LinkState()
    m.port, m.phase, m.session, m.reloading = LinkState.SIM, phase, session, reloading
    return m


def test_on_connecting_once_per_session():
    tm = manager()
    tm._on_link(link(LinkState.PHASE_CONNECTING, 0))
    assert tm.ran == []
    tm._on_link(link(session=1))
    assert tm.ran == ["open"]
    tm._on_link(link(session=1))              # the same session: not again
    assert tm.ran == ["open"]
    tm._on_link(link(LinkState.PHASE_LINK_LOST, 1))
    tm._on_link(link(session=2))              # connected again
    assert tm.ran == ["open", "open"]
    assert any("initial action" in t for t in tm.logged)


def test_after_the_simulator_gives_the_arm_back():
    tm = manager()
    tm._on_link(link(session=1))
    tm._on_link(link(session=1, reloading=True))
    assert tm.ran == ["open"]                 # not while reloading
    tm._on_link(link(session=1, reloading=False))
    assert tm.ran == ["open", "open"]


def test_it_waits_for_the_stop_and_for_a_busy_tool():
    tm = manager()
    tm._estop = True
    tm._on_link(link(session=1))
    assert tm.ran == []
    tm._estop = False
    tm._busy = True
    tm._try_initial()
    assert tm.ran == []
    tm._busy = False
    tm._try_initial()                         # _tick, _on_state and _fit call it
    assert tm.ran == ["open"]


def test_a_sheet_without_it_does_nothing():
    spec = {"actions": {k: v for k, v in SPEC["actions"].items() if k != "initial"}}
    tm = manager(spec)
    tm._on_link(link(session=1))
    assert tm.ran == []
