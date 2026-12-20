# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The sheet's `initial` action: done when the two could have parted.

On ENABLING the arm (SystemState.drives_enabled rising: the power-on
protocol), on fitting, when the simulator gives the arm back after a tool
change -- and only with the arm enabled, the port up and not reloading, the
stop not latched and the tool free.
"""

import threading

from barc_interfaces.msg import LinkState, SystemState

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
    tm._connected = tm._reloading = tm._estop = tm._busy = tm._enabled = False
    tm._stop_count = 0
    tm._mode = None
    tm._port_heard = True
    tm._sim = True
    tm._indices = None                        # no ports: the firmware driver sends nothing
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
    tm._publish_state = lambda: None          # the stop's own reaction publishes
    return tm


def link(phase=LinkState.PHASE_CONNECTED, reloading=False):
    m = LinkState()
    m.port, m.phase, m.session, m.reloading = LinkState.SIM, phase, 1, reloading
    return m


def state(enabled, latched=False):
    m = SystemState()
    m.drives_enabled, m.estop_latched = enabled, latched
    m.mode = SystemState.MODE_IDLE if enabled else SystemState.MODE_DISABLED
    return m


def test_connecting_does_nothing_enabling_does():
    tm = manager()
    tm._on_link(link())
    tm._on_state(state(False))
    assert tm.ran == []                       # connected, DISABLED: nothing yet
    tm._on_state(state(True))
    assert tm.ran == ["open"]
    tm._on_state(state(True))                 # still enabled: not again
    assert tm.ran == ["open"]
    tm._on_state(state(False))
    tm._on_state(state(True))                 # enabled again
    assert tm.ran == ["open", "open"]
    assert any("initial action" in t for t in tm.logged)


def test_after_the_simulator_gives_the_arm_back():
    tm = manager()
    tm._on_link(link())
    tm._on_state(state(True))
    tm._on_link(link(reloading=True))
    assert tm.ran == ["open"]                 # not while reloading
    tm._on_link(link(reloading=False))
    assert tm.ran == ["open", "open"]


def test_a_tool_fitted_while_disabled_waits_for_enable():
    tm = manager()
    tm._on_link(link())
    tm._on_state(state(False))
    tm._initial_due = True                    # as _fit leaves it
    tm._try_initial()
    assert tm.ran == []
    tm._on_state(state(True))
    assert tm.ran == ["open"]


def test_it_waits_for_the_stop_and_for_a_busy_tool():
    tm = manager()
    tm._on_link(link())
    tm._on_state(state(True, latched=True))
    assert tm.ran == []
    tm._busy = True
    tm._on_state(state(True))
    assert tm.ran == []
    tm._busy = False
    tm._try_initial()                         # _tick, _on_state and _fit call it
    assert tm.ran == ["open"]


def test_a_sheet_without_it_does_nothing():
    spec = {"actions": {k: v for k, v in SPEC["actions"].items() if k != "initial"}}
    tm = manager(spec)
    tm._on_link(link())
    tm._on_state(state(True))
    assert tm.ran == []



def test_the_stop_stops_the_tool_and_does_not_lock_it():
    # The on_estop once, on the rising edge; a command afterwards is obeyed.
    tm = manager()
    stops = []
    tm._apply_estop = lambda: stops.append(1)
    tm._send_config = lambda: None
    tm._on_state(state(True, latched=True))
    tm._on_state(state(True, latched=True))
    assert stops == [1] and tm._estop                         # once, not again
    real = ToolManager._command.__get__(tm)
    tm._outputs = lambda: SPEC["outputs"]
    tm._is_external = lambda: False
    tm._run = lambda name, act, steps=None: (True, f"'{name}' done")
    from barc_interfaces.srv import ToolCommand
    req = ToolCommand.Request()
    req.action, req.wait_for_completion = "open", True
    res = real(req, ToolCommand.Response())
    assert res.success and res.action == "open"


def test_an_action_running_when_the_stop_latches_ends_there():
    tm = manager()
    tm._stop_count = 0
    tm._outputs = lambda: SPEC["outputs"]
    tm._clamp = lambda ch, v: v
    tm._move_time = lambda targets: 0.0
    tm._sleep = lambda seconds: None
    tm._settle_gz = lambda: None
    tm._busy = True
    sent = []

    def set_outputs(targets, send=True):
        sent.append(dict(targets))
        tm._stop_count += 1                   # the stop latches during the first step
    tm._set_outputs = set_outputs
    act = {"set": [{"jaw": 10}, {"jaw": 29}]}
    ok, msg = ToolManager._run(tm, "open", act, [{"jaw": 10}, {"jaw": 29}])
    assert not ok and "the stop latched" in msg
    assert sent == [{"jaw": 10}] and not tm._busy
