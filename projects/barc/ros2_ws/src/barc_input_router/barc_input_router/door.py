# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The door itself: `~/ui_action`, dispatch by name and the service call.

Receives a request, finds the `_act_<name>` method, refuses a motion
the mode or the link rules out, and makes the fire-and-report service
calls that every action uses.

READS
  self._cli, self._link, self._state.
WRITES
  (none)
CALLS
  self._log (the node).
"""

from barc_interfaces.msg import EventLog, LinkState, SystemState


# The clients whose server writes its own refusals to /ui/event_log.
# link_manager logs every refusal of connect, disconnect and rescan itself,
# because it also refuses what nobody asked through this door (initial_port at
# birth); logging them here as well would make every refusal two lines. The
# answer still goes back to whoever asked, and a call that got no answer at all
# is still logged here: that one the server cannot write.
# tool_manager does the same for the tool: it logs the outcome of every
# action it runs and every request it refuses.
SELF_LOGGING_CLIENTS = frozenset({"link_set_port", "link_disconnect",
                                  "link_rescan", "link_reset_world", "tool", "set_tool",
                                  "tool_edit", "zero_joint", "control_mode"})

# Why a motion is refused while its allow_* flag is down, by mode. Only the
# words: which modes refuse is mode_manager's, read from the flags, and a mode
# missing here still refuses, with the generic sentence.
REFUSED_IN_MODE = {
    SystemState.MODE_ESTOP: "the stop is latched: rearm first",
    SystemState.MODE_ARRIVED: "the arm has just arrived: wait until it is IDLE again",
    SystemState.MODE_UNREACHABLE: ("the last goal could not be reached: wait until "
                                   "it is IDLE again"),
    SystemState.MODE_JOG: "the arm is busy jogging",
    SystemState.MODE_MOVE: "the arm is busy with a goal",
    SystemState.MODE_AUTO: "the arm is busy with a routine",
    SystemState.MODE_NO_PORT: "no port is open: choose one and open it first",
    SystemState.MODE_DISCONNECTED: "the arm is not connected",
    SystemState.MODE_TOOL_CHANGE: ("the tool is being changed: wait until the "
                                   "planner has the new one"),
    SystemState.MODE_DISABLED: "the arm is disabled: enable it first",
}

# Why a motion is refused when the port is chosen and the arm is not there, by
# phase of /link_state. The way out differs, so the sentence does too.
REFUSED_IN_PHASE = {
    LinkState.PHASE_CONNECTING: "the arm is not connected yet: wait for CONNECTED",
    LinkState.PHASE_LINK_LOST: ("the link to the arm is lost: wait for it to come "
                                "back, or close the port"),
    LinkState.PHASE_FAILED: ("the connection gave up: close the port and open "
                             "it again"),
}


class DoorMixin:
    """The door: ~/ui_action, dispatch by name, refusals and the service call."""

    # ---- The door ----
    def _srv_action(self, req, res):
        """Run an action for whoever called ~/ui_action.

        `success` means the request passed every check this node can make on
        its own -- the mode allows it, there is a port and an arm behind it
        (_motion_refused) -- and was DISPATCHED, not that it worked. The
        calls behind it are not awaited -- see _call -- so this cannot promise
        an outcome without blocking, and blocking here would put the GUI on the
        same thread that has to keep up with the pad. What actually happened
        arrives on /ui/event_log and /system_state, which is where the GUI is
        watching anyway.

        A refusal given here goes back in `message` to whoever asked, and it is
        the caller that writes it in the operator's log (barc_gui in its pane,
        gamepad_driver on /ui/event_log). Writing it here as well would put
        every refusal on the screen twice.
        """
        ok, why = self._run(req.action, "gui", req.argument)
        res.success = ok
        res.message = why or "requested"
        return res

    def _run(self, action: str, source: str, argument: str = ""):
        """Run one named action. Returns (ok, message).

        Dispatch is by method name so that adding an action is adding a method:
        the vocabulary and the code cannot drift apart, and an unknown action
        fails by name instead of doing nothing at all.
        """
        fn = getattr(self, f"_act_{action}", None)
        if fn is None:
            return False, f"unknown action '{action}'"
        return fn(source, argument)

    def _motion_refused(self, kind: str):
        """Why a motion of this kind cannot start now, or None if it can.

        `kind` is "jog", "goal" or "routine", the three allow_* flags of
        /system_state. Only what this node already holds is looked at, so the
        answer costs nothing and waits for nobody:

          port    no /link_state yet, or no port chosen: nothing to move.
          link    a port chosen and the arm not answering through it.
          flag    the allow_* flag mode_manager publishes for this kind. It is
                  the whole policy; the mode only picks the words.

        The port and the link are looked at before the flag, although the flag
        already says no without them, for the sake of the reason: "the arm is
        not connected" is what to act on, not the mode that follows from it.
        And /link_state can arrive before the /system_state derived from it,
        so an order sent in that instant is refused rather than let through
        on a flag that is about to fall.
        """
        st = self._state
        if st is None:
            return "no system state yet"
        link = self._link
        if link is None or link.port == LinkState.PORT_NONE:
            return REFUSED_IN_MODE[SystemState.MODE_NO_PORT]
        if link.phase != LinkState.PHASE_CONNECTED:
            return REFUSED_IN_PHASE.get(link.phase,
                                        REFUSED_IN_MODE[SystemState.MODE_DISCONNECTED])
        if getattr(st, f"allow_{kind}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.mode == SystemState.MODE_TEACH and kind == "routine":
            return "routines do not run in TEACH: leave TEACH first"
        if st.drives_enabled and not st.homed and st.mode != SystemState.MODE_MOVE:
            return "HOME first: the soft limits hold only after it"
        return REFUSED_IN_MODE.get(st.mode, "moving is not allowed right now")

    def _call(self, name, request):
        """Fire a service call without blocking, and report what came back.

        Not awaited: a peripheral can ask at pad rate, and blocking the door on
        a round trip would stall the next request behind it. But not awaited is
        not the same as not read -- the refusal arrives on a callback and goes
        to the event log, so a button that did nothing says why. Without that a
        refused action is indistinguishable from a dead one.
        """
        cli = self._cli[name]
        if not cli.service_is_ready():
            return False, f"{name} is not answering"

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, f"{name}: no answer")
                return
            if (not getattr(res, "success", True)
                    and name not in SELF_LOGGING_CLIENTS):
                reason = getattr(res, "message", "")
                self._log(EventLog.LEVEL_WARN,
                          f"{name} refused: {reason}" if reason else f"{name}: refused")

        cli.call_async(request).add_done_callback(done)
        return True, ""
