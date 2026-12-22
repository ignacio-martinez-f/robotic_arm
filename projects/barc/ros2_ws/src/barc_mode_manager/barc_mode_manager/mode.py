# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The reported mode, the hold after a goal, what may be started, and the base
state an operator asks for.

READS   _base _enabled _activity _alarm_cause _last_end _hold_until _by_hand
        _homed _activity_detail _unreachable_hold _arrival_hold _log
WRITES  _activity _activity_detail _last_end _hold_until _base _status
CALLS   _no_port (LinkMixin) _disconnected (LinkMixin)
        _estop_latched (EstopMixin) _tool_changing (ToolChangeMixin)
        _blocking (AlarmsMixin) _link_blocks_motion (LinkMixin)
        _on_model (ToolChangeMixin) _publish_state (SystemStateMixin)
        _transition_explained (SystemStateMixin) _enter_estop (EstopMixin)
"""

import time
from dataclasses import dataclass

from barc_interfaces.msg import ExecutionState, SystemState, EventLog

from .names import ALARM_NAMES, MODE_NAMES


# What each activity motion_controller reports means as a state. This mapping is
# the whole of the inversion: the arm does the work, and the state follows.
ACTIVITY_MODE = {
    ExecutionState.ACTIVITY_JOG:   SystemState.MODE_JOG,
    ExecutionState.ACTIVITY_GOAL:  SystemState.MODE_MOVE,
    ExecutionState.ACTIVITY_ROUTINE: SystemState.MODE_AUTO,
}

# The only two states an operator may ASK for.
#
# JOG, MOVE and AUTO are absent on purpose: they are consequences of work being
# done, and asking for one would grant a permission that nothing is using. The
# refusal says how to enter them (HOW_TO_ENTER), so a caller that asks for a
# state learns to ask for the work instead of failing silently. ESTOP and ALARM
# have their own entry points.
REQUESTABLE = (SystemState.MODE_IDLE, SystemState.MODE_TEACH)

HOW_TO_ENTER = {
    SystemState.MODE_JOG:   "send a jog step on /jog_step",
    SystemState.MODE_MOVE:  "send a goal to move_to_position",
    SystemState.MODE_AUTO:  "send a routine to execute_routine",
    SystemState.MODE_ESTOP: "call ~/estop",
    SystemState.MODE_ALARM: "raised by whoever detects the fault",
    SystemState.MODE_NO_PORT: "choose a port: connect through ui_action",
    SystemState.MODE_DISCONNECTED: "entered on its own: the chosen port does not answer",
    SystemState.MODE_TOOL_CHANGE: "change the tool: fit another one from the Tool tab",
    SystemState.MODE_DISABLED: "call ~/disable, or connect: every connection starts there",
}


@dataclass
class Permissions:
    """What may be STARTED right now."""
    jog: bool
    goal: bool
    routine: bool


class ModeMixin:
    """The mode the system reports, what it permits, and the base state asked for."""

    # ---- The reported mode ----
    def _mode(self):
        """The state to report, in order of precedence.

        NO_PORT or DISCONNECTED > ALARM > ESTOP > TOOL_CHANGE > DISABLED >
        activity > hold > base.

        A fault outranks the activity: the arm may well still be decelerating
        from a routine when the estop lands, and reporting AUTO because the
        activity has not cleared yet would tell an operator the exact opposite
        of the truth.
        """
        # Without a link nothing is known about the arm: showing ESTOP or
        # ALARM would claim something nobody can see. The latch and the alarm
        # stay underneath and come back on reconnecting; meanwhile
        # status_message says so, and the alarm box reads alarm_cause apart
        # from the mode. A requested Close does drop the arm's and the port
        # stack's alarms, and keeps the stop and the system's
        # (_drop_session_alarm). On LINK_LOST nothing is touched.
        if self._no_port():
            return SystemState.MODE_NO_PORT
        if self._disconnected():
            return SystemState.MODE_DISCONNECTED
        # A NOTICE is shown, not entered. Reporting MODE_ALARM for something
        # that blocks nothing would make the header lie, and teach an operator
        # that the alarm state means nothing in particular.
        if self._alarm_cause != SystemState.ALARM_NONE and self._blocking():
            return SystemState.MODE_ALARM
        if self._estop_latched():
            return SystemState.MODE_ESTOP
        # Before the activity: nothing starts while it holds, and a motion
        # caught by a change of tool is still a motion planned for the old one.
        if self._tool_changing():
            return SystemState.MODE_TOOL_CHANGE
        # The drives off: after the fault, the stop and the tool change, which
        # say more about what to do, and before anything the arm could be
        # doing, which with its drives off it is not.
        if not self._enabled:
            return SystemState.MODE_DISABLED
        if self._activity != ExecutionState.ACTIVITY_NONE:
            return ACTIVITY_MODE.get(self._activity, self._base)
        # Just arrived: a short while in which the arm is still but accepts
        # nothing yet. AFTER the activity and BEFORE the base state, because
        # it is only reached with the motion already over.
        if self._holding():
            # THE SAME HOLD, TWO SIGNS: a destination out of reach must not
            # light the same sign as one reached, because the still arm looks
            # the same in both cases.
            #
            # UNREACHABLE is a NOTICE, not an alarm. The arm is fine and
            # nothing is blocked beyond the hold itself -- alarm_cause stays
            # ALARM_NONE. The colour only says the request could not be met.
            if self._last_end == ExecutionState.ENDED_UNREACHABLE:
                return SystemState.MODE_UNREACHABLE
            return SystemState.MODE_ARRIVED
        return self._base

    def _now(self):
        """Monotonic seconds. time.monotonic and not the ROS clock: this
        measures how long a sign stays on screen, not how much simulated time
        went by, and under `use_sim_time` the two are not the same."""
        return time.monotonic()

    def _holding(self):
        """Whether the "just arrived" hold is still running."""
        return self._now() < self._hold_until

    # ---- What may be started ----
    def _permissions(self):
        """Which KINDS of motion are authorised, not whether one may start now.

        The distinction matters. motion_controller rereads its flag WHILE it
        runs -- between the segments of a routine, before every jog increment --
        so the flag for whatever holds the arm has to stay true. Turning it off
        because the arm is busy would make a running routine withdraw its own
        authority at the first segment boundary and abort itself.

        The other two go false, so the flags still say what is on offer. Two
        requests of the same kind arriving together are settled by the claim in
        motion_controller, which is the only place that can: mutual exclusion
        needs an instant, and a topic is always a message behind.
        """
        # Without a port nothing is authorised, and it has to be said HERE and
        # not left to /link_ok: with no watchdog running (or with
        # require_link_for_motion off) link_ok reads true, and a jog asked for
        # in NO_PORT would go through the gate as authorised.
        if self._no_port() or self._disconnected():
            return Permissions(False, False, False)

        if self._link_blocks_motion() is not None or self._estop_latched() \
                or self._blocking():
            return Permissions(False, False, False)

        # The planner has another tool: a plan now would be for the one that
        # came off. Nothing until it has the new one.
        if self._tool_changing():
            return Permissions(False, False, False)

        # The drives off, nothing. On, and the first HOME not done yet, only a
        # goal -- that HOME, unplanned, the only one motion_controller takes
        # then (input_router sends it on enabling) -- and the rest only once
        # the soft limits hold.
        if not self._enabled:
            return Permissions(False, False, False)
        # A driver changed by hand: the arm is not armed for work until the
        # rearm turns them all on again.
        if self._by_hand:
            return Permissions(False, False, False)
        if not self._homed:
            p = self._permissions_enabled()
            return Permissions(jog=False, goal=p.goal, routine=False)
        return self._permissions_enabled()

    def _permissions_enabled(self):
        """_permissions with the drives on: what the activity and the hold allow."""
        # Just arrived, NOTHING is authorised. That is what makes the ARRIVED
        # sign true: while it is read the arm accepts no new order, so nobody
        # chains one motion onto another without having seen the first end.
        #
        # UNREACHABLE does the same for a different reason: there the arm did
        # not move, so there is nothing to protect, but there are repeated
        # clicks to overlap. While the sign is read no other request gets in,
        # which is what stops three goals being chained by three clicks before
        # anyone has seen that the first was no good.
        if self._activity == ExecutionState.ACTIVITY_NONE and self._holding():
            return Permissions(False, False, False)

        if self._activity == ExecutionState.ACTIVITY_JOG:
            return Permissions(jog=True, goal=False, routine=False)
        if self._activity == ExecutionState.ACTIVITY_GOAL:
            return Permissions(jog=False, goal=True, routine=False)
        if self._activity == ExecutionState.ACTIVITY_ROUTINE:
            return Permissions(jog=False, goal=False, routine=True)

        if self._base == SystemState.MODE_TEACH:
            # Jog to position the arm, goals to return to a point already taught.
            # Routines are refused: running one while teaching would move the arm
            # out from under the operator writing the routine.
            return Permissions(jog=True, goal=True, routine=False)

        return Permissions(jog=True, goal=True, routine=True)

    # ---- What the arm is doing: /execution_state ----
    def _on_execution(self, msg: ExecutionState):
        """Follow /execution_state from motion_controller: what the arm is doing.

        Enters or leaves TOOL_CHANGE from the planner's model, records the
        activity, and starts the ARRIVED / UNREACHABLE hold when a goal ends.
        Called on every message.
        """
        changed = self._on_model(msg)
        if msg.activity == self._activity and msg.detail == self._activity_detail:
            if changed:
                self._publish_state()
            return
        # Only when A GOAL ends. A jog ends all the time -- every increment is
        # an activity that starts and ends -- and holding after each one would
        # make the sign flicker and block the next step.
        if (self._activity == ExecutionState.ACTIVITY_GOAL
                and msg.activity == ExecutionState.ACTIVITY_NONE):
            self._last_end = msg.last_end
            # A sign only when the goal arrived or could not be reached. A goal
            # cancelled or failed halfway has already explained itself in the
            # log, and one more sign adds nothing.
            if msg.last_end == ExecutionState.ENDED_UNREACHABLE:
                self._hold_until = self._now() + self._unreachable_hold
            elif msg.last_end in (ExecutionState.ENDED_OK,
                                  ExecutionState.ENDED_NONE):
                self._hold_until = self._now() + self._arrival_hold
        self._activity = msg.activity
        self._activity_detail = msg.detail
        # The status text and the log line come from _publish_state. Only HALF
        # of the mode changes arrive here -- those that start or end an
        # activity -- and the other half, the hold running out, passes through
        # no callback at all.
        self._publish_state()

    # ---- The base state an operator asks for ----
    def _srv_set_mode(self, req, res):
        """~/set_mode: ask for the base state, IDLE or TEACH.

        ESTOP goes to _enter_estop. The states that are only reported are
        refused with how to enter them. Either request is refused with a
        blocking alarm or a latched stop; TEACH also with no port, the drives
        off, no first HOME yet, or a link that blocks motion. Anything but
        IDLE is refused while the arm moves unless `force`.
        """
        requested = req.mode

        # ESTOP still answers here for callers that only know set_mode, but it
        # has its own service and that is the path a stop button should take.
        if requested == SystemState.MODE_ESTOP:
            self._enter_estop("estop requested")
            res.success, res.current_mode, res.message = True, self._mode(), "estop engaged"
            return res

        if requested not in REQUESTABLE:
            res.success, res.current_mode = False, self._mode()
            name = MODE_NAMES.get(requested, str(requested))
            how = HOW_TO_ENTER.get(requested)
            # Say how to get there rather than just refusing: a caller that
            # asks for a state is told which work enters it.
            res.message = (f"{name} is not requested, it is reported: {how}"
                           if how else f"{name} cannot be requested")
            return res

        # Without a port there is no arm to teach, and the link outranks the
        # alarm and the estop in _mode() for the same reason it is asked first
        # here: whatever else is standing, the arm cannot be seen. IDLE stays
        # accepted, it is how things are wound down.
        if requested == SystemState.MODE_TEACH \
                and (self._no_port() or self._disconnected()):
            res.success, res.current_mode = False, self._mode()
            res.message = "no port open"
            return res

        # An alarm outranks an estop: it is a detected fault, not a decision,
        # so it has to be cleared on its own terms before anything else.
        #
        # A NOTICE is not that. It restricts nothing by definition, and asking
        # `!= ALARM_NONE` here would make closing a window refuse the next
        # TEACH -- the operator told to clear an alarm about a peripheral that
        # holds no privilege over the arm. `_blocking()` is the question; ask
        # it everywhere.
        if self._blocking():
            res.success, res.current_mode = False, self._mode()
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "clear it first")
            return res

        if self._estop_latched():
            res.success, res.current_mode = False, self._mode()
            res.message = "estop is latched; call rearm first"
            return res

        # Teaching moves the arm: its drives on and its soft limits holding.
        if requested == SystemState.MODE_TEACH and not (self._enabled and self._homed):
            res.success, res.current_mode = False, self._mode()
            res.message = ("the arm is disabled: enable it first" if not self._enabled
                           else "the first HOME is not done yet")
            return res

        if requested == SystemState.MODE_TEACH:
            blocked = self._link_blocks_motion()
            if blocked:
                res.success, res.current_mode = False, self._mode()
                res.message = blocked
                return res

        # Changing the base state while the arm is moving would move the ground
        # under a running activity: it decides what the arm returns to when the
        # activity ends, and that is not a thing to redefine mid-flight. Going to
        # IDLE is allowed anyway, since that is how an operator winds things down.
        if self._activity != ExecutionState.ACTIVITY_NONE \
                and requested != SystemState.MODE_IDLE and not req.force:
            res.success, res.current_mode = False, self._mode()
            res.message = "motion in progress; stop it first or use force"
            return res

        previous = self._base
        self._base = requested
        self._status = MODE_NAMES[requested]
        self._transition_explained()
        self._publish_state()

        if previous != requested:
            note = " (forced)" if req.force else ""
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[previous]} -> {MODE_NAMES[requested]}{note}")

        res.success, res.current_mode = True, self._mode()
        res.message = MODE_NAMES[requested]
        return res
