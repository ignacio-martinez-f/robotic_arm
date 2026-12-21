# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Who has the arm, whether it may move, and saying what it is doing.

_claim() and _release() settle under one lock which single request runs;
_permitted() reads the authority from /system_state; _publish_activity()
sends /execution_state and the heartbeat, and is also the 1 Hz clock that
gives up a wait on a server that has gone (server_waits.py).

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _activity_lock _exec_pub _hb _last_end _model _model_detail _model_tcp
       _state
WRITES _activity _activity_detail
CALLS  _watch_wait
"""

from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import SystemState


class ActivityMixin:
    """Who has the arm, whether it may move, and saying what it is doing."""

    # ---- Who has the arm ----

    def _claim(self, activity: int, detail: str = "") -> bool:
        """Take the arm for this activity. False if something else has it.

        Claiming and checking happen under one lock, which is the point: two
        goals arriving in the same instant would both read allow_goal as true
        from /system_state and both start planning. Only the node that executes
        can settle that, and only atomically.
        """
        with self._activity_lock:
            if self._activity not in (ExecutionState.ACTIVITY_NONE, activity):
                return False
            changed = (self._activity != activity or self._activity_detail != detail)
            self._activity = activity
            self._activity_detail = detail
        if changed:
            self._publish_activity()
        return True

    def _release(self):
        """Hand the arm back. mode_manager returns the system to its base state."""
        with self._activity_lock:
            if self._activity == ExecutionState.ACTIVITY_NONE:
                return
            self._activity = ExecutionState.ACTIVITY_NONE
            self._activity_detail = ""
        self._publish_activity()

    def _permitted(self, what: str):
        """Return None if allowed, else why not. Absence of state is a refusal:
        without mode_manager there is no authority, and no authority means no
        motion rather than free motion."""
        st = self._state
        if st is None:
            return "no system state yet: is mode_manager running?"
        if getattr(st, f"allow_{what}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.estop_latched:
            return "estop latched"
        return f"{what} not allowed in the current mode"

    def _publish_activity(self):
        """Say what the arm is doing. Also on a timer, so that mode_manager
        starting late is not left reporting whatever it last heard."""
        # The heartbeat is also the clock of the server waits: if the goal in
        # progress is waiting on a dead server, it is given up here and its
        # coroutine ends as ENDED_FAILED and releases the arm.
        self._watch_wait()
        if self._state is None:
            self._hb.degraded("no /system_state: nobody is authorising")
        elif self._activity != ExecutionState.ACTIVITY_NONE:
            self._hb.busy(self._activity_detail or "moving")
        else:
            self._hb.ok()

        msg = ExecutionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.activity = self._activity
        msg.detail = self._activity_detail
        msg.last_end = self._last_end
        msg.model = self._model
        msg.model_detail = self._model_detail
        msg.model_tcp = list(self._model_tcp)
        self._exec_pub.publish(msg)
