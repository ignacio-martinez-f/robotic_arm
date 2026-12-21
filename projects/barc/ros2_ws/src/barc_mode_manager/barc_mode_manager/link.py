# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The port and the link: NO_PORT / DISCONNECTED, /link_ok and its expiry,
/link_state and its sessions, and the banner text.

READS   _link_state _link_ok _activity _tf _require_link _link_reported
        _link_timeout _log _link_at
WRITES  _link_reported _link_at _link_ok _link_state _armed_at_stop _base
        _status
CALLS   _publish_state (SystemStateMixin) _enter_estop (EstopMixin)
        _drives_off_holding (DrivesMixin) _drop_session_alarm (AlarmsMixin)
        _estop_latched (EstopMixin)
"""

import time

from std_msgs.msg import Bool

from barc_interfaces.msg import ExecutionState, SystemState, EventLog, LinkState


# How each port is named in status_message. Only for the text: the modes
# themselves do not depend on which port it is, so nothing else here branches
# on it.
PORT_NAMES = {
    LinkState.SIM: "SIM",
    LinkState.USB: "USB",
    LinkState.WIFI: "WIFI",
}


class LinkMixin:
    """What the port and the link say about the system."""

    # ---- NO_PORT and DISCONNECTED ----
    def _no_port(self):
        """Nobody has chosen a port: MODE_NO_PORT.

        No /link_state received yet, or port NONE. Nothing is missing and
        nothing failed; what is left to do is choose. DISCONNECTING also lands
        here, because link_manager publishes it with port NONE: the decision
        to leave the port is taken.
        """
        return (self._link_state is None
                or self._link_state.port == LinkState.PORT_NONE)

    def _disconnected(self):
        """A port is chosen and does not answer: MODE_DISCONNECTED.

        A port set with a phase other than CONNECTED. It is still coming
        (CONNECTING), it was lost (LINK_LOST) or the attempt gave up (FAILED);
        the way out is to wait, fix the cable, or close the port and try
        another. Mutually exclusive with _no_port() by construction.
        """
        return (not self._no_port()
                and self._link_state.phase != LinkState.PHASE_CONNECTED)

    # ---- Inputs: /link_ok and /link_state ----
    def _on_link_ok(self, msg: Bool):
        """Follow /link_ok from system_watchdog: is the arm reachable.

        Records when the report arrived, for its expiry (_link_blocks_motion).
        A link that drops while the arm is moving latches the stop.
        """
        self._link_reported = True
        self._link_at = time.monotonic()
        if self._link_ok and not msg.data:
            # Losing the arm mid-motion is a fault, not a state change: latch the
            # estop so recovery goes through an explicit rearm and the operator
            # has to look at the arm before it can move again.
            self._link_ok = False
            if self._activity != ExecutionState.ACTIVITY_NONE:
                self._enter_estop("link to the arm lost")
            else:
                self._publish_state()
            return
        self._link_ok = msg.data
        self._publish_state()

    def _on_link_state(self, msg: LinkState):
        """Follow link_manager. This node derives the two modes, it decides
        nothing about the connection: opening, closing and retrying are
        link_manager's. Besides reporting, it does only what losing the arm
        and a new session require.

        One connection is one session: when `session` changes, the tf buffer
        set_zero reads from is emptied. It is the only state this node keeps
        that is derived from time, and it outlives the port: a new port is a
        new clock, and a lookup with Time() would otherwise answer with the
        last transform of the previous session, putting a zero where the arm
        is not. The static transforms survive the clear(): tf2 keeps them in
        a StaticCache whose clearList() does nothing, and that matters,
        because /tf_static is latched and not republished on a timer, so a
        static frame emptied here would not come back until its publisher was
        born again (world -> base_link answers straight after clear();
        end_efector only once /tf refills it). What is a decision -- the stop
        latch, the base mode, the work zeros -- is not touched here: it lives
        in this node, which is not restarted with the port, precisely so that
        it survives. Nor are the system's alarms, whose cause is not the port.

        The one alarm this callback does drop is the arm's or the port
        stack's, and only on a Close the operator asked for: arriving at
        NO_PORT from DISCONNECTING or FAILED. See _drop_session_alarm for
        which ones and why the stop and the system's alarms stay.
        """
        was_connected = not (self._no_port() or self._disconnected())
        old_session = (self._link_state.session
                       if self._link_state is not None else 0)
        old_phase = (self._link_state.phase
                     if self._link_state is not None else None)
        self._link_state = msg
        if msg.session != old_session:
            # A new session: compared on CHANGE, not on increase, because a
            # restarted link_manager counts from 0 again.
            self._tf.clear()
            # Every connection starts DISABLED: the firmware boots with its
            # drives off, and a simulator just opened is told the same. A
            # session re-established with the firmware still running keeps
            # J2, J3 and J5 holding (_drives_off_holding).
            self._drives_off_holding()
            self._armed_at_stop = False
        if (msg.phase == LinkState.PHASE_NO_PORT
                and old_phase in (LinkState.PHASE_DISCONNECTING,
                                  LinkState.PHASE_FAILED)):
            # A requested Close: link_manager only reaches NO_PORT from a
            # phase with a port by way of disconnect. The first /link_state
            # (None -> NO_PORT) is not one: there is no session to close.
            self._drop_session_alarm()
        if was_connected and (self._no_port() or self._disconnected()):
            # A teaching session does not survive losing the arm, as it does
            # not survive a stop: on the way back the base is IDLE, and
            # entering TEACH is a decision again.
            self._base = SystemState.MODE_IDLE
            # Nor does the arming: what comes back is DISABLED. But J2, J3
            # and J5 keep holding (_drives_off_holding): a firmware that lost
            # its host makes a silent stop and cuts nothing.
            self._drives_off_holding()
            self._armed_at_stop = False
        self._publish_state()

    # ---- What the link allows ----
    def _link_blocks_motion(self):
        """Return a reason string if the link forbids motion, else None.

        The report EXPIRES. Without that, a watchdog that died while the link
        was green would leave this node authorising motion for ever on the
        strength of one old message -- and the node that would have noticed the
        watchdog was gone is the watchdog. Silence has to mean no.

        This is also what makes the watchdog safe to lose: the system stops
        authorising work instead of collapsing, and the arm has already stopped
        on its own, because the firmware halts when IT stops hearing ROS. Each
        side fails safe without depending on the other.
        """
        if not self._require_link:
            return None
        if self._link_ok and self._link_reported \
                and time.monotonic() - self._link_at > self._link_timeout:
            self._link_ok = False
            self._status = "no news from the link"
            self._log(EventLog.LEVEL_ERROR,
                      "no news from the link: motion authorisation withdrawn")
        if self._link_ok:
            return None
        if not self._link_reported:
            return ("no link report yet: system_watchdog is not publishing "
                    "/link_ok. Start it, or set require_link_for_motion:=false")
        return "link to the arm is down"

    def _real_arm(self):
        """USB or WiFi: a firmware that answers for itself."""
        return (self._link_state is not None
                and self._link_state.port in (LinkState.USB, LinkState.WIFI))

    # ---- The banner text ----
    def _link_status(self):
        """The second line of the banner in NO_PORT and DISCONNECTED.

        Built from /link_state on every publication, not kept in _status: the
        phase advances without passing through here (link_manager's detail
        names each step of the connection) and a stored text would stay on an
        old step. On reconnecting the mode changes and _publish_state goes back
        to _status.
        """
        ls = self._link_state
        if ls is None or ls.phase == LinkState.PHASE_NO_PORT:
            text = "no port: choose one and press Open"
        elif ls.phase == LinkState.PHASE_DISCONNECTING:
            # `port` is already NONE: the name of the one closing travels in
            # detail, and link_manager writes it whole.
            text = ls.detail or "closing the port"
        else:
            x = PORT_NAMES.get(ls.port, str(ls.port))
            if ls.phase == LinkState.PHASE_CONNECTING:
                text = (f"connecting over {x}: {ls.detail}" if ls.detail
                        else f"connecting over {x}")
            elif ls.phase == LinkState.PHASE_LINK_LOST:
                text = f"link lost over {x}; retrying"
            elif ls.phase == LinkState.PHASE_FAILED:
                # With the reason, if link_manager gives one: the generic text
                # does not say what is missing. An empty detail, or the
                # generic text itself (what link_manager writes when the
                # reconnection ladder runs out), is the generic: repeating it
                # after a colon would say the same thing twice.
                generic = f"no answer over {x}; close the port and try another"
                text = (f"no answer over {x}: {ls.detail}"
                        if ls.detail and ls.detail != generic else generic)
            else:
                # CONNECTED with port NONE: it should not be published, and if
                # it arrives it reads as what the port says, that there is none.
                text = "no port: choose one and press Open"
        if self._estop_latched():
            text += "; stop latched, rearm on reconnecting"
        return text
