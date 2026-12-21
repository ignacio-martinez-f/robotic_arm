# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The drives: arming (~/enable), ~/disable, the first HOME, drivers by hand,
and the readiness of the real arm.

READS   _enabled _log _alarm_cause _activity _homed _by_hand _drivers
        _readiness
WRITES  _drivers _by_hand _rearm_due _enabled _homed _status _base
CALLS   _transition_explained (SystemStateMixin)
        _publish_state (SystemStateMixin) _no_port (LinkMixin)
        _disconnected (LinkMixin) _estop_latched (EstopMixin)
        _blocking (AlarmsMixin) _tool_changing (ToolChangeMixin)
        _real_arm (LinkMixin)
"""

from barc_interfaces.msg import ExecutionState, SystemState, EventLog

from .names import ALARM_NAMES


# Every driver on: armed (arm_interfaces/Drives.DRIVES_ALL, one bit per joint).
DRIVES_ALL = 63
# J2 and J3 carry the arm's weight, J5 the wrist's: the firmware's
# DRIVES_HOLD_MASK, the drivers a stop never cuts.
DRIVES_HOLD = 0b010110
JOINTS = 6


class DrivesMixin:
    """The drives of the arm and the protocol that powers them on."""

    # ---- Arming and disarming: ~/enable, ~/disable, ~/homed ----
    def _srv_enable(self, req, res):
        """Turn the drives on: DISABLED -> IDLE, the first HOME still to do.

        Only the state: system_watchdog sees drives_enabled change and orders
        the arm (as it does the stop), and input_router, which asked, sends the
        first HOME as soon as this answers. Refused with no arm, with the stop
        latched, with a blocking alarm and while the tool is being changed --
        each with what to do instead. Already on is a success: a repeated call
        is the same order.
        """
        why = None
        if self._no_port() or self._disconnected():
            why = "no arm connected: open a port first"
        elif self._estop_latched():
            why = "the stop is latched: rearm first"
        elif self._blocking():
            why = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}): "
                   "clear it first")
        elif self._tool_changing():
            why = "the tool is being changed: wait until the planner has it"
        elif self._real_arm() and not self._arm_ready():
            why = f"the arm cannot be armed: {self._arm_not_ready()}"
        if why:
            res.success, res.message = False, why
            return res
        if self._enabled:
            res.success, res.message = True, "already enabled"
            return res
        # Arming and rearming (after a stop, or after drivers set by hand)
        # are one protocol: the check above, every driver on, the first HOME.
        self._drivers = DRIVES_ALL
        self._by_hand = False
        self._rearm_due = False
        self._enabled = True
        self._homed = False
        self._status = "enabled: HOME first"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, "DISABLED -> IDLE: drives on; the first HOME goes "
                  "without the soft limits")
        res.success, res.message = True, "enabled"
        return res

    def _srv_disable(self, req, res):
        """Turn the drives off: -> DISABLED.

        input_router takes the arm to its rest posture first and calls this
        when it is there; called on its own it turns them off where the arm
        is. Refused while the arm moves: a goal or a routine has to end first.
        """
        if not self._enabled:
            res.success, res.message = True, "already disabled"
            return res
        if self._activity != ExecutionState.ACTIVITY_NONE:
            res.success, res.message = False, "the arm is moving: stop it first"
            return res
        self._drives_off()
        self._base = SystemState.MODE_IDLE
        self._status = "disabled"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, "IDLE -> DISABLED: drives off")
        res.success, res.message = True, "disabled"
        return res

    def _srv_homed(self, req, res):
        """The first HOME since enabling is done: the soft limits hold now."""
        if not self._enabled:
            res.success, res.message = False, "the drives are off"
            return res
        if not self._homed:
            self._homed = True
            self._publish_state()
            self._log(EventLog.LEVEL_INFO, "first HOME done: the soft limits hold")
        res.success, res.message = True, "homed"
        return res

    # ---- Dropping the drives ----
    def _drives_off(self):
        """The drives are off now (a stop, a power cut, a new or lost port):
        DISABLED, and the next HOME is the first again. Not logged here: the
        cause is, by whoever calls."""
        self._enabled = False
        self._homed = False
        self._drivers = DRIVES_ALL
        self._by_hand = False

    def _drives_off_holding(self):
        """DISABLED after the link to a real arm is lost or a new session
        begins, with J2, J3 and J5 left as they were.

        The firmware's silent stop cuts nothing and ends when it hears the
        host again; a "drives off" ordered then is obeyed, and would drop the
        arm for a link that comes back within a second. A lost link is a loss
        of information, not a physical risk: the arming is lost, so the arm is
        DISABLED and the next HOME is the first, but the drivers that hold its
        weight and were on stay on, as after a stop. They go off by arming and
        then DISABLE (to the rest posture first), or by hand. A firmware that
        rebooted has them off; the order turns them on again where the arm
        stands, which does not move it.
        """
        held = (self._drives_mask() & DRIVES_HOLD) if self._real_arm() else 0
        self._drives_off()
        if held:
            self._drivers = held
            self._by_hand = True

    def _drives_mask(self):
        """SystemState.drives: the drivers ordered on, one bit per joint:
        all when armed, the mask set by hand, none otherwise."""
        if self._enabled:
            return DRIVES_ALL
        return self._drivers if self._by_hand else 0

    # ---- Readiness of the real arm ----
    def _arm_ready(self):
        """Whether arm_control has reported the real arm ready to be armed."""
        return self._readiness is not None and self._readiness.ready

    def _arm_not_ready(self):
        """Why the real arm cannot be armed: arm_control's reason, or that it
        has not said yet. Shown in the refusal of ~/enable."""
        if self._readiness is None:
            return "arm_control has not said whether the arm is ready"
        return self._readiness.reason or "not ready"

    # ---- Drivers by hand: ~/set_driver ----
    def _srv_set_driver(self, req, res):
        """Energise or de-energise ONE driver by hand (Status tab -> Advanced).

        Only on the real arm, with no stop latched and nothing moving, armed
        or disarmed: the GUI has warned first. It leaves the arm DISABLED with
        the drivers as they are now plus this change (drivers_by_hand):
        nothing moves until the arm is armed again, which turns every driver
        on and goes HOME. system_watchdog sees the mask in SystemState.drives
        and orders the arm.
        """
        joint = int(req.joint)
        why = None
        if not 0 <= joint <= JOINTS:
            why = f"no joint {joint}: 1 to {JOINTS}"
        elif not self._real_arm() or self._disconnected():
            why = "only on the real arm, over USB or WiFi"
        elif self._estop_latched():
            why = "the stop is latched: release it first"
        elif self._activity != ExecutionState.ACTIVITY_NONE:
            why = "the arm is moving: stop it first"
        if why:
            res.success, res.message = False, why
            return res
        # From the drivers as they are: all when armed, the mask set by hand,
        # or what the firmware reports (J2, J3 and J5 holding after a stop).
        if self._enabled:
            mask = DRIVES_ALL
        elif self._by_hand:
            mask = self._drivers
        else:
            mask = self._readiness.drives if self._readiness is not None else 0
        # Joint 0: every driver. All six on by hand is NOT the arming
        # (energised is not armed): the arm stays DISABLED, holding its pose,
        # and accepts no motion; the arming is ~/enable's, with its check and
        # its HOME.
        bit = DRIVES_ALL if joint == 0 else 1 << (joint - 1)
        mask = (mask | bit) if req.on else (mask & ~bit)
        self._enabled = False
        self._homed = False
        self._drivers = mask
        self._by_hand = True
        what = "energised" if req.on else "de-energised"
        if joint == 0:
            self._status = f"every driver {what} by hand, DISABLED: arm to work"
            log = f"every driver {what} by hand; DISABLED until the arm is armed again"
            res.message = f"every driver {what}"
        else:
            self._status = f"J{joint} {what} by hand, DISABLED: arm to work"
            log = f"driver J{joint} {what} by hand; DISABLED until the arm is armed again"
            res.message = f"J{joint} {what}"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, log)
        res.success = True
        return res
