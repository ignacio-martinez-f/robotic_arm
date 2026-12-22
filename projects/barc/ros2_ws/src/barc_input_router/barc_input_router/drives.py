# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The drives: power-on protocol, drivers by hand, encoder zero, control mode, DISABLE.

ENABLE and what follows it (the first HOME once the drives are on),
a driver set by hand, an encoder zeroed, the control mode, and DISABLE.

READS
  self._cli, self._goal_cli, self._rest, self._state.
WRITES
  (none)
CALLS
  self._act_home (goals.py), self._call (door.py), self._log (the node),
  self._motion_refused (door.py), self._send_joints (goals.py).
"""

import threading
import time

from std_srvs.srv import Trigger
from barc_interfaces.msg import EventLog, SystemState
from barc_interfaces.srv import SetControlMode, SetDriver, ZeroJoint

from .arguments import _closed_mask, _joint_number


# After ~/enable answers, how long the door waits for /system_state to say the
# drives are on before it sends the first HOME, and how often it looks [s].
ENABLE_STATE_WAIT = 3.0
ENABLE_STATE_POLL = 0.1


class DrivesMixin:
    """Power-on protocol, drivers by hand, encoder zero, control mode and DISABLE."""

    # ---- The drives: the power-on protocol ----
    def _act_enable(self, source, argument=""):
        """ENABLE: the drives on, and the first HOME at once.

        mode_manager turns DISABLED into IDLE (system_watchdog passes it on to
        the arm); as soon as /system_state says so, HOME goes, unplanned, and
        its end makes the soft limits hold. The tool's `initial` action is
        tool_manager's, on the same edge. Refused by mode_manager with its
        reason (no arm, the stop, an alarm, a tool change).
        """
        st = self._state
        # Armed with a driver changed by hand is not armed for work: ENABLE
        # is then the rearm (every driver on, HOME first), so it goes through.
        if st is not None and st.drives_enabled and not st.drivers_by_hand:
            return True, "already enabled"
        cli = self._cli["enable"]
        if not cli.service_is_ready():
            return False, "enable is not answering"

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN, f"enable refused: {why}")
                return
            self._home_once_enabled(time.monotonic() + ENABLE_STATE_WAIT)

        cli.call_async(Trigger.Request()).add_done_callback(done)
        return True, "enabling"

    def _home_once_enabled(self, deadline):
        """HOME as soon as /system_state says the drives are on.

        The answer of ~/enable and the state that follows it come on two
        channels with no order between them; HOME asked before the state has
        arrived would be refused as DISABLED. So it is asked again every
        ENABLE_STATE_POLL until the state says so, up to the deadline.
        """
        st = self._state
        if st is not None and st.drives_enabled and not st.drivers_by_hand:
            ok, msg = self._act_home("enable")
            if not ok:
                self._log(EventLog.LEVEL_WARN, f"enabled, but HOME did not go: {msg}")
            return
        if time.monotonic() > deadline:
            self._log(EventLog.LEVEL_WARN, "enabled, but the state did not say so: "
                      "press HOME")
            return
        t = threading.Timer(ENABLE_STATE_POLL, self._home_once_enabled, args=(deadline,))
        t.daemon = True
        t.start()

    def _act_set_driver(self, source, argument=""):
        """SET_DRIVER jN:on|off | all:on|off: one driver, or all, by hand.

        From the Status tab -> Advanced. Whoever asks has warned first (the
        GUI does). mode_manager decides: only on the real arm, armed or
        disarmed, with no stop and the arm still; then every motion is
        refused until the rearm (ENABLE). `all` is joint 0 there. All six
        on by hand is not the arming: the arm stays DISABLED.
        """
        joint, _, state = argument.strip().lower().partition(":")
        if joint == "all" and state in ("on", "off"):
            return self._call("set_driver", SetDriver.Request(joint=0, on=state == "on"))
        joint = _joint_number(joint)
        if joint is None or state not in ("on", "off"):
            return False, "set_driver takes jN:on|off or all:on|off, N from 1 to 6"
        return self._call("set_driver", SetDriver.Request(joint=joint, on=state == "on"))

    def _act_zero_joint(self, source, argument=""):
        """ZERO_JOINT jN: the position of joint N now becomes its encoder's zero.

        Whoever asks has asked "are you sure?" first (the GUI does).
        arm_control refuses it while the arm is moving and otherwise sends it
        to the firmware, armed or not, and writes the firmware's answer to the
        event log.
        """
        joint = _joint_number(argument.strip().lower())
        if joint is None:
            return False, "zero_joint takes jN, N from 1 to 6"
        return self._call("zero_joint", ZeroJoint.Request(joint=joint))

    def _act_control_mode(self, source, argument=""):
        """CONTROL_MODE closed:jN[,jN...] | closed:all | closed:none (Status -> Advanced).

        The joints named run closed loop (a PID on the encoder corrects the
        steps), the rest open loop. arm_control refuses it while the arm is
        armed or moving, or before the firmware reported who it is and its
        encoders; the board saves it in its flash, and arm_control writes the
        firmware's answer to the event log.
        """
        mask = _closed_mask(argument)
        if mask is None:
            return False, ("control_mode takes closed:jN[,jN...], closed:all or "
                           "closed:none, N from 1 to 6")
        return self._call("control_mode", SetControlMode.Request(closed_mask=mask))

    def _act_disable(self, source, argument=""):
        """DISABLE: to the rest posture (`rest_position`), then the drives off.

        Only from IDLE: the arm at rest, nothing running, no session. Always
        through the rest posture, with or without a HOME: a first HOME cut by
        an alarm leaves the arm unhomed, and the drives would go off where it
        stood. After the first HOME the way there is planned like any goal,
        with the soft limits; before it they do not hold yet and the arm may
        be wherever it came to rest, so it goes unplanned, in joints, as the
        first HOME does. Its end calls mode_manager's ~/disable; if it does
        not end, the drives stay on. The interface asks for a confirmation
        first: the real arm drops on its links when they go off.
        """
        st = self._state
        if st is None or not st.drives_enabled:
            return True, "already disabled"
        if st.mode != SystemState.MODE_IDLE:
            return False, "disable only from IDLE, with the arm at rest"
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        self._send_joints(self._rest, "the rest posture", unplanned=not st.homed,
                          then=lambda: self._call("disable", Trigger.Request()))
        return True, "to the rest posture, then the drives off"
