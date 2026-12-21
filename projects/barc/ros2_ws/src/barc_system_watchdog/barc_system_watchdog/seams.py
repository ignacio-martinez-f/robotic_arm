# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Who drives /estop_button and /arm_fault: the simulated button and faults,
and handing them to the firmware over USB and WiFi.

READS   _port _button_down _button_pub _button_lock _simulated_button
        _simulated_faults _fault_pub _log
WRITES  _port _button_down _button_pub _arm_estop_pending
CALLS   _arm_stop_wanted (ArmBridgeMixin)
"""

from std_msgs.msg import Bool

from barc_utils.qos import LATCHED
from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import EventLog, LinkState


class SeamsMixin:
    """The simulated button and faults, and who drives them by port."""

    # ---- The simulated button ----
    def _srv_simulate_button(self, req, res):
        """Drive /estop_button by hand, standing in for the mushroom.

        The seam that makes the whole safety sequence demonstrable without
        hardware. Over USB and WiFi this service refuses, saying why -- the
        firmware drives the topic -- and that is deliberate: engaging a stop
        from software is harmless, but RELEASING one would clear a physical
        latch from a screen, which is precisely what ISO 13850 forbids and
        what the asymmetry in mode_manager.rearm is built to stop.
        """
        why = self._not_simulated("the stop button")
        if why:
            res.success, res.message = False, why
            return res
        self._set_button(req.data)
        res.success = True
        res.message = ("stop button (simulated) PRESSED" if req.data
                       else "stop button (simulated) released")
        return res

    def _set_button(self, down: bool):
        """Publish the simulated stop button as pressed or released.

        Called by _srv_simulate_button; does nothing if it is already so or
        the firmware owns the button.
        """
        with self._button_lock:
            if down == self._button_down or self._button_pub is None:
                return
            self._button_down = down
            self._button_pub.publish(Bool(data=down))
        self._log(EventLog.LEVEL_ERROR if down else EventLog.LEVEL_WARN,
                  "stop button PRESSED" if down
                  else "stop button released; the arm is disarmed")

    # ---- Simulated arm faults ----
    def _srv_simulate_fault(self, req, res):
        """Make the arm report a fault, standing in for the firmware.

        The same seam as the estop button, and there for the same reason: the
        whole path -- fault, severity, what it does to a routine in flight --
        has to be exercisable before there is an arm to break. Over USB and
        WiFi the faults are the firmware's, and this refuses.
        """
        why = self._not_simulated("an arm fault")
        if why:
            res.success, res.message = False, why
            return res
        msg = ArmFault()
        msg.fault = req.fault
        msg.joint = req.joint
        self._fault_pub.publish(msg)
        res.success = True
        res.message = ("the arm stops reporting faults" if not req.fault
                       else f"the arm reports fault {req.fault}")
        return res

    # ---- Who drives the button and the faults ----
    def _real_port(self, port=None):
        """The port's name if the firmware drives them over it, else ''."""
        port = self._port if port is None else port
        return {LinkState.USB: "USB", LinkState.WIFI: "WiFi"}.get(port, "")

    def _not_simulated(self, what):
        """Why `what` cannot be simulated now, or '' if it can."""
        name = self._real_port()
        if name:
            return (f"{what} is the arm's own over {name}: its firmware "
                    "reports it, and it is not simulated")
        return ""

    def _follow_port(self, port):
        """Hand /estop_button over to the firmware, or take it back.

        Over USB and WiFi the publisher is destroyed, so its latched sample
        goes with it; back on the simulator or no port it is created again and
        the simulated button republished as it was left.
        """
        before, now = self._real_port(), self._real_port(port)
        self._port = port
        if now and not before and self._arm_stop_wanted():
            # The stop was put on before there was a firmware to send it to.
            self._arm_estop_pending = True
        if bool(before) == bool(now):
            return
        if self._simulated_button:
            with self._button_lock:
                if now and self._button_pub is not None:
                    self.destroy_publisher(self._button_pub)
                    self._button_pub = None
                elif not now and self._button_pub is None:
                    self._button_pub = self.create_publisher(
                        Bool, "/estop_button", LATCHED)
                    self._button_pub.publish(Bool(data=self._button_down))
        if now:
            self._log(EventLog.LEVEL_INFO,
                      f"over {now} the stop button and the arm faults come "
                      "from the arm's firmware: not simulated")
        elif self._simulated_button or self._simulated_faults:
            self._log(EventLog.LEVEL_INFO,
                      "without the arm's firmware, the stop button and the "
                      "arm faults are simulated again")
