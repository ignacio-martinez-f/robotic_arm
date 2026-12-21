# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Turning the sticks, triggers and bumpers into jog steps.

Every `publish_rate` the sticks, the triggers and the bumpers are read into
one JogStep, with the dead zone, the live-axis rule, the clashes between
paired controls and the brake when the pad is let go.

READS (node attributes)
  _deadzone, _axes, _live, _armed, _state, _speed, _space, _joint_step,
  _lin_step, _ang_step, _jog_pub

WRITES (node attributes)
  _clashing, _jogging, _last_input

CALLS
  _went_quiet and _pressed (PadMixin), _ask (ButtonsMixin), _log (the node's
  event logger), get_clock (Node)
"""

import time

from barc_interfaces.msg import EventLog, JogStep, SystemState
from barc_gamepad_driver.controls import AXIS_LX, AXIS_LY, AXIS_RX, AXIS_RY, AXIS_R2, AXIS_L2
from barc_gamepad_driver.settings import SPACES, SPEEDS


# A minor component of the right stick under this fraction of the major one is
# the thumb's drift, not a second turn: it is dropped, so a turn pushed roughly
# along one axis is a turn about that axis alone (see _tick).
SNAP = 0.35


class JogMixin:
    """Turning the sticks, triggers and bumpers into jog steps."""

    # ---- Reading the sticks and triggers ----
    def _dz(self, v):
        """Deadzone, rescaled so the usable travel still spans 0..1."""
        if abs(v) < self._deadzone:
            return 0.0
        return (abs(v) - self._deadzone) / (1.0 - self._deadzone) * (1 if v > 0 else -1)

    def _axis(self, idx, invert=False):
        """A stick axis as -1..1 after the dead zone; 0 while the axis is not live (_on_joy)."""
        if idx >= len(self._axes) or not self._live.get(idx, True):
            return 0.0
        v = self._dz(self._axes[idx])
        return -v if invert else v

    def _trigger(self, idx):
        """How far a trigger is pressed, 0..1.

        The pad reports +1 at rest and -1 fully pressed, but a trigger that has
        never been touched since connecting reports a flat 0 -- which would read
        as half pressed. So it counts for nothing until it is live (_on_joy).
        """
        if not self._live.get(idx) or idx >= len(self._axes):
            return 0.0
        return max(0.0, min(1.0, (1.0 - self._axes[idx]) / 2.0))

    # ---- Clashes: two controls asking for one axis both ways ----
    def _clashes(self, clashes, joint):
        """Say each clash once, when it starts.

        `clashes` is what is being held against itself right now -- "z" for
        both triggers, "yaw" for both bumpers -- and `joint` whether the pad
        is jogging joints, which names the axis differently. Held, it is not
        said again; let go and pressed again, it is a new gesture and it is.
        """
        for c in clashes - self._clashing:
            controls, axis = {
                "z":   ("L2 and R2", "J3" if joint else "Z"),
                "yaw": ("L1 and R1", "J6" if joint else "RZ"),
            }[c]
            self._log(EventLog.LEVEL_WARN,
                      f"{controls} at once ask for +{axis} and -{axis}: "
                      f"that axis is left out")
        # "mixed", a turn held with a translation, is kept: it is only known
        # further on, in the cartesian branch of _tick, which updates it.
        self._clashing = clashes | (self._clashing & {"mixed"})

    # ---- The brake ----
    def _brake(self):
        """Letting go of the stick stops the arm NOW, not at the end of a step.

        A step is a whole motion that starts and ends at rest, and the arm
        finishes the one in flight: measured at x10, letting go a quarter of
        the way into a step left the arm moving for about half a second and
        10 mm or 10 degrees further. The interface's buttons keep that -- a
        press is a distance, and it is made whole -- but a stick is a hand
        that is holding on, and letting go means stop.

        So the pad asks for `stop`, the same action as the stop button: a hold
        where the arm is, which preempts the step. Through the door, like any
        other action, and nothing new on the way. Only if the system says
        JOG, so a stick let go never stops anything else -- a routine or a goal
        someone else started. Quiet: it is not a press, and a refusal (the
        estop came first) is no news.

        What the hold costs, by port: in the simulator the controller jumps to
        it in 50 ms; on the arm, arm_control sends the firmware a STOP, which
        brakes along the path as hard as each joint's braking acceleration
        allows (a jog step stops in about 0.1 to 0.3 s) and then holds.
        """
        self._jogging = False
        st = self._state
        if st is not None and st.mode == SystemState.MODE_JOG:
            self._ask("stop", quiet=True)

    # ---- The jog tick ----
    def _tick(self):
        """Timer at `publish_rate`: drop a pad gone quiet, and when armed and jogging is
        allowed read the controls into one JogStep (joint or cartesian) and publish it;
        with nothing pushed, brake a step in flight."""
        self._went_quiet()
        if not self._armed or not self._axes:
            self._clashing = set()
            if self._jogging:
                self._brake()       # disarmed with the stick still pushed
            return
        st = self._state
        if st is None or not st.allow_jog:
            self._clashing = set()
            self._jogging = False
            return

        scale = SPEEDS[self._speed]
        joint = SPACES[self._space][0] == JogStep.SPACE_JOINT

        # Sticks for the two planes, triggers for the vertical, bumpers for
        # yaw. L1/R1 are buttons on this pad -- there is no third stick -- so
        # yaw is all or nothing, a full step.
        lx = self._axis(AXIS_LX, invert=True)   # joy reads left positive
        ly = self._axis(AXIS_LY)
        rx = self._axis(AXIS_RX)
        ry = self._axis(AXIS_RY)
        l2, r2 = self._trigger(AXIS_L2), self._trigger(AXIS_R2)
        l1, r1 = self._pressed("L1"), self._pressed("R1")

        # TWO CONTROLS PULLING ONE AXIS BOTH WAYS are not a move: they are a
        # hand that does not know which way it wants, and netting them out
        # would move the arm by the difference of two pressures nobody is
        # judging. The axis is left out and the log says why. The sticks
        # cannot clash -- one stick, one axis, one sign -- so only the paired
        # controls can: the triggers and the bumpers.
        clashes = set()
        up = l2 - r2
        if l2 > 0.0 and r2 > 0.0:
            clashes.add("z")
            up = 0.0
        yaw = (1.0 if r1 else 0.0) - (1.0 if l1 else 0.0)
        if l1 and r1:
            clashes.add("yaw")
        self._clashes(clashes, joint)

        if not any((lx, ly, rx, ry, up, yaw)):
            self._clashing.discard("mixed")
            if self._jogging:
                self._brake()
            return
        self._last_input = time.monotonic()

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = st.active_frame
        space = SPACES[self._space][0]
        msg.space = space

        if space == JogStep.SPACE_JOINT:
            # Six joints on the same six controls, in order. Nothing clever:
            # the operator learns one layout and it holds across spaces.
            r = self._joint_step * scale
            msg.joint_delta = [lx * r, ly * r, up * r, rx * r, ry * r, yaw * r]
        else:
            lr = self._lin_step * scale
            ar = self._ang_step * scale
            # TURNS COMBINE, AND SO DO TRANSLATIONS, BUT NOT ONE WITH THE
            # OTHER. A turn about one axis alone, with no translation, is a
            # step motion_controller makes by turning the joint whose axis
            # passes through the tip (_jog_per_axis), which keeps working with
            # the wrist straight. Anything else goes to the general IK, which
            # refuses a yaw with the wrist straight and loses its way near it.
            #
            # So the right stick SNAPS: a minor component under SNAP of the
            # major one is the thumb's drift and is dropped, and a turn pushed
            # roughly along one axis is that turn alone. Pushed clearly
            # diagonal, it is the two turns at once, as asked; and the bumpers
            # add yaw on top. A translation held during a turn is left out,
            # and said once: a turn about a point that moves is not a gesture
            # anyone judges by eye.
            if rx and ry:
                if abs(rx) < SNAP * abs(ry):
                    rx = 0.0
                elif abs(ry) < SNAP * abs(rx):
                    ry = 0.0
            turns = [rx, ry, yaw]
            mixed = any(turns) and any((lx, ly, up))
            if mixed:
                lx = ly = up = 0.0
                if "mixed" not in self._clashing:
                    self._log(EventLog.LEVEL_WARN,
                              "a turn and a translation at once: only the turn "
                              "is made")
            self._clashing = (self._clashing | {"mixed"} if mixed
                              else self._clashing - {"mixed"})
            # The left stick as the interface's pad is laid out: up and down
            # is X, left and right is Y, with +Y to the left, as it is seen
            # from behind the arm looking along +X. lx is positive to the
            # right (joy reads it left positive, so it is inverted above).
            msg.linear.x = ly * lr
            msg.linear.y = -lx * lr
            msg.linear.z = up * lr
            msg.angular.x = turns[0] * ar
            msg.angular.y = turns[1] * ar
            msg.angular.z = turns[2] * ar

        self._jog_pub.publish(msg)
        self._jogging = True
