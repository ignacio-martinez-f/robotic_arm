# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Jogging: peripheral streams, who holds the arm and the discrete presses.

Forwards each peripheral's jog increments to /jog_step, arbitrates between
peripherals (last active source wins), and turns a discrete press into one
step of the size the operator chose.

READS
  self._base_frame, self._hold_for, self._jog_pub, self._joints,
  self._limits, self._state, self._step_warn, self.get_clock.
WRITES
  self._held_at, self._holder, self._step_deg, self._step_mm.
CALLS
  self._log (the node), self._motion_refused (door.py).
"""

import re
import time

from barc_interfaces.msg import EventLog, JogStep, SystemState

from .arguments import DEG


class JogMixin:
    """Jogging: peripheral streams, arbitration, discrete presses, step size."""

    # ---- Peripheral streams ----
    def _on_peripheral_jog(self, msg: JogStep, source: str):
        """A peripheral asking for an increment.

        Every one of them comes through here rather than straight to /jog_step,
        so the arbitration between them has one place to live. A peripheral
        publishing jog steps directly would be a second hand on the same arm
        with nothing deciding between them -- which is the whole reason this
        node exists.

        The source is the TOPIC it arrived on, which is why each peripheral gets
        its own: last-active-source-wins needs to be able to tell them apart,
        and a shared channel makes that undecidable.
        """
        if not self._claim(source):
            return
        # Dropped without a word: the stick emits continuously, and the
        # screen already shows why nothing moves.
        if self._motion_refused("jog") is not None:
            return
        # THE WORK SPACE'S AXES, as for a jog asked from the screen. A pad
        # writes the frame it knows, the active one (base_link or tcp), and
        # knows nothing of work spaces: a step in base_link with a work zero
        # marked on a tilted surface would move along the base and not along
        # the part. Rewritten here, in the one place every jog goes through,
        # so the screen, the terminal and any pad move the same way.
        if (msg.space == JogStep.SPACE_CARTESIAN and self._state is not None
                and msg.header.frame_id in ("", self._base_frame)):
            msg.header.frame_id = self._jog_frame(self._state)
        self._jog_pub.publish(msg)

    # ---- Who holds the arm ----
    def _claim(self, source: str):
        """Last active source wins, and holds the arm briefly after it stops.

        Applied to JOG ONLY. Actions are never arbitrated: a stop pressed on a
        pad while somebody is jogging from a screen has to work, and deciding
        who "owns" the arm is not a question an emergency stop should be asking.
        """
        now = time.monotonic()
        if self._holder and self._holder != source and now - self._held_at < self._hold_for:
            return False
        self._holder, self._held_at = source, now
        return True

    # ---- Discrete presses, the jog's frame and its step size ----
    def _act_jog(self, source, argument=""):
        """One discrete increment: `+x`, `-z`, `+rx`, `+j3`... optionally `+x:5`.

        The incremental half of jogging, and the one a screen needs: an arrow
        button is a distance, not a speed. Ask for a millimetre and the arm
        moves a millimetre -- the IK resolves it exactly the way it resolves a
        stick increment, because a stick increment IS this with the distance
        computed from how far the thumb has pushed.

        A jog is a SHORT move, and short is doing work in that sentence. It goes
        the unplanned way -- one point straight to the controller, no collision
        checking, interpolated in JOINT space -- which is indistinguishable from
        a straight line at a millimetre and visibly not one at a hundred. Past
        jog_step_warn_mm it says so and still does it: the operator is watching,
        and refusing would be deciding for them. If the tool has to travel in a
        straight line, that is a routine with a LIN segment, not a jog.

        `+x+y` asks for two linear axes in one step (a corner of the d-pad).
        """
        # name -> (field, index, is_linear, space)
        #
        # The space is IN THE TABLE and not a separate setting because the
        # axis name already says it: a screen changes system by changing which
        # buttons it shows, with no extra setting to remember and no state that
        # can drift out of step with what is on display.
        CART = JogStep.SPACE_CARTESIAN
        JNT = JogStep.SPACE_JOINT
        axes = {
            "x": ("lin", 0, True, CART), "y": ("lin", 1, True, CART),
            "z": ("lin", 2, True, CART),
            "rx": ("ang", 0, False, CART), "ry": ("ang", 1, False, CART),
            "rz": ("ang", 2, False, CART),
        }
        # Curvilinear axes are frozen: three systems in every layer triple each change.
        for n in range(1, 7):
            axes[f"j{n}"] = ("joint", n - 1, False, JNT)

        raw = argument.strip().lower()
        spec, _, size = raw.partition(":")

        # TWO AXES AT ONCE: `+x+y`. Both go in the SAME JogStep -- the message
        # carries a Vector3 -- because as two requests motion_controller would
        # discard the second while the first runs, and the arm would move along
        # one axis with nothing saying so.
        #
        # Only between cartesian linear axes. Mixing a joint with an axis, or
        # two joints, would ask for two moves that share neither space nor
        # units, and a JogStep has no way to say that.
        signed = re.findall(r"[+-][a-z0-9]+", spec)
        if len(signed) > 1:
            combo = {}
            for part in signed:
                sign_i = -1.0 if part[0] == "-" else 1.0
                name_i = part[1:]
                if name_i not in ("x", "y", "z"):
                    return False, f"'{name_i}' cannot be combined; only x, y, z"
                if name_i in combo:
                    return False, f"'{name_i}' appears twice"
                combo[name_i] = sign_i
            st = self._state
            why = self._motion_refused("jog")
            if why:
                return False, why
            step = float(size) / 1000.0 if size else self._step_mm / 1000.0
            msg = JogStep()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._jog_frame(st)
            msg.space = JogStep.SPACE_CARTESIAN
            for name_i, sign_i in combo.items():
                setattr(msg.linear, name_i, sign_i * step)
            if not self._claim("~/ui_action"):
                return False, "another peripheral holds the arm right now"
            self._jog_pub.publish(msg)
            return True, f"{spec} {step * 1000:g} mm"

        sign = -1.0 if spec.startswith("-") else 1.0
        name = spec.lstrip("+-")
        if name not in axes:
            return False, ("use +/- followed by x y z (mm), rx ry rz (degrees) "
                           "or j1..j6 (degrees of one joint)")
        field, idx, linear, space = axes[name]

        if size:
            try:
                amount = float(size)
            except ValueError:
                return False, f"'{size}' is not a distance"
        else:
            amount = self._step_mm if linear else self._step_deg

        st = self._state
        why = self._motion_refused("jog")
        if why:
            return False, why
        if linear and amount > self._step_warn:
            self._log(EventLog.LEVEL_WARN,
                      f"{amount:.0f} mm step: a jog does not plan, so the TCP "
                      "will not travel in a straight line")

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._jog_frame(st)
        msg.space = space
        value = sign * (amount / 1000.0 if linear else amount * DEG)

        if field == "joint":
            # One joint, by name. Nothing about a joint needs a reference frame
            # or an inverse kinematics solution, and it is the only way out of a
            # pose where the cartesian jog has none -- which is why `home` is
            # not the only answer to an arm parked against a stop.
            #
            # THE LIMIT IS CHECKED BEFORE SENDING. Against a stop the cartesian
            # jog at least fails in the IK and says so; a joint jog sent
            # anyway is a position the controller accepts, never reaches, and
            # answers with an execution failure that leaves the simulation
            # stuck, once per press.
            #
            # The limits are the URDF's, the same ones `joint` uses. Without
            # them -- the URDF has not arrived yet -- the step goes anyway: a
            # worse message, but not a lie about how far the joint reaches.
            joints = self._joints
            if joints is not None and idx < len(joints.position):
                joint = joints.name[idx]
                lim = self._limits.get(joint)
                target = joints.position[idx] + value
                if lim is not None and not lim[0] <= target <= lim[1]:
                    return False, (
                        f"{joint} is at its limit: it reaches from "
                        f"{lim[0] / DEG:.1f} to {lim[1] / DEG:.1f} degrees and "
                        f"is at {joints.position[idx] / DEG:.1f}")
            deltas = [0.0] * 6
            deltas[idx] = value
            msg.joint_delta = deltas
        else:
            setattr(msg.linear if field == "lin" else msg.angular,
                    ("x", "y", "z")[idx], value)

        if not self._claim("~/ui_action"):
            return False, "another peripheral holds the arm right now"
        self._jog_pub.publish(msg)
        unit = "mm" if linear else "degrees"
        return True, f"{spec} {amount:g} {unit}"

    def _jog_frame(self, st):
        """The frame a jog is written in.

        The tool frame if chosen. Otherwise the active work space's, so that
        a zero marked with the TCP's orientation is jogged along its axes; the
        absolute space, or a relative one with no zero, has base_link's axes
        and goes as base_link.
        """
        if st.active_frame != self._base_frame:
            return st.active_frame
        if (st.active_work_space != SystemState.WORK_SPACE_ABSOLUTE
                and st.work_origin_set and st.work_frame):
            return st.work_frame
        return self._base_frame

    def _act_set_jog_step(self, source, argument=""):
        """Set what one press is worth, in mm (or degrees with `deg:`)."""
        raw = argument.strip().lower()
        angular = raw.startswith("deg:")
        raw = raw.split(":", 1)[1] if angular else raw
        try:
            value = float(raw)
        except ValueError:
            return False, "a number is needed (mm, or deg:<degrees>)"
        if value <= 0:
            return False, "the step must be positive"
        if angular:
            self._step_deg = value
        else:
            self._step_mm = value
        return True, f"{value:g} {'degrees' if angular else 'mm'}"
