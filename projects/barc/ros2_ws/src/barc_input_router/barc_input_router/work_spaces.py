# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Work spaces, zeros and reference frames.

Setting and clearing a zero, choosing the work space the operator is
working from and the reference frame the jog and the goals use.

READS
  self._state.
WRITES
  (none)
CALLS
  self._call (door.py).
"""

from std_srvs.srv import Trigger
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.msg import SystemState
from barc_interfaces.srv import SetReferenceFrame, SetWorkSpace, SetZero

from .arguments import DEG


class WorkSpacesMixin:
    """Work spaces, their zeros, and the reference frame."""

    # ---- Work spaces and frames ----
    def _act_set_zero(self, source, argument=""):
        """Mark the zero of a work space, where the TCP is or from numbers.

            set_zero                       all three axes, base_link's axes
            set_zero z                     only z (any of x, y, z)
            set_zero rot                   all three, with the TCP's orientation
            set_zero z;rot                 only z, along the TCP's axes
            set_zero space:2               in space 2 instead of the active one
            set_zero at:350,0,100          from numbers: BPos, mm in base_link
            set_zero at:350,0,100;rpy:0,0,90;space:2   with axes, deg

        WHERE THE TCP IS, the usual way: mode_manager reads it from the same
        transform chain the planner uses. WHICH AXES: `x`, `y`, `z` or any
        combination, all three with none. That is how a real part is clamped --
        touch one face and zero only that coordinate, then another face and
        another axis -- instead of forcing the tip onto an exact corner.

        `rot` takes the TCP's orientation as the zero's axes: WPos, goals and
        the jog in the work space then follow the part. Without it the axes
        are base_link's.

        `at:` is for a zero known from a drawing or written in a routine:
        BPos numbers, so they mean the same in a routine as on the screen.
        """
        req = SetZero.Request()
        chunks = [c.strip() for c in argument.strip().lower().split(";") if c.strip()]
        axes = ""
        at = rpy = None
        for chunk in chunks:
            if chunk == "rot":
                req.orientation = True
            elif chunk.startswith("space:"):
                try:
                    req.space = int(chunk[6:])
                except ValueError:
                    return False, f"'{chunk[6:]}' is not a work space; use 1..3"
                if not 1 <= req.space <= SystemState.WORK_SPACES:
                    return False, "only WPos1 to WPos3 take a zero; the TCP origin, MPos and BPos are fixed"
            elif chunk.startswith("at:") or chunk.startswith("rpy:"):
                key, _, text = chunk.partition(":")
                fields = [t.strip() for t in text.split(",")]
                if len(fields) != 3 or not all(fields):
                    return False, f"{key} takes three numbers"
                try:
                    nums = [float(t) for t in fields]
                except ValueError:
                    return False, f"'{text}' are not numbers"
                if key == "at":
                    at = nums
                else:
                    rpy = nums
            elif all(c in "xyz" for c in chunk):
                axes += chunk
            else:
                return False, (f"'{chunk}' is not understood; use x y z, rot, "
                               "space:N or at:x,y,z;rpy:r,p,y")
        if rpy is not None and at is None:
            return False, "rpy: goes with at:; without it the axes come from rot"
        if at is not None:
            if axes or req.orientation:
                return False, "at: gives the whole zero; it takes no axes and no rot"
            req.from_pose = True
            (req.pose.position.x, req.pose.position.y,
             req.pose.position.z) = [v / 1000.0 for v in at]
            qx, qy, qz, qw = rpy_to_quat(*[v * DEG for v in (rpy or [0.0, 0.0, 0.0])])
            (req.pose.orientation.x, req.pose.orientation.y,
             req.pose.orientation.z, req.pose.orientation.w) = qx, qy, qz, qw
            return self._call("set_zero", req)
        if not axes:
            axes = "xyz"
        req.x = "x" in axes
        req.y = "y" in axes
        req.z = "z" in axes
        return self._call("set_zero", req)

    def _act_set_work_space(self, source, argument=""):
        """Which work space to work in: `abs`, or `1`..`3`.

        CHOOSING IS NOT MARKING. This only says which; that space's zero is
        set with `set_zero`, where the tip is. Separate on purpose: choosing is
        cheap and done often, while marking moves the origin of everything
        read afterwards, so it cannot happen by accident while switching spaces
        to look.
        """
        raw = argument.strip().lower()
        if raw in ("abs", "absolute", "0", "wpos0", "tcp", ""):
            space = SystemState.WORK_SPACE_ABSOLUTE
        elif raw in ("mpos", "machine", "m"):
            space = SystemState.WORK_SPACE_MACHINE
        elif raw in ("bpos", "base", "b"):
            space = SystemState.WORK_SPACE_BASE
        else:
            try:
                space = int(raw.removeprefix("wpos"))
            except ValueError:
                return False, f"'{raw}' is not a work space; use tcp, 1..3, mpos or bpos"
        req = SetWorkSpace.Request()
        req.space = space
        return self._call("set_work_space", req)

    def _work_space_step(self, step):
        """The work space next to the active one, round the whole list."""
        st = self._state
        if st is None:
            return False, "no system state yet"
        # Absolute and the relative ones mode_manager has: the count comes
        # from its message, not from a number written here.
        count = SystemState.WORK_SPACE_BASE + 1
        req = SetWorkSpace.Request()
        req.space = (st.active_work_space + step) % count
        return self._call("set_work_space", req)

    def _act_work_space_next(self, source, argument=""):
        """Switch to the next work space: absolute, 1, 2, 3 and round again.

        The cycling version suits a thumb, as `frame_next` does; a dropdown
        wants to say which, and that is `set_work_space`.
        """
        return self._work_space_step(+1)

    def _act_work_space_prev(self, source, argument=""):
        """Switch to the previous work space: the other way round the same list."""
        return self._work_space_step(-1)

    def _act_clear_zero(self, source, argument=""):
        """CLEAR_ZERO: unmark the zero of the active work space (mode_manager)."""
        return self._call("clear_zero", Trigger.Request())

    def _act_frame_next(self, source, argument=""):
        """Switch the reference frame between base_link and tcp, as a toggle.

        Called by the pad's frame button; a dropdown names one with `set_frame`.
        """
        st = self._state
        if st is None:
            return False, "no system state yet"
        # The list of frames belongs to mode_manager, which is the node that
        # validates them; asking for the next one it does not have is answered
        # there rather than guessed here.
        req = SetReferenceFrame.Request()
        req.frame_id = ("tcp" if st.active_frame == "base_link"
                        else "base_link")
        return self._call("set_frame", req)

    def _act_set_frame(self, source, argument=""):
        """Pick the reference frame by name.

        The cycling version suits a thumb; a dropdown wants to say which. Both
        exist because the pad and the GUI are different shapes of the same
        control, not because one is better.
        """
        if not argument:
            return False, "the frame name is missing"
        req = SetReferenceFrame.Request()
        req.frame_id = argument
        return self._call("set_frame", req)
