# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tool by hand and the tool library.

Working the fitted tool, changing which tool is fitted, and saving or
deleting an entry of the tool library.

READS
  self._state.
WRITES
  (none)
CALLS
  self._call (door.py).
"""

from barc_interfaces.msg import SystemState
from barc_interfaces.srv import EditTool, SetTool, ToolCommand

from .arguments import _tool_request
from .door import REFUSED_IN_MODE


class ToolMixin:
    """The fitted tool by hand, and the tool library."""

    # ---- The tool ----
    def _act_tool(self, source, argument=""):
        """Work the fitted tool by hand: `tool close`, `tool close_to:22`.

        The argument is the action's name, and after a colon its value when
        the action takes one (in the action's unit; without it, its default).

        Without this the gripper could only ever move as part of a routine, which
        makes teaching one impossible: an operator has to be able to open the
        jaws, place the part, and close them before saving the point.

        The vocabulary belongs to the TOOL, not to this node -- `open` and
        `close` are strings the library declares, and a tool that offers
        something else offers it by saying so. A probe that only reads declares
        no actions at all, and is refused by tool_manager with the list of what
        it does have rather than failing silently.
        """
        # WITH NO NAME, THE TOOL'S OWN ACTION: tool_manager decides what the
        # fitted tool does with one press -- a gripper closes or opens,
        # another tool whatever it declares, one with nothing to do refuses
        # and says so. That is what a key that is always "the tool" asks for.
        why = self._tool_refused()
        if why:
            return False, why
        req, why = _tool_request(argument)
        if req is None:
            return False, why
        return self._call("tool", req)

    def _tool_refused(self, changing=False):
        """Why the tool cannot be worked by hand now, or None if it can.

        Never while a routine runs: the routine works the tool itself, between
        its movements, and a hand on it then is a second hand. With the stop
        latched it CAN be worked by hand: the stop stops the tool -- each
        output did its on_estop when it latched -- but does not lock it, so
        the operator may open the gripper from BARC. Without BARC or the CAN
        bus only the node's safe mode (E1+E6) is left. `changing` -- fitting,
        removing or swapping a tool -- is allowed with the arm IDLE or
        DISABLED (in manual work it is done disarmed), whatever drivers are on
        by hand: none, some (J2, J3 and J5 holding after a stop released) or
        all six. Never while it moves, and
        never with the stop still latched: release it first. And nothing during
        TOOL_CHANGE: like a movement, it takes no order but the stop until it
        ends.
        """
        st = self._state
        if st is None:
            return None
        if st.estop_latched:
            if changing:
                return "the stop is latched: release it first, then change the tool"
            return None
        if st.mode == SystemState.MODE_TOOL_CHANGE:
            return REFUSED_IN_MODE[SystemState.MODE_TOOL_CHANGE]
        if st.mode == SystemState.MODE_AUTO:
            return "a routine is running: the tool is the routine's until it ends"
        if changing and st.mode in (SystemState.MODE_JOG, SystemState.MODE_MOVE):
            return "the arm is moving: change the tool when it is still"
        if changing and st.mode not in (SystemState.MODE_IDLE, SystemState.MODE_DISABLED):
            return "the tool is changed only with the arm IDLE or DISABLED"
        return None

    def _act_tool_set(self, source, argument=""):
        """One channel of the fitted tool by hand: `tool_set jaw=25`.

        An output goes to that physical value (true/false or 1/0 for a digital
        one); with the simulated driver, an input is FORCED to that reading, to
        try an action's `until` without the sensor.
        """
        why = self._tool_refused()
        if why:
            return False, why
        name, _, value = argument.partition("=")
        name, value = name.strip(), value.strip().lower()
        if not name or not value:
            return False, "use channel=value, e.g. jaw=25"
        if value in ("true", "on", "yes"):
            number = 1.0
        elif value in ("false", "off", "no"):
            number = 0.0
        else:
            try:
                number = float(value)
            except ValueError:
                return False, f"'{value}' is not a value: a number, or true / false"
        req = ToolCommand.Request()
        req.channel = name
        req.value = number
        return self._call("tool", req)

    def _act_tool_save(self, source, argument=""):
        """Save a sheet of the tool library: `name\\n<the sheet's YAML>`.

        The first line is the name, `name|previous` when the sheet had another
        name (a rename, or the sheet being edited). tool_manager checks it
        again before writing: a sheet with errors is not saved.
        """
        head, _, text = argument.partition("\n")
        name, _, previous = head.partition("|")
        if not name.strip():
            return False, "the sheet needs a name"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_SAVE
        req.name, req.previous, req.text = name.strip(), previous.strip(), text
        return self._call("tool_edit", req)

    def _act_tool_delete(self, source, argument=""):
        """Delete a sheet of the tool library. Not the fitted one."""
        if not argument.strip():
            return False, "say which tool"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_DELETE
        req.name = argument.strip()
        return self._call("tool_edit", req)

    def _act_tool_save_action(self, source, argument=""):
        """Add an action to the fitted tool: its outputs as they are now.

        How positions are made: move the sliders, then name what they show.
        """
        if not argument.strip():
            return False, "the action needs a name"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_SAVE_ACTION
        req.name = argument.strip()
        return self._call("tool_edit", req)

    def _act_set_tool(self, source, argument=""):
        """Fit a tool, or remove the one fitted with an empty argument.

        Not cosmetic: the tool sets the working point every routine was taught
        against, so swapping one changes where every taught point IS. It also
        changes what the wrist has to hold.
        """
        why = self._tool_refused(changing=True)
        if why:
            return False, why
        # A teaching session is for the tool it started with: its points are
        # postures of the arm with that tool on (routine_manager's tool_ref.py).
        teach = getattr(self, "_teach", None)
        if teach is not None and teach.active and teach.steps:
            return False, ("a teaching session holds points taught with this tool: "
                           "finish it or discard it before changing the tool")
        if teach is not None and teach.pending:
            return False, ("an unfinished teaching draft was left with this tool: "
                           "resume and finish it, or discard it, before changing the tool")
        req = SetTool.Request()
        req.name = argument
        return self._call("set_tool", req)
