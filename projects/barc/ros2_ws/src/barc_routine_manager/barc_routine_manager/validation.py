# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Whether a step of a routine will work: limits, coordinates, tool steps.

READS   _joint_names  _lower  _upper  _library
WRITES  -
CALLS   -
"""


class ValidationMixin:
    """Checks a routine step against the model and the tool."""

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------
    def _check_step(self, d, routine=None):
        """Return a reason this step will not work, or '' if it is fine.

        Only what arithmetic can settle. Whether a PROGRAMMED pose is reachable
        needs the kinematics, which this node does not have; motion_controller
        checks those before it starts and reports them the same way."""
        if d.get("action"):
            # Against the sheet of the routine's OWN tool, fitted or not: the
            # routine runs with that one or not at all.
            tool = routine.tool if routine is not None else None
            action = str(d.get("action"))
            if tool is None:
                return ""
            if not tool:
                return f"the routine is for no tool: there is nothing to run '{action}' on"
            entry = (self._library or {}).get(tool)
            if entry is None or not entry["valid"]:
                return ""
            if action not in entry["actions"]:
                return f"'{tool}' has no action '{action}'"
            return _value_problem(action, entry["args"].get(action), d.get("value"))

        positions = d.get("joint_positions")
        if not positions:
            if d.get("position") is None and d.get("orientation_rpy") is None:
                return "says neither where to go nor how to turn"
            # The curvilinear systems are frozen: motion_controller converts
            # neither and refuses the routine when it starts. Said here, the
            # point shows as unusable before anybody presses play.
            system = str(d.get("coordinates", "CARTESIAN")).upper()
            if d.get("position") is not None and system != "CARTESIAN":
                return f"{system} coordinates are not supported"
            return ""

        if len(positions) != len(self._joint_names):
            return (f"has {len(positions)} joint values, the model has "
                    f"{len(self._joint_names)}")
        for name, q, lo, hi in zip(self._joint_names, positions, self._lower, self._upper):
            if q < lo or q > hi:
                return (f"{name} at {q * 57.2958:.1f} deg, outside "
                        f"[{lo * 57.2958:.1f}, {hi * 57.2958:.1f}]")
        return ""


def _value_problem(action, arg, value):
    """Why a tool step's value does not fit its action's argument; '' if it does.

    arg: the action's ToolArg, None when the library does not say. A step
    may carry value 0.0 on an action that takes none: that 0 is not a value.
    """
    if arg is None:
        return ""
    given = value is not None
    if given:
        try:
            value = float(value)
        except (TypeError, ValueError):
            return f"'{action}': '{value}' is not a number"
    if not arg.has_arg:
        if given and value != 0.0:
            return f"'{action}' takes no value"
        return ""
    if not given:
        if not arg.has_default:
            return f"'{action}' needs a value in {arg.unit}: it has no default"
        return ""
    if not arg.min - 1e-9 <= value <= arg.max + 1e-9:
        return (f"'{action}' {value:g} {arg.unit} is outside {arg.min:g} to "
                f"{arg.max:g} {arg.unit}")
    return ""
