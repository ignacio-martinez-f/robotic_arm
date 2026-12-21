# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which action one press of "the tool" means: the toggle pair, and whether an
action would change nothing.

READS   _fitted _last_action _spec
WRITES  nothing
CALLS   _clamp (ChannelsMixin), _is_external (FittingMixin), _out_target (ChannelsMixin),
        _outputs (ChannelsMixin), _with_squeeze (ActionsMixin)
"""

from barc_tool_manager import tool_schema as schema


# How close an output must be to where an action sets it for that action to
# change nothing (the toggle's choice, _already_there), in the output's unit.
TOGGLE_TOLERANCE = 1e-3


class OwnActionMixin:
    """Choosing the action "the tool" stands for."""

    # ---- The tool's own action ----
    def _toggle_pair(self, actions):
        """The sheet's `toggle` pair, both of them actions it has; else []."""
        toggle = [str(a) for a in
                  ((self._spec or {}).get("actions") or {}).get("toggle") or []
                  if a in actions]
        return toggle if len(toggle) == 2 else []

    def _own_action(self, actions):
        """The action one press of "the tool" means now: (name, None) or (None, why).

        A tool that declares `toggle` alternates between its two. A tool on
        pins goes by WHERE ITS OUTPUTS ARE: the second when the first would
        change nothing (its outputs already where it sets them), the first
        otherwise. So a gripper that starts closed -- an output never set
        stands at the low end of its range, which is where Gazebo spawns the
        jaws and where the view draws them -- opens on the first press, and a
        jaw set by hand counts as well as one set by an action. An external
        tool's outputs are its node's, so it goes by the last action it did:
        the other one, the first from rest. A tool with a single action does
        that one. A tool with none has nothing to actuate, and one with
        several and no `toggle` cannot be guessed: both refuse and say why.
        """
        toggle = self._toggle_pair(actions)
        if toggle:
            if self._is_external():
                return (toggle[1] if self._last_action == toggle[0] else toggle[0]), None
            return (toggle[1] if self._already_there(actions[toggle[0]]) else toggle[0]), None
        if len(actions) == 1:
            return next(iter(actions)), None
        if not actions:
            return None, f"'{self._fitted}' has nothing to actuate"
        return None, (f"'{self._fitted}' has no action of its own: say which "
                      f"({', '.join(actions)})")

    def _already_there(self, act):
        """Whether an action on pins would change nothing: every output it sets
        is already set there (an argument at its default). An output never
        set, or left with no pulse, counts at the low end of its range."""
        outs = self._outputs()
        steps, _why = schema.resolve_steps(act, outs, None)
        targets = {}
        for step in self._with_squeeze(act, steps or []):
            targets.update(step)
        if not targets:
            return False
        for name, value in targets.items():
            ch = outs[name]
            now = self._out_target(name)
            if now is None:
                now = self._clamp(ch, (ch.get("range") or [0.0])[0]) \
                    if ch.get("signal") != "digital" else 0.0
            if abs(self._clamp(ch, value) - float(now)) > TOGGLE_TOLERANCE:
                return False
        return True
