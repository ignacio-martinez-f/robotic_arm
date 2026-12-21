# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The ~/command service: running an action (on pins or forwarded to an external
tool's node), setting a channel by hand.

READS   _busy _ext _fitted _in _lock _log _sim _spec _stop_count
WRITES  _busy _forced _in _last_action _last_msg _last_ok _last_values
CALLS   _clamp (ChannelsMixin), _inputs (ChannelsMixin), _is_external (FittingMixin),
        _move_time (ChannelsMixin), _outputs (ChannelsMixin), _own_action (OwnActionMixin),
        _publish_state (MessagesMixin), _set_outputs (ChannelsMixin),
        _settle_gz (ModelViewMixin)
"""

import threading
import time

from rclpy.duration import Duration

from barc_interfaces.msg import EventLog

from barc_tool_manager import tool_schema as schema


# How often an `until` looks.
POLL = 0.05


class ActionsMixin:
    """Running the tool's actions."""

    # ---- The ~/command service ----
    def _srv_command(self, req, res):
        """Run an action or set a channel; every refusal is logged here.

        _run logs the outcome of what it runs, and this logs what never got
        that far, so the door does not have to (SELF_LOGGING_CLIENTS there):
        one line per refusal, wherever it came from.
        """
        res = self._command(req, res)
        if not res.success and not res.action:
            self._log(EventLog.LEVEL_WARN, res.message)
        return res

    def _command(self, req, res):
        """Work out what a ~/command request means and start it.

        A named channel is set by hand; otherwise the action (or the tool's
        own, when none is named) is checked, its argument resolved, and it runs
        in a worker thread or, with wait_for_completion, in the caller's.
        """
        if not self._fitted:
            res.success, res.message = False, "no tool fitted"
            return res
        if req.channel:
            return self._by_hand(req, res)

        actions = {k: v for k, v in ((self._spec.get("actions") or {}).items())
                   if k not in schema.RESERVED}
        if not req.action:
            # No action named: the tool's own, chosen HERE. The caller only
            # says "the tool", and which action that is depends on the tool
            # fitted and on what it did last, both of which this node knows.
            own, why = self._own_action(actions)
            if own is None:
                res.success, res.message = False, why
                res.supported = list(actions)
                return res
            req.action = own
        if req.action not in actions:
            res.success = False
            res.message = f"'{self._fitted}' does not support '{req.action}'"
            res.supported = list(actions)
            return res

        # The argument: given, or the action's default. An action that takes
        # none refuses a value, except 0: routine steps carry a 0 value.
        act = actions[req.action]
        if self._is_external():
            return self._command_external(req, res, act)
        arg = schema.action_arg(act, self._outputs())
        if arg is None and req.has_value and req.value != 0.0:
            res.success = False
            res.message = f"'{req.action}' takes no value"
            return res
        targets, why = schema.resolve_steps(act, self._outputs(),
                                            req.value if req.has_value else None)
        if targets is None:
            res.success, res.message = False, f"'{req.action}' {why}"
            return res
        if arg is not None:
            res.has_value = True
            res.value = float(req.value) if req.has_value else float(arg["default"])

        with self._lock:
            if self._busy:
                res.success, res.message = False, "the tool is still busy"
                return res
            self._busy = True
        self._publish_state()
        res.action = req.action
        if req.wait_for_completion:
            ok, msg = self._run(req.action, act, targets)
            res.success, res.message = ok, msg
        else:
            threading.Thread(target=self._run, args=(req.action, act, targets),
                             daemon=True).start()
            res.success, res.message = True, f"'{req.action}' started on '{self._fitted}'"
        return res

    def _command_external(self, req, res, act):
        """An external tool's action: its value checked here, the work its node's."""
        arg = schema.action_arg(act, {})
        if arg is None and req.has_value and req.value != 0.0:
            res.success, res.message = False, f"'{req.action}' takes no value"
            return res
        value = None
        if arg is not None:
            _targets, why = schema.resolve_set(act, {}, req.value if req.has_value else None)
            if why:
                res.success, res.message = False, f"'{req.action}' {why}"
                return res
            value = float(req.value) if req.has_value else float(arg["default"])
            res.has_value, res.value = True, value
        ext = self._ext
        if ext is None or not ext.ready:
            res.success = False
            res.message = ext.why_not_ready() if ext is not None else \
                f"'{self._fitted}' is not ready (its node is not started yet)"
            return res
        with self._lock:
            if self._busy:
                res.success, res.message = False, "the tool is still busy"
                return res
            self._busy = True
        self._publish_state()
        res.action = req.action
        if req.wait_for_completion:
            ok, msg, values = self._run_external(req.action, value)
            res.success, res.message, res.values = ok, msg, values
        else:
            threading.Thread(target=self._run_external, args=(req.action, value),
                             daemon=True).start()
            res.success, res.message = True, f"'{req.action}' started on '{self._fitted}'"
        return res

    # ---- Running an action ----
    def _run_external(self, name, value):
        """Run an action on the external tool's node and record how it ended.

        Returns (ok, message, values); the values are what the node reported.
        """
        ext = self._ext
        try:
            ok, msg, values = ext.run(name, value) if ext is not None else \
                (False, f"'{name}': the tool was removed", [])
        except Exception as exc:          # the node's side failing in a way not foreseen
            ok, msg, values = False, f"'{name}' failed on '{self._fitted}': {exc}", []
        if ok and values:
            msg += ": " + ", ".join(_value_text(v) for v in values)
        with self._lock:
            self._busy = False
            self._last_action, self._last_ok = name, ok
            self._last_msg = "" if ok else msg
            self._last_values = values
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        self._publish_state()
        return ok, msg, values

    def _run(self, name, act, steps=None):
        """One action, in order: set, then, squeeze, until, wait. (ok, message).

        steps: what it sets, in order, its argument already put in
        (schema.resolve_steps); None: the sheet's as written.
        """
        ok, msg = True, f"'{name}' done on '{self._fitted}'"
        stops = self._stop_count
        stopped = (f"'{name}' stopped on '{self._fitted}': the stop latched, each output "
                   "did its on_estop")
        try:
            if steps is None:
                steps, _why = schema.resolve_steps(act, self._outputs(), None)
            for targets in self._with_squeeze(act, steps or []):
                if self._stop_count != stops:
                    ok, msg = False, stopped
                    break
                targets = {k: self._clamp(self._outputs()[k], v) for k, v in targets.items()}
                if not targets:
                    continue
                took = self._move_time(targets)
                self._set_outputs(targets)
                self._publish_state()
                self._sleep(took)
                self._settle_gz()
            until = act.get("until") or {}
            if ok and self._stop_count != stops:
                ok, msg = False, stopped
            if ok and until:
                timeout = float(act.get("timeout", schema.DEFAULT_TIMEOUT))
                start = time.monotonic()
                while not all(self._condition(k, v) for k, v in until.items()):
                    if self._stop_count != stops:
                        ok, msg = False, stopped
                        break
                    if time.monotonic() - start > timeout:
                        waited = ", ".join(
                            f"{k} {str(v).lower() if isinstance(v, bool) else v}"
                            for k, v in until.items())
                        ok = False
                        msg = (f"'{name}' on '{self._fitted}' gave up after "
                               f"{timeout:g} s waiting for {waited}")
                        break
                    time.sleep(POLL)
            if ok:
                self._sleep(float(act.get("wait", 0.0)))
        except Exception as exc:     # a sheet that read right and still fails
            ok, msg = False, f"'{name}' failed on '{self._fitted}': {exc}"
        with self._lock:
            self._busy = False
            self._last_action, self._last_ok = name, ok
            self._last_msg = "" if ok else msg
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        self._publish_state()
        return ok, msg

    def _with_squeeze(self, act, steps):
        """The steps of an action with its squeeze (`squeeze_us`) as one more:
        each servo it names pushed on from where the last step left it."""
        sq = (act or {}).get("squeeze_us") or {}
        if not sq or not steps:
            return list(steps)
        last = {}
        for targets in steps:
            last.update(targets)
        outs = self._outputs()
        push = {ch: schema.squeezed(outs[ch], self._clamp(outs[ch], last[ch]), us)
                for ch, us in sq.items() if ch in last and ch in outs}
        return list(steps) + ([push] if push else [])

    # ---- One channel by hand ----
    def _by_hand(self, req, res):
        """One channel set by hand: an output, or a simulated input forced."""
        name = req.channel
        res.action = ""
        if name in self._outputs():
            with self._lock:
                if self._busy:
                    res.success, res.message = False, "the tool is still busy"
                    return res
            ch = self._outputs()[name]
            value = self._clamp(ch, req.value)
            took = self._move_time({name: value})
            self._set_outputs({name: value})
            self._publish_state()
            if req.wait_for_completion:
                self._sleep(took)
            res.success = True
            res.message = f"{name} sent to {self._show(ch, value)}"
            return res
        if name in self._inputs():
            # Forcing is the simulator's: on the real arm an input is read.
            if not self._sim:
                res.success = False
                res.message = ("an input is forced only in the simulator: on the real "
                               "arm it is read")
                return res
            ch = self._inputs()[name]
            with self._lock:
                self._in[name] = self._clamp(ch, req.value)
                self._forced.add(name)
            self._publish_state()
            res.success = True
            res.message = f"{name} forced to {self._show(ch, self._in[name])}"
            return res
        res.success = False
        res.message = f"'{self._fitted}' has no channel '{name}'"
        res.supported = list(self._outputs()) + list(self._inputs())
        return res

    @staticmethod
    def _show(ch, value):
        if ch.get("signal") == "digital":
            return ch.get("when_active", "active") if value else \
                ch.get("when_inactive", "inactive")
        return f"{value:g} {ch.get('unit', '')}".strip()

    # ---- Waiting ----
    def _condition(self, name, cond):
        """Whether the input `name` meets the `until` condition `cond` now.

        A digital input is compared with a boolean; an analog one with a
        comparison text such as "< 30". An input never read does not meet it.
        """
        ch = self._inputs()[name]
        value = self._in.get(name)
        if value is None:
            return False
        if ch.get("signal") == "digital":
            return bool(value) == bool(cond)
        m = schema.CONDITION.match(str(cond))
        if not m:
            return False
        op, ref = m.group(1), float(m.group(2))
        return {"<": value < ref, "<=": value <= ref, ">": value > ref,
                ">=": value >= ref, "==": abs(value - ref) < 1e-9}[op]

    def _sleep(self, seconds):
        if seconds > 0:
            self.get_clock().sleep_for(Duration(nanoseconds=int(seconds * 1e9)))


def _value_text(v):
    shown = v.text or f"{v.value:g}"
    return f"{v.name} {shown}" + (f" {v.unit}" if v.unit else "")
