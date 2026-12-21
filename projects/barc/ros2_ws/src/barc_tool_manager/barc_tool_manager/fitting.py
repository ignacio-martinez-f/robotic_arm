# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which tool is fitted: ~/set_tool, fit, refit from an edited sheet, remove;
bringing an external tool's node up and down.

READS   _busy _estop _ext _fitted _forced _in _lock _log _mode _out _port_heard _real _sheets
        _sim _spec
WRITES  _ext _fitted _forced _in _initial_due _last_action _last_msg _last_ok _last_values
        _model _out _spec
CALLS   _publish_state (MessagesMixin), _publish_tcp (TcpMixin),
        _send_config (FirmwareDriverMixin), _state_msg (MessagesMixin),
        _try_initial (InitialMixin)
"""

from barc_tool_sdk import sheet as ext_sheet

from barc_interfaces.msg import EventLog, SystemState

from barc_tool_manager.external import ExternalTool


class FittingMixin:
    """Fitting a tool and taking it off."""

    # ---- The ~/set_tool service ----
    def _srv_set_tool(self, req, res):
        """Fit the named tool, or remove the fitted one when the name is empty.

        Refused while an action runs, with the stop latched, or with the arm in
        a mode other than IDLE or DISABLED.
        """
        # With the arm IDLE or DISABLED, whoever asks (the door says it first,
        # with its words), whatever drivers are on by hand (in manual work the
        # tool is changed disarmed); not with the stop still latched: release
        # it first. Before /system_state is heard there is nobody to ask:
        # tool_manager alone, in a test or a script.
        why = None
        if self._estop:
            why = "the stop is latched: release it first, then change the tool"
        elif self._mode is not None and self._mode not in (SystemState.MODE_IDLE,
                                                          SystemState.MODE_DISABLED):
            why = "the tool is changed only with the arm IDLE or DISABLED"
        with self._lock:
            if why is None and self._busy:
                why = "a tool action is running"
            if why is not None:
                res.success, res.message = False, why
                res.state = self._state_msg()
                self._log(EventLog.LEVEL_WARN, why)
                return res
        ok, msg = self._fit(req.name)
        res.success, res.message = ok, msg
        res.state = self._state_msg()
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        return res

    # ---- Fitting ----
    def _fit(self, name):
        """Fit `name`, or remove the tool when it is empty; (ok, message)."""
        if name:
            entry = self._sheets.get(name)
            if entry is None:
                return False, f"no tool '{name}' in the library"
            if entry["errors"]:
                return False, f"'{name}' has errors in its sheet: fix it first"
        self._stop_external()
        with self._lock:
            self._fitted = name or None
            self._spec = self._sheets[name]["sheet"] if name else None
            self._model = self._sheets[name].get("model") if name else None
            self._out = {}
            self._in = {}
            self._forced = set()
            self._last_action, self._last_ok, self._last_msg = "", True, ""
            self._last_values = []
            self._default_inputs()
            self._initial_due = bool(name)
        self._send_config()
        self._start_external()
        self._publish_tcp()
        self._publish_state()
        self._try_initial()
        if name and self._is_external():
            return True, f"fitted '{name}'; starting its node"
        return True, (f"fitted '{name}'" if name else "tool removed")

    # ---- An external tool's node ----
    def _is_external(self):
        return ext_sheet.is_external(self._spec or {})

    def _start_external(self):
        """The fitted external tool's node, up -- once the port is known."""
        if not self._fitted or not self._is_external() or self._ext is not None:
            return
        if not self._port_heard:
            return                    # _on_link starts it: `simulated` is the port's
        self._ext = ExternalTool(self, self._fitted, self._spec, self._sim, self._log,
                                 self._publish_state)

    def _stop_external(self):
        ext, self._ext = self._ext, None
        if ext is not None:
            ext.close()

    # ---- Fitting again from an edited sheet ----
    def _refit(self):
        """The fitted tool from its sheet again, keeping what its channels hold."""
        if self._is_external() or ext_sheet.is_external(self._sheets[self._fitted]["sheet"]):
            # Its node was started from the sheet as it was: again, from the edited one.
            self._stop_external()
        with self._lock:
            keep_out, keep_in, forced = dict(self._out), dict(self._in), set(self._forced)
            self._spec = self._sheets[self._fitted]["sheet"]
            self._model = self._sheets[self._fitted].get("model")
            outs = self._spec.get("outputs") or {}
            ins = self._spec.get("inputs") or {}
            self._out = {k: v for k, v in keep_out.items() if k in outs}
            self._default_inputs()
            self._in.update({k: v for k, v in keep_in.items() if k in ins})
            self._forced = {k for k in forced if k in ins}
        self._send_config()
        self._start_external()
        self._publish_tcp()
        self._publish_state()

    def _default_inputs(self):
        """What the simulated inputs read before anything is forced; on the
        firmware driver, unknown until the board says."""
        for name, ch in ((self._spec or {}).get("inputs") or {}).items():
            if self._real:
                self._in[name] = None
            elif ch.get("signal") == "digital":
                self._in[name] = 0.0
            else:
                self._in[name] = float(ch["range"][0])
