# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The ~/edit_tool service: check, save, rename, delete a sheet; save the outputs
as an action.

READS   _fitted _lock _log _sheets _spec
WRITES  _fitted
CALLS   _load_model (LibraryMixin), _out_target (ChannelsMixin), _outputs (ChannelsMixin),
        _path (LibraryMixin), _refit (FittingMixin), _scan (LibraryMixin),
        _validate (LibraryMixin), _write (LibraryMixin)
"""

import os

from barc_interfaces.msg import EventLog
from barc_interfaces.srv import EditTool

from barc_tool_manager import tool_schema as schema


class EditingMixin:
    """Changing the library from the editor."""

    # ---- The ~/edit_tool service ----
    def _srv_edit(self, req, res):
        """Check, save or delete a sheet. A refusal to CHANGE the library is
        logged; a check is not: the editor asks one at every pause in typing."""
        res = self._edit(req, res)
        if not res.success and req.op != EditTool.Request.OP_VALIDATE:
            first = f" -- {res.errors[0]}" if res.errors else ""
            self._log(EventLog.LEVEL_WARN, f"{res.message}{first}")
        return res

    def _edit(self, req, res):
        """Send an ~/edit_tool request to the handler of its operation."""
        op = req.op
        if op in (EditTool.Request.OP_VALIDATE, EditTool.Request.OP_SAVE):
            return self._edit_save(req, res, save=(op == EditTool.Request.OP_SAVE))
        if op == EditTool.Request.OP_DELETE:
            return self._edit_delete(req, res)
        if op == EditTool.Request.OP_SAVE_ACTION:
            return self._edit_save_action(req, res)
        res.success, res.message = False, "unknown operation"
        return res

    def _edit_save(self, req, res, save):
        """Check the sheet text and, when `save` is set and it is right, write it.

        A rename removes the old file; the folder is read again, and the sheet
        is fitted again when it is the fitted one.
        """
        name = req.name.strip()
        # Every name but the one the sheet had: saving over itself is not a
        # clash, a new sheet or a rename onto another tool's name is.
        others = [n for n in self._sheets if n != req.previous]
        sheet, errors = schema.load_text(req.text)
        if not errors:
            errors = self._validate(name, sheet, others)
        if not errors:
            errors = self._load_model(sheet)[1]
        res.errors = errors
        if errors:
            res.success = False
            res.message = (f"the sheet of '{name}' has {len(errors)} error(s)" if save
                           else "the sheet has errors")
            return res
        if not save:
            res.success, res.message = True, "the sheet is right"
            return res
        try:
            self._write(name, req.text if req.text.endswith("\n") else req.text + "\n")
            if req.previous and req.previous != name and os.path.isfile(self._path(req.previous)):
                os.remove(self._path(req.previous))
        except OSError as exc:
            res.success, res.message = False, f"cannot write the sheet: {exc}"
            return res
        renamed_fitted = req.previous and req.previous == self._fitted and req.previous != name
        self._scan(force=True)
        if renamed_fitted:
            with self._lock:
                self._fitted = name
        if self._fitted == name:
            self._refit()
        res.success = True
        res.message = (f"'{req.previous}' saved as '{name}'"
                       if req.previous and req.previous != name else f"'{name}' saved")
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _edit_delete(self, req, res):
        """Delete a sheet from the library; the fitted one cannot be deleted."""
        name = req.name.strip()
        if name not in self._sheets:
            res.success, res.message = False, f"no tool '{name}' in the library"
            return res
        if name == self._fitted:
            res.success, res.message = False, f"'{name}' is fitted: remove it first"
            return res
        try:
            os.remove(self._path(name))
        except OSError as exc:
            res.success, res.message = False, f"cannot delete the sheet: {exc}"
            return res
        self._scan(force=True)
        res.success, res.message = True, f"'{name}' deleted"
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    # ---- Saving the outputs as an action ----
    def _edit_save_action(self, req, res):
        """Add an action to the fitted sheet that sets every output to where it is.

        The new sheet is checked before it is written; the fitted tool is
        fitted again from it.
        """
        name = req.name.strip()
        if not self._fitted:
            res.success, res.message = False, "no tool fitted"
            return res
        if not schema.NAME.match(name) or name in schema.RESERVED:
            res.success, res.message = False, "an action's name is letters, digits, - and _"
            return res
        if name in ((self._spec.get("actions") or {})):
            res.success, res.message = False, f"'{self._fitted}' already has an action '{name}'"
            return res
        values = {}
        for ch_name, ch in self._outputs().items():
            v = self._out_target(ch_name)
            if v is None:
                continue
            values[ch_name] = bool(v) if ch.get("signal") == "digital" else round(v, 3)
        if not values:
            res.success = False
            res.message = "no output has a value yet: move them first"
            return res
        text, kept = schema.add_action(self._sheets[self._fitted]["text"], name, values)
        sheet, errors = schema.load_text(text)
        errors = errors or self._validate(self._fitted, sheet)
        if errors:
            res.success, res.errors = False, errors
            res.message = f"the action would leave the sheet of '{self._fitted}' wrong"
            return res
        try:
            self._write(self._fitted, text)
        except OSError as exc:
            res.success, res.message = False, f"cannot write the sheet: {exc}"
            return res
        self._scan(force=True)
        self._refit()
        res.success = True
        res.message = (f"action '{name}' added to '{self._fitted}'" if kept else
                       f"action '{name}' added to '{self._fitted}'; its sheet was written "
                       f"again whole and lost its comments")
        self._log(EventLog.LEVEL_INFO, res.message)
        return res
