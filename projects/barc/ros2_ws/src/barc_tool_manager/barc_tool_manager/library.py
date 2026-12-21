# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The folder of sheets and the arm's ports: making a starter library, reading the
folder again when it changes, checking each sheet and its model; the 2 s timer.

READS   _arm_links _dir_stamp _examples _fitted _flange _lib_dir _lock _log _model _ports
        _ports_error _ports_file _sheets _spec
WRITES  _dir_stamp _indices _ports _ports_error _sheets
CALLS   _publish_library (MessagesMixin), _publish_state (MessagesMixin), _refit (FittingMixin),
        _try_initial (InitialMixin)
"""

import os
import shutil

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from barc_utils.tool_model import ModelError, ToolModel, arm_links
from barc_interfaces.msg import EventLog

from barc_tool_manager import firmware
from barc_tool_manager import tool_schema as schema


# The tool a machine gets when there are no examples to copy either: a gripper
# in the single-file format of tool_schema.migrate_legacy (a name and a time
# per action), migrated into a sheet.
FALLBACK_LEGACY = {
    "description": "AR4 servo gripper",
    "tcp_offset": [0.100, 0.0, 0.0], "tcp_rotation_rpy": [0.0, 0.0, 0.0],
    "mass": 0.076, "com_offset": 0.015,
    "actions": {"open": {"duration": 0.6}, "close": {"duration": 0.6}},
    "toggle": ["close", "open"],
}


class LibraryMixin:
    """The tool library on disk, kept read and checked."""

    # ---- The arm's ports and the folder ----
    def _load_ports(self):
        """Read the arm's ports file and work out which firmware pin is which port.

        A file that cannot be read leaves no ports, and every sheet is then
        refused with that reason; called once at startup.
        """
        try:
            with open(self._ports_file, encoding="utf-8") as fh:
                self._ports = schema.parse_ports(yaml.safe_load(fh))
            self._ports_error = ""
        except (OSError, ValueError, yaml.YAMLError) as exc:
            self._ports = None
            self._ports_error = f"the arm's ports cannot be read ({self._ports_file}): {exc}"
            self.get_logger().error(self._ports_error)
            return
        try:
            self._indices = firmware.port_indices(self._ports)
        except ValueError as exc:
            self._indices = None
            self.get_logger().error(f"{exc}: the firmware driver cannot configure the "
                                    "tool's ports")

    def _prepare_library(self):
        """Make the library folder when it is missing.

        A tools.yaml found beside it is migrated into sheets; otherwise the
        examples are copied in (and a one-gripper fallback if there are none).
        """
        if os.path.isdir(self._lib_dir):
            return
        try:
            os.makedirs(self._lib_dir, exist_ok=True)
        except OSError as exc:
            self.get_logger().error(f"cannot create {self._lib_dir}: {exc}")
            return
        legacy = os.path.join(os.path.dirname(self._lib_dir), "tools.yaml")
        readme = os.path.join(self._examples, "README.md")
        if os.path.isfile(readme):
            shutil.copy(readme, os.path.join(self._lib_dir, "README.md"))
        if os.path.isfile(legacy):
            try:
                with open(legacy, encoding="utf-8") as fh:
                    tools = (yaml.safe_load(fh) or {}).get("tools", {}) or {}
                for name, spec in tools.items():
                    sheet = schema.migrate_legacy(spec or {})
                    self._write(name, f"# {name}: migrated from tools.yaml\n\n"
                                      + schema.dump(sheet))
                os.replace(legacy, legacy + ".migrated")
                self._log(EventLog.LEVEL_INFO,
                          f"the tool library is now one file per tool in {self._lib_dir}; "
                          f"the old tools.yaml is kept as tools.yaml.migrated")
                return
            except (OSError, yaml.YAMLError) as exc:
                self.get_logger().error(f"cannot migrate {legacy}: {exc}")
        copied = 0
        if os.path.isdir(self._examples):
            for f in sorted(os.listdir(self._examples)):
                if f.endswith(".yaml"):
                    shutil.copy(os.path.join(self._examples, f),
                                os.path.join(self._lib_dir, f))
                    copied += 1
                elif os.path.isdir(os.path.join(self._examples, f)):
                    # A sheet's 3D model: the folder beside it that its
                    # `model` names (ar4_gripper/: the URDF and its meshes).
                    shutil.copytree(os.path.join(self._examples, f),
                                    os.path.join(self._lib_dir, f))
        if not copied:
            self._write("ar4_gripper", schema.dump(schema.migrate_legacy(FALLBACK_LEGACY)))
        self.get_logger().info(f"wrote a starter tool library in {self._lib_dir}")

    def _path(self, name):
        return os.path.join(self._lib_dir, f"{name}.yaml")

    def _write(self, name, text):
        """Write a sheet whole or not at all: a temporary file, then a rename."""
        tmp = self._path(name) + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(text)
        os.replace(tmp, self._path(name))

    def _stamp(self):
        try:
            return tuple(sorted((f, os.path.getmtime(os.path.join(self._lib_dir, f)))
                                for f in os.listdir(self._lib_dir) if f.endswith(".yaml")))
        except OSError:
            return ()

    # ---- Reading and checking the sheets ----
    def _scan(self, force=False):
        """Read the folder again if anything in it changed; True if it did."""
        stamp = self._stamp()
        if not force and stamp == self._dir_stamp:
            return False
        self._dir_stamp = stamp
        sheets = {}
        for f, mtime in stamp:
            name = f[:-len(".yaml")]
            try:
                with open(os.path.join(self._lib_dir, f), encoding="utf-8") as fh:
                    text = fh.read()
            except OSError as exc:
                sheets[name] = {"text": "", "sheet": None, "errors": [str(exc)]}
                continue
            sheet, errors = schema.load_text(text)
            if not errors:
                errors = self._validate(name, sheet)
            model = None
            if not errors:
                model, errors = self._load_model(sheet)
            sheets[name] = {"text": text, "sheet": sheet, "errors": errors, "model": model}
        with self._lock:
            self._sheets = sheets
        self._publish_library()
        return True

    def _validate(self, name, sheet, others=()):
        if self._ports is None:
            return [self._ports_error]
        return schema.validate(name, sheet, self._ports, others)

    def _read_arm_links(self):
        try:
            share = get_package_share_directory("barc_description")
            with open(os.path.join(share, "urdf", "arm_no_tool.urdf"), encoding="utf-8") as fh:
                return arm_links(fh.read())
        except (PackageNotFoundError, OSError):
            return set()

    def _load_model(self, sheet):
        """(ToolModel or None, errors): the sheet's model, read and checked.

        What tool_schema cannot see, because it reads no files: that the URDF
        is there and usable, and that each output's joint is one of its joints
        that moves on its own.
        """
        block = sheet.get("model")
        if not isinstance(block, dict):
            return None, []
        path = os.path.join(self._lib_dir, os.path.expanduser(block["urdf"]))
        try:
            model = ToolModel(path, self._arm_links)
        except ModelError as exc:
            return None, [f"model.urdf: {exc}"]
        errors = []
        movable = model.movable()
        for out, ch in (sheet.get("outputs") or {}).items():
            j = ch.get("joint") if isinstance(ch, dict) else None
            if isinstance(j, dict) and j.get("name") not in movable:
                errors.append(f"outputs.{out}.joint.name: '{j.get('name')}' is not a joint "
                              f"of the model that moves on its own; those are: "
                              + (", ".join(movable) or "none"))
        return (None if errors else model), errors

    # ---- Watching the folder ----
    def _tick(self):
        """The 2 s timer: read the folder again if it changed, then say the state.

        A sheet edited by hand fits the tool again when it is the fitted one;
        the sheet's `initial` action is tried; /tool_state goes out again.
        """
        if self._scan():
            # The fitted sheet edited by hand: fitted again from the edited one,
            # or left as it was if it no longer reads right.
            if self._fitted:
                entry = self._sheets.get(self._fitted)
                if entry is None:
                    self._log(EventLog.LEVEL_WARN,
                              f"the fitted tool's sheet '{self._fitted}' is gone; it stays "
                              f"fitted as it was read")
                elif not entry["errors"] and (entry["sheet"] != self._spec
                                              or self._model_changed(entry)):
                    self._refit()
                elif entry["errors"]:
                    self._log(EventLog.LEVEL_WARN,
                              f"the sheet of '{self._fitted}' has errors now; the tool "
                              f"stays fitted as it was read")
        self._try_initial()
        self._publish_state()

    def _model_changed(self, entry):
        """Whether the sheet's model, as read now, is not the one fitted."""
        new, old = entry.get("model"), self._model
        if new is None or old is None:
            return new is not old
        flange = self._flange
        return new.planner_fragment(flange) != old.planner_fragment(flange)
