# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The library folder: where it is, the scan, the broken files, the catalogue,
the reload, the atomic write, ~/list_routines and ~/set_library_path.

READS   _path  _lock  _broken  _default_path  _routines  _catalogue_seen
        _catalogue_pub  _log
WRITES  _catalogue_seen  _path  _routines  _broken
CALLS   _summary (ConversionsMixin)
"""

import os
import shutil
import tempfile

import yaml

from barc_utils.paths import resolve
from barc_interfaces.msg import EventLog, RoutineCatalogue, RoutineSummary

from barc_routine_manager.routine import _read_routine


class LibraryMixin:
    """The routine library folder: scan, catalogue, write, list and move it."""

    # ------------------------------------------------------------------
    # Library location
    # ------------------------------------------------------------------
    def _migrate_routes_folder(self):
        """Copy a `routes/` folder beside the library to `routines/`, once.

        Only for the data folder's own library, and only when routines/ does
        not exist and routes/ beside it does. The old folder is left as it
        is; the files inside are copied unchanged. Called once, at start.
        """
        if os.path.basename(os.path.normpath(self._default_path)) != "routines":
            return
        old = os.path.join(os.path.dirname(os.path.normpath(self._default_path)), "routes")
        if os.path.exists(self._default_path) or not os.path.isdir(old):
            return
        try:
            shutil.copytree(old, self._default_path)
            self.get_logger().info(f"routes are routines now: {old} copied to "
                                   f"{self._default_path}, and left as it was")
        except OSError as exc:
            self.get_logger().error(f"cannot copy {old} to {self._default_path}: {exc}")

    def _resolve_default_path(self, param):
        """The parameter, then BARC_ROUTINES_DIR, then the data folder.

        The order barc_utils.paths.resolve() gives every library. A wrong answer
        costs more here than an empty list: the first taught waypoint CREATES
        the directory (see _write), so the operator's routines would be saved
        into a tree nobody reads while the node reports none in theirs.
        """
        return resolve(param, "BARC_ROUTINES_DIR", "routines")

    def _rescan(self):
        """Load every routine in the library. Called on start and on a path change."""
        with self._lock:
            self._routines.clear()
            self._broken.clear()
            if not os.path.isdir(self._path):
                return 0
            for fn in sorted(os.listdir(self._path)):
                if not fn.endswith(".yaml"):
                    continue
                full = os.path.join(self._path, fn)
                stem = os.path.splitext(fn)[0]
                try:
                    routine = _read_routine(full)
                    if not routine.name:
                        routine.name = stem
                    routine.mtime = os.path.getmtime(full)
                    routine.file = full
                    self._routines[routine.name] = routine
                except Exception as exc:
                    # One unreadable file must not cost the whole library,
                    # and it must not vanish from it either.
                    self._mark_broken(stem, full, exc)
            return len(self._routines)

    def _mark_broken(self, name, path, exc):
        """List a file that does not read as broken, with why, and log it.
        Called by the scan and by the reload."""
        why = str(exc)
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            mtime = 0.0
        self._broken[name] = (why, mtime)
        self.get_logger().error(f"cannot read {os.path.basename(path)}: {why}")

    def _refuse_broken(self, name, res):
        """Refuse to touch a routine whose file does not read. True if refused."""
        if name not in self._broken:
            return False
        res.success = False
        res.message = f"'{name}' cannot be read: {self._broken[name][0]}"
        return True

    def _file_for(self, name):
        """The path a routine of this name has in the library."""
        return os.path.join(self._path, f"{name}.yaml")

    def _publish_catalogue(self, force=False):
        """Publish the catalogue when it has actually changed.

        Compared against what was last sent rather than published on a tick: a
        latched topic that repeats itself teaches subscribers to ignore it, and
        an interface redrawing a list twice a second for no reason is worse than
        one that redraws when something happened.
        """
        summaries = self._summaries()
        fingerprint = tuple((s.name, s.point_count, s.problem, s.tool,
                             s.tool_declared, s.tool_problem) for s in summaries)
        if not force and fingerprint == self._catalogue_seen:
            return
        self._catalogue_seen = fingerprint

        msg = RoutineCatalogue()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.library_path = self._path
        msg.routines = summaries
        self._catalogue_pub.publish(msg)

    def _summaries(self):
        """Every file in the library by name, the broken ones included."""
        out = [self._summary(r) for r in self._routines.values()]
        for name, (why, _) in self._broken.items():
            s = RoutineSummary()
            s.name = name
            s.problem = why
            out.append(s)
        return sorted(out, key=lambda s: s.name)

    def _watch_library(self):
        """Notice files appearing, changing or vanishing on their own.

        Routines are meant to be written by hand as well as taught, so a catalogue
        that only updated when somebody used a service would be stale exactly
        for the operator who edited a file in a text editor and went looking for
        it in the list.
        """
        self._refresh()
        self._publish_catalogue()

    def _refresh(self, name=None):
        """Re-read from disk anything that changed underneath us.

        Routines are meant to be written by hand as well as taught, so the file is
        the truth and this cache is only a copy. Without this a routine edited in
        an editor would keep serving the version loaded at startup, and the
        operator would be debugging a file the system never read."""
        if not os.path.isdir(self._path):
            return
        on_disk = {f[:-5] for f in os.listdir(self._path) if f.endswith(".yaml")}
        known = set(self._routines) | set(self._broken)

        # A file that appeared or vanished changes the catalogue, and so does
        # a broken one written again: it may read now.
        if on_disk != known or any(
                self._mtime(self._file_for(n)) != mtime
                for n, (_, mtime) in self._broken.items()):
            self._rescan()
            return

        targets = [name] if name else list(self._routines)
        for n in targets:
            routine = self._routines.get(n)
            if routine is None:
                continue
            if self._mtime(routine.file) <= routine.mtime:
                continue
            try:
                fresh = _read_routine(routine.file)
            except Exception as exc:
                # Edited into something that does not read: the file is the
                # truth, so the copy in memory goes and the file is listed as
                # broken instead of the old version being served.
                del self._routines[n]
                self._mark_broken(os.path.splitext(os.path.basename(routine.file))[0],
                                  routine.file, exc)
                continue
            fresh.name = fresh.name or n
            fresh.mtime = self._mtime(routine.file)
            fresh.file = routine.file
            self._routines[fresh.name] = fresh
            self.get_logger().info(f"'{fresh.name}' reloaded: the file changed")

    @staticmethod
    def _mtime(path):
        """Modification time of a file, 0.0 if it cannot be read."""
        try:
            return os.path.getmtime(path)
        except OSError:
            return 0.0

    def _write(self, routine):
        """Write a routine atomically.

        Straight to the file would leave a half-written routine if power drops
        mid-save, and losing a taught routine to a flicker is not acceptable when
        teaching one takes real time. Write elsewhere, then rename: the rename
        is atomic, so the file on disk is always a whole routine."""
        os.makedirs(self._path, exist_ok=True)
        target = self._file_for(routine.name)
        fd, tmp = tempfile.mkstemp(dir=self._path, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                yaml.safe_dump(routine.to_yaml(), fh, sort_keys=False,
                               allow_unicode=True, default_flow_style=False)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, target)
            routine.file = target
            routine.mtime = os.path.getmtime(target)
        except Exception:
            if os.path.exists(tmp):
                os.unlink(tmp)
            raise

    def _srv_list(self, req, res):
        """~/list_routines: the summaries of the library, optionally filtered
        by part of the name. Called by the screens."""
        self._refresh()
        res.routines = self._summaries()
        if req.name_filter:
            f = req.name_filter.lower()
            res.routines = [s for s in res.routines if f in s.name.lower()]
        res.success = True
        res.message = f"{len(res.routines)} routine(s)"
        return res

    def _srv_set_path(self, req, res):
        """~/set_library_path: point the node at another folder (the default
        when none is given) and rescan it. Called by the Routines tab."""
        new_path = (os.path.abspath(os.path.expanduser(req.path))
                    if req.path else self._default_path)

        if not os.path.isdir(new_path):
            if not req.create:
                res.success = False
                res.message = f"'{new_path}' does not exist (pass create to make it)"
                res.active_path, res.routines_found = self._path, len(self._routines)
                return res
            try:
                os.makedirs(new_path, exist_ok=True)
            except Exception as exc:
                res.success, res.message = False, f"cannot create '{new_path}': {exc}"
                res.active_path, res.routines_found = self._path, len(self._routines)
                return res

        # Nothing is moved or copied: the previous library stays put, so
        # switching away and back is not destructive.
        self._path = new_path
        n = self._rescan()
        res.success = True
        res.message = f"library at {new_path}: {n} routine(s)"
        res.active_path, res.routines_found = self._path, n
        self._log(EventLog.LEVEL_INFO, res.message)
        return res
