# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Finishing a teaching session never writes over a broken file of the library.

The file of a routine that does not read is the only copy of whatever it held,
so finishing a session under its name is refused, `overwrite` set or not, and
the file is left byte for byte as it was. The mixins are driven without a node:
no ROS graph is needed to call _teach.
"""

import logging
import threading
from types import SimpleNamespace

from barc_interfaces.srv import TeachCommand

from barc_routine_manager.library import LibraryMixin
from barc_routine_manager.routine import DRAFT_NAME, Routine
from barc_routine_manager.teaching import TeachingMixin


class _Session(LibraryMixin, TeachingMixin):
    """The library and the teaching session, with only what they touch."""

    def __init__(self, library, draft_file):
        self._path = str(library)
        self._default_path = str(library)
        self._draft_file = str(draft_file)
        self._lock = threading.Lock()
        self._routines = {}
        self._broken = {}
        self._origin_name = self._origin_folder = ""
        self._cursor = 0
        self._draft = Routine(name=DRAFT_NAME,
                              points=[{"name": "p1", "x": 0.1, "y": 0.0, "z": 0.2}])

    def get_logger(self):
        return logging.getLogger("test_finish_broken")

    def _publish_catalogue(self):
        pass


def _finish(session, name, overwrite):
    Op = TeachCommand.Request
    req = SimpleNamespace(operation=Op.OP_FINISH, name=name, folder="",
                          description="", overwrite=overwrite)
    res = SimpleNamespace(success=True, message="", path="")
    session._teach(req, res, req.operation, Op)
    return res


def test_finishing_over_a_broken_file_is_refused(tmp_path):
    library = tmp_path / "routines"
    library.mkdir()
    broken = library / "x.yaml"
    broken.write_bytes(b"name: [x\npoints: {\n")
    session = _Session(library, tmp_path / "draft.yaml")
    session._rescan()
    assert "x" in session._broken

    res = _finish(session, "x", overwrite=True)

    assert res.success is False
    assert res.message.startswith("'x' cannot be read: ")
    assert broken.read_bytes() == b"name: [x\npoints: {\n"
    assert session._draft is not None
