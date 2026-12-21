# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The pad's forbidden signal topics contain the routine logic's own.

signals.py keeps a copy of barc_routine_logic.header.FORBIDDEN_PUB_TOPICS and
FORBIDDEN_PUB_PREFIXES (plus the pad's namespace). A topic added there must be
added here, or a button could publish on it.
"""

import pytest

from barc_gamepad_driver import signals

header = pytest.importorskip("barc_routine_logic.header")


def test_topics_contain_routine_logic_topics():
    missing = [t for t in header.FORBIDDEN_PUB_TOPICS
               if t not in signals.SIGNAL_FORBIDDEN_TOPICS]
    assert not missing, f"add to SIGNAL_FORBIDDEN_TOPICS: {missing}"


def test_prefixes_contain_routine_logic_prefixes():
    missing = [p for p in header.FORBIDDEN_PUB_PREFIXES
               if p not in signals.SIGNAL_FORBIDDEN_PREFIXES]
    assert not missing, f"add to SIGNAL_FORBIDDEN_PREFIXES: {missing}"
