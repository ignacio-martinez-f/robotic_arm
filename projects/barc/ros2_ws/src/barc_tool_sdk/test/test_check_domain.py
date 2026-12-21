# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The ROS domain a check picks: held for the check, free again once released."""

from barc_tool_sdk import check


def test_two_picks_held_together_differ(tmp_path):
    a = check.pick_domain(str(tmp_path))
    b = check.pick_domain(str(tmp_path))
    try:
        assert a.domain != b.domain
        assert a.domain == check.DOMAIN_FIRST
        assert b.domain == check.DOMAIN_FIRST + 1
    finally:
        a.release()
        b.release()


def test_released_domain_is_reused(tmp_path):
    a = check.pick_domain(str(tmp_path))
    first = a.domain
    a.release()
    b = check.pick_domain(str(tmp_path))
    try:
        assert b.domain == first
    finally:
        b.release()
