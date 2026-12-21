# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine's value as text, for whoever watches it run: the Routines tab
and `barc_cmd.sh status`, through /routine_values.

In the units the routine's own expressions use, so that what is read on the
screen is what a condition compares: metres for a pose's x, y, z, degrees for
its angles and joints. Nothing is converted for display, on purpose: a value
shown in mm next to a condition written in m would be read as a mismatch.
"""

from barc_routine_logic.expr import UNKNOWN

POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")


def _number(v):
    """A number as short text: whole values without a decimal point."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if v != v:                       # NaN
        return "nan"
    if v == int(v) and abs(v) < 1e9:
        # One number type in the language: a counter at 3.0 reads 3.
        return str(int(v))
    return f"{v:.4g}" if abs(v) >= 1e-3 else f"{v:.3g}"


def show(value):
    """(text, known). Unknown is ("", False): a signal never heard or stale,
    an output not sent yet, a variable without a value."""
    if value is UNKNOWN or value is None:
        return "", False
    if isinstance(value, (bool, int, float)):
        return _number(value), True
    if isinstance(value, str):
        return f'"{value}"', True
    if isinstance(value, dict):
        parts = []
        for k in POSE_KEYS:
            v = value.get(k)
            if v is not None:
                parts.append(f"{k} {v:.3f}" if k in ("x", "y", "z") else f"{k} {v:.1f}")
        if value.get("hit") is not None:
            parts.append("hit" if value["hit"] else "no hit")
        if not parts:
            return "", False
        return " ".join(parts), True
    return str(value), True
