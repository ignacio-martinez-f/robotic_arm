# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""How one entry of a table is written."""


def _e(key, es):
    """One entry: the node's English text, which is also its key, and its Spanish.
    """
    return (key, {"es": es, "en": key})
