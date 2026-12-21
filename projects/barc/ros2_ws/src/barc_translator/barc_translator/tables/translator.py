# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of barc_translator, in each language.

The key of each entry is the English text the node writes, exactly as it
writes it, with `{}` where it drops a value in; `_e` builds the entry with its
Spanish. The catalog joins this table with the others (catalog.py).
"""

from barc_translator.tables.entry import _e

ENTRIES = [
    _e("barc_translator ready; {} entries, languages: {}",
       "barc_translator listo; {} entradas, idiomas: {}"),
]
