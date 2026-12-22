# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""How a text is matched against the catalog and translated.

Pure logic, with no ROS in it: `Translator` compiles `catalog.ENTRIES` and
answers one text at a time. The node (translator_node.py) wraps it in a service.
"""

import re

from barc_translator.catalog import ENTRIES, FIRMWARE_ENTRIES

# How deep a value inside a hole is translated in turn. mode_manager writes
# "connecting over SIM: <link_manager's detail>", and that detail is a sentence
# of the catalog itself; two levels cover every nesting the nodes produce, and
# the limit keeps a pathological text from recursing without end [levels].
MAX_DEPTH = 2


class Translator:
    """The catalog, compiled once.

    Entries without holes go to a dict: they are nearly all the traffic and
    resolve in one lookup. Entries with `{}` become regular expressions anchored
    end to end. Those of the firmware tables (FIRMWARE_ENTRIES) are tried first:
    a firmware line is written there as the firmware builds it, and must not
    fall into a node's general pattern such as "{} refused: {}". Within each
    group, the one with the most fixed text is tried first. Unanchored, or tried
    in the wrong order, "routine '{}' started" would swallow "routine 'x'
    started, cycling" and answer one for the other. At equal fixed text, the
    catalog order decides.

    A value in a hole comes back untouched, unless it is itself a text of the
    catalog: then it is translated too, which is what lets a node quote another
    node's sentence. Routine names, joint names and numbers are not in the
    catalog, so they come back as they went in.
    """

    def __init__(self):
        """Splits ENTRIES into the exact dict and the anchored patterns: the
        firmware's first, then the rest, each longest first."""
        firmware = {key for key, _ in FIRMWARE_ENTRIES}
        self._exact = {}
        patterns = []
        for key, texts in ENTRIES:
            if "{}" not in key:
                self._exact[key] = texts
                continue
            pieces = [re.escape(p) for p in key.split("{}")]
            fixed = len(key) - 2 * key.count("{}")
            rank = (key not in firmware, -fixed)
            patterns.append((rank, re.compile("^" + "(.+?)".join(pieces) + "$"), texts))
        # sorted() is stable: at equal rank, the catalog order decides.
        self._patterns = [(rx, texts) for _, rx, texts in
                          sorted(patterns, key=lambda p: p[0])]

    def __call__(self, text, language, depth=0):
        """Translates `text` into `language`: (translated text, whether it was recognised).

        `depth` is the nesting level of the call, for the MAX_DEPTH limit.
        """
        texts = self._exact.get(text)
        if texts is not None:
            return texts.get(language, text), language in texts

        for rx, texts in self._patterns:
            m = rx.match(text)
            if not m:
                continue
            template = texts.get(language)
            if template is None:
                return text, False
            values = []
            for value in m.groups():
                if depth < MAX_DEPTH:
                    inner, known = self(value, language, depth + 1)
                    value = inner if known else value
                values.append(value)
            parts = template.split("{}")
            out = parts[0]
            for value, rest in zip(values, parts[1:]):
                out += value + rest
            return out, True

        return text, False
