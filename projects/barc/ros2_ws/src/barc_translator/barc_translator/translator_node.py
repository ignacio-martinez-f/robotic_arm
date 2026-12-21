# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Translates what the system has already said, for whoever is going to show it.

It is a peripheral of the interfaces, not a part of the control: if it is not
there, interfaces show the original English and nothing else changes. Moving
the arm never waits on it.

WHY A NODE AND NOT A TABLE INSIDE THE GUI
  So the nodes stay out of it. The alternatives were a code per message, which
  every node and two message definitions would carry, or a language parameter
  per node, which means relaunching the whole system to change language. Here
  the cost lands in one place, and a third language is one more text per entry
  in `tables/` and one more code in `catalog.py`. Being outside, it serves any interface: a
  screen, a remote panel or an HTTP bridge ask the same service.

WHAT IT OWNS
  The compiled catalog (a `Translator`), and the set of texts it has already
  reported as unknown, so each one is reported once.

WHAT IT READS
  The catalog modules (`catalog.py` and `tables/`), once at startup. No topic.

WHAT IT SERVES
  ~/translate   barc_interfaces/Translate: a batch of finished texts and a
                language in, the same batch translated and a `known` per text
                out.

WHAT IT PUBLISHES
  /node_heartbeat, /ui/event_log (its startup line only).

WHAT IT DOES NOT DO
  It does not translate proper names nor the machine's vocabulary. And it does
  not guess: what it does not recognise goes back as it came, marked in
  `known`, so a gap shows as a gap instead of passing for a translation.

WHERE THINGS ARE
  translator_node.py  this file: the node, its service and `main`.
  matcher.py          `Translator`: how a text is matched against the catalog.
  catalog.py          the catalog: languages, the joined tables, the machine
                      words and node names, and `check()`.
  tables/             the texts, one module per node whose messages they hold.
"""

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_interfaces.msg import EventLog
from barc_interfaces.srv import Translate

from barc_translator.catalog import ENTRIES, LANGUAGES, check
from barc_translator.matcher import Translator


class TranslatorNode(Node):
    """The node: owns the compiled `Translator` and serves ~/translate."""

    # ---- Wiring: parameter, service, heartbeat, startup line ----
    def __init__(self):
        super().__init__("barc_translator")

        # Log each text that arrives and is not in the catalog, ONCE: if a node
        # repeats its line a hundred times the developer's log must not repeat
        # it a hundred times, but losing it would lose the list of what is left
        # to translate.
        self.declare_parameter("report_unknown", True)

        g = self.get_parameter
        self._report = bool(g("report_unknown").value)
        # What has been logged already, kept apart: a text may equal a code.
        self._reported_languages = set()
        self._reported_texts = set()
        self._log = EventLogger(self).log

        problems = check()
        for p in problems:
            self.get_logger().error(f"catalog: {p}")

        self._translate = Translator()

        cb = ReentrantCallbackGroup()
        self.create_service(Translate, "~/translate", self._srv_translate,
                            callback_group=cb)
        self._hb = Heartbeat(self, callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"barc_translator ready; {len(ENTRIES)} entries, "
                  f"languages: {', '.join(LANGUAGES)}")

    def _srv_translate(self, req, res):
        """Service ~/translate: translates a batch of texts into one language.

        Called by any interface. Fills `texts` and `known` in the order of the
        request; an unknown language or text goes back as it came.
        """
        language = req.language
        if language not in LANGUAGES and language not in self._reported_languages:
            self._reported_languages.add(language)
            self.get_logger().warning(
                f"unknown language '{language}'; the original text goes back. "
                f"Available: {', '.join(LANGUAGES)}")

        texts, known = [], []
        for text in req.texts:
            out, ok = self._translate(text, language)
            texts.append(out)
            known.append(ok)
            if not ok and self._report and text not in self._reported_texts:
                self._reported_texts.add(text)
                self.get_logger().info(f"untranslated: {text!r}")

        res.texts = texts
        res.known = known
        return res


def main(args=None):
    """Entry point (`barc_translator`): builds the node and spins until a signal."""
    rclpy.init(args=args)
    node = TranslatorNode()
    try:
        rclpy.spin(node)
    # A signal (Ctrl+C, stop.sh, a clock restart) ends the spin: a normal exit.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
