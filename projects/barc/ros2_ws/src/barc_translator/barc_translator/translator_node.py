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
  the cost lands in one place, and a third language is one more column in
  `catalog.py`. Being outside, it serves any interface: a screen, a remote
  panel or an HTTP bridge ask the same service.

WHAT IT OWNS
  The compiled catalog, and the list of texts it has already reported as
  unknown, so each one is reported once.

READS
  catalog.py, once at startup.

SERVES
  ~/translate   barc_interfaces/Translate: a batch of finished texts and a
                language in, the same batch translated and a `known` per text
                out.

PUBLISHES
  /node_heartbeat, /ui/event_log (its startup line only).

WHAT IT DOES NOT DO
  It does not translate proper names nor the machine's vocabulary. And it does
  not guess: what it does not recognise goes back as it came, marked in
  `known`, so a gap shows as a gap instead of passing for a translation.

Traduce lo que el sistema ya ha dicho, para quien lo va a mostrar.

Es un periferico de las interfaces, no una pieza del control: si no esta, las
interfaces muestran el ingles original y no cambia nada mas. Mover el brazo
nunca le espera.

POR QUE UN NODO Y NO UNA TABLA DENTRO DE LA GUI
  Para que los nodos no participen. Las alternativas eran un codigo por
  mensaje, que llevarian todos los nodos y dos definiciones de mensaje, o un
  parametro de idioma en cada nodo, que obliga a relanzar el sistema entero
  para cambiar de idioma. Aqui el coste cae en un sitio, y un tercer idioma es
  una columna mas en `catalog.py`. Al estar fuera, sirve a cualquier interfaz:
  una pantalla, un panel remoto o un puente HTTP piden el mismo servicio.

LO QUE ES SUYO
  El catalogo compilado, y la lista de textos que ya ha avisado como
  desconocidos, para avisar de cada uno una sola vez.

LEE
  catalog.py, una vez al arrancar.

SIRVE
  ~/translate   barc_interfaces/Translate: entra un lote de textos terminados y
                un idioma, sale el mismo lote traducido y un `known` por texto.

PUBLICA
  /node_heartbeat, /ui/event_log (solo su linea de arranque).

LO QUE NO HACE
  No traduce nombres propios ni el vocabulario de la maquina. Y no adivina: lo
  que no reconoce sale como entro, marcado en `known`, para que un hueco se
  vea como hueco en vez de pasar por traducido.
"""

import re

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

# How deep a value inside a hole is translated in turn. mode_manager writes
# "connecting over SIM: <link_manager's detail>", and that detail is a sentence
# of the catalog itself; two levels cover every nesting the nodes produce, and
# the limit keeps a pathological text from recursing without end.
#
# Hasta que profundidad se traduce a su vez el valor de un hueco. mode_manager
# escribe "connecting over SIM: <el detalle de link_manager>", y ese detalle es
# una frase del propio catalogo; dos niveles cubren todo anidamiento que
# producen los nodos, y el limite impide que un texto patologico recurra sin
# fin.
MAX_DEPTH = 2


# ----------------------------------------------------------------------
# The table, compiled
# La tabla, compilada
# ----------------------------------------------------------------------
class Translator:
    """The catalog, compiled once.

    Entries without holes go to a dict: they are nearly all the traffic and
    resolve in one lookup. Entries with `{}` become regular expressions anchored
    end to end, tried from the one with the most fixed text to the one with the
    least. Unanchored, or tried in the wrong order, "routine '{}' started" would
    swallow "routine 'x' started, cycling" and answer one for the other.

    A value in a hole comes back untouched, unless it is itself a text of the
    catalog: then it is translated too, which is what lets a node quote another
    node's sentence. Routine names, joint names and numbers are not in the
    catalog, so they come back as they went in.

    El catalogo, compilado una vez.

    Las entradas sin huecos van a un diccionario: son casi todo el trafico y se
    resuelven de una consulta. Las que llevan `{}` pasan a expresiones regulares
    ancladas de principio a fin, que se prueban de la que tiene mas texto fijo
    a la que tiene menos. Sin anclar, o en otro orden, "routine '{}' started" se
    comeria "routine 'x' started, cycling" y diria una cosa por otra.

    El valor de un hueco sale intacto, salvo que sea a su vez un texto del
    catalogo: entonces tambien se traduce, que es lo que deja a un nodo citar
    la frase de otro. Los nombres de rutina y de junta y los numeros no estan en
    el catalogo, asi que salen como entraron.
    """

    def __init__(self):
        self._exact = {}
        patterns = []
        for key, texts in ENTRIES:
            if "{}" not in key:
                self._exact[key] = texts
                continue
            pieces = [re.escape(p) for p in key.split("{}")]
            fixed = len(key) - 2 * key.count("{}")
            patterns.append((fixed, re.compile("^" + "(.+?)".join(pieces) + "$"), texts))
        # sorted() is stable: at equal fixed text, the catalog order decides.
        # sorted() es estable: a igual texto fijo, decide el orden del catalogo.
        self._patterns = [(rx, texts) for _, rx, texts in
                          sorted(patterns, key=lambda p: -p[0])]

    def __call__(self, text, language, depth=0):
        """-> (translated text, whether it was recognised)"""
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


# ----------------------------------------------------------------------
# The node
# El nodo
# ----------------------------------------------------------------------
class TranslatorNode(Node):

    def __init__(self):
        super().__init__("barc_translator")

        # Log each text that arrives and is not in the catalog, ONCE: if a node
        # repeats its line a hundred times the developer's log must not repeat
        # it a hundred times, but losing it would lose the list of what is left
        # to translate.
        #
        # Deja en el log cada texto que llega y no esta en el catalogo, UNA
        # vez: si un nodo repite su linea cien veces, el log del desarrollador
        # no debe repetirla cien veces, pero perderla seria quedarse sin la
        # lista de lo que falta por traducir.
        self.declare_parameter("report_unknown", True)

        g = self.get_parameter
        self._report = bool(g("report_unknown").value)
        self._reported = set()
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
        language = req.language
        if language not in LANGUAGES and language not in self._reported:
            self._reported.add(language)
            self.get_logger().warning(
                f"unknown language '{language}'; the original text goes back. "
                f"Available: {', '.join(LANGUAGES)}")

        texts, known = [], []
        for text in req.texts:
            out, ok = self._translate(text, language)
            texts.append(out)
            known.append(ok)
            if not ok and self._report and text not in self._reported:
                self._reported.add(text)
                self.get_logger().info(f"untranslated: {text!r}")

        res.texts = texts
        res.known = known
        return res


def main(args=None):
    rclpy.init(args=args)
    node = TranslatorNode()
    try:
        rclpy.spin(node)
    # A signal (Ctrl+C, stop.sh, a clock restart) ends the spin: a normal exit.
    # Una senal (Ctrl+C, stop.sh, un reinicio de reloj) acaba el spin: es una
    # salida normal.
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
