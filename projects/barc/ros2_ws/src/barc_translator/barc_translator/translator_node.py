"""Traduce lo que el sistema ya ha dicho, para quien lo va a mostrar.

Es un periferico de la interfaz, no una pieza del control: si no esta, las
interfaces enseñan el texto original y no pasa absolutamente nada. Nadie le
pregunta antes de mover el brazo.

POR QUE UN NODO Y NO UNA TABLA DENTRO DE LA GUI
  Porque asi los nodos no se tocan. La alternativa era darle un codigo a cada
  mensaje -- 118 sitios repartidos por siete nodos, mas dos definiciones de
  mensaje -- o un parametro de idioma a cada nodo, que obliga a relanzar el
  sistema entero para cambiar de idioma. Aqui el coste cae en un sitio, y
  anadir un tercer idioma es una columna en `catalogo.py`.

  Y al estar fuera, sirve a cualquier interfaz: una pantalla, un panel remoto o
  un puente HTTP piden lo mismo por el mismo servicio.

LO QUE NO HACE
  No traduce nombres propios ni el vocabulario de la maquina. Y no adivina: lo
  que no reconoce sale como entro, marcado en `known`, para que se vea que
  falta en vez de que parezca traducido.
"""

import re

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from barc.heartbeat import Heartbeat
from barc_interfaces.srv import Translate

from barc_translator.catalogo import ENTRADAS, IDIOMAS, comprobar


class Traductor:
    """La tabla, compilada una vez.

    Las entradas sin huecos van a un diccionario porque son la inmensa mayoria
    del trafico y se resuelven de un golpe. Las que llevan `{}` se prueban en
    orden, y van ancladas de principio a fin: sin anclar, "ruta '{}' lanzada"
    se comeria "ruta 'x' lanzada en ciclo" y diria una cosa por otra.
    """

    def __init__(self):
        self._exactas = {}
        self._patrones = []
        for patron, textos in ENTRADAS:
            if "{}" in patron:
                trozos = [re.escape(t) for t in patron.split("{}")]
                self._patrones.append(
                    (re.compile("^" + "(.+?)".join(trozos) + "$"), textos))
            else:
                self._exactas[patron] = textos

    def __call__(self, texto, idioma):
        """-> (texto, lo_reconoci)"""
        textos = self._exactas.get(texto)
        if textos is not None:
            return textos.get(idioma, texto), idioma in textos

        for regex, textos in self._patrones:
            m = regex.match(texto)
            if not m:
                continue
            plantilla = textos.get(idioma)
            if plantilla is None:
                return texto, False
            # Los valores que metio el nodo se devuelven intactos: son nombres
            # de ruta, de junta o numeros, y traducirlos seria inventarselos.
            partes = plantilla.split("{}")
            fuera = partes[0]
            for grupo, resto in zip(m.groups(), partes[1:]):
                fuera += grupo + resto
            return fuera, True

        return texto, False


class TranslatorNode(Node):

    def __init__(self):
        super().__init__("barc_translator")

        # Los mensajes que llegan y no estan en la tabla. Se avisa UNA vez de
        # cada uno: si un nodo repite su linea cien veces, el log del
        # desarrollador no debe repetirla cien veces, pero perderla del todo
        # seria quedarse sin la lista de lo que falta por traducir.
        self.declare_parameter("report_unknown", True)
        self._report = self.get_parameter("report_unknown").value
        self._avisados = set()

        problemas = comprobar()
        for p in problemas:
            self.get_logger().error("catalogo: " + p)

        self._traducir = Traductor()

        cb = ReentrantCallbackGroup()
        self.create_service(Translate, "~/translate", self._on_translate,
                            callback_group=cb)
        self._hb = Heartbeat(self, callback_group=cb)

        self.get_logger().info(
            "barc_translator listo; %d entradas, idiomas: %s%s"
            % (len(ENTRADAS), ", ".join(IDIOMAS),
               "" if not problemas else "  (%d problemas en el catalogo)" % len(problemas)))

    def _on_translate(self, req, res):
        idioma = req.language
        if idioma not in IDIOMAS and idioma not in self._avisados:
            self._avisados.add(idioma)
            self.get_logger().warn(
                "idioma '%s' desconocido; devuelvo el texto original. "
                "Disponibles: %s" % (idioma, ", ".join(IDIOMAS)))

        textos, conocidos = [], []
        for texto in req.texts:
            fuera, conocido = self._traducir(texto, idioma)
            textos.append(fuera)
            conocidos.append(conocido)
            if not conocido and self._report and texto not in self._avisados:
                self._avisados.add(texto)
                self.get_logger().info("sin traducir: %r" % texto)

        res.texts = textos
        res.known = conocidos
        return res


def main(args=None):
    rclpy.init(args=args)
    nodo = TranslatorNode()
    try:
        rclpy.spin(nodo)
    # A signal (Ctrl+C, stop.sh, a clock restart) ends the spin: a normal exit.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
