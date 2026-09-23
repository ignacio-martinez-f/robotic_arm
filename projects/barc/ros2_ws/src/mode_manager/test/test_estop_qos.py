"""Con que QoS se escucha el paro de emergencia, y con cual el enlace.

La prueba fija una asimetria que no se ve leyendo una sola linea, y que si se
"corrige" a ojo rompe una cosa u otra:

  /estop_button  el que lo publica habla SOLO cuando el boton cambia, asi que
                 la unica noticia de que la seta esta abajo es una muestra
                 retenida. Un lector VOLATILE no la recibe: mode_manager
                 arrancaria en IDLE con estop_hw:false y los tres permisos en
                 true, autorizando movimiento con el paro puesto.

  /link_ok       el watchdog lo republica en CADA ciclo y su publicador es
                 VOLATILE. Pedir TRANSIENT_LOCAL aqui haria las dos QoS
                 incompatibles: no se conectaria nadie, y el nodo dejaria de
                 tener noticias del enlace en vez de tenerlas mejor.

  /link_state    como /estop_button: link_manager lo publica enclavado y solo
                 al cambiar. Un lector VOLATILE que llegue tarde no recibe
                 nunca el puerto puesto, y mode_manager se quedaria en SIN
                 PUERTO, sin permisos, con el simulador conectado.

Se mira la suscripcion construida, no el trafico: no hace falta levantar ningun
otro nodo para saber con que perfil se pidio.

POR QUE LA PRUEBA SE ENCIERRA EN SU PROPIO DOMINIO
  Lo que se construye aqui es un ModeManager DE VERDAD, no un doble: leer la
  QoS que el nodo pide de verdad exige crear sus suscripciones. Un `rclpy.init()`
  a secas lo deja en el ROS_DOMAIN_ID del entorno, que es el del sistema en
  marcha, porque lo normal es compilar y probar con el simulador levantado.

  El sintoma de dejarlo asi: durante `colcon test` aparece un SEGUNDO
  /mode_manager en el grafo vivo, publicando /system_state --enclavado, o sea
  que se lo queda tambien quien se suscriba despues-- y sirviendo ~/set_mode,
  ~/estop y ~/set_work_space en paralelo con el de verdad. La GUI pinta el
  estado del que conteste antes y motion_controller obedece los permisos del
  que gane, que no tiene por que ser el mismo. Es el peligro del que avisa el
  lanzador a proposito de motion_controller: dos no fallan, se pelean, y el
  sintoma no se parece a la causa. Ahi el estado del brazo parpadea durante
  unos segundos y nadie lo relaciona con una prueba unitaria.

  ModeManager() no acepta un context --llama a super().__init__("mode_manager")
  sin reenviarlo--, asi que el aislamiento no puede entrar por el constructor.
  Entra por el unico sitio que la prueba si controla: el contexto por defecto
  de ESTE proceso se inicializa con un domain_id propio y el nodo nace dentro.
  DDS no descubre entre dominios distintos, asi que el grafo de al lado no se
  entera de que esto ha existido.
"""

import os

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from mode_manager.mode_manager_node import ModeManager


# 101 es el ultimo dominio valido con la configuracion de serie de DDS en Linux
# (0..101 con el rango de puertos efimeros por defecto). Se coge el techo a
# proposito: el 0 es el que sale cuando ROS_DOMAIN_ID no esta puesto, que es el
# caso normal en este equipo, y los numeros bajos son los que se reparten a mano
# cuando alguien separa dos maquinas. El extremo de arriba es el mas dificil de
# pisar sin querer, y si se pisa la prueba lo dice: se comprueba mas abajo que
# el nodo esta en ESTE dominio y no en el del entorno.
ISOLATED_DOMAIN = 101


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _subscription(node, topic):
    for sub in node.subscriptions:
        if sub.topic_name == topic:
            return sub
    raise AssertionError(f"mode_manager no se suscribe a {topic}")


def test_estop_button_latched_and_link_ok_volatile(node):
    # Primero el aislamiento, porque si falla lo demas se estaria midiendo
    # encima del grafo de verdad. Se imprime para poder verlo con `pytest -s`.
    entorno = os.environ.get("ROS_DOMAIN_ID", "<sin poner, o sea 0>")
    print(f"nodo en el dominio {node.context.get_domain_id()}; "
          f"ROS_DOMAIN_ID del entorno = {entorno}")
    assert node.context.get_domain_id() == ISOLATED_DOMAIN

    estop = _subscription(node, "/estop_button").qos_profile
    assert estop.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert estop.reliability == ReliabilityPolicy.RELIABLE
    assert estop.history == HistoryPolicy.KEEP_LAST
    assert estop.depth == 1

    link = _subscription(node, "/link_ok").qos_profile
    assert link.durability == DurabilityPolicy.VOLATILE

    port = _subscription(node, "/link_state").qos_profile
    assert port.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert port.reliability == ReliabilityPolicy.RELIABLE
    assert port.history == HistoryPolicy.KEEP_LAST
    assert port.depth == 1
