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

Se mira la suscripcion construida, no el trafico: no hace falta levantar ningun
otro nodo para saber con que perfil se pidio.
"""

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from mode_manager.mode_manager_node import ModeManager


@pytest.fixture
def node():
    rclpy.init()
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
    estop = _subscription(node, "/estop_button").qos_profile
    assert estop.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert estop.reliability == ReliabilityPolicy.RELIABLE
    assert estop.history == HistoryPolicy.KEEP_LAST
    assert estop.depth == 1

    link = _subscription(node, "/link_ok").qos_profile
    assert link.durability == DurabilityPolicy.VOLATILE
