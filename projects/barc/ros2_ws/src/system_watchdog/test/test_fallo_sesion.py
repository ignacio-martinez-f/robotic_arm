"""El fallo del brazo es de la sesion: se olvida al salir de CONNECTED.

E-05: el vigilante guardaba el ultimo /arm_fault sin caducidad y no escuchaba
/link_state. Tras un Cerrar nadie dice FAULT_NONE -- el puerto ya no esta --,
asi que un encoder perdido antes de cerrar seguia en /active_alarms en SIN
PUERTO ("1 activa(s)") y se volvia a alzar cada veinte comprobaciones, tambien
al reconectar. Ahora se olvida al SALIR de CONNECTED, y solo entonces: un
CONNECTING que se republica al avanzar su detalle no borra un fallo que el
brazo haya dicho mientras se hacia el enlace.

Como en test_restart_window.py: el SystemWatchdog de verdad, sin spin, con los
callbacks llamados a mano, en un dominio aparte para no aparecer en el grafo
vivo.
"""

import pytest
import rclpy

from barc_interfaces.msg import ArmFault, LinkState, SystemState
from system_watchdog.system_watchdog_node import SystemWatchdog


# El mismo que test_restart_window.py: los dos corren en el mismo proceso, uno
# detras de otro, y cada uno cierra su contexto al acabar.
ISOLATED_DOMAIN = 77


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _fase(node, phase, port=LinkState.SIM):
    msg = LinkState()
    msg.phase = phase
    msg.port = port
    node._on_link_state(msg)


def _encoder_j2(node):
    f = ArmFault()
    f.fault = ArmFault.FAULT_ENCODER_LOST
    f.joint = "joint_2"
    node._on_arm_fault(f)


def test_cerrar_olvida_el_fallo_del_brazo(node):
    _fase(node, LinkState.PHASE_CONNECTING)
    _fase(node, LinkState.PHASE_CONNECTED)
    _encoder_j2(node)
    node._joints = {"joint_2": 3.0}      # fuera de recorrido
    assert node._check_arm_fault()[0] == SystemState.ALARM_ENCODER_LOST

    # Cerrar: DISCONNECTING llega con port NONE.
    _fase(node, LinkState.PHASE_DISCONNECTING, LinkState.PORT_NONE)
    assert node._arm_fault is None
    assert node._check_arm_fault() is None
    # Y la junta vieja tampoco sigue alzando JOINT_LIMIT sin puerto.
    assert node._check_joint_limits() is None

    _fase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    assert node._check_arm_fault() is None


def test_enlace_perdido_tambien_lo_olvida(node):
    _fase(node, LinkState.PHASE_CONNECTED)
    _encoder_j2(node)
    _fase(node, LinkState.PHASE_LINK_LOST)
    assert node._check_arm_fault() is None


def test_un_fallo_dicho_conectando_sobrevive_al_siguiente_conectando(node):
    _fase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    _fase(node, LinkState.PHASE_CONNECTING)
    _encoder_j2(node)
    # link_manager republica CONNECTING con otro detalle: no se sale de nada.
    _fase(node, LinkState.PHASE_CONNECTING)
    _fase(node, LinkState.PHASE_CONNECTED)
    assert node._check_arm_fault()[0] == SystemState.ALARM_ENCODER_LOST
