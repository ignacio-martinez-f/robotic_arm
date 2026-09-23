"""Que se lleva un Cerrar pedido, que no, y que un aviso no se enclava.

Dos arreglos de E-05, y el residuo de E-06, que van juntos porque los dos
deciden cuando deja de estar una alarma sin que nadie llame a clear_alarm:

  Cerrar   al llegar a NO_PORT desde DISCONNECTING o FAILED se retira la
           alarma de la sesion (enlace, pila, lecturas del brazo). Antes un
           encoder perdido sobrevivia al cierre y al reconectar salia
           "DESCONECTADO -> ALARM" con /active_alarms vacio. El paro y las de
           seguridad (TILT, DRIVER_FAULT, DEENERGISE) se quedan SIEMPRE: esto
           es lo que no puede romperse nunca, y por eso va primero.

  Aviso    un NOTICE no se enclava: se retira en cuanto /active_alarms deja de
           traer su causa. Antes, tras relanzar move_group, alarm_cause se
           quedaba en 6 con severidad aviso hasta clear_alarm.

El ModeManager de verdad, sin spin: los callbacks se llaman a mano con los
mensajes que manda una sesion real. En el dominio de test_estop_qos.py, por lo
mismo que alli: un segundo /mode_manager en el grafo vivo se pelearia con el de
verdad.
"""

import pytest
import rclpy
from std_srvs.srv import Trigger

from barc_interfaces.msg import ActiveAlarms, Alarm, LinkState, SystemState
from barc_interfaces.srv import RaiseAlarm
from mode_manager.mode_manager_node import ModeManager


ISOLATED_DOMAIN = 101


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _fase(node, phase, port=LinkState.SIM, session=1):
    msg = LinkState()
    msg.phase = phase
    msg.port = port
    msg.session = session
    node._on_link_state(msg)


def _conectar(node, session=1):
    _fase(node, LinkState.PHASE_CONNECTING, session=session - 1)
    _fase(node, LinkState.PHASE_CONNECTED, session=session)


def _cerrar(node, session=1):
    _fase(node, LinkState.PHASE_DISCONNECTING, LinkState.PORT_NONE, session)
    _fase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE, session)


def _alzar(node, cause, severity, detail="x"):
    req = RaiseAlarm.Request()
    req.cause, req.severity, req.detail = cause, severity, detail
    assert node._srv_raise_alarm(req, RaiseAlarm.Response()).success


def _lista(node, *alarmas):
    msg = ActiveAlarms()
    for cause, severity in alarmas:
        a = Alarm()
        a.cause, a.severity = cause, severity
        msg.alarms.append(a)
    node._on_active_alarms(msg)


def test_cerrar_borra_encoder_y_conserva_el_paro(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT,
           "sin lectura de encoder (joint_2)")
    node._srv_estop(Trigger.Request(), Trigger.Response())
    assert node._mode() == SystemState.MODE_ALARM

    _cerrar(node)
    assert node._mode() == SystemState.MODE_NO_PORT
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._estop_latched() and node._estop_sw

    # Al reabrir no sale ALARMA: sale el paro, que se rearma solo con rearm.
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_ESTOP
    assert node._estop_latched()


def test_cerrar_sin_paro_vuelve_a_reposo(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _cerrar(node)
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_IDLE
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_cerrar_desde_fallido_tambien(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_JOINT_LIMIT, SystemState.SEVERITY_HALT)
    _fase(node, LinkState.PHASE_LINK_LOST)
    _fase(node, LinkState.PHASE_FAILED)
    _fase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    assert node._alarm_cause == SystemState.ALARM_NONE


@pytest.mark.parametrize("cause, severity", [
    (SystemState.ALARM_TILT, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE),
    (SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT),
    # Una causa de sesion alzada como DEENERGISE sigue siendo un corte.
    (SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_DEENERGISE),
])
def test_cerrar_conserva_las_de_seguridad(node, cause, severity):
    _conectar(node)
    _alzar(node, cause, severity)
    _cerrar(node)
    assert node._alarm_cause == cause
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_ALARM


def test_un_tilt_tapado_por_un_aviso_sobrevive_al_cierre(node):
    # El aviso de link_manager pisa la causa (la severidad se queda en HALT):
    # sin recordar que hubo un TILT, esto se leeria como ALARM_OTHER de
    # link_manager y el Cerrar se lo llevaria.
    _conectar(node)
    _alzar(node, SystemState.ALARM_TILT, SystemState.SEVERITY_HALT)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group se cerro, relanzando")
    _lista(node)
    _cerrar(node)
    assert node._alarm_cause != SystemState.ALARM_NONE
    assert node._blocking()


def test_otro_alarm_other_no_se_va_con_el_puerto(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
           "no esta corriendo: motion_controller")
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER


def test_enlace_perdido_no_borra_nada(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _fase(node, LinkState.PHASE_LINK_LOST)
    _fase(node, LinkState.PHASE_CONNECTING)
    _fase(node, LinkState.PHASE_CONNECTED, session=2)
    assert node._mode() == SystemState.MODE_ALARM


def test_un_aviso_no_se_enclava(node):
    _conectar(node)
    node._base = SystemState.MODE_TEACH
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group se cerro, relanzando")
    # Mientras el vigilante lo trae, se queda.
    _lista(node, (SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE))
    assert node._alarm_cause == SystemState.ALARM_OTHER
    assert node._mode() == SystemState.MODE_TEACH

    # En cuanto deja de traerlo, se va solo, sin clear_alarm y sin tocar el
    # estado base.
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._base == SystemState.MODE_TEACH


def test_una_parada_si_se_enclava(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_ENCODER_LOST
    assert node._mode() == SystemState.MODE_ALARM
    node._srv_clear_alarm(Trigger.Request(), Trigger.Response())
    assert node._alarm_cause == SystemState.ALARM_NONE
