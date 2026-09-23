"""Que se lleva un Cerrar pedido, que no, y que un aviso no se enclava.

Dos arreglos de E-05, y el residuo de E-06, que van juntos porque los dos
deciden cuando deja de estar una alarma sin que nadie llame a clear_alarm:

  Cerrar   al llegar a NO_PORT desde DISCONNECTING o FAILED cada alarma sigue
           a su fuente (D17): se retiran las del brazo (encoders, limites,
           homing, vuelco, driver, con cualquier severidad) y la de la pila
           del puerto (link_manager); se quedan las del sistema (un nodo
           caido, una ruta invalida), tambien tapadas por un aviso. Antes un
           encoder perdido sobrevivia al cierre y al reconectar salia
           "DESCONECTADO -> ALARM" con /active_alarms vacio (E-05); y hasta
           D17 el vuelco sobrevivia y la ruta invalida se borraba. El paro se
           queda SIEMPRE: esto es lo que no puede romperse nunca, y por eso
           va primero.

  Aviso    un NOTICE no se enclava: se retira en cuanto /active_alarms deja de
           traer su causa. Antes, tras relanzar move_group, alarm_cause se
           quedaba en 6 con severidad aviso hasta clear_alarm. Tampoco un
           vuelco de severidad aviso (hasta D17 si). Lo unico que un aviso no
           retira es la alarma del sistema enclavada que tapa.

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
    # D17: las del brazo se van todas, tambien las que hasta ahora se
    # guardaban por prudencia (vuelco, driver, cualquier desenergizado).
    (SystemState.ALARM_TILT, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE),
    (SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_DEENERGISE),
    (SystemState.ALARM_ENCODER_BUS, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_ENCODER_MISMATCH, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_HOMING_FAILED, SystemState.SEVERITY_BLOCK),
])
def test_cerrar_borra_las_del_brazo(node, cause, severity):
    _conectar(node)
    _alzar(node, cause, severity)
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_IDLE


def test_un_vuelco_se_va_al_cerrar_y_el_paro_se_queda(node):
    # Lo que no puede romperse: la alarma sigue a su fuente, el paro a la
    # decision del operador.
    _conectar(node)
    _alzar(node, SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
           "LA BASE ESTA VOLCANDO")
    node._srv_estop(Trigger.Request(), Trigger.Response())
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._estop_latched() and node._estop_sw
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_ESTOP


def test_un_tilt_tapado_por_un_aviso_de_la_pila_se_va_al_cerrar(node):
    # Las dos fuentes, el brazo y la pila, se van con el puerto: da igual
    # cual quede a la vista.
    _conectar(node)
    _alzar(node, SystemState.ALARM_TILT, SystemState.SEVERITY_HALT)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group se cerro, relanzando")
    _lista(node)
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


@pytest.mark.parametrize("cause, severity, detail", [
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
     "no esta corriendo: motion_controller"),
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
     "dejo de responder: motion_controller"),
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
     "sin /system_state"),
    # Hasta D17 se borraba: una ruta invalida no depende del puerto.
    (SystemState.ALARM_ROUTE_INVALID, SystemState.SEVERITY_BLOCK,
     "la ruta tiene puntos fuera de alcance"),
])
def test_las_del_sistema_no_se_van_con_el_puerto(node, cause, severity, detail):
    _conectar(node)
    _alzar(node, cause, severity, detail)
    _cerrar(node)
    assert node._alarm_cause == cause
    assert node._alarm_detail == detail
    _conectar(node, session=2)
    assert node._mode() == SystemState.MODE_ALARM


def test_un_nodo_caido_tapado_por_un_aviso_del_brazo_se_queda(node):
    # El aviso del brazo pisa causa y detalle (la severidad se queda en
    # BLOCK): sin la marca se leeria como un TILT y el Cerrar se lo llevaria,
    # con el nodo nucleo todavia sin correr.
    _conectar(node)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
           "no esta corriendo: motion_controller")
    _alzar(node, SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE,
           "la base esta desnivelada")
    _lista(node, (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK))
    _cerrar(node)
    assert node._alarm_cause != SystemState.ALARM_NONE
    assert node._blocking()


def test_un_aviso_no_retira_la_del_sistema_que_tapa(node):
    # Misma causa (ALARM_OTHER): raise_alarm toma la severidad del aviso y
    # la alarma se lee NOTICE. Ni irse el aviso ni un Cerrar se llevan el
    # nodo muerto que habia debajo.
    _conectar(node)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
           "dejo de responder: motion_controller")
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group se cerro, relanzando")
    assert node._alarm_severity == SystemState.SEVERITY_NOTICE
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER


def test_clear_alarm_quita_la_marca_del_sistema(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
           "no esta corriendo: motion_controller")
    node._srv_clear_alarm(Trigger.Request(), Trigger.Response())
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_un_aviso_del_sistema_se_queda_al_cerrar_pero_no_se_enclava(node):
    # Un nodo opcional que se calla: aviso del sistema. El puerto no lo
    # arregla, asi que el Cerrar no se lo lleva; pero sigue siendo un aviso,
    # y se va solo cuando el vigilante deja de traerlo.
    _conectar(node)
    _alzar(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "dejo de responder: barc_gui")
    _cerrar(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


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


def test_un_vuelco_de_aviso_ya_no_se_enclava(node):
    # Hasta D17 la regla de seguridad lo dejaba enclavado hasta clear_alarm.
    _conectar(node)
    _alzar(node, SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE,
           "la base esta desnivelada")
    _lista(node, (SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE))
    assert node._alarm_cause == SystemState.ALARM_TILT
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_una_parada_si_se_enclava(node):
    _conectar(node)
    _alzar(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _lista(node)
    assert node._alarm_cause == SystemState.ALARM_ENCODER_LOST
    assert node._mode() == SystemState.MODE_ALARM
    node._srv_clear_alarm(Trigger.Request(), Trigger.Response())
    assert node._alarm_cause == SystemState.ALARM_NONE
