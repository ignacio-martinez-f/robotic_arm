"""La ventana de expect_restart caduca, y un degradado de link_manager no para.

Dos fallos del vigilante que se tapaban uno a otro, y por eso van juntos:

  E-02  expect_restart guardaba el fin de la ventana con el reloj de ROS --hora
        de pared, segundos desde 1970-- y _check lo comparaba con
        time.monotonic(), segundos desde el arranque de la maquina. La
        comparacion salia verdadera para siempre: si el vigilante no llegaba a
        ver irse y volver a nadie, la ventana no se cerraba nunca y un nodo
        nucleo podia morir sin alarma el resto de la sesion. Es lo que pasaba
        en cada arranque por el icono, donde el aviso llega durante la gracia
        de arranque.

  E-06  con la ventana abierta para siempre se callaban tambien los
        degradados. Al arreglar E-02 aflora que el de link_manager --enlace
        perdido sin reparar-- se convertia en ALARMA BLOCK, que este nodo no
        borra al irse la causa: tras perder y recuperar el enlace se quedaba
        ALARMA "link_manager: ..." enclavada con /active_alarms vacio. Ahora es
        NOTICE: la perdida de enlace ya bloquea por DESCONECTADO.

No hace falta ningun otro nodo ni trafico: se construye el SystemWatchdog de
verdad y se llama a _check a mano, con los latidos puestos en su diccionario.
El temporizador del nodo no corre porque nadie hace spin, asi que las
comprobaciones son exactamente las que la prueba pide. _raise se sustituye por
un registro, que es lo que se mira: que se habria llevado a mode_manager.

POR QUE SU PROPIO DOMINIO
  Por lo mismo que mode_manager/test/test_estop_qos.py: se compila y se prueba
  con el sistema levantado, y un segundo /system_watchdog en el grafo vivo
  publicaria /active_alarms enclavado y /link_ok encima del de verdad. El
  contexto por defecto de ESTE proceso nace en un dominio aparte, y DDS no
  descubre entre dominios.
"""

import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from barc_interfaces.msg import Heartbeat as HeartbeatMsg, SystemState
from system_watchdog.system_watchdog_node import SystemWatchdog


# Distinto del 101 de mode_manager, por si colcon prueba los dos paquetes a la
# vez, y lejos de los numeros bajos que se reparten a mano.
ISOLATED_DOMAIN = 77

# Corta para que la prueba no tarde, y de sobra frente a lo que dura un _check.
RESTART_GRACE = 1.0


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    # Sin gracia de arranque: lo que se prueba es lo que viene despues.
    node._started = time.monotonic() - node._grace - 1.0
    node.set_parameters([Parameter("restart_grace", value=RESTART_GRACE)])
    node.alzadas = []

    def registrar(cause, severity, detail, action):
        node.alzadas.append((cause, severity, detail))
    node._raise = registrar
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _latir(node, estados):
    """Un latido reciente de cada nodo de `estados` (nombre -> (status, detalle))."""
    ahora = time.monotonic()
    for nombre, (status, detalle) in estados.items():
        node._beats[nombre] = (ahora, status, detalle)


def _nucleo_menos(node, ausente):
    return {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core if n != ausente}


def _comprobar(node, veces):
    for _ in range(veces):
        _latir(node, _nucleo_menos(node, "motion_controller"))
        node._check()


def test_la_ventana_de_reinicio_caduca_aunque_no_se_vaya_nadie(node):
    assert "motion_controller" in node._core

    # El aviso llega y nadie muere: es el caso del arranque por el icono, o el
    # de quien avisa y luego no mata a nadie.
    res = node._srv_expect_restart(Trigger.Request(), Trigger.Response())
    assert res.success

    # El fin de la ventana esta en el reloj con que se compara. Con el reloj de
    # ROS esto daba unos 1,8e9 s menos el tiempo desde el arranque.
    queda = node._reinicio_hasta - time.monotonic()
    assert 0.0 < queda <= RESTART_GRACE

    # Mientras dura, motion_controller ausente se ve pero no se alza.
    _comprobar(node, node._debounce + 1)
    assert node._reiniciando(time.monotonic())
    assert node.alzadas == []

    # Pasado el plazo, la ventana se cierra sola...
    time.sleep(RESTART_GRACE + 0.2)
    assert not node._reiniciando(time.monotonic())

    # ...y el mismo nodo ausente vuelve a ser alarma, tras el antirrebote.
    _comprobar(node, node._debounce)
    assert node.alzadas, "pasada restart_grace, un nodo nucleo ausente no alarma"
    cause, severity, detail = node.alzadas[-1]
    assert cause == SystemState.ALARM_OTHER
    assert severity == SystemState.SEVERITY_BLOCK
    assert detail == "no esta corriendo: motion_controller"


def test_degradado_solo_de_link_manager_es_aviso(node):
    estados = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    estados["link_manager"] = (HeartbeatMsg.STATUS_DEGRADED,
                               "sim: Gazebo no responde")
    _latir(node, estados)

    cause, severity, detail, _ = node._check_nodes(time.monotonic())
    assert cause == SystemState.ALARM_OTHER
    assert severity == SystemState.SEVERITY_NOTICE
    assert detail == "link_manager: sim: Gazebo no responde"

    # Y lo que llega a mode_manager es ese NOTICE, que no pasa a MODE_ALARM.
    for _ in range(node._debounce):
        _latir(node, estados)
        node._check()
    assert node.alzadas[-1][1] == SystemState.SEVERITY_NOTICE


def test_degradado_de_otro_nodo_sigue_bloqueando(node):
    estados = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    estados["link_manager"] = (HeartbeatMsg.STATUS_DEGRADED, "sin enlace")
    estados["motion_controller"] = (HeartbeatMsg.STATUS_DEGRADED, "atascado")
    _latir(node, estados)
    assert node._check_nodes(time.monotonic())[1] == SystemState.SEVERITY_BLOCK

    estados["link_manager"] = (HeartbeatMsg.STATUS_OK, "")
    _latir(node, estados)
    assert node._check_nodes(time.monotonic())[1] == SystemState.SEVERITY_BLOCK
