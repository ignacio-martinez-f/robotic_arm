"""Execution state and authority for the arm.

This node decides WHAT THE SYSTEM WILL ACCEPT and reports WHAT IT IS DOING, on
/system_state. It is the only place where that policy lives, so no other node
has to re-derive it: they read the flags and obey.

It AUTHORISES, it never commands motion. Nothing here publishes a trajectory,
a jog or a goal. motion_controller is the only node that turns an authorised
request into movement, which is what keeps "who moved the arm" answerable with
a single node.

THE STATE IS REPORTED, NOT GRANTED
  Modelled on a CNC controller, which reports Idle / Run / Jog rather than
  asking an operator to declare a mode before sending a G1. IDLE is the base
  state; asking for the work is what selects the others, and they end on their
  own.

      IDLE ---- a jog step ------> JOG   ---- increment done ----> IDLE
      IDLE ---- a goal ---------->  MOVE ---- destination reached -> IDLE
      IDLE ---- a route --------->  AUTO ---- route finished -----> IDLE
      IDLE <--- set_mode --------> TEACH  (the one state you ask for)

  So this node does not hand out MOVE and then wait for somebody to use it. It
  subscribes to /execution_state, which motion_controller publishes because it
  is the only node that can know, and reports the state that follows from it.

  What it still decides is whether the work may START AT ALL: an estop, an
  alarm or a dead link refuse every request, and that refusal is the authority.

WHAT IT OWNS
  * the reported execution state, and the base state to return to
  * which input source may drive the arm right now
  * the estop latch and the alarm
  * the reference frame jog and cartesian goals are expressed in

WHAT IT READS
  * /execution_state (barc_interfaces/ExecutionState) from motion_controller
  * /link_ok         (std_msgs/Bool) from system_watchdog: is the arm reachable.
                     It EXPIRES: silence is not consent, and a watchdog that
                     died with the link green must not leave this node
                     believing the arm is reachable for ever.
  * /estop_button    (std_msgs/Bool) from system_watchdog: is the PHYSICAL
                     emergency button engaged. Mirrored, never written: ROS
                     cannot release a mushroom.
  * /link_state      (barc_interfaces/LinkState) from link_manager, latched:
                     which port the program works through and how far the
                     connection got. NO_PORT and DISCONNECTED are derived from
                     it and sit above everything else (D3). When its `session`
                     changes, the tf buffer is emptied (D16).
  * /active_alarms   (barc_interfaces/ActiveAlarms) from system_watchdog,
                     latched: what is wrong right now. Read for ONE thing
                     only, to withdraw a standing NOTICE whose cause the
                     watchdog no longer reports. It never raises anything:
                     raising stays the watchdog's, through ~/raise_alarm.

  Absent publishers leave the flags at their configured defaults, so this node
  is useful before either of those exists. The one exception is /link_state:
  with none received the state is NO_PORT, because without a port there is
  nothing known about the arm to report.

WHAT SURVIVES CLOSING THE PORT, AND WHAT DOES NOT
  An alarm lives as long as its source; the stop lives as long as the
  operator decides (D17). Closing the port is not a verdict on the arm, so
  when /link_state arrives at NO_PORT from DISCONNECTING or FAILED -- a
  Close the operator asked for -- the standing alarm is sorted by where it
  came from:

    * the ARM's (ENCODER_MISMATCH, ENCODER_LOST, ENCODER_BUS, JOINT_LIMIT,
      HOMING_FAILED, TILT, DRIVER_FAULT, at any severity, DEENERGISE
      included) is dropped: its source is no longer connected. If the fault
      is still there, the arm reports it again on the next port and the
      watchdog mirrors it (D5). In Gazebo it does not come back, because the
      virtual arm is restarted whole.
    * the PORT STACK's (link_manager's own ALARM_OTHER) goes with the stack.
    * the SYSTEM's (ROUTE_INVALID, and any other ALARM_OTHER: a core node
      that is not running or stopped answering, no /system_state) stays: its
      cause does not depend on the port. It also stays when a milder alarm
      has since overwritten cause and detail on top of it; see
      _alarma_de_sistema.

  The stop is never dropped on a Close: estop_sw, estop_latched and estop_hw
  are not even read there. It is a decision, not a report, and it is lowered
  with rearm, with the arm in sight. Before D17 the tilt, the driver and any
  DEENERGISE outlived the Close as well, and a route-invalid did not; before
  E-05 everything did, and a lost encoder came back on reconnecting as ALARM
  with nothing in /active_alarms. A LINK_LOST is not a Close: the port is
  still set, and everything stays underneath until the link comes back (D3).

A NOTICE IS SHOWN, NOT LATCHED
  An alarm raised as NOTICE blocks nothing, so there is nothing for an
  operator to acknowledge: it is withdrawn on its own as soon as
  /active_alarms stops carrying its cause. HALT, BLOCK and DEENERGISE stay
  latched until clear_alarm, as before. A tilt raised as NOTICE is no
  exception any more (D17). The one thing a NOTICE cannot withdraw is a
  latched system alarm it happens to cover.
"""

import time

from dataclasses import dataclass

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time

from tf2_ros import Buffer, TransformListener, TransformException

from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc.heartbeat import Heartbeat
from barc_interfaces.msg import (ActiveAlarms, ExecutionState, SystemState, EventLog,
                                LinkState)
from barc_interfaces.srv import (SetMode, SetReferenceFrame, RaiseAlarm,
                                SetWorkSpace, SetZero)


MODE_NAMES = {
    SystemState.MODE_IDLE:  "IDLE",
    SystemState.MODE_JOG:   "JOG",
    SystemState.MODE_MOVE:  "MOVE",
    SystemState.MODE_ARRIVED: "ARRIVED",
    SystemState.MODE_UNREACHABLE: "UNREACHABLE",
    SystemState.MODE_AUTO:  "AUTO",
    SystemState.MODE_ESTOP: "ESTOP",
    SystemState.MODE_ALARM: "ALARM",
    SystemState.MODE_TEACH: "TEACH",
    # Los dos modos del enlace (D3) ya con su nombre de pantalla: son los que
    # se leen en el banner y en el registro, y no tienen equivalente de CNC que
    # justifique el ingles de los de arriba.
    SystemState.MODE_NO_PORT: "SIN PUERTO",
    SystemState.MODE_DISCONNECTED: "DESCONECTADO",
}

# How each port is named in status_message. Only for the text: the modes
# themselves do not depend on which port it is (D3), so nothing else here
# branches on it.
PORT_NAMES = {
    LinkState.SIM: "SIM",
    LinkState.USB: "USB",
    LinkState.WIFI: "WIFI",
}

# Severity by how much it restricts, which is NOT the order the constants are
# numbered in: HALT is zero so that an unset field stops the arm. Compare
# through here, never with < and >.
SEVERITY_RANK = {
    SystemState.SEVERITY_NOTICE: 0,
    SystemState.SEVERITY_BLOCK: 1,
    SystemState.SEVERITY_HALT: 2,
    SystemState.SEVERITY_DEENERGISE: 3,
}

SEVERITY_NAMES = {
    SystemState.SEVERITY_NOTICE: "aviso",
    SystemState.SEVERITY_BLOCK: "bloqueante",
    SystemState.SEVERITY_HALT: "parada",
    SystemState.SEVERITY_DEENERGISE: "corte de potencia",
}

ALARM_NAMES = {
    SystemState.ALARM_NONE:             "none",
    SystemState.ALARM_TILT:             "base tilt",
    SystemState.ALARM_JOINT_LIMIT:      "joint outside its travel",
    SystemState.ALARM_ENCODER_MISMATCH: "encoder mismatch",
    SystemState.ALARM_HOMING_FAILED:    "homing failed",
    SystemState.ALARM_ROUTE_INVALID:    "route holds unreachable points",
    SystemState.ALARM_OTHER:            "fault",
    SystemState.ALARM_ENCODER_LOST:     "encoder sin lectura",
    SystemState.ALARM_ENCODER_BUS:      "bus de encoders caido",
    SystemState.ALARM_DRIVER_FAULT:     "driver apagado sin motivo",
}

# What clears each alarm, when the detector does not say something more
# specific. An alarm that reaches the operator without a way out is a machine
# that has stopped for reasons of its own, which is the thing GRBL's numbered
# alarms exist to avoid.
ALARM_ACTIONS = {
    SystemState.ALARM_TILT:
        "levantar la base y verificar el apoyo, luego borrar la alarma",
    SystemState.ALARM_JOINT_LIMIT:
        "mover la junta dentro de su recorrido y borrar la alarma",
    SystemState.ALARM_ENCODER_MISMATCH:
        "verificar el acople del motor y rehacer el homing",
    SystemState.ALARM_HOMING_FAILED:
        "revisar el sensor de referencia y repetir el homing",
    SystemState.ALARM_ROUTE_INVALID:
        "corregir los puntos fuera de limite o volver a ensenar la ruta",
    SystemState.ALARM_ENCODER_LOST:
        "revisar el conector del encoder de esa junta",
    SystemState.ALARM_ENCODER_BUS:
        "revisar el bus de encoders y el nodo que los lee",
    SystemState.ALARM_DRIVER_FAULT:
        "revisar la alimentacion y el enable de ese driver",
    SystemState.ALARM_OTHER:
        "revisar el detalle y borrar la alarma",
}

# Cada alarma sigue a su fuente (D17, cabecera). Las del BRAZO se van con un
# Cerrar pedido, con cualquier severidad, DEENERGISE incluida: su fuente ya no
# esta conectada, y si siguen el brazo las vuelve a decir por el puerto
# siguiente. Con ellas se va la de la pila del puerto, el ALARM_OTHER de
# link_manager, que se reconoce por su texto (_es_de_link_manager).
CAUSAS_DEL_BRAZO = (
    SystemState.ALARM_ENCODER_MISMATCH,
    SystemState.ALARM_ENCODER_LOST,
    SystemState.ALARM_ENCODER_BUS,
    SystemState.ALARM_JOINT_LIMIT,
    SystemState.ALARM_HOMING_FAILED,
    SystemState.ALARM_TILT,
    SystemState.ALARM_DRIVER_FAULT,
)

# Las del SISTEMA se quedan: su causa no depende del puerto. Ademas de estas,
# cualquier ALARM_OTHER que no sea de link_manager -- un nodo que no esta
# corriendo o dejo de responder, sin /system_state -- (_es_del_sistema). Bajo
# ALARM_OTHER cabe tambien un fallo del brazo sin nombre; se queda con las del
# sistema porque por el numero no se distinguen, y quedarse es lo prudente.
CAUSAS_DEL_SISTEMA = (
    SystemState.ALARM_ROUTE_INVALID,
)

# What each activity motion_controller reports means as a state. This mapping is
# the whole of the inversion: the arm does the work, and the state follows.
ACTIVITY_MODE = {
    ExecutionState.ACTIVITY_JOG:   SystemState.MODE_JOG,
    ExecutionState.ACTIVITY_GOAL:  SystemState.MODE_MOVE,
    ExecutionState.ACTIVITY_ROUTE: SystemState.MODE_AUTO,
}

# Which source a state hands the arm to. The finer arbitration between the GUI
# and the pendant belongs to input_router, which is the node that can see which
# one is actually being touched.
SOURCE_FOR_MODE = {
    SystemState.MODE_IDLE:  SystemState.SOURCE_NONE,
    SystemState.MODE_JOG:   SystemState.SOURCE_GUI,
    SystemState.MODE_MOVE:  SystemState.SOURCE_GUI,
    SystemState.MODE_AUTO:  SystemState.SOURCE_ROUTE,
    SystemState.MODE_TEACH: SystemState.SOURCE_GUI,
    SystemState.MODE_ESTOP: SystemState.SOURCE_NONE,
    SystemState.MODE_ALARM: SystemState.SOURCE_NONE,
}

# The only two states an operator may ASK for.
#
# JOG, MOVE and AUTO are absent on purpose: they are consequences of work being
# done, and asking for one would grant a permission that nothing is using. The
# refusal says so, so a caller written against the old model learns what to do
# instead of failing silently. ESTOP and ALARM have their own entry points.
REQUESTABLE = (SystemState.MODE_IDLE, SystemState.MODE_TEACH)

HOW_TO_ENTER = {
    SystemState.MODE_JOG:   "send a jog step on /jog_step",
    SystemState.MODE_MOVE:  "send a goal to move_to_position",
    SystemState.MODE_AUTO:  "send a route to execute_route",
    SystemState.MODE_ESTOP: "call ~/estop",
    SystemState.MODE_ALARM: "raised by whoever detects the fault",
    SystemState.MODE_NO_PORT: "elige un puerto: connect por la puerta",
    SystemState.MODE_DISCONNECTED: "se entra solo: el puerto puesto no responde",
}


@dataclass
class Permissions:
    """What may be STARTED right now."""
    jog: bool
    goal: bool
    route: bool


class ModeManager(Node):

    def __init__(self):
        super().__init__("mode_manager")

        self.declare_parameter("publish_rate", 5.0)
        self.declare_parameter("require_link_for_motion", True)
        # How long a /link_ok report stays believable. Longer than the
        # watchdog's publishing period by enough to survive a hiccup, short
        # enough that a dead watchdog stops authorising motion promptly.
        self.declare_parameter("link_timeout", 3.0)
        self.declare_parameter("default_frame", "base_link")
        self.declare_parameter("available_frames", ["base_link", "end_efector"])
        # De donde a donde se mide para poner el cero de trabajo. La punta es un
        # parametro porque el dia que haya pinza deja de ser la brida.
        self.declare_parameter("tcp_frame", "end_efector")

        self._rate = self.get_parameter("publish_rate").value
        self._require_link = self.get_parameter("require_link_for_motion").value
        self._link_timeout = self.get_parameter("link_timeout").value
        self._frame = self.get_parameter("default_frame").value
        self._tcp_frame = self.get_parameter("tcp_frame").value

        # Varios espacios de trabajo, como los G54..G59 de una fresadora, mas
        # el absoluto. Se guardan TODOS y no solo el activo: cambiar de espacio
        # tiene que ser barato, y si cambiar borrase el anterior nadie usaria
        # mas de uno.
        #
        # El indice 0 de estas listas es el relativo 1. El absoluto no cabe
        # aqui porque no se marca: es el cero de la maquina y esta donde esta.
        self._espacios = [[0.0, 0.0, 0.0] for _ in range(SystemState.WORK_SPACES)]
        self._espacio_puesto = [False] * SystemState.WORK_SPACES
        self._espacio_activo = SystemState.WORK_SPACE_ABSOLUTE

        # EL CERO MAQUINA: donde cae la punta con las juntas en su cero. Es una
        # propiedad de la maquina, como `home_position` en input_router, y por
        # eso es un parametro y no algo que se calcule al vuelo.
        #
        # No es el origen de base_link. base_link esta en el eje de la cintura,
        # DENTRO de la maquina, y no es un sitio al que el brazo pueda ir; el
        # cero maquina si -- se llega pulsando HOME -- y por eso es el que sirve
        # de referencia, igual que en una fresadora.
        #
        # SI SE CAMBIA `home_position` O EL URDF, HAY QUE VOLVER A MEDIRLO. El
        # valor sale de la cinematica directa con las seis juntas en cero:
        #     ros2 service call /compute_fk moveit_msgs/srv/GetPositionFK ...
        # Cuanto se queda diciendo "META" antes de volver a REPOSO. Con menos de
        # un segundo no se llega a leer; con mucho mas, estorba a quien ya sabe
        # que llego y quiere seguir.
        self.declare_parameter("arrival_hold", 1.5)
        # Lo mismo que la llegada, porque el trabajo es el mismo: que de tiempo
        # a leerlo. Parametro aparte aun asi, porque los dos carteles estan por
        # motivos distintos -- el de llegada tapa un brazo que acaba de pararse,
        # este sale de una meta que no llego a moverlo -- y el dia que uno tenga
        # que durar otra cosa no hay que tocar el otro.
        self.declare_parameter("unreachable_hold", 1.5)
        self._llegada_hasta = 0.0

        self.declare_parameter("machine_origin", [0.3441, 0.0, 0.426156])
        self._cero_maquina = list(
            self.get_parameter("machine_origin").value)

        # Para leer donde esta la punta cuando se pide el cero. No se guarda de
        # /joint_states ni se calcula aqui: la cadena de transformadas es la
        # misma que usa el planificador, y asi no pueden discrepar.
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._frames = list(self.get_parameter("available_frames").value)

        # --- Authority state ---
        # The base state is what the system returns to when an activity ends. It
        # starts IDLE: coming up in a session state would mean an operator found
        # the system already teaching without having asked.
        self._base = SystemState.MODE_IDLE
        self._activity = ExecutionState.ACTIVITY_NONE
        self._fin = ExecutionState.ENDED_NONE
        self._activity_detail = ""
        # The LATCH and its SOURCES are separate things, and keeping them apart
        # is what makes the two estops compose instead of clash.
        #
        # The sources say where the stop came from and therefore what has to
        # happen for each to go away. The latch is the stop itself, and it
        # survives the source: releasing the button does NOT restart the arm.
        # That is ISO 13850, and the reason is that a mushroom is often released
        # by whoever is closest, not by whoever knows why it was hit.
        self._latched = False
        self._estop_hw = False      # the physical button, mirrored from the arm
        self._estop_sw = False      # asked for from the GUI or the pendant
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_severity = SystemState.SEVERITY_HALT
        self._alarm_detail = ""
        self._alarm_action = ""
        # Si desde el ultimo clear_alarm se enclavo alguna del sistema (una
        # ROUTE_INVALID, o un ALARM_OTHER que no es de link_manager, con
        # severidad que enclava: no NOTICE). Hace falta aparte de
        # _alarm_cause porque una alarma mas suave que llega despues pisa la
        # causa y el detalle aunque no baje la severidad: un "no esta
        # corriendo" tapado por un aviso del brazo se leeria como TILT, y un
        # Cerrar lo borraria. Mientras este puesta, el Cerrar no borra nada y
        # un aviso no puede retirarla (D17; antes protegia las de seguridad).
        self._alarma_de_sistema = False
        self._status = "ready"
        # El ultimo modo que se PUBLICO. Hace falta guardarlo porque el modo no
        # cambia solo cuando alguien llama: la espera de META / INALCANZABLE se
        # agota sola, y entonces _mode() devuelve otra cosa sin que ninguna
        # callback se haya enterado. Comparar contra esto en _publish_state es lo
        # que hace visible ESE cambio, que es el unico que no tiene quien lo
        # cuente.
        #
        # Nace en SIN PUERTO y no en IDLE: sin /link_state todavia, eso es lo
        # que _mode() va a decir en el primer tic, y empezar en IDLE pondria en
        # el registro un "IDLE -> SIN PUERTO" que no ha pasado.
        self._last_mode = SystemState.MODE_NO_PORT

        # The last /link_state received, or None while link_manager has not
        # spoken. None counts as NO_PORT (D3): nobody chose a port yet.
        self._link_state = None

        self._link_ok = not self._require_link

        # "Nobody has reported yet" is not the same as "the link is down", and
        # telling them apart matters: with require_link on and no watchdog
        # running, every request would be refused for a reason that sounds like
        # a hardware fault when it is really a missing node.
        self._link_reported = False
        self._link_at = 0.0

        # /system_state is latched: a GUI or a node that starts later gets the
        # current state immediately instead of sitting blind until the next tick.
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._state_pub = self.create_publisher(SystemState, "/system_state", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self.create_subscription(ExecutionState, "/execution_state",
                                 self._on_execution, 10)
        self.create_subscription(Bool, "/link_ok", self._on_link_ok, 10)
        # El mismo perfil enclavado, y por el mismo motivo pero al reves: el que
        # publica /estop_button habla SOLO cuando el boton cambia, asi que la
        # unica noticia de que la seta esta abajo es la muestra retenida, y un
        # lector VOLATILE no la recibe nunca. Reiniciar esta capa con el boton
        # pulsado (restart_app.sh) es el camino corto al sintoma: mode_manager
        # vuelve creyendo estop_hw:false, se reporta IDLE y publica allow_jog,
        # allow_goal y allow_route en true -- autoriza mover el brazo con el paro
        # de emergencia puesto.
        #
        # /link_ok se queda con la QoS por defecto A PROPOSITO: alli el watchdog
        # republica en cada ciclo y su publicador es VOLATILE, asi que pedir
        # TRANSIENT_LOCAL haria las dos QoS incompatibles y el enlace no llegaria
        # a conectar.
        self.create_subscription(Bool, "/estop_button", self._on_estop_button, latched)
        # /link_state tambien va enclavado, y por el motivo de /estop_button:
        # link_manager lo publica solo cuando cambia, asi que quien llegue tarde
        # (o esta capa si alguien la reinicia) solo sabe por que puerto se
        # trabaja por la muestra retenida. Un lector VOLATILE se quedaria en
        # SIN PUERTO con el simulador conectado.
        self.create_subscription(LinkState, "/link_state", self._on_link_state, latched)
        # Enclavado como lo publica el vigilante. Solo para retirar un aviso
        # cuya causa ya no esta (cabecera); nada de aqui alza una alarma.
        self.create_subscription(ActiveAlarms, "/active_alarms",
                                 self._on_active_alarms, latched)

        self.create_service(SetMode, "~/set_mode", self._srv_set_mode)
        self.create_service(SetReferenceFrame, "~/set_reference_frame", self._srv_set_frame)
        self.create_service(SetWorkSpace, "~/set_work_space", self._srv_set_work_space)
        self.create_service(Trigger, "~/estop", self._srv_estop)
        self.create_service(Trigger, "~/rearm", self._srv_rearm)
        self.create_service(RaiseAlarm, "~/raise_alarm", self._srv_raise_alarm)
        self.create_service(Trigger, "~/clear_alarm", self._srv_clear_alarm)
        self.create_service(SetZero, "~/set_zero", self._srv_set_zero)
        self.create_service(Trigger, "~/clear_zero", self._srv_clear_zero)

        # Republished on a timer as well as on every change. The steady tick is
        # what lets a watchdog notice that this node died: a latched topic alone
        # would keep serving a stale state forever.
        self.create_timer(1.0 / self._rate, self._publish_state)

        # No callback group: this node runs on a single-threaded executor.
        self._hb = Heartbeat(self)

        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"mode_manager ready, {MODE_NAMES[self._mode()]}")

    # ------------------------------------------------------------------
    # The reported state
    # ------------------------------------------------------------------
    def _estop_latched(self):
        return self._latched

    def _no_port(self):
        """Nobody has chosen a port: MODE_NO_PORT.

        D3: "sin ningun /link_state recibido, o con port = NONE, es NO_PORT".
        Nothing is missing and nothing failed; what is left to do is choose.
        DISCONNECTING also lands here, because link_manager already publishes
        it with port NONE: the decision to leave the port is taken.
        """
        return (self._link_state is None
                or self._link_state.port == LinkState.PORT_NONE)

    def _disconnected(self):
        """A port is chosen and does not answer: MODE_DISCONNECTED.

        D3: "con puerto puesto y phase != CONNECTED, es DISCONNECTED". It is
        still coming (CONNECTING), it was lost (LINK_LOST) or the attempt gave
        up (FAILED); the way out is to wait, fix the cable, or close the port
        and try another. Mutually exclusive with _no_port() by construction.
        """
        return (not self._no_port()
                and self._link_state.phase != LinkState.PHASE_CONNECTED)

    def _mode(self):
        """The state to report, in order of precedence.

        A fault outranks everything: the arm may well still be decelerating from
        a route when the estop lands, and reporting AUTO because the activity has
        not cleared yet would tell an operator the exact opposite of the truth.

        Except the link. D3: NO_PORT or DISCONNECTED > ALARM > ESTOP > activity
        > arrival > base.
        """
        # Sin enlace no se sabe nada del brazo: pintar PARO o ALARMA seria
        # afirmar algo que no se puede ver. El enclavamiento y la alarma siguen
        # debajo y reaparecen al reconectar; mientras tanto lo dice
        # status_message y la caja de alarmas lee alarm_cause aparte del modo.
        # Con un matiz desde E-05 y D17: un Cerrar PEDIDO se lleva las alarmas
        # del brazo y de la pila del puerto, y deja el paro y las del sistema
        # (_olvidar_alarma_de_sesion). En LINK_LOST no se toca nada.
        if self._no_port():
            return SystemState.MODE_NO_PORT
        if self._disconnected():
            return SystemState.MODE_DISCONNECTED
        # A NOTICE is shown, not entered. Reporting MODE_ALARM for something
        # that blocks nothing would make the header lie, and teach an operator
        # that the alarm state means nothing in particular.
        if self._alarm_cause != SystemState.ALARM_NONE and self._blocking():
            return SystemState.MODE_ALARM
        if self._estop_latched():
            return SystemState.MODE_ESTOP
        if self._activity != ExecutionState.ACTIVITY_NONE:
            return ACTIVITY_MODE.get(self._activity, self._base)
        # Recien llegado: un rato corto en el que el brazo esta quieto pero
        # todavia no acepta nada. Va DESPUES de la actividad y ANTES del estado
        # base, porque solo se llega aqui con el movimiento ya terminado.
        if self._en_llegada():
            # LA MISMA ESPERA, DOS CARTELES. Antes se decia ARRIVED pasara lo
            # que pasara, asi que un destino fuera de alcance encendia el mismo
            # letrero que uno alcanzado: el brazo quieto se ve igual en los dos
            # casos y nada mas lo distinguia.
            #
            # INALCANZABLE es un AVISO, no una alarma. El brazo esta bien y no
            # se bloquea nada -- los permisos son los del estado base y
            # alarm_cause sigue en ALARM_NONE. El color solo dice que lo pedido
            # no se pudo cumplir.
            if self._fin == ExecutionState.ENDED_UNREACHABLE:
                return SystemState.MODE_UNREACHABLE
            return SystemState.MODE_ARRIVED
        return self._base

    def _reloj(self):
        """Segundos monotonos. time.monotonic y no el reloj de ROS: esto mide
        cuanto lleva un cartel en pantalla, no cuanto tiempo de simulacion ha
        pasado, y con `use_sim_time` los dos no son lo mismo."""
        return time.monotonic()

    def _en_llegada(self):
        """Si todavia dura el rato de "acaba de llegar"."""
        return self._reloj() < self._llegada_hasta

    def _blocking(self):
        """Does the standing alarm restrict anything at all."""
        return (self._alarm_cause != SystemState.ALARM_NONE
                and self._alarm_severity != SystemState.SEVERITY_NOTICE)

    def _permissions(self):
        """Which KINDS of motion are authorised, not whether one may start now.

        The distinction matters. motion_controller rereads its flag WHILE it
        runs -- between the segments of a route, before every jog increment --
        so the flag for whatever holds the arm has to stay true. Turning it off
        because the arm is busy would make a running route withdraw its own
        authority at the first segment boundary and abort itself.

        The other two go false, so the flags still say what is on offer. Two
        requests of the same kind arriving together are settled by the claim in
        motion_controller, which is the only place that can: mutual exclusion
        needs an instant, and a topic is always a message behind.
        """
        # Without a port nothing is authorised, and it has to be said HERE and
        # not left to /link_ok: with no watchdog running (or with
        # require_link_for_motion off) link_ok reads true, and a jog asked for
        # in SIN PUERTO was measured going through the gate as authorised.
        if self._no_port() or self._disconnected():
            return Permissions(False, False, False)

        if self._link_blocks_motion() is not None or self._estop_latched() \
                or self._blocking():
            return Permissions(False, False, False)

        # Recien llegado no se autoriza NADA. Es lo que hace que el cartel de
        # META sea cierto: mientras se lee, el brazo no acepta una orden nueva,
        # asi que nadie encadena un movimiento sobre otro sin haber visto que
        # el primero termino.
        #
        # INALCANZABLE hace lo mismo, y por un motivo distinto: ahi el brazo no
        # se movio, asi que no hay nada que proteger, pero si hay clics
        # repetidos que solapar. Mientras el cartel se lee no entra otra
        # peticion, que es lo que evita encadenar tres metas por pulsar tres
        # veces sin haber visto que la primera no valia.
        if self._activity == ExecutionState.ACTIVITY_NONE and self._en_llegada():
            return Permissions(False, False, False)

        if self._activity == ExecutionState.ACTIVITY_JOG:
            return Permissions(jog=True, goal=False, route=False)
        if self._activity == ExecutionState.ACTIVITY_GOAL:
            return Permissions(jog=False, goal=True, route=False)
        if self._activity == ExecutionState.ACTIVITY_ROUTE:
            return Permissions(jog=False, goal=False, route=True)

        if self._base == SystemState.MODE_TEACH:
            # Jog to position the arm, goals to return to a point already taught.
            # Routes are refused: running one while teaching would move the arm
            # out from under the operator writing the route.
            return Permissions(jog=True, goal=True, route=False)

        return Permissions(jog=True, goal=True, route=True)

    # ------------------------------------------------------------------
    # Inputs from other nodes
    # ------------------------------------------------------------------
    def _on_execution(self, msg: ExecutionState):
        if msg.activity == self._activity and msg.detail == self._activity_detail:
            return
        # Solo al terminar UNA META. Un jog acaba constantemente -- cada
        # incremento es una actividad que empieza y termina -- y poner el cartel
        # en cada uno lo dejaria parpadeando y bloquearia el siguiente paso.
        if (self._activity == ExecutionState.ACTIVITY_GOAL
                and msg.activity == ExecutionState.ACTIVITY_NONE):
            self._fin = msg.last_end
            # Solo hay cartel si la meta llego o si no se pudo alcanzar. Una
            # meta cancelada o fallada a mitad ya se explico en el registro por
            # si sola, y un letrero mas no aniade nada.
            if msg.last_end == ExecutionState.ENDED_UNREACHABLE:
                self._llegada_hasta = (self._reloj()
                                       + self.get_parameter("unreachable_hold").value)
            elif msg.last_end in (ExecutionState.ENDED_OK,
                                  ExecutionState.ENDED_NONE):
                self._llegada_hasta = (self._reloj()
                                       + self.get_parameter("arrival_hold").value)
        self._activity = msg.activity
        self._activity_detail = msg.detail
        # El cartel y la linea de registro los pone _publish_state. Aqui llega
        # solo la MITAD de los cambios de modo -- los que empiezan o terminan una
        # actividad -- y la otra mitad, la espera de llegada que se agota sola,
        # no pasa por ningun sitio.
        self._publish_state()

    def _on_estop_button(self, msg: Bool):
        """Mirror the physical button. This node observes it, it never sets it.

        By the time this arrives the arm has already stopped: the button is wired
        to the firmware and resolved there, without ROS, precisely so that the
        stop does not depend on the health of the software it is stopping. What
        happens here is bookkeeping -- the state catches up with a machine that
        is already safe.
        """
        if msg.data == self._estop_hw:
            return
        self._estop_hw = msg.data
        if msg.data:
            self._latched = True
            self._base = SystemState.MODE_IDLE
            self._status = "paro de emergencia fisico"
            self._transition_explained()
            self._publish_state()
            self._log(EventLog.LEVEL_ERROR,
                      "ESTOP fisico: el boton esta pulsado")
        else:
            # The latch stays. Releasing the button makes rearming POSSIBLE, it
            # does not do it: restarting an arm because somebody untwisted a
            # mushroom is exactly what the standard forbids.
            self._status = "boton liberado; rearma para continuar"
            self._publish_state()
            self._log(EventLog.LEVEL_WARN,
                      "el boton de emergencia se libero; falta rearmar")

    def _on_link_ok(self, msg: Bool):
        self._link_reported = True
        self._link_at = time.monotonic()
        if self._link_ok and not msg.data:
            # Losing the arm mid-motion is a fault, not a state change: latch the
            # estop so recovery goes through an explicit rearm and the operator
            # has to look at the arm before it can move again.
            self._link_ok = False
            if self._activity != ExecutionState.ACTIVITY_NONE:
                self._enter_estop("link to the arm lost")
            else:
                self._publish_state()
            return
        self._link_ok = msg.data
        self._publish_state()

    def _on_link_state(self, msg: LinkState):
        """Follow link_manager. This node derives the two modes, it decides
        nothing about the connection: opening, closing and retrying are
        link_manager's (D1), and the only things done here besides reporting
        are what D3 asks of losing the arm and what D16 asks of a new session.

        One connection is one session (D16): when `session` changes, the tf
        buffer set_zero reads from is emptied. It is the only state this node
        keeps that is derived from time, and it outlives the port: a new port
        is a new clock, and a lookup with Time() would otherwise answer with
        the last transform of the previous session, putting a zero where the
        arm no longer is. The static transforms survive the clear(): tf2
        keeps them in a StaticCache whose clearList() does nothing, and that
        matters, because /tf_static is latched and not republished on a
        timer: a static frame emptied here would not come back until its
        publisher was born again (checked on the live system: world ->
        base_link answers straight after clear(), end_efector only once
        /tf refills it). What is a decision -- the stop latch, the base mode,
        the work zeros -- is not touched here: it lives in this node, which
        is not restarted with the port, precisely so that it survives (D6).
        Nor are the system's alarms, whose cause is not the port (D17).

        The one alarm this callback does drop is the arm's or the port
        stack's, and only on a Close the operator asked for: arriving at
        NO_PORT from DISCONNECTING or FAILED. See _olvidar_alarma_de_sesion
        for which ones and why the stop and the system's alarms stay.
        """
        was_connected = not (self._no_port() or self._disconnected())
        old_session = (self._link_state.session
                       if self._link_state is not None else 0)
        old_phase = (self._link_state.phase
                     if self._link_state is not None else None)
        self._link_state = msg
        if msg.session != old_session:
            # Sesion nueva: se compara si CAMBIA, no si sube, porque un
            # link_manager que se reinicia vuelve a contar desde 0.
            self._tf.clear()
        if (msg.phase == LinkState.PHASE_NO_PORT
                and old_phase in (LinkState.PHASE_DISCONNECTING,
                                  LinkState.PHASE_FAILED)):
            # Un Cerrar pedido: link_manager solo llega a NO_PORT desde una
            # fase con puerto pasando por disconnect. El primer /link_state
            # (None -> NO_PORT) no lo es: no hay sesion que cerrar.
            self._olvidar_alarma_de_sesion()
        if was_connected and (self._no_port() or self._disconnected()):
            # Una sesion de ensenanza no sobrevive a perder el brazo, igual que
            # no sobrevive a un paro: al volver se vuelve a REPOSO y entrar en
            # TEACH es otra vez una decision.
            self._base = SystemState.MODE_IDLE
        self._publish_state()

    def _on_active_alarms(self, msg: ActiveAlarms):
        """Withdraw a standing NOTICE once the watchdog stops reporting it.

        WHAT IT DOES: if the standing alarm is a NOTICE and no alarm in the
        list has its cause, the alarm is dropped, with a line in the log. A
        NOTICE blocks nothing and the mode never went to ALARM for it, so
        there is nothing to acknowledge; latching it only left alarm_cause
        standing until somebody called clear_alarm -- after a move_group
        restart, cause 6 with severity aviso for the rest of the session
        (residue of E-06).

        WHAT IT DOES NOT DO: withdraw anything that restricts. HALT, BLOCK
        and DEENERGISE stay latched until clear_alarm: the condition going
        away is not the operator having seen it. Nor a latched system alarm
        that a NOTICE has since covered (_alarma_de_sistema): when the
        notice repeats the cause -- link_manager's ALARM_OTHER on top of a
        "dejo de responder" -- raise_alarm takes its severity, it reads
        NOTICE, and without the mark the notice going away would take the
        dead node's alarm with it.
        A tilt raised as NOTICE, on the other hand, IS withdrawn: until D17
        the safety causes were kept latched at any severity. Nor does it
        touch base_mode, which clear_alarm drops to IDLE: a notice never
        took it anywhere. And nothing is decided while the watchdog is
        silent: no list, no withdrawal.

        No race with the raise: the watchdog publishes the list before it
        raises, and only after the same cause has headed it for
        alarm_debounce checks, so any list that arrives after a raise
        already carries it while the condition holds.
        """
        if (self._alarm_cause == SystemState.ALARM_NONE
                or self._alarm_severity != SystemState.SEVERITY_NOTICE
                or self._alarma_de_sistema):
            return
        if any(a.cause == self._alarm_cause for a in msg.alarms):
            return
        retirada = ALARM_NAMES.get(self._alarm_cause, "fault")
        detalle = self._alarm_detail
        self._quitar_alarma()
        self._status = MODE_NAMES[self._mode()]
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"aviso retirado, su causa ya no esta ({retirada}): {detalle}")

    def _olvidar_alarma_de_sesion(self):
        """On a Close the operator asked for, drop what came from the port.

        Each alarm follows its source (D17): "una alarma vive lo que vive su
        fuente; el paro vive lo que decida el operador".

        WHAT IT DROPS: the standing alarm when it is the ARM's --
        CAUSAS_DEL_BRAZO, at any severity, DEENERGISE included -- or the
        PORT STACK's, link_manager's own ALARM_OTHER. Their source is no
        longer connected. The arm that answers on the next port reports
        again whatever it still has, and the mode follows from that (D5); in
        Gazebo it does not come back, because the virtual arm restarts whole.
        Before E-05 everything outlived the Close: "1 activa(s)" in SIN
        PUERTO and "ALARMA:7" on reconnecting, with /active_alarms empty.
        Until D17 the tilt, the driver and any DEENERGISE were kept out of
        prudence; closing a port is not a verdict on the arm either way.

        WHAT IT NEVER DROPS: the stop -- estop_sw, the latch and estop_hw are
        not even read here: it is a decision, not a report -- and the
        SYSTEM's alarms: ROUTE_INVALID and any other ALARM_OTHER (a core node
        not running or not answering), whose cause is not the port. Nor
        anything at all while _alarma_de_sistema is set: then the cause and
        detail on show may be a milder alarm's, raised on top of a system one
        that is still underneath.

        base_mode is already IDLE (leaving CONNECTED dropped it), so this
        does not go through clear_alarm, which would log it as the operator's.
        """
        causa = self._alarm_cause
        if causa == SystemState.ALARM_NONE:
            return
        if self._alarma_de_sistema or self._es_del_sistema(causa,
                                                           self._alarm_detail):
            self._log(EventLog.LEVEL_WARN,
                      f"la alarma del sistema sigue tras cerrar el puerto "
                      f"({ALARM_NAMES.get(causa, 'fault')}): {self._alarm_detail}; "
                      "su causa no depende del puerto")
            return
        del_puerto = (causa in CAUSAS_DEL_BRAZO
                      or (causa == SystemState.ALARM_OTHER
                          and self._es_de_link_manager(self._alarm_detail)))
        if not del_puerto:
            # Una causa que esta tabla no conoce: quedarse es lo prudente.
            return
        detalle = self._alarm_detail
        self._quitar_alarma()
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"alarma del puerto cerrado retirada "
                  f"({ALARM_NAMES.get(causa, 'fault')}): {detalle}; "
                  "si sigue, el brazo la dira al volver")

    @classmethod
    def _es_del_sistema(cls, causa, detalle):
        """ROUTE_INVALID, or an ALARM_OTHER that is not link_manager's.

        By cause and detail only, not by severity: the severity says how much
        it restricts, not where it came from. A DEENERGISE is the arm's
        through its cause (only the arm cuts power, and it does so as TILT).
        """
        return (causa in CAUSAS_DEL_SISTEMA
                or (causa == SystemState.ALARM_OTHER
                    and not cls._es_de_link_manager(detalle)))

    @staticmethod
    def _es_de_link_manager(detalle):
        """If an ALARM_OTHER is link_manager's own degraded heartbeat.

        The watchdog writes it as "<node>: <detail>", one per degraded node
        joined with "; ". It counts only if EVERY part is link_manager's: a
        second node degraded in the same alarm is a symptom a new port does
        not cure, and that one stays.
        """
        partes = detalle.split("; ") if detalle else []
        return bool(partes) and all(p.startswith("link_manager: ") for p in partes)

    def _quitar_alarma(self):
        """Empty the alarm fields, and nothing else. base_mode is not touched."""
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_severity = SystemState.SEVERITY_HALT
        self._alarm_detail = ""
        self._alarm_action = ""
        self._alarma_de_sistema = False

    def _link_blocks_motion(self):
        """Return a reason string if the link forbids motion, else None.

        The report EXPIRES. Without that, a watchdog that died while the link
        was green would leave this node authorising motion for ever on the
        strength of one old message -- and the node that would have noticed the
        watchdog was gone is the watchdog. Silence has to mean no.

        This is also what makes the watchdog safe to lose: the system stops
        authorising work instead of collapsing, and the arm has already stopped
        on its own, because the firmware halts when IT stops hearing ROS. Each
        side fails safe without depending on the other.
        """
        if not self._require_link:
            return None
        if self._link_ok and self._link_reported \
                and time.monotonic() - self._link_at > self._link_timeout:
            self._link_ok = False
            self._status = "sin noticias del enlace"
            self._log(EventLog.LEVEL_ERROR,
                      "sin noticias del enlace: se deja de autorizar movimiento")
        if self._link_ok:
            return None
        if not self._link_reported:
            return ("no link report yet: system_watchdog is not publishing "
                    "/link_ok. Start it, or set require_link_for_motion:=false")
        return "link to the arm is down"

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_set_mode(self, req, res):
        requested = req.mode

        # ESTOP still answers here for callers that only know set_mode, but it
        # has its own service and that is the path a stop button should take.
        if requested == SystemState.MODE_ESTOP:
            self._enter_estop("estop requested")
            res.success, res.current_mode, res.message = True, self._mode(), "estop engaged"
            return res

        if requested not in REQUESTABLE:
            res.success, res.current_mode = False, self._mode()
            name = MODE_NAMES.get(requested, str(requested))
            how = HOW_TO_ENTER.get(requested)
            # Say how to get there rather than just refusing. A caller written
            # against a model where you asked for MOVE first should be told what
            # replaced it, not left guessing at a bare rejection.
            res.message = (f"{name} is not requested, it is reported: {how}"
                           if how else f"{name} cannot be requested")
            return res

        # Without a port there is no arm to teach, and the link outranks the
        # alarm and the estop in _mode() for the same reason it is asked first
        # here: whatever else is standing, the arm cannot be seen. IDLE stays
        # accepted, it is how things are wound down.
        if requested == SystemState.MODE_TEACH \
                and (self._no_port() or self._disconnected()):
            res.success, res.current_mode = False, self._mode()
            res.message = "no port open"
            return res

        # An alarm outranks an estop: it is a detected fault, not a decision,
        # so it has to be cleared on its own terms before anything else.
        #
        # A NOTICE is not that. It restricts nothing by definition, and asking
        # `!= ALARM_NONE` here made closing a window refuse the next TEACH --
        # the operator being told to clear an alarm about a peripheral that
        # holds no privilege over the arm. Measured: it cost seven checks
        # across three suites, all of them looking like TEACH was broken.
        # `_blocking()` is the question; ask it everywhere.
        if self._blocking():
            res.success, res.current_mode = False, self._mode()
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "clear it first")
            return res

        if self._estop_latched():
            res.success, res.current_mode = False, self._mode()
            res.message = "estop is latched; call rearm first"
            return res

        if requested == SystemState.MODE_TEACH:
            blocked = self._link_blocks_motion()
            if blocked:
                res.success, res.current_mode = False, self._mode()
                res.message = blocked
                return res

        # Changing the base state while the arm is moving would move the ground
        # under a running activity: it decides what the arm returns to when the
        # activity ends, and that is not a thing to redefine mid-flight. Going to
        # IDLE is allowed anyway, since that is how an operator winds things down.
        if self._activity != ExecutionState.ACTIVITY_NONE \
                and requested != SystemState.MODE_IDLE and not req.force:
            res.success, res.current_mode = False, self._mode()
            res.message = "motion in progress; stop it first or use force"
            return res

        previous = self._base
        self._base = requested
        self._status = MODE_NAMES[requested]
        self._transition_explained()
        self._publish_state()

        if previous != requested:
            note = " (forced)" if req.force else ""
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[previous]} -> {MODE_NAMES[requested]}{note}")

        res.success, res.current_mode = True, self._mode()
        res.message = MODE_NAMES[requested]
        return res

    def _srv_set_frame(self, req, res):
        if req.frame_id not in self._frames:
            res.success = False
            res.message = f"unknown frame '{req.frame_id}'"
            res.active_frame, res.available = self._frame, self._frames
            return res

        # Changing the frame mid-motion would move the goalposts under a jog
        # that is already resolving against the old one.
        if self._activity != ExecutionState.ACTIVITY_NONE:
            res.success = False
            res.message = "motion in progress; cannot change the reference frame"
            res.active_frame, res.available = self._frame, self._frames
            return res

        self._frame = req.frame_id
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, f"reference frame -> {self._frame}")

        res.success = True
        res.message = f"reference frame {self._frame}"
        res.active_frame, res.available = self._frame, self._frames
        return res

    def _srv_estop(self, req, res):
        self._enter_estop("paro de emergencia solicitado")
        res.success, res.message = True, "paro activado"
        return res

    def _srv_rearm(self, req, res):
        # Rearming is for estops. An alarm has its own exit, so that clearing a
        # detected fault is never something that happens by reflex on the way
        # out of a stop.
        #
        # A NOTICE does not count, and the difference is not academic: an
        # optional node going away raises one, so with the old test -- any
        # alarm at all -- closing a window and then pressing the stop left an
        # arm that could not be rearmed until somebody cleared a notice about a
        # window they had shut on purpose. A severity that restricts nothing
        # must not restrict this either. `_permissions()` already reads it this
        # way; this is the same question asked in the same words.
        if self._blocking():
            res.success = False
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "use clear_alarm")
            return res

        # Rearmar es afirmar que el brazo esta en condiciones de moverse, y sin
        # enlace no se le ve. El paro enclavado se queda debajo y se rearma al
        # reconectar, que es lo que status_message dice mientras tanto.
        if self._no_port() or self._disconnected():
            res.success = False
            res.message = "sin enlace con el brazo: no se puede rearmar"
            return res

        if not self._estop_latched():
            res.success, res.message = True, "no hay nada que rearmar"
            return res

        # THE asymmetry, and the reason the two sources cannot clash: this
        # releases the software latch and nothing else. A physical button is
        # released by hand, and a screen that claimed otherwise would report a
        # ready machine with the mushroom still down.
        if self._estop_hw:
            self._estop_sw = False        # lo nuestro si se limpia
            self._publish_state()
            res.success = False
            res.message = ("el paro fisico sigue activo: libera el boton de "
                           "emergencia en el brazo")
            return res

        blocked = self._link_blocks_motion()
        if blocked:
            res.success, res.message = False, f"no se puede rearmar: {blocked}"
            return res

        # Rearming clears the latch and drops the base state to IDLE, never back
        # into a session that was open: resuming has to be a deliberate act.
        self._estop_sw = False
        self._latched = False
        self._base = SystemState.MODE_IDLE
        self._status = "rearmado, IDLE"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, "paro liberado; IDLE")

        res.success, res.message = True, "rearmado; IDLE"
        return res

    def _srv_raise_alarm(self, req, res):
        cause = req.cause if req.cause in ALARM_NAMES else SystemState.ALARM_OTHER
        detail = req.detail or ALARM_NAMES[cause]

        # Re-raising the same cause is normal, not an error: the detector keeps
        # reporting while the condition holds, and that is what stops an
        # operator from clearing their way past a fault that is still there.
        repeated = (self._alarm_cause == cause)

        # The WORST standing alarm wins while more than one is up. A lost
        # encoder arriving after a route-invalid notice must not be softened
        # by it.
        severity = (req.severity if req.severity in SEVERITY_RANK
                    else SystemState.SEVERITY_HALT)
        if (repeated or self._alarm_cause == SystemState.ALARM_NONE
                or SEVERITY_RANK[severity] >= SEVERITY_RANK[self._alarm_severity]):
            self._alarm_severity = severity
        # Se recuerda aunque la causa quede pisada por otra mas suave: es lo
        # que impide que un Cerrar o un aviso que se va se lleven un nodo
        # muerto tapado (ver __init__). Solo si enclava: un aviso del sistema
        # (un nodo opcional que se calla) sigue sin enclavarse, y se retira
        # cuando el vigilante deja de traerlo, como cualquier aviso.
        if (self._es_del_sistema(cause, detail)
                and severity != SystemState.SEVERITY_NOTICE):
            self._alarma_de_sistema = True

        self._alarm_cause = cause
        self._alarm_detail = detail
        self._alarm_action = req.action or ALARM_ACTIONS.get(cause, "")
        self._status = f"alarm: {detail}"
        self._transition_explained()
        self._publish_state()

        if not repeated:
            self._log(EventLog.LEVEL_ERROR,
                      f"ALARMA {SEVERITY_NAMES.get(self._alarm_severity, '')} "
                      f"({ALARM_NAMES[cause]}): {detail}")

        res.success = True
        res.message = f"alarm raised: {ALARM_NAMES[cause]}"
        return res

    def _srv_clear_alarm(self, req, res):
        if self._alarm_cause == SystemState.ALARM_NONE:
            res.success, res.message = True, "no alarm to clear"
            return res

        # No check that the cause is gone: this node is not the one watching for
        # it. Whatever raised the alarm will raise it again on its next check if
        # the condition still holds, which keeps the fault authoritative without
        # mode_manager having to know how to measure every kind of fault.
        cleared = ALARM_NAMES.get(self._alarm_cause, "fault")
        self._quitar_alarma()
        self._base = SystemState.MODE_IDLE
        self._status = "alarm cleared, IDLE"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, f"alarm cleared ({cleared}); IDLE")

        res.success = True
        res.message = f"alarm cleared ({cleared}); IDLE"
        return res

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _enter_estop(self, reason: str):
        already = self._estop_latched()
        self._estop_sw = True
        self._latched = True
        # Drop the base state too: whatever session was open does not survive a
        # stop, for the same reason rearming does not resume one.
        self._base = SystemState.MODE_IDLE
        self._status = reason
        self._transition_explained()
        self._publish_state()
        if not already:
            self._log(EventLog.LEVEL_ERROR, f"ESTOP: {reason}")

    # ------------------------------------------------------------------
    # El cero de trabajo
    # ------------------------------------------------------------------
    def _srv_set_zero(self, req, res):
        """Marcar aqui el origen del espacio de trabajo.

        Se lee de TF y no de un numero que mande quien pulsa: asi el cero sale
        de la misma cadena de transformadas que usa el planificador, y no puede
        quedar puesto en un sitio donde el brazo no estaba.

        Marca el espacio ACTIVO, el que se eligio antes. Con el absoluto puesto
        se rechaza: el cero de la maquina esta donde esta, y no hacer nada en
        silencio dejaria al operador creyendo que marco algo.
        """
        if self._espacio_activo == SystemState.WORK_SPACE_ABSOLUTE:
            res.success = False
            res.message = ("el absoluto no se marca; elige un espacio "
                           "relativo antes de poner el cero")
            return res
        try:
            tr = self._tf.lookup_transform(self._base_frame(), self._tcp_frame, Time())
        except TransformException as e:
            res.success = False
            res.message = f"no se pudo leer donde esta la punta: {e}"
            return res

        p = tr.transform.translation
        i = self._espacio_activo - 1
        # Con los tres en false se entiende que se piden LOS TRES: un servicio
        # en el que no pedir nada no hiciera nada seria una llamada que se puede
        # escribir mal sin que nadie lo note.
        ejes = [req.x, req.y, req.z]
        if not any(ejes):
            ejes = [True, True, True]

        # Marcar un eje suelto sobre un espacio SIN cero deja los otros dos
        # valiendo cero, que no es "sin marcar" sino "marcado en la base". Se
        # rellenan con la posicion actual: el cero queda entero y en un sitio
        # donde el brazo estaba, que es la regla de siempre.
        actual = [p.x, p.y, p.z]
        if not self._espacio_puesto[i]:
            self._espacios[i] = list(actual)
        for k in range(3):
            if ejes[k]:
                self._espacios[i][k] = actual[k]
        self._espacio_puesto[i] = True
        self._publish_state()

        cuales = "".join(n for n, on in zip("xyz", ejes) if on)
        o = self._espacios[i]
        self._log(EventLog.LEVEL_INFO,
                  f"cero {cuales} del espacio {self._espacio_activo} en "
                  f"{o[0] * 1000:.1f}, {o[1] * 1000:.1f}, {o[2] * 1000:.1f} mm")
        res.success = True
        res.message = f"cero {cuales} puesto en el espacio {self._espacio_activo}"
        return res

    def _srv_set_work_space(self, req, res):
        """En que espacio se trabaja. Elegir no es marcar.

        Elegir es barato y se hace a menudo; marcar mueve el origen de todo lo
        que se lea despues. Por eso son dos servicios y no uno con una bandera:
        una sola llamada que hiciera las dos cosas pondria el cero cada vez que
        alguien cambia de espacio para MIRAR.

        Se puede elegir un espacio sin cero marcado. No es un error: es como se
        llega a marcarlo. Lo que se publica dice que ese espacio esta vacio, y
        quien lea sabra que ahi todavia no hay nada que restar.
        """
        if req.space > SystemState.WORK_SPACES:
            res.success = False
            res.message = (f"no hay espacio {req.space}; hay el absoluto y "
                           f"del 1 al {SystemState.WORK_SPACES}")
            res.active_space = self._espacio_activo
            return res

        self._espacio_activo = req.space
        self._publish_state()
        if req.space == SystemState.WORK_SPACE_ABSOLUTE:
            texto = "trabajando en absoluto"
        elif self._espacio_puesto[req.space - 1]:
            texto = f"trabajando en el espacio {req.space}"
        else:
            texto = f"espacio {req.space}, todavia sin cero puesto"
        self._log(EventLog.LEVEL_INFO, texto)
        res.success, res.message = True, texto
        res.active_space = self._espacio_activo
        return res

    def _srv_clear_zero(self, req, res):
        if self._espacio_activo == SystemState.WORK_SPACE_ABSOLUTE:
            res.success = False
            res.message = "el absoluto no tiene cero que quitar"
            return res
        i = self._espacio_activo - 1
        if not self._espacio_puesto[i]:
            res.success, res.message = True, "no habia cero que quitar"
            return res
        self._espacios[i] = [0.0, 0.0, 0.0]
        self._espacio_puesto[i] = False
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, "cero de trabajo quitado")
        res.success, res.message = True, "cero de trabajo quitado"
        return res

    def _base_frame(self):
        """Desde donde se mide en absoluto: el primero de los marcos disponibles.

        No se inventa un nombre: es el mismo `default_frame` con el que arranca
        el sistema, para que no haya dos ideas distintas de que es el absoluto.
        """
        return self.get_parameter("default_frame").value

    def _transition_explained(self):
        """Dar por contada la transicion que se acaba de provocar.

        Quien cambia el modo a proposito sabe POR QUE, y escribe una linea mejor
        que la que sale de mirar el antes y el despues: "ESTOP: link to the arm
        lost" dice algo que "IDLE -> ESTOP" no dice, y su texto de estado
        tampoco se debe pisar con el nombre pelado del modo. Marcarlo ANTES de
        publicar es lo que evita que el mismo cambio salga dos veces en
        /ui/event_log, la linea buena y detras la generica.
        """
        self._last_mode = self._mode()

    def _publish_state(self):
        mode = self._mode()

        # EL MODO TAMBIEN CAMBIA SIN QUE NADIE LLAME, y este es el unico sitio
        # por el que pasan los dos casos. La espera de META / INALCANZABLE se
        # agota sola: _en_llegada() pasa a false y el modo baja a REPOSO en este
        # mismo tic, sin callback de por medio. Mientras esto se hacia en
        # _on_execution ese cambio no lo veia nadie -- medido: catorce segundos
        # despues de una meta fuera de alcance el estado publicado era ya IDLE
        # con los permisos abiertos, pero status_message seguia diciendo
        # UNREACHABLE y el registro no contaba la vuelta. barc_gui pinta ese
        # texto en la linea de detalle, asi que la ventana describia un brazo
        # esperando algo que habia terminado hacia rato.
        if mode != self._last_mode:
            detail = (self._activity_detail
                      if self._activity != ExecutionState.ACTIVITY_NONE else "")
            self._status = f"{MODE_NAMES[mode]}: {detail}" if detail \
                else MODE_NAMES[mode]
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[self._last_mode]} -> {MODE_NAMES[mode]}")
            self._last_mode = mode

        perms = self._permissions()

        msg = SystemState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = mode
        msg.base_mode = self._base
        msg.authorised_source = SOURCE_FOR_MODE.get(mode, SystemState.SOURCE_NONE)

        msg.allow_jog = perms.jog
        msg.allow_goal = perms.goal
        msg.allow_route = perms.route

        msg.alarm_cause = self._alarm_cause
        msg.alarm_severity = self._alarm_severity
        msg.alarm_detail = self._alarm_detail
        msg.alarm_action = self._alarm_action
        msg.motion_active = self._activity != ExecutionState.ACTIVITY_NONE
        msg.estop_latched = self._estop_latched()
        msg.estop_hw = self._estop_hw
        msg.estop_sw = self._estop_sw
        msg.link_ok = self._link_ok
        msg.active_frame = self._frame
        # Se publica el origen YA ELEGIDO, para que quien haga cuentas no tenga
        # que indexar nada. Con el absoluto activo son tres ceros, que es
        # exactamente lo que hay que restar.
        activo = self._espacio_activo
        msg.machine_origin = [float(v) for v in self._cero_maquina]
        if activo == SystemState.WORK_SPACE_ABSOLUTE:
            # El absoluto SIEMPRE tiene origen: es el cero maquina, y esta
            # donde esta lo mire quien lo mire.
            msg.work_origin = [float(v) for v in self._cero_maquina]
            msg.work_origin_set = True
        else:
            msg.work_origin = [float(v) for v in self._espacios[activo - 1]]
            msg.work_origin_set = self._espacio_puesto[activo - 1]
        msg.active_work_space = activo
        msg.work_space_set = list(self._espacio_puesto)
        if mode in (SystemState.MODE_NO_PORT, SystemState.MODE_DISCONNECTED):
            msg.status_message = self._link_status()
        else:
            msg.status_message = self._status

        self._state_pub.publish(msg)

    def _link_status(self):
        """La segunda linea del banner en SIN PUERTO y DESCONECTADO (D15).

        Sale de /link_state en cada publicacion, no se guarda en _status: la
        fase avanza sin pasar por aqui ("Gazebo en pie", "esperando
        move_action"...) y un texto guardado se quedaria en el peldano de
        antes. Al reconectar el modo cambia y _publish_state vuelve a _status.
        """
        ls = self._link_state
        if ls is None or ls.phase == LinkState.PHASE_NO_PORT:
            texto = "sin puerto: elige uno y pulsa Abrir"
        elif ls.phase == LinkState.PHASE_DISCONNECTING:
            # `port` ya es NONE: el nombre del que se cierra viaja en detail,
            # y link_manager lo escribe ya entero ("cerrando el puerto SIM").
            texto = ls.detail or "cerrando el puerto"
        else:
            x = PORT_NAMES.get(ls.port, str(ls.port))
            if ls.phase == LinkState.PHASE_CONNECTING:
                texto = (f"conectando por {x}: {ls.detail}" if ls.detail
                         else f"conectando por {x}")
            elif ls.phase == LinkState.PHASE_LINK_LOST:
                texto = f"enlace perdido por {x}; reintentando"
            elif ls.phase == LinkState.PHASE_FAILED:
                # Con el motivo, si link_manager lo da (grupo 8 de la
                # auditoria): el panel de enlace ya lo ensenaba y el banner
                # se quedaba en el generico, que no dice que falta. detail
                # vacio, o el propio generico (lo que escribe link_manager al
                # agotar la escalera de D12), es el generico: repetirlo tras
                # dos puntos seria decir lo mismo dos veces.
                generico = f"sin respuesta por {x}; cierra el puerto y prueba otro"
                texto = (f"sin respuesta por {x}: {ls.detail}"
                         if ls.detail and ls.detail != generico else generico)
            else:
                # CONNECTED con port NONE: no deberia publicarse, y si llega
                # se lee como lo que dice el puerto, que no hay.
                texto = "sin puerto: elige uno y pulsa Abrir"
        if self._estop_latched():
            texto += "; paro enclavado, rearma al reconectar"
        return texto

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "mode_manager"
        msg.text = text
        self._log_pub.publish(msg)

        if level == EventLog.LEVEL_ERROR:
            self.get_logger().error(text)
        elif level == EventLog.LEVEL_WARN:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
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
