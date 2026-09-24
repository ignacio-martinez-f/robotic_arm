"""The node that watches the others, and the bridge to the arm's own safety.

It is the only node that talks to the arm about SAFETY -- the emergency stop in
both directions -- and the only one that decides whether a symptom is a fault.
Everything else reports; this judges; mode_manager is told.

WHY THE JUDGING IS HERE AND NOT IN THE NODES
  A node that raised its own alarms would be setting policy from inside the
  thing being watched, and a single bad reading would stop the arm. Symptoms
  arrive on /node_heartbeat, get debounced against a count, and only then become
  an alarm. A false alarm is not a harmless conservative choice: it leaves an
  operator with a machine that will not move and no fault to find.

WHY IT WATCHES HEARTBEATS AT ALL
  There is no other way to tell an idle node from a wedged one. Both are alive
  in `ps`, both hold their topics open, and a node that has stopped servicing
  anything looks exactly like a node with nothing to do. route_manager has done
  precisely that -- alive, burning a core, answering nothing -- and a caller
  that fires and forgets read the silence as success. When a node's executor
  stops turning, the timer behind its heartbeat stops too, and the silence is
  the signal.

WHAT IT PUBLISHES, AND WHAT IT DELIBERATELY DOES NOT
  /link_ok says the arm is reachable. In simulation the arm's stand-in is the
  simulator, so it means /joint_states is arriving. mode_manager gates every
  motion on it, which is why the whole system has been running with
  require_link_for_motion:=false until this node existed.

  /estop_button carries the state of the PHYSICAL button. What differs between
  the bench and the simulator is only who drives it: the firmware bridge on the
  real arm, and here a service, so the whole ISO 13850 sequence can be shown
  without a mushroom to twist -- press, watch rearm be refused, release, rearm.

  It is published ON CHANGE, never on a timer. A node repeating "not pressed"
  twice a second would be asserting something it cannot know, and would fight
  anything else driving the topic. Silence means nobody has said otherwise.

  simulated_estop_button is the seam, and it is the whole difference between the
  two: true here, false with real hardware, where the firmware drives the topic
  and no service may fake it. Faking an ENGAGE is harmless; faking a RELEASE
  would clear a physical latch from software, which is the one thing the
  protocol exists to prevent. See mode_manager's README.

WHAT IT FORGETS WHEN THE ARM GOES, AND WHAT IT DOES NOT
  What the arm said about itself belongs to the connection it was said over
  (D16: one connection is one session). It reads /link_state, latched like
  mode_manager, and the moment the phase LEAVES CONNECTED it drops the last
  /arm_fault and the last joint positions. Without that a lost encoder
  reported before Close stayed in /active_alarms for ever -- "1 activa(s)" in
  SIN PUERTO and the same fault again on reconnecting, from a port that no
  longer said it (E-05). A real arm that still has the fault reports it again
  when it comes back, and that is the one that counts (D5).

  It forgets only on LEAVING CONNECTED, not on every phase that is not
  CONNECTED: link_manager republishes CONNECTING as its detail advances, and
  a bridge that reports a fault while the link is still being made must not
  have it wiped by the next step of the ladder.

  What it does not forget is anything that is not a reading: the button
  (latched by whoever drives it) and the heartbeats. And it never clears an
  alarm in mode_manager -- that decision is mode_manager's, which keeps the
  stop and the safety alarms across a Close (see its README).
"""

import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from barc.heartbeat import Heartbeat
from barc_interfaces.msg import (ActiveAlarms, Alarm, ArmFault, EventLog, Heartbeat as HeartbeatMsg,
                                LinkState, SystemState)
from barc_interfaces.srv import RaiseAlarm, SimulateFault


class SystemWatchdog(Node):

    def __init__(self):
        super().__init__("system_watchdog")

        # Core nodes must be there; optional ones may simply not have been
        # launched, and alarming on a node nobody asked for teaches an operator
        # that the alarm state means nothing.
        #
        # The distinction is about being ABSENT, not about mattering less: an
        # optional node that WAS running and went quiet is still a crash, and is
        # still reported. Being optional buys silence about never appearing, not
        # about dying.
        self.declare_parameter("core_nodes", [
            "mode_manager", "link_manager", "motion_controller", "input_router"])
        # input_router es NUCLEO desde que es la unica puerta: sin el no entra
        # ningun comando de nadie. gamepad_driver es opcional porque es un
        # periferico, y el sistema funciona sin ninguno conectado.
        # link_manager es NUCLEO desde que el lanzador le delega la conexion:
        # sin el nadie abre ni cierra un puerto.
        self.declare_parameter("optional_nodes", [
            "route_manager", "tool_manager", "gamepad_driver"])
        # Shown to the operator when a node is gone. RESTARTING THE LAYER, not
        # launching the one node: a node that is wedged rather than dead is
        # still holding its topics, and launching another on top gives two
        # instances fighting over them -- which has already happened once here.
        # One instruction covers both cases and cannot produce that.
        self.declare_parameter("restart_hint", "")
        self.declare_parameter("check_rate", 2.0)
        # Cuanto dura la ventana de reinicio. Tiene que cubrir lo que tarda la
        # capa en bajar y volver -- medido, unos 16 s -- con margen de sobra.
        self.declare_parameter("restart_grace", 35.0)
        self.declare_parameter("heartbeat_timeout", 3.0)
        self.declare_parameter("joint_state_timeout", 1.0)
        # Nothing is judged during startup: app.sh brings the nodes up several
        # seconds apart, and alarming on a node that has not been launched yet
        # would make the system unusable exactly when it is being started.
        self.declare_parameter("startup_grace", 20.0)
        # Consecutive bad checks before a symptom becomes an alarm. A false
        # alarm leaves an operator with a machine that will not move and no
        # fault to find, so a single bad reading is never enough.
        self.declare_parameter("alarm_debounce", 3)
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # From the URDF. A joint sitting exactly on its limit is not a fault,
        # hence the margin: without it, parking the arm against a stop alarms.
        self.declare_parameter("joint_limits_lower",
                               [-3.141593, -0.610865, -0.506145,
                                -3.141593, -2.007129, -3.141593])
        self.declare_parameter("joint_limits_upper",
                               [3.141593, 1.570796, 1.169371,
                                3.141593, 2.007129, 3.141593])
        self.declare_parameter("joint_limit_margin", 0.02)
        # Faults the arm can be simulated into reporting, for the same reason
        # the estop button can: so the whole path is exercisable without one.
        self.declare_parameter("simulated_arm_faults", True)
        # True here, false with real hardware. See the header.
        self.declare_parameter("simulated_estop_button", True)

        g = self.get_parameter
        self._core = list(g("core_nodes").value)
        self._optional = list(g("optional_nodes").value)
        self._expected = self._core + self._optional
        self._restart_hint = g("restart_hint").value
        self._rate = g("check_rate").value
        self._hb_timeout = g("heartbeat_timeout").value
        self._js_timeout = g("joint_state_timeout").value
        self._grace = g("startup_grace").value
        self._debounce = g("alarm_debounce").value
        self._joint_names = list(g("joint_names").value)
        self._lower = list(g("joint_limits_lower").value)
        self._upper = list(g("joint_limits_upper").value)
        self._margin = g("joint_limit_margin").value
        self._simulated_faults = g("simulated_arm_faults").value
        self._arm_fault = None        # last ArmFault, or None if nobody has spoken
        self._simulated_button = g("simulated_estop_button").value

        cb = ReentrantCallbackGroup()

        self._started = time.monotonic()
        self._beats = {}              # node -> (monotonic, status, detail)
        self._js_at = 0.0
        self._joints = {}
        self._state = None
        self._link_ok = False
        self._strikes = {}            # cause -> consecutive bad checks
        self._raised = None           # the cause currently raised, or None
        self._reinicio_hasta = 0.0    # hasta cuando (monotonic) un ausente esta explicado
        self._reinicio_empezo = False # si ya se ha visto irse a alguien
        self._estop_commanded = False
        # La ultima fase de /link_state, o None si link_manager no ha hablado.
        # Solo sirve para ver SALIR de CONNECTED (cabecera).
        self._link_phase = None

        self._link_pub = self.create_publisher(Bool, "/link_ok", 10)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        # Enclavado: una interfaz que abra mas tarde tiene que enterarse de lo
        # que ya estaba mal, no esperar a que cambie algo.
        self._pub_alarms = self.create_publisher(
            ActiveAlarms, "/active_alarms",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))
        # Latched: a mode_manager that starts later must learn the button is
        # down, and a topic that only speaks on change would leave it believing
        # the arm is safe to move.
        self._button_pub = self.create_publisher(
            Bool, "/estop_button",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))
        self._button_down = False

        self.create_subscription(HeartbeatMsg, "/node_heartbeat", self._on_beat, 20,
                                 callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)
        self.create_subscription(ArmFault, "/arm_fault", self._on_arm_fault, 10,
                                 callback_group=cb)
        # Enclavado, con el perfil de mode_manager y por lo mismo: link_manager
        # lo publica solo al cambiar, y un lector VOLATILE que llegue tarde no
        # sabria nunca que el puerto esta abierto ni cuando deja de estarlo.
        self.create_subscription(
            LinkState, "/link_state", self._on_link_state,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST),
            callback_group=cb)

        self._alarm_cli = self.create_client(RaiseAlarm, "/mode_manager/raise_alarm",
                                             callback_group=cb)

        # Quien va a reiniciar la capa lo dice ANTES de matar nada.
        self.create_service(Trigger, "~/expect_restart",
                            self._srv_expect_restart, callback_group=cb)

        if self._simulated_button:
            self.create_service(SetBool, "~/simulate_estop_button",
                                self._srv_simulate_button, callback_group=cb)
        if self._simulated_faults:
            self._fault_pub = self.create_publisher(ArmFault, "/arm_fault", 10)
            self.create_service(SimulateFault, "~/simulate_arm_fault",
                                self._srv_simulate_fault, callback_group=cb)

        self.create_timer(1.0 / self._rate, self._check, callback_group=cb)

        # It watches itself like any other node: a watchdog that did not
        # heartbeat would be the one process nobody notices dying.
        self._hb = Heartbeat(self, callback_group=cb)
        self._log(EventLog.LEVEL_INFO,
                  f"system_watchdog listo; vigila {len(self._core)} nodo(s) de "
                  f"nucleo y {len(self._optional)} opcional(es), "
                  f"{self._grace:.0f} s de gracia al arrancar"
                  + ("; boton de paro SIMULADO" if self._simulated_button else "")
                  + ("; fallos del brazo SIMULABLES" if self._simulated_faults else ""))

    # ------------------------------------------------------------------
    # The physical button
    # ------------------------------------------------------------------
    def _srv_simulate_button(self, req, res):
        """Drive /estop_button by hand, standing in for the mushroom.

        The seam that makes the whole safety sequence demonstrable without
        hardware. On the real arm this service does not exist -- the firmware
        drives the topic -- and that is deliberate: engaging a stop from
        software is harmless, but RELEASING one would clear a physical latch
        from a screen, which is precisely what ISO 13850 forbids and what the
        asymmetry in mode_manager.rearm is built to stop.
        """
        self._set_button(req.data)
        res.success = True
        res.message = ("boton de paro (simulado) PULSADO" if req.data
                       else "boton de paro (simulado) liberado")
        return res

    def _set_button(self, down: bool):
        if down == self._button_down:
            return
        self._button_down = down
        self._button_pub.publish(Bool(data=down))
        self._log(EventLog.LEVEL_ERROR if down else EventLog.LEVEL_WARN,
                  "boton de paro PULSADO" if down
                  else "boton de paro liberado; falta rearmar")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_beat(self, msg: HeartbeatMsg):
        self._beats[msg.node] = (time.monotonic(), msg.status, msg.detail)

    def _on_joints(self, msg: JointState):
        self._js_at = time.monotonic()
        for name, pos in zip(msg.name, msg.position):
            self._joints[name] = pos

    def _on_arm_fault(self, msg: ArmFault):
        """What the arm says about itself.

        Stored, not judged: the mapping from fault to alarm is a table, because
        the decision of WHICH fault this is was already made where the sensor
        is. Re-deciding it here would be a second opinion that is wrong exactly
        when it matters.
        """
        self._arm_fault = msg if msg.fault != ArmFault.FAULT_NONE else None

    def _on_link_state(self, msg: LinkState):
        """Forget what the arm said when the connection it was said over ends.

        WHAT IT DOES: on the way OUT of CONNECTED -- to LINK_LOST,
        DISCONNECTING or anything else -- it drops the last /arm_fault and the
        last joint positions, so /active_alarms stops carrying a fault from a
        port that is no longer there (E-05). Before, the fault was kept with
        no expiry: "1 activa(s)" in SIN PUERTO, and on reconnecting a fault
        nobody had reported in the new session.

        WHAT IT DOES NOT DO: forget on every phase other than CONNECTED. The
        CONNECTING phase is republished as its detail advances, and a fault
        the arm reports while the link is still being made would be wiped by
        the next step. Nor does it touch mode_manager's alarm: whether the
        alarm itself survives the Close is decided there, where the stop and
        the safety alarms are kept.

        The joint positions go for the same reason as the fault. They are a
        reading from the arm, and a joint left past its travel would keep
        re-raising JOINT_LIMIT from the old session's last sample, in SIN
        PUERTO, every twentieth check.
        """
        salia = (self._link_phase == LinkState.PHASE_CONNECTED
                 and msg.phase != LinkState.PHASE_CONNECTED)
        self._link_phase = msg.phase
        if not salia:
            return
        if self._arm_fault is not None:
            self._log(EventLog.LEVEL_INFO,
                      "se olvida el fallo del brazo de la sesion que termina "
                      f"({self._arm_fault.fault}"
                      + (f", {self._arm_fault.joint}" if self._arm_fault.joint else "")
                      + "): si sigue, el brazo lo dira al volver")
        self._arm_fault = None
        self._joints = {}

    def _on_state(self, msg: SystemState):
        self._state = msg
        # The other half of the estop protocol: a virtual stop is COMMANDED by
        # watching estop_sw here, not by a service call. Going through the state
        # topic is what keeps the hardware and the reported state from
        # disagreeing -- if the GUI could de-energise the arm without
        # mode_manager knowing, the two would drift apart in the one situation
        # where they must not.
        if msg.estop_sw != self._estop_commanded:
            self._estop_commanded = msg.estop_sw
            self._command_arm_estop(msg.estop_sw)

    # ------------------------------------------------------------------
    # The bridge to the arm
    # ------------------------------------------------------------------
    def _command_arm_estop(self, engage: bool):
        """Tell the arm to de-energise and stop, or release it.

        THE SEAM. On the real arm this sends the order over the link to the
        firmware, which does what the physical button does in hardware: cut the
        drivers and stop. In simulation there is nothing to send it to, so it is
        logged and no more.

        The order says STOP. It does not say which joints to de-energise -- that
        is firmware policy and must never travel as a ROS message. J2 and J3
        hold the arm against gravity, and a stale config that dropped them would
        turn a safety stop into a fall.
        """
        what = "PARO" if engage else "liberacion del paro"
        self._log(EventLog.LEVEL_WARN,
                  f"[sim] se enviaria al brazo: {what} (sin firmware conectado)")

    # ------------------------------------------------------------------
    # Judging
    # ------------------------------------------------------------------
    def _check(self):
        now = time.monotonic()
        starting = (now - self._started) < self._grace

        self._update_link(now)

        if starting:
            self._hb.busy("periodo de gracia al arrancar")
            return

        # Worst first: the arm being outside its travel outranks a node being
        # quiet, because one is about the machine and the other about the
        # software watching it. Tipping outranks everything: it is the one fault
        # where waiting for another check to agree costs more than being wrong.
        #
        # ALL of them are evaluated, not just up to the first hit. This used to
        # be an `or` chain, and being a short circuit it meant that with the arm
        # past its travel nobody ever asked whether a node had also gone quiet:
        # the second condition was true, standing, and invisible. What gets
        # RAISED is still the first in this order -- the decision about whether
        # the arm may move is made exactly as before -- but what gets REPORTED
        # is everything.
        arm = self._check_arm_fault()
        limites = self._check_joint_limits()
        nodos = self._check_nodes(now)

        activas = [f for f in (arm, limites, nodos) if f is not None]
        # Se publica TODO, tambien durante un reinicio: la ventana calla la
        # alarma, no el hecho.
        self._publish_alarms(activas)

        if self._reiniciando(now):
            if nodos is not None:
                # Ya se fue alguien: el reinicio esta en marcha de verdad.
                self._reinicio_empezo = True
            elif self._reinicio_empezo:
                # Y han vuelto todos: se acabo, y no hay por que seguir ciego el
                # resto del plazo. El plazo es el limite de paciencia, no la
                # duracion: dejarlo correr entero convertiria cada reinicio en
                # medio minuto en el que un nodo puede morirse de verdad sin que
                # nadie lo diga.
                #
                # Hace falta haber VISTO irse a alguien antes de dar el reinicio
                # por terminado. Quien avisa lo hace ANTES de matar, asi que en
                # esos primeros segundos siguen todos vivos: sin esta condicion
                # la ventana se cerraba sola antes de que empezase lo que venia
                # a cubrir, y la alarma volvia igual.
                self._reinicio_hasta = 0.0
                self._reinicio_empezo = False
                self._log(EventLog.LEVEL_INFO,
                          "la capa volvio; se vigila de nuevo")

        if self._reiniciando(now) and nodos is not None:
            # Alguien dijo que iba a reiniciar la capa, asi que un nodo que se
            # calla ya esta explicado. Sin esto, el remedio de una alarma
            # generaba otra: reiniciar mata los nodos, el vigilante los echa de
            # menos y levanta una PARADA que bloquea el brazo justo despues de
            # arreglarlo. Medido, no supuesto.
            #
            # Solo callan los nodos. Un vuelco o una junta fuera de recorrido
            # durante un reinicio siguen siendo un vuelco y una junta fuera:
            # que alguien reinicie software no explica que el brazo se caiga.
            activas = [f for f in (arm, limites) if f is not None]

        fault = activas[0] if activas else None

        if fault is None:
            self._strikes.clear()
            if self._raised is not None:
                # Deliberately NOT calling clear_alarm. The condition going away
                # is not the operator having seen it: they clear it, and if it
                # is still there this node raises it again on the next check.
                self._log(EventLog.LEVEL_INFO,
                          "la causa de la alarma ya no esta; queda por borrar")
                self._raised = None
            self._hb.ok()
            return

        cause, severity, detail, action = fault
        self._hb.degraded(detail)
        self._strikes[cause] = self._strikes.get(cause, 0) + 1
        if self._strikes[cause] < self._debounce:
            return
        self._raise(cause, severity, detail, action)

    def _update_link(self, now):
        """/link_ok: is the arm talking.

        In simulation the arm's stand-in is the simulator, so this is whether
        /joint_states is arriving. Not debounced against a count: at 200 Hz, a
        second of silence is already two hundred missing messages, and waiting
        longer to admit the arm is gone is not caution.
        """
        fresh = self._js_at > 0 and (now - self._js_at) < self._js_timeout
        if fresh == self._link_ok:
            self._link_pub.publish(Bool(data=self._link_ok))
            return
        self._link_ok = fresh
        self._link_pub.publish(Bool(data=fresh))
        self._log(EventLog.LEVEL_INFO if fresh else EventLog.LEVEL_ERROR,
                  "enlace con el brazo restablecido" if fresh
                  else "se perdio el enlace con el brazo: no llega /joint_states")

    def _check_arm_fault(self):
        """Turn what the arm reported into the alarm the system understands.

        A table, not a judgement. The measurement, the threshold and the
        decision all happened at the sensor; repeating any of that here would
        be guessing at a number this node does not have.

        FAULT_TILT_CRITICAL is the only entry that cuts power, and the only one
        in the whole system: past the tipping point the assembly is going over
        on gravity, holding position is a fiction, and the motors being
        back-driven is how they break. Every other fault stops the arm and
        leaves it holding, because a lost encoder endangers the machine and
        nobody else.
        """
        f = self._arm_fault
        if f is None:
            return None
        joint = f" ({f.joint})" if f.joint else ""
        table = {
            ArmFault.FAULT_TILT_WARN: (
                SystemState.ALARM_TILT, SystemState.SEVERITY_HALT,
                "la base esta desnivelada",
                "nivela la base y borra la alarma"),
            ArmFault.FAULT_TILT_CRITICAL: (
                SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
                "LA BASE ESTA VOLCANDO",
                "apartate, endereza el brazo y rearmalo"),
            ArmFault.FAULT_ENCODER_LOST: (
                SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT,
                f"sin lectura de encoder{joint}",
                "revisa el conector del encoder de esa junta"),
            ArmFault.FAULT_ENCODER_BUS: (
                SystemState.ALARM_ENCODER_BUS, SystemState.SEVERITY_HALT,
                "el bus de encoders no responde",
                "revisa el bus y el nodo que lee los encoders"),
            ArmFault.FAULT_DRIVER: (
                SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT,
                f"driver apagado sin motivo{joint}",
                "revisa la alimentacion y el enable de ese driver"),
        }
        entry = table.get(f.fault)
        if entry is None:
            return (SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
                    f.detail or f"el brazo reporta un fallo desconocido ({f.fault})",
                    "revisa el log del firmware")
        cause, severity, detail, action = entry
        return (cause, severity, f.detail or detail, action)

    def _srv_simulate_fault(self, req, res):
        """Make the arm report a fault, standing in for the firmware.

        The same seam as the estop button, and there for the same reason: the
        whole path -- fault, severity, what it does to a route in flight -- has
        to be exercisable before there is an arm to break.
        """
        msg = ArmFault()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.fault = req.fault
        msg.joint = req.joint
        self._fault_pub.publish(msg)
        res.success = True
        res.message = ("el brazo deja de reportar fallos" if not req.fault
                       else f"el brazo reporta el fallo {req.fault}")
        return res

    def _check_joint_limits(self):
        if not self._joints:
            return None
        for i, name in enumerate(self._joint_names):
            if name not in self._joints:
                continue
            q = self._joints[name]
            lo = self._lower[i] - self._margin
            hi = self._upper[i] + self._margin
            if q < lo or q > hi:
                deg = q * 57.29577951308232
                # HALT: where the arm is can no longer be trusted, so it stops
                # where it is rather than carrying on to a point computed from a
                # model that no longer matches the machine.
                return (SystemState.ALARM_JOINT_LIMIT, SystemState.SEVERITY_HALT,
                        f"{name} fuera de recorrido: {deg:.1f} grados",
                        "mueve la junta dentro de su recorrido y borra la alarma")
        return None

    def _check_nodes(self, now):
        """Missing or unhappy nodes.

        A node that never appeared is reported differently from one that stopped:
        the first is usually somebody who did not launch it, the second is a
        node that died or wedged, and sending an operator looking for the wrong
        one wastes the time an alarm is supposed to save.
        """
        silent, missing, degraded, degraded_names = [], [], [], []
        for name in self._expected:
            beat = self._beats.get(name)
            if beat is None:
                if name in self._core:
                    missing.append(name)
            elif now - beat[0] > self._hb_timeout:
                silent.append(name)
            elif beat[1] == HeartbeatMsg.STATUS_DEGRADED:
                degraded.append(f"{name}: {beat[2]}")
                degraded_names.append(name)

        # A node going quiet is BLOCK, not HALT. Nothing about the arm has
        # changed -- its position is still trustworthy -- so refusing new work
        # is enough, and clamping it between two taught points because the
        # gripper manager died would be the sort of over-reaction that teaches
        # operators to ignore alarms. The exception is the node that MOVES the
        # arm: with it gone, nothing is driving anything and stopping is moot,
        # but saying HALT keeps the reported state honest.
        #
        # AND LOSING AN OPTIONAL NODE ONLY WARNS. It holds no privilege over the
        # arm: a screen or a pendant that goes away takes nothing with it --
        # closing the interface's window stops nothing. Blocking on it made
        # closing the GUI leave the arm refusing every command, which is both
        # a lie about the danger and the fastest way to teach an operator that
        # alarms are noise. It is still
        # reported, with the same detail, so the disappearance is never silent.
        restart = "reinicia la capa de aplicacion"
        if self._restart_hint:
            restart += f": {self._restart_hint}"

        if silent:
            core_silent = [n for n in silent if n in self._core]
            if "motion_controller" in core_silent:
                severity = SystemState.SEVERITY_HALT
            elif core_silent:
                severity = SystemState.SEVERITY_BLOCK
            else:
                severity = SystemState.SEVERITY_NOTICE
            accion = (restart + ", y revisa su log" if core_silent
                      else "no bloquea nada; vuelve a lanzarlo cuando quieras")
            return (SystemState.ALARM_OTHER, severity,
                    "dejo de responder: " + ", ".join(silent), accion)
        if missing:
            return (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
                    "no esta corriendo: " + ", ".join(missing),
                    restart)
        if degraded:
            # The reporting node judged its own symptom no further than saying
            # it exists, so this is BLOCK: enough to stop new work, not enough
            # to interrupt what is already running on a node's own say-so.
            #
            # SALVO QUE TODOS SEAN DE link_manager, que entonces es NOTICE.
            # link_manager solo se declara degradado en LINK_LOST, mientras
            # relanza una pieza del puerto que se murio (move_group, con el
            # simulador), y eso ya bloquea por su propio camino:
            # mode_manager pasa a DESCONECTADO y retira los permisos mientras
            # /link_state no vuelva a CONNECTED. Hacerlo ademas BLOCK no
            # bloqueaba nada mas y dejaba la alarma ENCLAVADA, porque este nodo
            # no llama a clear_alarm cuando la causa se va: al recuperarse el
            # enlace se pasaba de DESCONECTADO a ALARMA "link_manager: ..." con
            # /active_alarms ya vacio, una parada sin causa que encontrar
            # (E-06). NOTICE lo sigue diciendo, con las mismas palabras, y el
            # modo vuelve a REPOSO al reconectar.
            #
            # TODOS, no alguno: un degradado de otro nodo en la misma lista es
            # un sintoma que DESCONECTADO no cubre, y sigue mandando BLOCK.
            if all(n == "link_manager" for n in degraded_names):
                severity = SystemState.SEVERITY_NOTICE
            else:
                severity = SystemState.SEVERITY_BLOCK
            return (SystemState.ALARM_OTHER, severity,
                    "; ".join(degraded),
                    "revisa el detalle del nodo que reporta")
        return None

    def _srv_expect_restart(self, req, res):
        """Aviso de que la capa se va a reiniciar.

        Lo llama quien esta a punto de matar nodos a proposito. No apaga la
        vigilancia: las condiciones se siguen viendo y publicando, lo unico que
        no pasa es que un nodo ausente se convierta en alarma mientras dure.

        Es lo mismo que hara falta para distinguir cerrar una ventana de que se
        muera: hoy este nodo no puede notar la diferencia, y por eso hay que
        decirsela.

        El plazo es un LIMITE DE PACIENCIA, no una duracion: la ventana se
        cierra sola en cuanto todos vuelven a latir. Dejarla correr entera
        convertiria cada reinicio en medio minuto en el que un nodo puede
        morirse de verdad sin que nadie lo diga.

        Y si nadie se va, o se va y no vuelve, CADUCA a los restart_grace
        segundos: a partir de ahi un nodo nucleo ausente vuelve a ser alarma.
        Es la red para quien avisa y luego no mata a nadie, o mata y no
        relanza.

        EL PLAZO SE GUARDA EN time.monotonic(), el mismo reloj con que _check
        mide `now`. Se guardaba con get_clock().now(), que en este nodo es la
        hora de pared en segundos desde 1970 (unos 1,8e9), y se comparaba con
        segundos desde el arranque de la maquina: la comparacion salia
        verdadera para siempre y la ventana solo se cerraba si llegaba a ver
        irse y volver a alguien. En un arranque por el icono el aviso llega
        durante la gracia de arranque, el vigilante no ve irse a nadie, y un
        nodo nucleo podia morir despues sin alarma el resto de la sesion
        (E-02). test/test_restart_window.py lo fija.
        """
        grace = self.get_parameter("restart_grace").value
        self._reinicio_hasta = time.monotonic() + grace
        self._reinicio_empezo = False
        self._log(EventLog.LEVEL_INFO,
                  "reinicio anunciado: %.0f s sin alarmar por nodos ausentes"
                  % grace)
        res.success, res.message = True, "aviso recibido"
        return res

    def _reiniciando(self, now):
        """Si sigue abierta la ventana de expect_restart.

        `now` es time.monotonic(), igual que _reinicio_hasta: mezclar aqui el
        reloj de ROS con el monotono es lo que dejaba la ventana abierta para
        siempre.
        """
        return now < self._reinicio_hasta

    def _publish_alarms(self, activas):
        """Lo que se ve mal ahora mismo, entero.

        Se publica siempre, tambien cuando no hay nada: una lista vacia es una
        respuesta -- no pasa nada -- y callarse no lo es. Enclavado, para que
        una pantalla que abra despues se entere igual.
        """
        msg = ActiveAlarms()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.alarms = []
        for cause, severity, detail, action in activas:
            a = Alarm()
            a.cause = cause
            a.severity = severity
            a.detail = detail
            a.action = action
            msg.alarms.append(a)
        self._pub_alarms.publish(msg)

    def _raise(self, cause, severity, detail, action):
        if self._raised == cause and self._strikes.get(cause, 0) % 20 != 0:
            # Re-raising the same cause is how the alarm stays true while the
            # condition holds, but doing it twice a second would bury the log.
            return
        first = self._raised != cause
        self._raised = cause
        if not self._alarm_cli.service_is_ready():
            if first:
                self._log(EventLog.LEVEL_ERROR,
                          f"{detail} (mode_manager no responde para alarmar)")
            return
        req = RaiseAlarm.Request()
        req.cause = cause
        req.severity = severity
        req.detail = detail
        req.action = action
        self._alarm_cli.call_async(req)

        # THE ONE AUTOMATIC POWER CUT. Everything else in this node stops the
        # arm and leaves it holding; this is the case where holding is a
        # fiction. It goes out here rather than through estop_sw because it is
        # a fault the system detected, not a stop anybody asked for.
        if severity == SystemState.SEVERITY_DEENERGISE:
            self._command_arm_estop(True)

        if first:
            self._log(EventLog.LEVEL_ERROR, f"ALARMA: {detail}")

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "system_watchdog"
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
    node = SystemWatchdog()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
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
