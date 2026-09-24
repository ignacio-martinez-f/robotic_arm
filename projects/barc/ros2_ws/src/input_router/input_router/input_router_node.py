"""The door every operator command comes through.

One place where a request becomes a system action, whoever is asking. A GUI, a
gamepad, a touch panel, a script: all of them ask here, and nothing downstream
learns which it was.

WHY ONE DOOR
  Two interfaces that could each move the arm are two hands on it, and the
  arbitration between them has to live somewhere. Here it can be decided; spread
  across the peripherals it cannot.

  It is also what keeps the input layer replaceable. This node knows how to ask
  mode_manager, motion_controller, route_manager and tool_manager for things; no
  peripheral does. Adding one is writing something that calls `~/ui_action`.

COMMANDS THROUGH THE DOOR, DATA THROUGH TOPICS
  Only commands come through here. Reading cannot put two hands on the arm, and
  proxying every read would make this a bottleneck coupled to every data shape
  in the system -- so an interface subscribes to /system_state,
  /route_catalogue, /tool_state, /playback_state and /ui/event_log directly, and
  stays current instead of polling and being a little behind.

THE VOCABULARY IS THE SPECIFICATION
  What is not in `_act_*` is something a peripheral cannot do -- and would
  therefore have to reach around this node to do, which is the one thing that
  must not happen. When something is missing, the fix is a new action here, not
  a client somewhere else.

WHAT IT DOES NOT DO
  It never moves the arm and never decides whether a request is allowed. It
  reads /system_state like everyone else and asks; motion_controller executes,
  mode_manager authorises.

  It knows nothing about any particular device. Axis indices, button layouts,
  arming and profiles belong to the peripheral -- see gamepad_driver, which is
  the first one and deliberately has no privileges this node grants to anybody
  else.
"""

import math
import re
from xml.etree import ElementTree
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from barc.heartbeat import Heartbeat
from barc_interfaces.action import ExecuteRoute, MoveToPosition
from barc_interfaces.msg import EventLog, JogStep, LinkState, SystemState
from barc_interfaces.srv import (EditRoute, ListRoutes, SaveWaypoint, SetLibraryPath,
                                SetWorkSpace, SetZero,
                                SetMode, SetPlayback, SetPort, SetReferenceFrame,
                                SetTool, ToolCommand, TriggerAction)


# The word `connect` and `rescan` take, and the port it names. A table and not
# a chain of ifs: the door turns a word into a number and knows nothing else
# about ports. What each one needs -- a world, a serial device, an arm on the
# network -- is link_manager's business, one module per port there.
PUERTO_DE = {"sim": LinkState.SIM, "usb": LinkState.USB, "wifi": LinkState.WIFI}

# The clients whose server writes its own refusals to /ui/event_log. link_manager
# says "connect rechazado: ...", "disconnect rechazado: ..." and "rescan
# rechazado: ..." itself, because it also refuses what nobody asked through
# this door (initial_port at birth); logging them here as well made every
# refusal two lines (E-28). The answer still goes back to whoever asked, and
# a call that got no answer at all is still logged here: that one the server
# cannot write.
SE_REGISTRAN_SOLOS = frozenset({"link_set_port", "link_disconnect",
                                "link_rescan"})


# Validated against this pendant with the `joy` package (NOT joy_linux: it
# reconnects over Bluetooth and joy_linux does not). Indices are the pad's, so
# a different pad is a parameter change, not a code change.


def _quat_from_rpy(roll, pitch, yaw):
    """Roll/pitch/yaw a cuaternion. A mano, para no arrastrar otra libreria.

    El orden es el mismo que usa motion_controller al leer un punto ensenado
    -- Z despues Y despues X -- porque los mismos tres angulos escritos aqui y
    guardados alli tienen que llevar al brazo al mismo sitio.
    """
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class InputRouter(Node):

    def __init__(self):
        super().__init__("input_router")

        # Every channel a peripheral may send jog increments on. One topic per
        # peripheral, because arbitration is "last active source wins" and that
        # is not decidable if two of them arrive on the same channel. Adding a
        # peripheral is adding a name here.
        self.declare_parameter("jog_sources", ["~/ui_jog", "/gamepad_driver/jog"])
        # How long the source that jogged last keeps the arm to itself.
        self.declare_parameter("owner_hold", 0.5)
        # The route the PENDANT teaches into. It has no keyboard, so it
        # cannot name one; the GUI passes a name through TriggerAction.
        self.declare_parameter("teach_route", "ensenada")
        # A posture the arm can always be sent to, well clear of every limit.
        # Not a taught point: a taught point belongs to a route and can be
        # deleted, while this has to exist on a machine that has never been
        # taught anything. It is a property of the arm, so it is a parameter.
        # Los CEROS de junta, no una postura escogida a ojo. Home es "vuelve al
        # origen del modelo": el sitio desde el que se miden todas las juntas y
        # el que un operador puede reconocer sin consultar nada. Los seis ceros
        # caen dentro del recorrido mecanico de sus juntas -- se comprobo contra
        # los limites del URDF -- asi que la postura es legal por construccion y
        # no por suerte.
        self.declare_parameter("home_position", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        # How far ONE discrete press moves. The stick is a speed control and
        # measures nothing; a button is a distance, and an operator who asks for
        # a millimetre means a millimetre. Both exist because they are different
        # gestures, not because one is better.
        self.declare_parameter("jog_step_mm", 1.0)
        self.declare_parameter("jog_step_deg", 1.0)
        # Beyond this a discrete jog is warned about rather than refused: it
        # still goes the unplanned way, straight in JOINT space, so the tool
        # does not travel the straight line the operator is picturing.
        self.declare_parameter("jog_step_warn_mm", 20.0)
        # Desde donde se miden las coordenadas curvilineas. No se adivina del
        # estado: `active_frame` dice cual esta puesto ahora, no cual es la base
        # de la maquina, y son la misma cadena solo por casualidad.
        self.declare_parameter("base_frame", "base_link")

        g = self.get_parameter
        self._sources = list(g("jog_sources").value)
        self._joints = None
        # Vacio hasta que llegue el URDF. Sin limites no se inventa ninguno: se
        # manda y que decida el de abajo, que es peor mensaje pero no una
        # mentira sobre hasta donde llega la maquina.
        self._limites = {}
        self._base_frame = g("base_frame").value
        self._owner_hold = g("owner_hold").value
        self._teach_route = g("teach_route").value
        self._home = list(g("home_position").value)
        self._step_mm = g("jog_step_mm").value
        self._step_deg = g("jog_step_deg").value
        self._step_warn = g("jog_step_warn_mm").value
        # Points taught from the pendant are numbered. The counter is seeded
        # from the route on entering TEACH, so a second session continues the
        # route instead of overwriting p1 onwards.
        self._point_n = 0
        self._seed_token = 0

        self._state = None
        self._owner = ""
        self._owner_at = 0.0

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        self._jog_pub = self.create_publisher(JogStep, "/jog_step", 10)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        # DATOS por topics, ordenes por una puerta. Leer no puede poner dos manos
        # en el brazo, asi que suscribirse a lo que hace falta para VALIDAR
        # antes de mandar no rompe la regla: la rompe mandar por otro sitio.
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        # El URDF, para sacar los limites de cada junta. Se lee de la MISMA
        # fuente que usa el planificador: unos limites copiados a mano en un
        # parametro se quedan viejos el dia que alguien toca el modelo, y el
        # sintoma seria un movimiento aceptado aqui y rechazado abajo.
        self.create_subscription(
            String, "/robot_description", self._on_urdf,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE),
            callback_group=cb)
        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)
        for topic in self._sources:
            self.create_subscription(
                JogStep, topic,
                lambda msg, src=topic: self._on_peripheral_jog(msg, src), 10,
                callback_group=cb)

        self.create_service(TriggerAction, "~/ui_action", self._srv_action,
                            callback_group=cb)

        # Relative, like the action clients below and for the same reason: a name
        # without a leading slash resolves against this node's NAMESPACE, not its
        # name, so in the default one these are still /mode_manager/estop and the
        # rest -- `ros2 service list` says so -- and inside a namespace they travel
        # with the servers that answer them. Absolute, the servers would follow the
        # namespace and these would stay pointing at the root: nothing raises, and
        # the symptom is a door that quietly stops opening.
        self._cli = {
            "estop": self.create_client(Trigger, "mode_manager/estop", callback_group=cb),
            "rearm": self.create_client(Trigger, "mode_manager/rearm", callback_group=cb),
            "clear_alarm": self.create_client(Trigger, "mode_manager/clear_alarm",
                                              callback_group=cb),
            "set_work_space": self.create_client(
                SetWorkSpace, "mode_manager/set_work_space",
                callback_group=cb),
            "set_zero": self.create_client(SetZero, "mode_manager/set_zero",
                                           callback_group=cb),
            "clear_zero": self.create_client(Trigger, "mode_manager/clear_zero",
                                             callback_group=cb),
            "set_mode": self.create_client(SetMode, "mode_manager/set_mode",
                                           callback_group=cb),
            "set_frame": self.create_client(SetReferenceFrame,
                                            "mode_manager/set_reference_frame",
                                            callback_group=cb),
            "playback": self.create_client(SetPlayback, "motion_controller/set_playback",
                                           callback_group=cb),
            "save": self.create_client(SaveWaypoint, "route_manager/save_waypoint",
                                       callback_group=cb),
            "list": self.create_client(ListRoutes, "route_manager/list_routes",
                                       callback_group=cb),
            "edit": self.create_client(EditRoute, "route_manager/edit_route",
                                       callback_group=cb),
            "library": self.create_client(SetLibraryPath,
                                          "route_manager/set_library_path",
                                          callback_group=cb),
            "tool": self.create_client(ToolCommand, "tool_manager/command",
                                       callback_group=cb),
            "set_tool": self.create_client(SetTool, "tool_manager/set_tool",
                                           callback_group=cb),
            "sim_button": self.create_client(
                SetBool, "system_watchdog/simulate_estop_button",
                callback_group=cb),
            # The port. Open and close are two services, not a toggle, for
            # the reason estop and rearm are: a retried call must never close
            # a port it meant to open. ~/rescan has SetPort's shape with the
            # option left empty.
            "link_set_port": self.create_client(SetPort, "link_manager/set_port",
                                                callback_group=cb),
            "link_disconnect": self.create_client(Trigger, "link_manager/disconnect",
                                                  callback_group=cb),
            "link_rescan": self.create_client(SetPort, "link_manager/rescan",
                                              callback_group=cb),
        }

        # Actions, not services: starting a route or a goal is work with a
        # duration, and the two long-running things the arm does are the two
        # that could not be asked for through this door until now.
        #
        # No leading slash on purpose. motion_controller creates both servers
        # with relative names, so a relative name here resolves against the same
        # namespace and the two sides travel together the day the simulator is
        # launched inside one to hold two arms. Absolute, the servers would move
        # under the namespace and these clients would stay pointing at the root:
        # nothing raises, and the symptom is actions that never answer. In the
        # default namespace this is still /execute_route and /move_to_position,
        # which `ros2 action list` confirms.
        self._route_cli = ActionClient(self, ExecuteRoute, "execute_route",
                                       callback_group=cb)
        self._goal_cli = ActionClient(self, MoveToPosition, "move_to_position",
                                      callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  "input_router listo; escucha jog en "
                  + ", ".join(self._sources))

    # ------------------------------------------------------------------
    # Profiles
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        self._state = msg
    def _on_peripheral_jog(self, msg: JogStep, source: str):
        """A peripheral asking for an increment.

        Every one of them comes through here rather than straight to /jog_step,
        so the arbitration between them has one place to live. A peripheral
        publishing jog steps directly would be a second hand on the same arm
        with nothing deciding between them -- which is the whole reason this
        node exists.

        The source is the TOPIC it arrived on, which is why each peripheral gets
        its own: last-active-source-wins needs to be able to tell them apart,
        and a shared channel makes that undecidable.
        """
        if not self._claim(source):
            return
        if self._state is None or not self._state.allow_jog:
            return
        self._jog_pub.publish(msg)

    # ------------------------------------------------------------------
    # Arming
    # ------------------------------------------------------------------
    def _claim(self, source: str):
        """Last active source wins, and holds the arm briefly after it stops.

        Applied to JOG ONLY. Actions are never arbitrated: a stop pressed on a
        pad while somebody is jogging from a screen has to work, and deciding
        who "owns" the arm is not a question an emergency stop should be asking.
        """
        now = time.monotonic()
        if self._owner and self._owner != source and now - self._owner_at < self._owner_hold:
            return False
        self._owner, self._owner_at = source, now
        return True

    # ------------------------------------------------------------------
    # Actions
    # ------------------------------------------------------------------
    def _srv_action(self, req, res):
        """Run an action for the GUI.

        `success` means the request was DISPATCHED, not that it worked. The
        calls behind it are not awaited -- see _call -- so this cannot promise
        an outcome without blocking, and blocking here would put the GUI on the
        same thread that has to keep up with the pad. What actually happened
        arrives on /ui/event_log and /system_state, which is where the GUI is
        watching anyway.
        """
        ok, why = self._run(req.action, "gui", req.argument)
        res.success = ok
        res.message = why or "solicitado"
        return res

    def _run(self, action: str, source: str, argument: str = ""):
        """Run one named action. Returns (ok, message).

        Dispatch is by method name so that adding an action is adding a method:
        the vocabulary and the code cannot drift apart, and an unknown action
        fails by name instead of doing nothing at all.
        """
        fn = getattr(self, f"_act_{action}", None)
        if fn is None:
            return False, f"accion desconocida '{action}'"
        return fn(source, argument)

    def _call(self, name, request):
        """Fire a service call without blocking, and report what came back.

        Not awaited: these run inside a joy callback at pad rate, and blocking
        one on a round trip would stall the next frame of input. But not awaited
        is not the same as not read -- the refusal arrives on a callback and goes
        to the event log, so a button that did nothing says why. Without that a
        refused action is indistinguishable from a dead one.
        """
        cli = self._cli[name]
        if not cli.service_is_ready():
            return False, f"{name} no responde"

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, f"{name}: sin respuesta")
                return
            if (not getattr(res, "success", True)
                    and name not in SE_REGISTRAN_SOLOS):
                self._log(EventLog.LEVEL_WARN,
                          f"{name}: {getattr(res, 'message', 'rechazado')}")

        cli.call_async(request).add_done_callback(done)
        return True, ""

    # --- the vocabulary ---
    def _act_estop(self, source, argument=""):
        """One button, two meanings, decided by the state -- never by a toggle
        in the service. A service that toggled would RELEASE the stop on a
        repeated or retried call, which is ordinary on a network."""
        st = self._state
        if st is not None and st.estop_latched:
            if st.estop_hw:
                return False, ("el paro fisico sigue activo: libera el boton "
                               "en el brazo")
            return self._call("rearm", Trigger.Request())
        return self._call("estop", Trigger.Request())

    def _act_estop_button(self, source, argument=""):
        """Press or release the PHYSICAL button, simulated.

        Only exists because the simulator has no mushroom. It is what makes the
        ISO 13850 sequence demonstrable end to end -- press, watch rearm be
        refused, release, rearm -- and on the real arm the service behind it is
        not there at all, because releasing a physical latch from a screen is
        the one thing that protocol forbids.
        """
        st = self._state
        down = (argument.lower() not in ("0", "false", "off", "no")
                if argument else not (st is not None and st.estop_hw))
        req = SetBool.Request()
        req.data = down
        return self._call("sim_button", req)

    def _act_clear_alarm(self, source, argument=""):
        return self._call("clear_alarm", Trigger.Request())

    def _act_set_zero(self, source, argument=""):
        """Marcar aqui el origen del espacio de trabajo: `set_zero` o `set_zero x`.

        DONDE se marca no lleva argumento a proposito: el cero es donde ESTA la
        punta, y dejarlo escribir a mano seria dejar poner el cero en un sitio
        donde el brazo no ha estado. Lo lee mode_manager de la misma cadena de
        transformadas que usa el planificador.

        QUE EJES si: `x`, `y`, `z` o cualquier combinacion, y sin argumento los
        tres. Asi se amarra una pieza de verdad -- se toca una cara y se pone a
        cero solo esa coordenada, luego otra cara y otro eje -- en vez de
        obligar a colocar la punta en una esquina exacta que a menudo no existe
        o no se alcanza, que es de donde salen los ceros puestos a ojo.
        """
        crudo = argument.strip().lower()
        req = SetZero.Request()
        if not crudo:
            req.x = req.y = req.z = True
        else:
            if any(c not in "xyz" for c in crudo):
                return False, f"'{crudo}' no son ejes; usa x, y, z o nada"
            req.x = "x" in crudo
            req.y = "y" in crudo
            req.z = "z" in crudo
        return self._call("set_zero", req)

    def _act_set_work_space(self, source, argument=""):
        """En que espacio de trabajo se trabaja: `abs`, o `1`..`3`.

        ELEGIR NO ES MARCAR. Este solo dice cual; el cero de ese espacio se
        pone con `set_zero`, y se pone donde este la punta. Separado a
        proposito: elegir es barato y se hace a menudo, y marcar mueve el
        origen de todo lo que se lea despues, asi que no puede caer por
        accidente al cambiar de espacio para mirar.
        """
        crudo = argument.strip().lower()
        if crudo in ("abs", "absoluto", "0", ""):
            espacio = SystemState.WORK_SPACE_ABSOLUTE
        else:
            try:
                espacio = int(crudo)
            except ValueError:
                return False, f"'{crudo}' no es un espacio; usa abs o 1..3"
        req = SetWorkSpace.Request()
        req.space = espacio
        return self._call("set_work_space", req)

    def _act_clear_zero(self, source, argument=""):
        return self._call("clear_zero", Trigger.Request())

    def _act_teach_toggle(self, source, argument=""):
        st = self._state
        if st is None:
            return False, "sin estado del sistema"
        if argument:
            self._teach_route = argument
        entering = st.base_mode != SystemState.MODE_TEACH
        req = SetMode.Request()
        req.mode = SystemState.MODE_TEACH if entering else SystemState.MODE_IDLE
        ok, why = self._call("set_mode", req)
        if ok and entering:
            # A cero ANTES de sembrar, y por eso el contador arranca cada sesion
            # de nuevo: dejarlo como quedo hacia que la segunda sesion siguiera
            # numerando desde donde acabo la primera, y los puntos salian p13,
            # p14, p15 en una ruta recien creada.
            self._point_n = 0
            self._seed_point_counter()
        return ok, why

    def _seed_point_counter(self):
        """Continue numbering where the route left off.

        Without this a second teaching session starts at p1 again and silently
        REPLACES the points of the first: route_manager matches points by name,
        which is what makes re-teaching a single point work at all.
        """
        cli = self._cli["list"]
        if not cli.service_is_ready():
            return
        self._seed_token += 1
        token = self._seed_token
        req = ListRoutes.Request()
        req.name_filter = self._teach_route

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                return
            # Dos condiciones, y cada una tapa un fallo distinto que ya ocurrio:
            #
            #   token   una sesion posterior ya pidio otra semilla, y esta
            #           respuesta es de la anterior -- llega tarde y miente.
            #   ==0     alguien guardo un punto mientras la consulta viajaba.
            #           Sembrar entonces retrocede el contador y el segundo
            #           punto REEMPLAZA al primero: se vio como una ruta de dos
            #           puntos cuando se habian guardado tres.
            if token != self._seed_token or self._point_n != 0:
                return
            self._point_n = next((r.point_count for r in res.routes
                                  if r.name == self._teach_route), 0)

        cli.call_async(req).add_done_callback(done)

    def _act_run_route(self, source, argument=""):
        """Start a stored route. The argument is its name.

        Distinct from `play`, which RESUMES one already loaded -- and until this
        existed there was no way to start one through this node at all, so the
        GUI would have had to reach past it to the action server. That would
        have put a second hand on the arm with nothing arbitrating between them,
        which is the one thing this node is for.
        """
        if not argument:
            return False, "hace falta el nombre de la ruta"
        if not self._route_cli.server_is_ready():
            return False, "execute_route no responde"
        # `ruta[:ciclica[:desde[:velocidad]]]`. Cyclic playback is a real mode
        # of operation, not a debug switch: a demonstration that stops after one
        # pass is a different thing from a cell running a task.
        parts = argument.split(":")
        goal = ExecuteRoute.Goal()
        goal.route_name = parts[0]
        if len(parts) > 1:
            goal.loop = parts[1].lower() in ("1", "true", "si", "ciclica", "loop")
        if len(parts) > 2 and parts[2].isdigit():
            goal.start_index = int(parts[2])
        if len(parts) > 3:
            try:
                goal.velocity_scaling = float(parts[3])
            except ValueError:
                return False, f"'{parts[3]}' no es una velocidad"
        self._route_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO,
                  f"ruta '{goal.route_name}' lanzada"
                  + (" en ciclo" if goal.loop else ""))
        return True, f"ruta '{goal.route_name}'"

    def _on_joints(self, msg):
        self._joints = msg

    def _on_urdf(self, msg):
        """Los limites de cada junta, sacados del URDF que publica el sistema.

        Se guardan en radianes, que es como vienen y como viajan; la conversion
        a grados es cosa de quien los ensena.
        """
        try:
            raiz = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"no se pudo leer el URDF: {e}")
            return
        limites = {}
        for junta in raiz.findall("joint"):
            lim = junta.find("limit")
            nombre = junta.get("name")
            if lim is None or nombre is None:
                continue
            lo, hi = lim.get("lower"), lim.get("upper")
            if lo is None or hi is None:
                continue
            limites[nombre] = (float(lo), float(hi))
        if limites:
            self._limites = limites
            self.get_logger().info(f"limites de {len(limites)} juntas leidos del URDF")

    def _act_joint(self, source, argument=""):
        """Llevar UNA junta a un angulo: `j3:45`, en grados.

        No es un jog. Un jog dice cuanto moverse y esto dice ADONDE ir, que es
        lo que hace falta cuando se conoce el numero -- una postura de un plano,
        un cero de fabricante -- y contarlo a incrementos seria pedirle al
        operador que haga la resta.

        Va como meta articular: sin cinematica inversa y sin ambiguedad. Las
        otras cinco juntas se dejan donde estan, leidas de /joint_states, no
        supuestas: suponerlas moveria cinco juntas para colocar una.

        SE COMPRUEBAN LOS LIMITES AQUI, y se dicen. Mandarlo y dejar que falle
        abajo da un rechazo sin numeros -- "no se pudo planificar" -- cuando lo
        que el operador necesita saber es hasta donde puede pedir.
        """
        crudo = argument.strip().lower()
        nombre, _, valor = crudo.partition(":")
        if not nombre.startswith("j") or not valor:
            return False, "usa j1..j6 y el angulo, p.ej. j3:45"
        try:
            indice = int(nombre[1:])
        except ValueError:
            return False, f"'{nombre}' no es una junta; usa j1..j6"
        try:
            grados = float(valor)
        except ValueError:
            return False, f"'{valor}' no es un angulo"

        msg = self._joints
        if msg is None or not msg.name:
            return False, "todavia no se sabe donde estan las juntas"
        if not 1 <= indice <= len(msg.name):
            return False, f"no hay junta {indice}; hay {len(msg.name)}"

        st = self._state
        if st is None or not st.allow_goal:
            return False, "no se permite mover ahora mismo"

        GRADO = 0.017453292519943295
        objetivo = grados * GRADO
        junta = msg.name[indice - 1]
        lim = self._limites.get(junta)
        if lim is not None and not lim[0] <= objetivo <= lim[1]:
            return False, (f"{junta} llega de {lim[0] / GRADO:.1f} a "
                           f"{lim[1] / GRADO:.1f} grados; {grados:.1f} se sale")

        if not self._goal_cli.server_is_ready():
            return False, "move_to_position no responde"
        destino = list(msg.position)
        destino[indice - 1] = objetivo
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(v) for v in destino]
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"{junta} a {grados:.1f} grados")
        return True, f"{junta} a {grados:.1f}"

    def _act_jog(self, source, argument=""):
        """One discrete increment: `+x`, `-z`, `+rx`, `+j3`... optionally `+x:5`.

        The incremental half of jogging, and the one a screen needs: an arrow
        button is a distance, not a speed. Ask for a millimetre and the arm
        moves a millimetre -- the IK resolves it exactly the way it resolves a
        stick increment, because a stick increment IS this with the distance
        computed from how far the thumb has pushed.

        A jog is a SHORT move, and short is doing work in that sentence. It goes
        the unplanned way -- one point straight to the controller, no collision
        checking, interpolated in JOINT space -- which is indistinguishable from
        a straight line at a millimetre and visibly not one at a hundred. Past
        jog_step_warn_mm it says so and still does it: the operator is watching,
        and refusing would be deciding for them. If the tool has to travel in a
        straight line, that is a route with a LIN segment, not a jog.
        """
        # name -> (campo, indice, es_lineal, espacio)
        #
        # El espacio va EN LA TABLA y no aparte porque el nombre del eje ya lo
        # dice: nadie escribe `rho` pensando en cartesianas. Asi la pantalla
        # cambia de sistema cambiando que botones ensena, sin un ajuste mas que
        # recordar ni un estado que se pueda quedar desincronizado con lo que se
        # esta mirando.
        #
        # `phi` sale una sola vez, en cilindricas, y no es una omision: en
        # esfericas d_phi con r y theta fijos describe EL MISMO circulo
        # horizontal que en cilindricas con rho y z fijos. Dos nombres para el
        # mismo movimiento solo darian dos formas de escribirlo.
        CART = JogStep.SPACE_CARTESIAN
        JNT = JogStep.SPACE_JOINT
        axes = {
            "x": ("lin", 0, True, CART), "y": ("lin", 1, True, CART),
            "z": ("lin", 2, True, CART),
            "rx": ("ang", 0, False, CART), "ry": ("ang", 1, False, CART),
            "rz": ("ang", 2, False, CART),
        }
        # CONGELADO: los ejes curvilineos             (2026-08-30)
        #
        # Se quitan del vocabulario, no del proyecto. Se implementaron antes de
        # tiempo -- el sistema no tiene ni una beta -- y sostener tres sistemas
        # de coordenadas en cada capa multiplica el trabajo de cada cambio en la
        # unica que se usa. Decision del usuario, y es la correcta.
        #
        # Lo que hacian: las tres componentes viajan en `linear`, con las
        # unidades que fija JogStep -- [m, rad, m] en cilindricas y
        # [m, rad, rad] en esfericas -- asi que el indice y la unidad NO van
        # siempre juntos, que es la parte que cuesta acertar.
        #
        # `phi` salia una sola vez, en cilindricas, y no era una omision: en
        # esfericas d_phi con r y theta fijos describe EL MISMO circulo
        # horizontal que en cilindricas con rho y z fijos.
        #
        #     CIL = JogStep.SPACE_CYLINDRICAL
        #     ESF = JogStep.SPACE_SPHERICAL
        #     "rho": ("lin", 0, True, CIL), "phi": ("lin", 1, False, CIL),
        #     "r": ("lin", 0, True, ESF), "theta": ("lin", 1, False, ESF),
        #
        # Para descongelar hace falta ademas: en motion_controller las cuatro
        # conversiones y _curvilinear_step, y en barc_gui el selector de
        # sistema de la pestana de movimiento.
        for n in range(1, 7):
            axes[f"j{n}"] = ("joint", n - 1, False, JNT)

        crudo = argument.strip().lower()

        # UN VECTOR EN EL PLANO: `jog vec:12.5,-7.3`, en milimetros.
        #
        # CONGELADO 2026-08-30 con el stick de la GUI, que era quien lo mandaba.
        # Ver la cabecera de barc_gui/include/barc_gui/stick.hpp: alli esta el
        # porque. Se queda escrito porque es lo que va a necesitar el mando --
        # un stick de verdad da una direccion libre, no ocho -- y ya estaba
        # probado contra el brazo antes de pararlo.
        #
        # Lo que hacia: meter las componentes en UN SOLO JogStep. En dos
        # peticiones no vale, porque motion_controller descarta la segunda
        # mientras corre la primera. La combinacion de ejes con nombre --
        # `+x+y`, la de las esquinas del pad -- si esta viva, y es la misma idea.
        #
        # if crudo.startswith("vec:"):
        #     try:
        #         comp = [float(v) for v in crudo[4:].split(",")]
        #     except ValueError:
        #         return False, f"'{crudo[4:]}' no son numeros separados por comas"
        #     if len(comp) not in (2, 3):
        #         return False, "vec pide dos o tres numeros, en mm"
        #     if len(comp) == 2:
        #         comp.append(0.0)
        #     st = self._state
        #     if st is None or not st.allow_jog:
        #         return False, "no se permite mover ahora mismo"
        #     msg = JogStep()
        #     msg.header.stamp = self.get_clock().now().to_msg()
        #     msg.header.frame_id = st.active_frame
        #     msg.space = JogStep.SPACE_CARTESIAN
        #     msg.linear.x, msg.linear.y, msg.linear.z = [v / 1000.0 for v in comp]
        #     if not self._claim("~/ui_action"):
        #         return False, "otro periferico tiene el brazo ahora mismo"
        #     self._jog_pub.publish(msg)
        #     return True, ("vec %.1f,%.1f,%.1f mm" % tuple(comp))

        spec, _, size = crudo.partition(":")

        # DOS EJES A LA VEZ: `+x+y`, que es lo que pide una esquina de la
        # cruceta. Van los dos en el MISMO JogStep -- el mensaje lleva un
        # Vector3 -- porque en dos peticiones motion_controller descarta la
        # segunda mientras corre la primera y el brazo se moveria en un solo eje
        # sin que nada lo dijera.
        #
        # Solo entre lineales cartesianos. Mezclar una junta con un eje, o dos
        # juntas, pediria dos movimientos que no comparten ni espacio ni
        # unidades, y no hay forma de escribirlo en un JogStep.
        partes = re.findall(r"[+-][a-z0-9]+", spec)
        if len(partes) > 1:
            comp = {}
            for parte in partes:
                s_i = -1.0 if parte[0] == "-" else 1.0
                n_i = parte[1:]
                if n_i not in ("x", "y", "z"):
                    return False, f"'{n_i}' no se puede combinar; solo x, y, z"
                if n_i in comp:
                    return False, f"'{n_i}' esta dos veces"
                comp[n_i] = s_i
            st = self._state
            if st is None or not st.allow_jog:
                return False, "no se permite mover ahora mismo"
            paso = float(size) / 1000.0 if size else self._step_mm / 1000.0
            msg = JogStep()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = st.active_frame
            msg.space = JogStep.SPACE_CARTESIAN
            for n_i, s_i in comp.items():
                setattr(msg.linear, n_i, s_i * paso)
            if not self._claim("~/ui_action"):
                return False, "otro periferico tiene el brazo ahora mismo"
            self._jog_pub.publish(msg)
            return True, f"{spec} {paso * 1000:g} mm"

        sign = -1.0 if spec.startswith("-") else 1.0
        name = spec.lstrip("+-")
        if name not in axes:
            return False, ("usa +/- seguido de x y z (mm), rx ry rz (grados) "
                           "o j1..j6 (grados de una junta)")
        campo, idx, linear, espacio = axes[name]

        if size:
            try:
                amount = float(size)
            except ValueError:
                return False, f"'{size}' no es una distancia"
        else:
            amount = self._step_mm if linear else self._step_deg

        st = self._state
        if st is None or not st.allow_jog:
            return False, "no se permite mover ahora mismo"
        # CONGELADO con los ejes curvilineos. Las curvilineas se definen
        # respecto a la BASE, y motion_controller rechaza una pedida en otro
        # marco -- un radio medido desde la herramienta no es el radio que
        # nadie quiso decir -- pero lo hace con un aviso en SU log, donde el
        # operador no mira. Por eso se decia aqui, que es donde se pregunto.
        #
        # if espacio in (CIL, ESF) and st.active_frame != self._base_frame:
        #     return False, (f"'{name}' se mide desde la base; cambia el marco "
        #                    f"a {self._base_frame} o usa x y z")
        if linear and amount > self._step_warn:
            self._log(EventLog.LEVEL_WARN,
                      f"paso de {amount:.0f} mm: el jog no planifica, asi que el "
                      "TCP no ira en linea recta")

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = st.active_frame
        msg.space = espacio
        value = sign * (amount / 1000.0 if linear
                        else amount * 0.017453292519943295)

        if campo == "joint":
            # One joint, by name. Nothing about a joint needs a reference frame
            # or an inverse kinematics solution, and it is the only way out of a
            # pose where the cartesian jog has none -- which is why `home` is
            # not the only answer to an arm parked against a stop.
            #
            # SE COMPRUEBA EL LIMITE ANTES DE MANDARLO, y esto arreglo un fallo
            # que se veia: contra un tope, el jog articular no decia nada -- el
            # cartesiano al menos falla en la IK y lo cuenta -- y seguir
            # pulsando mandaba una y otra vez una posicion imposible. El
            # controlador la aceptaba, no la alcanzaba, y devolvia un fallo de
            # ejecucion que dejaba la simulacion trabada.
            #
            # Los limites son los del URDF, los mismos que usa `joint`. Sin
            # ellos -- si el URDF no ha llegado todavia -- se manda igual: es
            # peor mensaje, pero no una mentira sobre hasta donde llega.
            jog_msg = self._joints
            if jog_msg is not None and idx < len(jog_msg.position):
                nombre_junta = jog_msg.name[idx]
                lim = self._limites.get(nombre_junta)
                destino = jog_msg.position[idx] + value
                if lim is not None and not lim[0] <= destino <= lim[1]:
                    GRADO = 0.017453292519943295
                    return False, (
                        f"{nombre_junta} esta en su tope: llega de "
                        f"{lim[0] / GRADO:.1f} a {lim[1] / GRADO:.1f} grados y "
                        f"esta en {jog_msg.position[idx] / GRADO:.1f}")
            deltas = [0.0] * 6
            deltas[idx] = value
            msg.joint_delta = deltas
        else:
            setattr(msg.linear if campo == "lin" else msg.angular,
                    ("x", "y", "z")[idx], value)

        if not self._claim("~/ui_action"):
            return False, "otro periferico tiene el brazo ahora mismo"
        self._jog_pub.publish(msg)
        unit = "mm" if linear else "grados"
        return True, f"{spec} {amount:g} {unit}"

    def _act_set_jog_step(self, source, argument=""):
        """Set what one press is worth, in mm (or degrees with `deg:`)."""
        raw = argument.strip().lower()
        angular = raw.startswith("deg:")
        raw = raw.split(":", 1)[1] if angular else raw
        try:
            value = float(raw)
        except ValueError:
            return False, "hace falta un numero (mm, o deg:<grados>)"
        if value <= 0:
            return False, "el paso tiene que ser positivo"
        if angular:
            self._step_deg = value
        else:
            self._step_mm = value
        return True, f"{value:g} {'grados' if angular else 'mm'}"

    def _act_home(self, source, argument=""):
        """Volver al origen DESDE EL QUE SE ESTA TRABAJANDO.

        Cual sea ese origen depende del espacio elegido, y las dos formas son
        distintas de verdad, no una variante de la otra:

          absoluto    los ceros de junta. Es una POSTURA, y va en espacio
                      articular: sin cinematica inversa y sin ambiguedad.
          relativo N  el cero que se marco en ese espacio. Es un PUNTO, y va
                      como meta cartesiana; la herramienta se queda como esta,
                      porque el cero de trabajo guarda traslacion y nada mas.

        Tiene sentido asi porque "a casa" significa "al sitio desde el que
        estoy midiendo". Con un espacio relativo puesto, la postura de reposo
        de la maquina no es el sitio del que cuelgan los numeros que se estan
        leyendo, y volver ahi seria irse de la pieza.

        OJO A LO QUE SE PIERDE. La version articular era la unica salida de un
        tope: contra un tope el jog cartesiano deja de funcionar -- la
        cinematica inversa no tiene solucion vecina, cada incremento se rechaza
        y el brazo parece congelado sin motivo visible -- y salir de ahi exige
        un movimiento articular. Con un espacio relativo puesto, HOME ya no lo
        es. La salida sigue existiendo: `joint jN:0` mueve una junta a un
        angulo, en espacio articular, y esta en la pantalla al lado de cada
        junta. Antes de que existiera, quitar esto habria dejado el terminal
        como unica via.
        """
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position no responde"

        st = self._state
        relativo = (st is not None
                    and st.active_work_space != SystemState.WORK_SPACE_ABSOLUTE)

        goal = MoveToPosition.Goal()
        if not relativo:
            goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
            goal.joint_positions = [float(x) for x in self._home]
            self._goal_cli.send_goal_async(goal)
            self._log(EventLog.LEVEL_INFO, "yendo a la postura de reposo")
            return True, "postura de reposo"

        if not st.work_origin_set:
            return False, (f"el espacio {st.active_work_space} no tiene cero "
                           "puesto; ponlo con set_zero o cambia a absoluto")
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = MoveToPosition.Goal.COORD_CARTESIAN
        goal.specified = [True, True, True, False, False, False]
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = self._base_frame
        (goal.pose.pose.position.x, goal.pose.pose.position.y,
         goal.pose.pose.position.z) = [float(v) for v in st.work_origin]
        goal.pose.pose.orientation.w = 1.0
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO,
                  f"yendo al cero del espacio {st.active_work_space}")
        return True, f"cero del espacio {st.active_work_space}"

    def _act_goto(self, source, argument=""):
        """Send the arm to a taught point, named `route/point`.

        Only stored waypoints, deliberately: a name is something an operator can
        pick from a list and a pendant can carry, while raw coordinates are not.
        Anything needing arbitrary numbers is a jog or a route, both of which
        already have a way in.

        The route half is required and checked HERE rather than left to fail
        downstream, because the failure there is silent: the goal is refused,
        the arm does not move, and nothing says why.
        """
        if not argument:
            return False, "hace falta el punto, en la forma ruta/punto"
        if "/" not in argument:
            return False, (f"'{argument}' no dice de que ruta; usa ruta/punto, "
                           "porque dos rutas pueden tener un punto con ese nombre")
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position no responde"
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_WAYPOINT
        goal.waypoint_name = argument
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"yendo al punto '{argument}'")
        return True, f"punto '{argument}'"

    def _act_tool(self, source, argument=""):
        """Work the fitted tool by hand. The argument is the action's name.

        Without this the gripper could only ever move as part of a route, which
        makes teaching one impossible: an operator has to be able to open the
        jaws, place the part, and close them before saving the point.

        The vocabulary belongs to the TOOL, not to this node -- `open` and
        `close` are strings the library declares, and a tool that offers
        something else offers it by saying so. A probe that only reads declares
        no actions at all, and is refused here with the list of what it does
        have rather than failing silently.
        """
        if not argument:
            return False, "hace falta la accion de la herramienta"
        req = ToolCommand.Request()
        req.action = argument
        req.wait_for_completion = True
        return self._call("tool", req)

    def _act_set_tool(self, source, argument=""):
        """Fit a tool, or remove the one fitted with an empty argument.

        Not cosmetic: the tool sets the working point every route was taught
        against, so swapping one changes where every taught point IS. It also
        changes what the wrist has to hold.
        """
        req = SetTool.Request()
        req.name = argument
        return self._call("set_tool", req)

    def _act_route_edit(self, source, argument=""):
        """Edit a stored route: `operacion:ruta[:punto[:extra]]`.

        One action for the eight operations rather than eight actions, because
        they take the same three arguments in different combinations and a GUI
        builds the string from a form either way. Teaching without editing means
        a single bad point costs the whole route.

        Examples:
            borrar:pick:p3          delete a point
            mover:pick:p3:0         move it to index 0
            renombrar:pick:p3:base  rename it
            vaciar:pick             keep the route, drop its points
            borrar_ruta:pick        delete the route
        """
        ops = {
            "borrar": EditRoute.Request.OP_DELETE_POINT,
            "mover": EditRoute.Request.OP_MOVE_POINT,
            "renombrar": EditRoute.Request.OP_RENAME_POINT,
            "vaciar": EditRoute.Request.OP_CLEAR_ROUTE,
            "borrar_ruta": EditRoute.Request.OP_DELETE_ROUTE,
            "renombrar_ruta": EditRoute.Request.OP_RENAME_ROUTE,
        }
        parts = argument.split(":")
        if len(parts) < 2 or parts[0] not in ops:
            return False, ("usa operacion:ruta[:punto[:extra]], con operacion en "
                           + ", ".join(sorted(ops)))
        req = EditRoute.Request()
        req.operation = ops[parts[0]]
        req.route_name = parts[1]
        req.point_name = parts[2] if len(parts) > 2 else ""
        extra = parts[3] if len(parts) > 3 else ""
        if req.operation == EditRoute.Request.OP_MOVE_POINT:
            if not extra.isdigit():
                return False, "mover necesita el indice destino"
            req.new_index = int(extra)
        else:
            req.new_name = extra
        return self._call("edit", req)

    def _act_set_library(self, source, argument=""):
        """Point route_manager at a different route library."""
        if not argument:
            return False, "hace falta la ruta de la biblioteca"
        req = SetLibraryPath.Request()
        req.path = argument
        req.create = True     # una carpeta nueva es un caso normal, no un error
        return self._call("library", req)

    def _act_play(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PLAY
        return self._call("playback", req)

    def _act_pause(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PAUSE
        return self._call("playback", req)

    def _act_stop(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_STOP
        return self._call("playback", req)

    def _act_save_point(self, source, argument=""):
        st = self._state
        if st is None or st.base_mode != SystemState.MODE_TEACH:
            return False, "solo se guardan puntos en modo ensenar"
        # `ruta:punto` re-ensena un punto que ya existe; solo la ruta (o nada)
        # anade el siguiente. Corregir donde esta un punto es la mitad de
        # ensenar, y sin nombre no habia forma de apuntar a uno concreto.
        route, _, point = argument.partition(":")
        req = SaveWaypoint.Request()
        req.route_name = route or self._teach_route
        if point:
            req.point_name = point
        else:
            self._point_n += 1
            req.point_name = f"p{self._point_n}"
        req.insert_index = 0xFFFFFFFF          # append
        ok, why = self._call("save", req)
        if ok:
            self._log(EventLog.LEVEL_INFO,
                      f"punto {req.point_name} guardado en '{req.route_name}'")
        return ok, why

    def _act_frame_next(self, source, argument=""):
        st = self._state
        if st is None:
            return False, "sin estado del sistema"
        # The list of frames belongs to mode_manager, which is the node that
        # validates them; asking for the next one it does not have is answered
        # there rather than guessed here.
        req = SetReferenceFrame.Request()
        req.frame_id = ("end_efector" if st.active_frame == "base_link"
                        else "base_link")
        return self._call("set_frame", req)

    def _act_move(self, source, argument=""):
        """Go to a point written as numbers, in the system it was thought in.

            move cart:100,200,300            mm, absolute in the active frame
            move cart:100,200,300;rpy:0,90,0 and hold the tool like this
            move cart:100,200,300;lin        straight line instead of the
                                             default free path

        WHY THIS EXISTS ALONGSIDE `goto`. `goto` reaches a point somebody taught
        and named, which is what a pendant and a route need. This one reaches a
        point somebody can measure off a drawing, which is what a screen with
        numbers on it needs. Neither replaces the other: a name survives the
        part moving on the bench, and coordinates survive nobody having taught
        anything yet.

        UNITS ARE THE OPERATOR'S -- mm and degrees -- like the rest of this
        node's surface. The action underneath speaks metres and radians, and the
        conversion belongs on this side of the door so that a number typed on a
        screen means the same as a number typed in a terminal.

        WITHOUT `rpy:` THE TOOL IS LEFT AS IT IS, which is what three numbers
        mean. It is not a default chosen here: the goal carries has_orientation
        and motion_controller applies the same rule a taught point gets.

        There is no CIRC. An arc needs a third point to pass through, and a
        single destination has nowhere to put one -- that is a route with a CIRC
        segment, and route_manager already models it.
        """
        SISTEMAS = {"cart": MoveToPosition.Goal.COORD_CARTESIAN}
        # Que componentes son angulos, por sistema. Sin esto, un phi en grados
        # llegaria abajo como si fueran metros y el brazo se iria a otro sitio
        # sin que nada avisara.
        ANGULARES = {"cart": ()}
        # CONGELADO con el resto de lo curvilineo:
        #     "cyl": MoveToPosition.Goal.COORD_CYLINDRICAL,
        #     "sph": MoveToPosition.Goal.COORD_SPHERICAL
        #     ANGULARES = {"cart": (), "cyl": (1,), "sph": (1, 2)}

        trozos = [t.strip() for t in argument.strip().lower().split(";") if t.strip()]
        if not trozos:
            return False, ("hace falta el punto, p.ej. move cart:100,200,300 "
                           "(en mm)")

        sistema, _, crudo = trozos[0].partition(":")
        if sistema not in SISTEMAS:
            # cyl y sph siguen escritos en el mensaje y en la ayuda de arriba,
            # pero estan congelados: se rechazan por aqui como cualquier otra
            # palabra que no se entiende.
            return False, f"'{sistema}' no es un sistema; hoy solo cart"
        # UNA CASILLA VACIA NO ES UN ERROR: es "esa no la pido". `cart:150,,`
        # dice donde tiene que quedar la X y no dice nada de las otras dos.
        # Cuantas mas se rellenan mas restringido queda el movimiento, y las
        # tres es el punto de siempre.
        piezas = crudo.split(",")
        if len(piezas) != 3:
            return False, f"hacen falta tres huecos, no {len(piezas)}"
        nums = []
        for pieza in piezas:
            suelto = pieza.strip()
            if not suelto:
                nums.append(None)
                continue
            try:
                nums.append(float(suelto))
            except ValueError:
                return False, f"'{suelto}' no es un numero"

        rpy = None
        camino = MoveToPosition.Goal.PATH_PTP
        arco = None
        horario = False
        for extra in trozos[1:]:
            if extra in ("cw", "horario"):
                horario = True
            elif extra in ("ccw", "antihorario"):
                horario = False
            elif extra in ("lin", "recto"):
                camino = MoveToPosition.Goal.PATH_LIN
            elif extra in ("ptp", "rapid"):
                camino = MoveToPosition.Goal.PATH_PTP
            elif extra.startswith("circ:"):
                # CONGELADO 2026-08-31. El arco esta hecho y probado -- la
                # geometria, el punto intermedio, Pilz -- pero desde la postura
                # de reposo J5 esta en cero, la muneca pierde un eje y ningun
                # arco sale de ahi. Un camino que falla justo donde el brazo
                # arranca no se ofrece. Se retoma despues de la entrega; el
                # porque completo esta en la GUI, en anadirCamino.
                return False, "el arco esta congelado; usa ptp o lin"
                # `circ:B,A` -- barrido y ceja, los dos en grados.
                #
                # El barrido es cuanto de circunferencia se recorre, y de el sale
                # el radio: los dos puntos ya estan puestos. Menos de 180 es por
                # el lado corto y mas por el largo, sin signos que recordar. La
                # ceja es cuanto se tumba el plano del arco, y su signo elige
                # cual de los dos centros simetricos.
                trozos_arco = extra[5:].split(",")
                if len(trozos_arco) != 2:
                    return False, "circ pide barrido y angulo: circ:90,0"
                try:
                    arco = [float(v.strip()) for v in trozos_arco]
                except ValueError:
                    return False, f"'{extra[5:]}' no son dos numeros"
                if not 0.0 < arco[0] < 360.0:
                    return False, "el barrido va entre 0 y 360 grados, sin llegar"
                camino = MoveToPosition.Goal.PATH_CIRC
            elif extra.startswith("rpy:"):
                trozos_rpy = extra[4:].split(",")
                if len(trozos_rpy) != 3:
                    return False, "rpy pide tres huecos, en grados"
                rpy = []
                for t in trozos_rpy:
                    suelto = t.strip()
                    if not suelto:
                        rpy.append(None)
                        continue
                    try:
                        rpy.append(float(suelto))
                    except ValueError:
                        return False, f"'{suelto}' no es un angulo"
            else:
                return False, (f"no se que es '{extra}'; usa rpy:, lin, ptp, "
                               "circ:barrido,angulo, cw o ccw")

        st = self._state
        if st is None or not st.allow_goal:
            return False, "no se permite mover ahora mismo"
        # CONGELADO: cyl y sph se miden desde la base, asi que se comprobaba
        # que el marco activo fuera la base antes de aceptarlas.
        # if sistema in ("cyl", "sph") and st.active_frame != self._base_frame:
        #     return False, (f"{sistema} se mide desde la base; cambia el marco "
        #                    f"a {self._base_frame} o usa cart")
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position no responde"

        if rpy is None:
            rpy = [None, None, None]
        mascara = [v is not None for v in nums] + [v is not None for v in rpy]
        if not any(mascara):
            return False, "no has pedido ninguna coordenada"

        GRADO = 0.017453292519943295
        angulares = ANGULARES[sistema]
        # Lo que no se pidio va a cero y no se mira: la mascara dice cuales
        # valen, y motion_controller rellena el resto con donde esta el brazo.
        valores = [0.0 if n is None else (n * GRADO if i in angulares else n / 1000.0)
                   for i, n in enumerate(nums)]

        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = SISTEMAS[sistema]
        goal.path_type = camino
        if arco is not None:
            goal.arc_sweep = arco[0] * GRADO
            goal.arc_tilt = abs(arco[1]) * GRADO
            goal.arc_clockwise = horario
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = st.active_frame

        # SE SUMA EL ORIGEN DEL ESPACIO ACTIVO. Los numeros se escriben en el
        # mismo espacio en el que se leen, que es lo unico que un operador puede
        # dar por supuesto: si la pantalla dice 100 y escribir 100 llevase a
        # otro sitio, la pantalla estaria mintiendo.
        #
        # Antes esto no se hacia y el hueco estaba anotado en el propio mensaje:
        # "Motion does NOT use this yet". La regla que pedia -- refuse rather
        # than silently fall back to absolute -- es la de aqui abajo.
        if not st.work_origin_set:
            return False, ("el espacio de trabajo elegido no tiene cero "
                           "puesto; ponlo con set_zero o cambia a absoluto")
        # El origen se le suma SOLO a lo que se pidio. A un hueco vacio
        # sumarle el origen lo convertiria en una peticion de ir al cero del
        # espacio, que es justo lo contrario de no haber dicho nada.
        valores = [v + o if m else v
                   for v, o, m in zip(valores, st.work_origin, mascara[:3])]

        (goal.pose.pose.position.x, goal.pose.pose.position.y,
         goal.pose.pose.position.z) = valores

        goal.specified = mascara
        # El cuaternion se arma con lo que haya; los angulos que no se pidieron
        # entran como cero y motion_controller los sustituye por los de ahora
        # antes de resolver nada. Aqui no se puede hacer mejor: este nodo no
        # sabe como esta el brazo, y preguntarselo a TF seria una segunda fuente
        # de la misma verdad.
        qx, qy, qz, qw = _quat_from_rpy(*[0.0 if a is None else a * GRADO
                                          for a in rpy])
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._goal_cli.send_goal_async(goal)
        como = {MoveToPosition.Goal.PATH_LIN: "en linea recta",
                MoveToPosition.Goal.PATH_CIRC: "por un arco",
                }.get(camino, "por el camino libre")
        self._log(EventLog.LEVEL_INFO,
                  f"yendo a {sistema} {crudo} {como}")
        return True, f"{sistema} {crudo}"

    def _act_set_frame(self, source, argument=""):
        """Pick the reference frame by name.

        The cycling versions suit a thumb; a dropdown wants to say which. Both
        exist because the pendant and the GUI are different shapes of the same
        control, not because one replaced the other.
        """
        if not argument:
            return False, "hace falta el nombre del marco"
        req = SetReferenceFrame.Request()
        req.frame_id = argument
        return self._call("set_frame", req)

    # --- the port ---
    def _act_connect(self, source, argument=""):
        """Open a port: `sim`, or `sim arm_world_cubo.sdf`.

        The first word is the port and the rest, if any, the option on its
        second row (a world, a serial device, an arm on the network). Empty is
        the port's default, which link_manager resolves and announces in
        LinkPort.help -- this node does not know it and should not.

        No permission is looked at, as with the stop: opening a port moves
        nothing, and link_manager is who refuses (a port already open, a port
        not available on this machine, an option that does not exist). It
        also writes the refusal to /ui/event_log itself, once, so _call does
        not repeat it (SE_REGISTRAN_SOLOS).
        """
        partes = argument.split(None, 1)
        if not partes:
            return False, "hace falta el puerto: " + ", ".join(PUERTO_DE)
        modo = partes[0]
        opcion = partes[1] if len(partes) > 1 else ""
        if modo.lower() not in PUERTO_DE:
            return False, f"puerto desconocido: {modo}"
        req = SetPort.Request()
        req.port = PUERTO_DE[modo.lower()]
        req.option = opcion.strip()
        return self._call("link_set_port", req)

    def _act_disconnect(self, source, argument=""):
        """Close the port that is open, whichever it is.

        No argument: there is only ever one port open, and link_manager knows
        which. It refuses while the arm is moving, and says so.
        """
        return self._call("link_disconnect", Trigger.Request())

    def _act_rescan(self, source, argument="sim"):
        """Look again at what a port offers: `rescan sim` (the default).

        The worlds folder, the serial devices, the arms on the network --
        whatever that port's second row lists. link_manager republishes
        /link_state only if the list changed.
        """
        modo = argument.strip() or "sim"
        if modo.lower() not in PUERTO_DE:
            return False, f"puerto desconocido: {modo}"
        req = SetPort.Request()
        req.port = PUERTO_DE[modo.lower()]
        return self._call("link_rescan", req)

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "input_router"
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
    node = InputRouter()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
