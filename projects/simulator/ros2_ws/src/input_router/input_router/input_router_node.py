"""Where human input becomes a system request.

Every operator gesture enters here -- the pendant's sticks and buttons, and the
GUI's jog and action requests -- and leaves as one of the things the system
already understands: a jog step, a service call, an emergency stop. Nothing
downstream has to know whether a thumb or a mouse caused it.

THE PENDANT FOLLOWS, IT DOES NOT DECIDE
  The GUI is the interface that drives the system. The pendant is for comfort:
  positioning the arm by hand, teaching a point, showing what the machine can
  do. So it never asks for a state change of its own accord -- it watches the
  state and switches to whichever profile is useful there.

  That is deliberate, and it is what stops two interfaces from fighting over one
  arm. The operator changes state from the GUI; the pendant's buttons change
  meaning underneath them.

  The profile is chosen from the state with JOG and MOVE folded back into
  base_mode. Those two are transient consequences of work the operator is
  already doing, so nudging a stick must not swap the buttons out from under
  their thumb; AUTO and the fault states are real contexts and do get their own.

ARMED OR INERT
  The pendant does nothing at all until it is armed, and it disarms itself after
  a period of quiet. A pendant left on a bench cannot move the arm because
  something fell on it, and unlike a held enabling device this cannot be defeated
  with tape.

  Arming does NOT change what the arm is doing. It only lets the pendant ask.

  The one exception is the emergency stop, which works armed or not. An
  emergency stop that first requires arming is not an emergency stop.

WHAT IT DOES NOT DO
  It never moves the arm and never decides whether a request is allowed. It
  reads /system_state like everyone else and asks; motion_controller executes,
  mode_manager authorises. Keeping this node at the surface is what makes the
  whole input layer replaceable without touching anything that moves.
"""

import os
import time

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool, Trigger

from sim_common.heartbeat import Heartbeat
from sim_interfaces.action import ExecuteRoute, MoveToPosition
from sim_interfaces.msg import (ControllerBinding, ControllerBindings, EventLog,
                                JogStep, SystemState)
from sim_interfaces.srv import (EditRoute, ListRoutes, SaveWaypoint, SetLibraryPath,
                                SetMode, SetPlayback, SetReferenceFrame, SetTool,
                                ToolCommand, TriggerAction)


# Validated against this pendant with the `joy` package (NOT joy_linux: it
# reconnects over Bluetooth and joy_linux does not). Indices are the pad's, so
# a different pad is a parameter change, not a code change.
AXIS_LX, AXIS_LY = 0, 1          # left stick.  LX reads inverted on this pad.
AXIS_RX, AXIS_RY = 2, 3          # right stick
AXIS_R2, AXIS_L2 = 4, 5          # analogue triggers
AXIS_PADX, AXIS_PADY = 6, 7      # d-pad, reported as an axis

BUTTONS = {
    "A": 0, "B": 1, "X": 3, "Y": 4,
    "L1": 6, "R1": 7,
    "L2D": 8, "R2D": 9,
    "CAP": 10, "PLAY": 11,
    "L3": 13, "R3": 14,
    "HOME": 15,
}

SPACES = [
    (JogStep.SPACE_CARTESIAN, "cartesiano"),
    (JogStep.SPACE_JOINT, "articular"),
    (JogStep.SPACE_CYLINDRICAL, "cilindrico"),
    (JogStep.SPACE_SPHERICAL, "esferico"),
]

SPEEDS = [0.25, 0.5, 1.0, 1.5, 2.0]

# Which profile serves which state. JOG and MOVE are absent on purpose: they are
# folded back into base_mode before the lookup, so the buttons do not change
# under the operator's thumb every time the arm moves.
PROFILE_FOR_MODE = {
    SystemState.MODE_IDLE:  "idle",
    SystemState.MODE_TEACH: "teach",
    SystemState.MODE_AUTO:  "auto",
    SystemState.MODE_ESTOP: "estop",
    SystemState.MODE_ALARM: "alarm",
}

# An emergency stop is not subject to arming, to arbitration, or to the profile.
ALWAYS_ALLOWED = {"estop"}

DEFAULT_PROFILES = {
    "profiles": {
        "idle": {
            "X":    {"action": "teach_toggle", "label": "Entrar a ensenar"},
            "A":    {"action": "play",         "label": "Reproducir ruta"},
            "B":    {"action": "space_next",   "label": "Espacio de jog"},
            "Y":    {"action": "frame_next",   "label": "Marco de referencia"},
            "L3":   {"action": "speed_down",   "label": "Paso -"},
            "R3":   {"action": "speed_up",     "label": "Paso +"},
            "HOME": {"action": "estop",        "label": "PARO de emergencia"},
        },
        "teach": {
            "A":    {"action": "save_point",   "label": "Guardar punto"},
            "X":    {"action": "teach_toggle", "label": "Salir de ensenar"},
            "B":    {"action": "space_next",   "label": "Espacio de jog"},
            "Y":    {"action": "frame_next",   "label": "Marco de referencia"},
            "L3":   {"action": "speed_down",   "label": "Paso -"},
            "R3":   {"action": "speed_up",     "label": "Paso +"},
            "HOME": {"action": "estop",        "label": "PARO de emergencia"},
        },
        "auto": {
            "A":    {"action": "pause",        "label": "Pausar"},
            "B":    {"action": "play",         "label": "Continuar"},
            "X":    {"action": "stop",         "label": "Detener y liberar"},
            "HOME": {"action": "estop",        "label": "PARO de emergencia"},
        },
        "estop": {
            "HOME": {"action": "estop",        "label": "Rearmar"},
        },
        "alarm": {
            "Y":    {"action": "clear_alarm",  "label": "Borrar alarma"},
            "HOME": {"action": "estop",        "label": "PARO de emergencia"},
        },
    }
}


class InputRouter(Node):

    def __init__(self):
        super().__init__("input_router")

        self.declare_parameter("profiles_file", "")
        self.declare_parameter("joy_topic", "/joy")
        self.declare_parameter("publish_rate", 25.0)
        self.declare_parameter("deadzone", 0.15)
        # The button that arms the pendant. PLAY is the "menu" key on this pad.
        self.declare_parameter("arm_button", "PLAY")
        self.declare_parameter("disarm_timeout", 30.0)
        # Rates at FULL deflection. A stick is a speed control, not a position
        # one, so the increment is rate * dt and the feel does not change if the
        # publish rate does.
        self.declare_parameter("linear_rate", 0.05)      # [m/s]
        self.declare_parameter("angular_rate", 0.30)     # [rad/s]
        self.declare_parameter("joint_rate", 0.30)       # [rad/s]
        # How long the source that jogged last keeps the arm to itself.
        self.declare_parameter("owner_hold", 0.5)
        self.declare_parameter("button_debounce", 0.25)
        # The route the PENDANT teaches into. It has no keyboard, so it
        # cannot name one; the GUI passes a name through TriggerAction.
        self.declare_parameter("teach_route", "ensenada")
        # A posture the arm can always be sent to, well clear of every limit.
        # Not a taught point: a taught point belongs to a route and can be
        # deleted, while this has to exist on a machine that has never been
        # taught anything. It is a property of the arm, so it is a parameter.
        self.declare_parameter("home_position", [0.0, 0.4, 0.3, 0.0, 0.5, 0.0])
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

        g = self.get_parameter
        self._joy_topic = g("joy_topic").value
        self._rate = g("publish_rate").value
        self._deadzone = g("deadzone").value
        self._arm_button = g("arm_button").value
        self._disarm_after = g("disarm_timeout").value
        self._lin_rate = g("linear_rate").value
        self._ang_rate = g("angular_rate").value
        self._joint_rate = g("joint_rate").value
        self._owner_hold = g("owner_hold").value
        self._debounce = g("button_debounce").value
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

        self._profiles_file = self._resolve_profiles(g("profiles_file").value)
        self._profiles = self._load_profiles()

        # --- pendant state ---
        self._armed = False
        self._last_input = 0.0
        self._axes = []
        self._buttons = []
        self._btn_prev = {}
        self._btn_at = {}
        # Triggers rest at +1 and read a spurious 0 until they are first moved,
        # so each is ignored until it has been seen to move once. Without this a
        # pendant that has just connected commands full Z the moment it is armed.
        self._trigger_live = {AXIS_L2: False, AXIS_R2: False}

        # --- system state ---
        self._state = None
        self._space = 0
        self._speed = 2               # index into SPEEDS; 1.0
        self._profile_name = "idle"
        self._owner = ""
        self._owner_at = 0.0

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self._jog_pub = self.create_publisher(JogStep, "/jog_step", 10)
        self._bind_pub = self.create_publisher(ControllerBindings,
                                               "/controller_bindings", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self.create_subscription(Joy, self._joy_topic, self._on_joy, 10,
                                 callback_group=cb)
        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)
        self.create_subscription(JogStep, "~/ui_jog", self._on_ui_jog, 10,
                                 callback_group=cb)

        self.create_service(TriggerAction, "~/ui_action", self._srv_action,
                            callback_group=cb)

        self._cli = {
            "estop": self.create_client(Trigger, "/mode_manager/estop", callback_group=cb),
            "rearm": self.create_client(Trigger, "/mode_manager/rearm", callback_group=cb),
            "clear_alarm": self.create_client(Trigger, "/mode_manager/clear_alarm",
                                              callback_group=cb),
            "set_mode": self.create_client(SetMode, "/mode_manager/set_mode",
                                           callback_group=cb),
            "set_frame": self.create_client(SetReferenceFrame,
                                            "/mode_manager/set_reference_frame",
                                            callback_group=cb),
            "playback": self.create_client(SetPlayback, "/motion_controller/set_playback",
                                           callback_group=cb),
            "save": self.create_client(SaveWaypoint, "/route_manager/save_waypoint",
                                       callback_group=cb),
            "list": self.create_client(ListRoutes, "/route_manager/list_routes",
                                       callback_group=cb),
            "edit": self.create_client(EditRoute, "/route_manager/edit_route",
                                       callback_group=cb),
            "library": self.create_client(SetLibraryPath,
                                          "/route_manager/set_library_path",
                                          callback_group=cb),
            "tool": self.create_client(ToolCommand, "/tool_manager/command",
                                       callback_group=cb),
            "set_tool": self.create_client(SetTool, "/tool_manager/set_tool",
                                           callback_group=cb),
            "sim_button": self.create_client(
                SetBool, "/system_watchdog/simulate_estop_button",
                callback_group=cb),
        }

        # Actions, not services: starting a route or a goal is work with a
        # duration, and the two long-running things the arm does are the two
        # that could not be asked for through this door until now.
        self._route_cli = ActionClient(self, ExecuteRoute, "/execute_route",
                                       callback_group=cb)
        self._goal_cli = ActionClient(self, MoveToPosition, "/move_to_position",
                                      callback_group=cb)

        self.create_timer(1.0 / self._rate, self._tick, callback_group=cb)
        self.create_timer(1.0, self._housekeeping, callback_group=cb)

        self._publish_bindings()
        self._log(EventLog.LEVEL_INFO,
                  f"input_router listo, {len(self._profiles)} perfil(es); "
                  f"arma el mando con {self._arm_button}")

    # ------------------------------------------------------------------
    # Profiles
    # ------------------------------------------------------------------
    def _resolve_profiles(self, param):
        if param:
            return os.path.abspath(os.path.expanduser(param))
        env = os.environ.get("ARM_CONTROLLER_PROFILES")
        if env:
            return os.path.abspath(os.path.expanduser(env))
        return os.path.expanduser("~/tesis_robotic_arm/robotic_arm_external/"
                                  "simulator/controller_profiles.yaml")

    def _load_profiles(self):
        """Read the profiles, writing a starter file if there is none.

        Seeding rather than starting empty means the pendant works the first time
        it runs, and the file that appears documents its own format. Bindings are
        data because the point is that an operator can rearrange them: adding a
        button to a profile is an edit, not a release.
        """
        if not os.path.isfile(self._profiles_file):
            try:
                os.makedirs(os.path.dirname(self._profiles_file), exist_ok=True)
                with open(self._profiles_file, "w", encoding="utf-8") as fh:
                    yaml.safe_dump(DEFAULT_PROFILES, fh, sort_keys=False,
                                   allow_unicode=True)
                self.get_logger().info(f"perfiles iniciales en {self._profiles_file}")
            except OSError as exc:
                self.get_logger().warning(f"no se pudo escribir los perfiles: {exc}")
                return DEFAULT_PROFILES["profiles"]
        try:
            with open(self._profiles_file, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            return data.get("profiles") or DEFAULT_PROFILES["profiles"]
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().error(f"perfiles ilegibles ({exc}); uso los de fabrica")
            return DEFAULT_PROFILES["profiles"]

    def _profile(self):
        return self._profiles.get(self._profile_name, {})

    def _select_profile(self):
        """Pick the profile for the current state.

        JOG and MOVE fold back into base_mode: they are what the arm is doing
        because of something the operator is already in the middle of, so
        swapping the buttons out mid-gesture would be hostile.
        """
        st = self._state
        if st is None:
            return "idle"
        mode = st.mode
        if mode in (SystemState.MODE_JOG, SystemState.MODE_MOVE):
            mode = st.base_mode
        return PROFILE_FOR_MODE.get(mode, "idle")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        self._state = msg
        name = self._select_profile()
        if name != self._profile_name:
            self._profile_name = name
            self._publish_bindings()

    def _on_joy(self, msg: Joy):
        self._axes = list(msg.axes)
        self._buttons = list(msg.buttons)

        for ax in (AXIS_L2, AXIS_R2):
            if not self._trigger_live.get(ax) and ax < len(self._axes) \
                    and abs(self._axes[ax]) > 1e-3:
                self._trigger_live[ax] = True

        for control, idx in BUTTONS.items():
            if idx < len(self._buttons):
                self._edge(control, self._buttons[idx] > 0)
        # The d-pad arrives as two axes but behaves like four buttons, so it is
        # treated as four: pressing a direction is one action, not a stream.
        if len(self._axes) > AXIS_PADY:
            px, py = self._axes[AXIS_PADX], self._axes[AXIS_PADY]
            self._edge("PAD_LEFT", px > 0.5)
            self._edge("PAD_RIGHT", px < -0.5)
            self._edge("PAD_UP", py > 0.5)
            self._edge("PAD_DOWN", py < -0.5)

    def _edge(self, control: str, down: bool):
        was = self._btn_prev.get(control, False)
        self._btn_prev[control] = down
        if not down or was:
            return

        now = time.monotonic()
        if now - self._btn_at.get(control, 0.0) < self._debounce:
            return
        self._btn_at[control] = now

        if control == self._arm_button:
            self._toggle_arm()
            return

        binding = self._profile().get(control)
        if not binding:
            return
        action = binding.get("action", "")

        # The stop works whether or not the pendant is armed. Everything else
        # needs arming, which is the point of arming.
        if not self._armed and action not in ALWAYS_ALLOWED:
            return

        self._last_input = now
        ok, why = self._run(action, "mando")
        if not ok and why:
            self._log(EventLog.LEVEL_WARN, f"{binding.get('label', action)}: {why}")

    def _on_ui_jog(self, msg: JogStep):
        """The GUI asking for an increment.

        It comes through here rather than straight to /jog_step so that both
        interfaces are arbitrated in one place. A GUI publishing jog steps
        directly would be a second hand on the same arm with nothing deciding
        between them.
        """
        if not self._claim("gui"):
            return
        if self._state is None or not self._state.allow_jog:
            return
        self._last_input = time.monotonic()
        self._jog_pub.publish(msg)

    # ------------------------------------------------------------------
    # Arming
    # ------------------------------------------------------------------
    def _toggle_arm(self):
        self._armed = not self._armed
        self._last_input = time.monotonic()
        if self._armed:
            self._log(EventLog.LEVEL_INFO,
                      f"mando armado; se desarma solo tras {self._disarm_after:.0f} s "
                      "sin uso")
        else:
            self._log(EventLog.LEVEL_INFO, "mando desarmado")
        self._publish_bindings()

    def _housekeeping(self):
        if self._armed and time.monotonic() - self._last_input > self._disarm_after:
            self._armed = False
            self._log(EventLog.LEVEL_INFO,
                      "mando desarmado por inactividad")
        self._publish_bindings()

    # ------------------------------------------------------------------
    # Jog
    # ------------------------------------------------------------------
    def _dz(self, v):
        """Deadzone, rescaled so the usable travel still spans 0..1."""
        if abs(v) < self._deadzone:
            return 0.0
        return (abs(v) - self._deadzone) / (1.0 - self._deadzone) * (1 if v > 0 else -1)

    def _axis(self, idx, invert=False):
        if idx >= len(self._axes):
            return 0.0
        v = self._dz(self._axes[idx])
        return -v if invert else v

    def _trigger(self, idx):
        """How far a trigger is pressed, 0..1.

        The pad reports +1 at rest and -1 fully pressed, but a trigger that has
        never been touched since connecting reports a flat 0 -- which would read
        as half pressed. So it counts for nothing until it has moved once.
        """
        if not self._trigger_live.get(idx) or idx >= len(self._axes):
            return 0.0
        return max(0.0, min(1.0, (1.0 - self._axes[idx]) / 2.0))

    def _tick(self):
        if not self._armed or not self._axes:
            return
        st = self._state
        if st is None or not st.allow_jog:
            return

        dt = 1.0 / self._rate
        scale = SPEEDS[self._speed]

        # The mapping the operator asked for: sticks for the two planes,
        # triggers for the vertical, bumpers for yaw. Yaw is the odd one out
        # because L1/R1 are buttons on this pad -- there is no third stick -- so
        # it moves at half of a full deflection: fast enough to be useful,
        # slow enough not to feel like a different control.
        lx = self._axis(AXIS_LX, invert=True)   # this pad reports LX inverted
        ly = self._axis(AXIS_LY)
        rx = self._axis(AXIS_RX)
        ry = self._axis(AXIS_RY)
        up = self._trigger(AXIS_L2) - self._trigger(AXIS_R2)
        yaw = 0.0
        if BUTTONS["R1"] < len(self._buttons) and self._buttons[BUTTONS["R1"]]:
            yaw += 0.5
        if BUTTONS["L1"] < len(self._buttons) and self._buttons[BUTTONS["L1"]]:
            yaw -= 0.5

        if not any((lx, ly, rx, ry, up, yaw)):
            return
        if not self._claim("mando"):
            return
        self._last_input = time.monotonic()

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = st.active_frame
        space = SPACES[self._space][0]
        msg.space = space

        if space == JogStep.SPACE_JOINT:
            # Six joints on the same six controls, in order. Nothing clever:
            # the operator learns one layout and it holds across spaces.
            r = self._joint_rate * scale * dt
            msg.joint_delta = [lx * r, ly * r, up * r, rx * r, ry * r, yaw * r]
        else:
            lr = self._lin_rate * scale * dt
            ar = self._ang_rate * scale * dt
            msg.linear.x = lx * lr
            msg.linear.y = ly * lr
            msg.linear.z = up * lr
            msg.angular.x = rx * ar
            msg.angular.y = ry * ar
            msg.angular.z = yaw * ar

        self._jog_pub.publish(msg)

    def _claim(self, source: str):
        """Last active source wins, and holds the arm briefly after it stops.

        Applied to JOG ONLY. Actions are never arbitrated: a stop pressed on the
        pendant while somebody is jogging from the GUI has to work, and deciding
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
            if not getattr(res, "success", True):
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

    def _act_jog(self, source, argument=""):
        """One discrete increment: `+x`, `-z`, `+rx`... optionally `+x:5`.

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
        axes = {"x": (0, 1), "y": (1, 1), "z": (2, 1),
                "rx": (0, 0), "ry": (1, 0), "rz": (2, 0)}
        spec, _, size = argument.strip().lower().partition(":")
        sign = -1.0 if spec.startswith("-") else 1.0
        name = spec.lstrip("+-")
        if name not in axes:
            return False, "usa +x -x +y -y +z -z +rx -rx +ry -ry +rz -rz"
        idx, linear = axes[name]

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
        if linear and amount > self._step_warn:
            self._log(EventLog.LEVEL_WARN,
                      f"paso de {amount:.0f} mm: el jog no planifica, asi que el "
                      "TCP no ira en linea recta")

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = st.active_frame
        msg.space = JogStep.SPACE_CARTESIAN
        value = sign * (amount / 1000.0 if linear else amount * 0.017453292519943295)
        target = msg.linear if linear else msg.angular
        setattr(target, ("x", "y", "z")[idx], value)

        if not self._claim("gui"):
            return False, "el mando tiene el brazo ahora mismo"
        self._last_input = time.monotonic()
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
        self._publish_bindings()
        return True, f"{value:g} {'grados' if angular else 'mm'}"

    def _act_home(self, source, argument=""):
        """Send the arm to a known posture, clear of every joint limit.

        Every machine needs one, and this one earned it by not having it. The
        arm can be left parked against a joint stop -- by a route that ends
        there, or by jogging into it -- and from there CARTESIAN JOG STOPS
        WORKING: the inverse kinematics has no neighbouring solution when a
        joint cannot move further, so every increment is refused and the arm
        appears frozen for no visible reason.

        Recovering from that needs a move in JOINT space, which nothing else in
        this vocabulary offers: `goto` needs a taught point, and a route may not
        exist yet. Without this, the way out was a terminal.
        """
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position no responde"
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(x) for x in self._home]
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, "yendo a la postura de reposo")
        return True, "postura de reposo"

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

    def _act_set_space(self, source, argument=""):
        names = {n: i for i, (_, n) in enumerate(SPACES)}
        if argument not in names:
            return False, "espacios: " + ", ".join(names)
        self._space = names[argument]
        self._publish_bindings()
        return True, argument

    def _act_set_speed(self, source, argument=""):
        try:
            want = float(argument)
        except ValueError:
            return False, "velocidades: " + ", ".join(str(x) for x in SPEEDS)
        if want not in SPEEDS:
            return False, "velocidades: " + ", ".join(str(x) for x in SPEEDS)
        self._speed = SPEEDS.index(want)
        return True, f"x{want}"

    def _act_space_next(self, source, argument=""):
        self._space = (self._space + 1) % len(SPACES)
        self._log(EventLog.LEVEL_INFO, f"jog {SPACES[self._space][1]}")
        self._publish_bindings()
        return True, SPACES[self._space][1]

    def _act_speed_up(self, source, argument=""):
        self._speed = min(self._speed + 1, len(SPEEDS) - 1)
        self._log(EventLog.LEVEL_INFO, f"paso x{SPEEDS[self._speed]}")
        return True, f"x{SPEEDS[self._speed]}"

    def _act_speed_down(self, source, argument=""):
        self._speed = max(self._speed - 1, 0)
        self._log(EventLog.LEVEL_INFO, f"paso x{SPEEDS[self._speed]}")
        return True, f"x{SPEEDS[self._speed]}"

    # ------------------------------------------------------------------
    # Housekeeping
    # ------------------------------------------------------------------
    def _publish_bindings(self):
        msg = ControllerBindings()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.profile = self._profile_name
        msg.for_mode = (self._state.mode if self._state is not None
                        else SystemState.MODE_IDLE)
        msg.armed = self._armed
        msg.disarm_in = float(
            max(0.0, self._disarm_after - (time.monotonic() - self._last_input))
            if self._armed else 0.0)

        for control, binding in self._profile().items():
            b = ControllerBinding()
            b.control = control
            b.action = binding.get("action", "")
            b.label = binding.get("label", b.action)
            msg.bindings.append(b)

        # The sticks are fixed for a given pad, so they are reported rather than
        # bound: the GUI tab should show the whole pendant, not only the half an
        # operator can rearrange.
        for control, label in (
                ("STICK_L", "X / Y"),
                ("STICK_R", "roll / pitch"),
                ("L2 / R2", "Z arriba / abajo"),
                ("L1 / R1", "yaw - / +"),
                (self._arm_button, "armar / desarmar el mando")):
            b = ControllerBinding()
            b.control = control
            b.action = ""
            b.label = f"{label}  [{SPACES[self._space][1]}]" if "STICK" in control else label
            msg.bindings.append(b)

        self._bind_pub.publish(msg)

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
