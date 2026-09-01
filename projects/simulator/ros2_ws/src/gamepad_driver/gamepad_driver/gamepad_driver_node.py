"""The gamepad, and nothing else.

Everything about THIS pad lives here: which axis is which, what each button
does in each state, when it is armed, and how far a thumb has to push before the
arm moves. Nothing else in the system knows any of it.

WHY IT IS ITS OWN NODE
  It used to live inside input_router, which made the pad a resident and the GUI
  a visitor -- and the next peripheral would have had to choose which of the two
  to imitate. There is no reason for a pad to be closer to the system than a
  screen is. Both are peripherals; both ask through the same door.

  So this node is the FIRST peripheral rather than a special case, and it is the
  proof that the door works: everything it does, it does through input_router's
  `~/ui_action` and a jog topic. If something here could not be expressed that
  way, that would be a hole in the vocabulary, not a reason to reach around it.

WHAT IT OWNS, AND WHAT IT DOES NOT
  It owns the DEVICE: indices, deadzones, the arming timer, the profiles, and
  the jog space and speed the sticks are working in -- those are properties of
  how this pad is being used, not of the arm, and a GUI jogging at the same time
  has its own.

  It owns no authority. It reads /system_state like everyone else and asks;
  mode_manager authorises, motion_controller executes. It cannot move the arm.

THE PENDANT FOLLOWS, IT DOES NOT DECIDE
  The profile is chosen from the state, with JOG and MOVE folded back into
  base_mode: those are transient consequences of work the operator is already
  doing, so nudging a stick must not swap the buttons out from under their
  thumb. AUTO and the fault states are real contexts and do get their own.

ARMED OR INERT
  It does nothing until armed, and disarms itself after a period of quiet. A pad
  left on a bench cannot move the arm because something fell on it, and unlike a
  held enabling device this cannot be defeated with tape. Arming does NOT change
  what the arm is doing -- it only lets the pad ask.

  The emergency stop works armed or not. One that needs arming first is not an
  emergency stop.
"""

import os
import time

import yaml

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Joy

from sim_common.heartbeat import Heartbeat
from sim_common.rutas import external_path
from sim_interfaces.msg import (ControllerBinding, ControllerBindings, EventLog,
                                JogStep, SystemState)
from sim_interfaces.srv import TriggerAction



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



class GamepadDriver(Node):

    def __init__(self):
        super().__init__("gamepad_driver")

        self.declare_parameter("profiles_file", "")
        self.declare_parameter("joy_topic", "/joy")
        self.declare_parameter("publish_rate", 25.0)
        self.declare_parameter("deadzone", 0.15)
        # The button that arms the pad. PLAY is the "menu" key on this one.
        self.declare_parameter("arm_button", "PLAY")
        self.declare_parameter("disarm_timeout", 30.0)
        # Rates at FULL deflection. A stick is a speed control, not a position
        # one, so the increment is rate * dt and the feel does not change if the
        # publish rate does. The GUI's buttons are the other model -- a distance
        # per press -- and ask input_router for it by name.
        self.declare_parameter("linear_rate", 0.05)      # [m/s]
        self.declare_parameter("angular_rate", 0.30)     # [rad/s]
        self.declare_parameter("joint_rate", 0.30)       # [rad/s]
        self.declare_parameter("button_debounce", 0.25)
        # Where this pad's jog goes. A separate topic from the GUI's so that
        # input_router can tell the two apart: last active source wins, and
        # that is not decidable if both arrive on the same channel.
        self.declare_parameter("jog_topic", "/gamepad_driver/jog")
        self.declare_parameter("action_service", "/input_router/ui_action")

        g = self.get_parameter
        self._joy_topic = g("joy_topic").value
        self._rate = g("publish_rate").value
        self._deadzone = g("deadzone").value
        self._arm_button = g("arm_button").value
        self._disarm_after = g("disarm_timeout").value
        self._lin_rate = g("linear_rate").value
        self._ang_rate = g("angular_rate").value
        self._joint_rate = g("joint_rate").value
        self._debounce = g("button_debounce").value

        self._profiles_file = self._resolve_profiles(g("profiles_file").value)
        self._profiles = self._load_profiles()

        # --- pad state ---
        self._armed = False
        self._last_input = 0.0
        self._axes = []
        self._buttons = []
        self._btn_prev = {}
        self._btn_at = {}
        # Triggers rest at +1 and read a spurious 0 until they are first moved,
        # so each is ignored until it has been seen to move once. Without this a
        # pad that has just connected commands full Z the moment it is armed.
        self._trigger_live = {AXIS_L2: False, AXIS_R2: False}

        # --- what the pad is working in. Its own, not the system's: a GUI
        # jogging at the same time has its own space and its own step. ---
        self._space = 0
        self._speed = 2               # index into SPEEDS; 1.0
        self._state = None
        self._profile_name = "idle"

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self._jog_pub = self.create_publisher(JogStep, g("jog_topic").value, 10)
        self._bind_pub = self.create_publisher(ControllerBindings,
                                               "/controller_bindings", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self.create_subscription(Joy, self._joy_topic, self._on_joy, 10,
                                 callback_group=cb)
        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)

        # THE DOOR. Every button press leaves through here, exactly as a GUI's
        # would. Nothing in this node calls mode_manager, motion_controller or
        # route_manager: it does not know they exist.
        self._action_cli = self.create_client(TriggerAction,
                                              g("action_service").value,
                                              callback_group=cb)

        self.create_timer(1.0 / self._rate, self._tick, callback_group=cb)
        self.create_timer(1.0, self._housekeeping, callback_group=cb)

        self._publish_bindings()
        self._log(EventLog.LEVEL_INFO,
                  f"gamepad_driver listo, {len(self._profiles)} perfil(es); "
                  f"arma el mando con {self._arm_button}")

    def _on_state(self, msg: SystemState):
        self._state = msg
        name = self._select_profile()
        if name != self._profile_name:
            self._profile_name = name
            self._publish_bindings()

    # ------------------------------------------------------------------
    # Asking, through the door
    # ------------------------------------------------------------------
    def _ask(self, action: str, argument: str = ""):
        """Send one action to input_router and forget it.

        Not awaited: this runs in a joy callback at pad rate, and blocking on a
        round trip would stall the next frame of input. The refusal comes back
        on a callback and goes to the event log, so a button that did nothing
        says why -- which is the whole difference between not awaiting a result
        and not reading one.
        """
        if not self._action_cli.service_is_ready():
            self._log(EventLog.LEVEL_WARN, "input_router no responde")
            return

        req = TriggerAction.Request()
        req.action = action
        req.argument = argument

        def done(fut):
            res = fut.result()
            if res is not None and not res.success:
                self._log(EventLog.LEVEL_WARN, f"{action}: {res.message}")

        self._action_cli.call_async(req).add_done_callback(done)

    # ------------------------------------------------------------------
    # The pad's own settings
    # ------------------------------------------------------------------
    def _cycle_space(self):
        self._space = (self._space + 1) % len(SPACES)
        self._log(EventLog.LEVEL_INFO, f"jog {SPACES[self._space][1]}")
        self._publish_bindings()

    def _change_speed(self, step):
        self._speed = min(max(self._speed + step, 0), len(SPEEDS) - 1)
        self._log(EventLog.LEVEL_INFO, f"paso x{SPEEDS[self._speed]}")
        self._publish_bindings()


    def _resolve_profiles(self, param):
        """The parameter, then ARM_CONTROLLER_PROFILES, then the external tree.

        The env var stays ahead of the tree so a second pad can be tried against
        its own bindings without editing a launch file. The tree is last because
        it is where the file an operator actually edits lives, and asking
        sim_common for it -- rather than writing the path out here -- is what
        keeps this node and the two launch files naming the same directory on a
        machine that is not this one.
        """
        if param:
            return os.path.abspath(os.path.expanduser(param))
        env = os.environ.get("ARM_CONTROLLER_PROFILES")
        if env:
            return os.path.abspath(os.path.expanduser(env))
        return external_path("simulator", "controller_profiles.yaml")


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

        # The stop works whether or not the pad is armed. Everything else needs
        # arming, which is the point of arming.
        if not self._armed and action not in ALWAYS_ALLOWED:
            return

        self._last_input = now

        # Three of them never leave this node: the jog space, the step scale
        # and how fast the sticks move are properties of THIS pad, not of the
        # arm. A GUI jogging at the same time has its own, and asking the system
        # to hold one shared value would make two interfaces fight over a
        # setting neither of them owns.
        if action == "space_next":
            self._cycle_space()
        elif action == "speed_up":
            self._change_speed(+1)
        elif action == "speed_down":
            self._change_speed(-1)
        else:
            self._ask(action, binding.get("argument", ""))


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
        msg.source = "gamepad_driver"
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



def main(args=None):
    rclpy.init(args=args)
    node = GamepadDriver()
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
