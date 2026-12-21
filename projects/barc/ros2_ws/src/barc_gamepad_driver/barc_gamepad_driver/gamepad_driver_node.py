# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The gamepad, and nothing else.

Everything about THIS pad lives in this package: which axis is which, what each
button does in each state, when it is armed, and how far a thumb has to push
before the arm moves. Nothing else in the system knows any of it.

WHY IT IS ITS OWN NODE
  A separate node, not part of input_router, so the pad is a peer with no
  privilege a GUI lacks. There is no reason for a pad to be closer to the
  system than a screen is: both are peripherals, both ask through the same door.

  So this node is the proof that the door works: what it asks of the system, it
  asks through input_router's `~/ui_action` and a jog topic, and what it asks
  of the interface it asks by `~/ui_request`. If something here could not be
  expressed that way, that would be a hole in the vocabulary, not a reason to
  reach around it.

WHAT IT OWNS
  The DEVICE: the layouts, the deadzone, the arming timer, the profiles, and
  the jog space and speed the sticks are working in. Those are properties of how this
  pad is being used, not of the arm, and a GUI jogging at the same time has its
  own.

WHAT IT READS
  `joy_topic` (/joy, from the `joy` package's joy_node) and /system_state
  (latched), which picks the profile and says whether jogging is allowed.
  `input_devices_file` (/proc/bus/input/devices), to know which pad it is.
  Files: the profiles file, and the state file where the jog space and speed
  are kept.

WHAT IT SERVES
  Nothing.

WHAT IT CALLS
  `action_service` (input_router/ui_action, TriggerAction), without waiting
  for the answer.

WHAT IT PUBLISHES
  Its jog steps on `jog_topic`, one of input_router's `jog_sources`.
  /controller_bindings (latched): what each control does right now, and
  which pad and layout.
  ~/joy: the pad in the canonical order, for the GUI's pad map.
  ~/ui_request (String): the interface's own buttons the pad presses
  (GUI_ACTIONS in buttons.py).
  One std_msgs/Bool topic per button named in `signal_buttons`, sent with
  every /joy.
  /ui/event_log and /node_heartbeat.

THE PAD FOLLOWS, IT DOES NOT DECIDE
  The profile is chosen from the state, with JOG and MOVE folded back into
  base_mode: those are transient consequences of work the operator is already
  doing, so nudging a stick must not swap the buttons out from under their
  thumb. AUTO and the fault states are real contexts and do get their own.

ARMED OR INERT
  It moves nothing until armed, and disarms itself after a period of quiet. A
  pad left on a bench cannot move the arm because something fell on it, and
  unlike a held enabling device this cannot be defeated with tape. Arming does
  NOT change what the arm is doing -- it only lets the pad ask for motion: the
  sticks, and the keys that move the arm or the tool. What moves nothing
  (ALLOWED_DISARMED) works disarmed too, and the emergency stop above all: one
  that needs arming first is not an emergency stop.

ANY PAD, READ IN ONE ORDER
  Which index each pad gives each control is in layouts.py, one table per
  model, picked by the device's bus, vendor and product on every connection.
  /joy is translated into the canonical order there before anything here
  reads it, and republished in that order on ~/joy for the GUI's pad map. So
  the profiles name controls, never indices, and hold for every pad.

THE DEVICE TABLES, ONCE EACH
  The AXIS_* indices and BUTTONS (controls.py), SPACES and SPEEDS (settings.py),
  PROFILE_FOR_MODE and DEFAULT_PROFILES (profiles.py), and ALLOWED_DISARMED and
  GUI_ACTIONS (buttons.py) are the whole description of the pad, each written
  once. Python keeps the LAST assignment to a module-level name, so a second
  copy further down would win in silence. A different pad gets a layout in
  layouts.py, never a second copy of these.

A PAD THAT GOES QUIET IS GONE
  joy repeats its message at 20 Hz while a pad is there. A silence longer
  than a second drops the last message, brakes a jog in flight and disarms
  the pad: a link lost with a stick pushed must not keep the arm moving.

WHAT IT DOES NOT DO
  It owns no authority and cannot move the arm. It reads /system_state like
  everyone else and asks; mode_manager authorises, motion_controller executes.
  Nothing in it calls mode_manager, motion_controller or routine_manager: it does
  not know they exist.

WHERE THINGS ARE
  gamepad_driver_node.py  this file: header, wiring, `main`.
  controls.py             the canonical axes and buttons by name (no ROS).
  signals.py              buttons as signals: topic rules and parsing (no ROS).
  layouts.py              which pad it is and where its controls are in /joy
                          (no ROS).
  settings.py             the pad's jog space and speed, and keeping them.
  profiles.py             finding, loading and choosing profiles; the
                          /controller_bindings message.
  pad.py                  reading /joy in the canonical order; a pad that goes
                          quiet.
  buttons.py              presses: edges, pairs, debounce, arming check, and
                          where each action goes.
  arming.py               arming by hand, disarming after quiet.
  jog.py                  sticks, triggers and bumpers into jog steps; clashes;
                          the brake.
"""

import math

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_interfaces.msg import ControllerBindings, EventLog, JogStep, SystemState
from barc_interfaces.srv import TriggerAction

from barc_gamepad_driver.arming import ArmingMixin
from barc_gamepad_driver.buttons import ButtonsMixin
from barc_gamepad_driver.controls import (AXIS_L2, AXIS_LX, AXIS_LY, AXIS_R2, AXIS_RX,
                                          AXIS_RY, BUTTONS)
from barc_gamepad_driver.jog import JogMixin
from barc_gamepad_driver.layouts import pick_layout
from barc_gamepad_driver.pad import PadMixin
from barc_gamepad_driver.profiles import ProfilesMixin
from barc_gamepad_driver.settings import SettingsMixin
from barc_gamepad_driver.signals import parse_signal_buttons


class GamepadDriver(ProfilesMixin, PadMixin, ButtonsMixin, SettingsMixin, ArmingMixin, JogMixin,
                    Node):
    """The gamepad node: the wiring here, each responsibility in its own mixin."""

    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
    def __init__(self):
        super().__init__("gamepad_driver")

        # Where the profiles live. Empty falls through to
        # BARC_CONTROLLER_PROFILES and then to the data folder, so rearranging
        # the buttons is editing a file outside git, not the package.
        self.declare_parameter("profiles_file", "")
        # Where the speed and the jog space are kept, so a driver switched off
        # and on again comes back as it was left. Empty: nothing is kept, and
        # every start is x1 and cartesian -- a driver run by hand, a test.
        # WHOSE MEMORY IT IS: the session's, not the pad's. The launcher
        # names the file and the scripts that start, stop and restart BARC
        # delete it, so a new session starts from the defaults.
        self.declare_parameter("state_file", "")
        # The topic joy_node publishes on; a second pad needs a second one.
        self.declare_parameter("joy_topic", "/joy")
        # How often the sticks are turned into jog steps.
        self.declare_parameter("publish_rate", 25.0)
        # Stick travel ignored around the centre, as a fraction of full
        # deflection: a stick at rest never reads exactly zero, and without it
        # an armed pad would creep.
        self.declare_parameter("deadzone", 0.15)
        # The button that arms the pad. PLAY is the "+" or menu key (Menu on an Xbox).
        self.declare_parameter("arm_button", "PLAY")
        # Seconds without input before the pad disarms itself. Long enough not
        # to interrupt someone thinking between moves, short enough that a pad
        # put down is inert by the time anyone else picks it up.
        self.declare_parameter("disarm_timeout", 30.0)
        # One step at FULL deflection and x1, scaled by SPEEDS. A STEP, not a
        # rate: motion_controller makes one step at a time and drops whatever
        # arrives while it is busy, so how fast the arm goes is how big each
        # step is and how long the arm takes over it, never how often this
        # node publishes. A millimetre and a degree, so the same speed reads
        # the same number in both.
        self.declare_parameter("linear_step", 0.001)     # [m]
        self.declare_parameter("angular_step", 1.0)      # [deg]
        self.declare_parameter("joint_step", 1.0)        # [deg]
        # Seconds a button is deaf after a press: a worn or bouncing contact
        # would otherwise fire an action twice, and a toggle twice is no toggle.
        self.declare_parameter("button_debounce", 0.25)
        # Where this pad's jog goes. A separate topic from the GUI's so that
        # input_router can tell the two apart: last active source wins, and
        # that is not decidable if both arrive on the same channel.
        self.declare_parameter("jog_topic", "/gamepad_driver/jog")
        # Relative, like input_router's own clients: resolved against this
        # node's namespace, the door is found inside one as well as outside.
        self.declare_parameter("action_service", "input_router/ui_action")
        # Which layout /joy is read with (layouts.LAYOUTS). "auto": the one
        # that matches the first joystick in `input_devices_file`, checked
        # again on every connection; a name forces that one.
        self.declare_parameter("pad_layout", "auto")
        self.declare_parameter("input_devices_file", "/proc/bus/input/devices")
        # Buttons published as std_msgs/Bool topics a routine can read as
        # signals ("L1=/pad/deadman"): a dead-man taken from the pad. Sent
        # with every /joy, which joy_node repeats at 20 Hz while the pad is
        # there, so a routine's `stale` sees a pad that went away. Read
        # armed or not: reading a button moves nothing.
        self.declare_parameter("signal_buttons", [""])

        g = self.get_parameter
        self._joy_topic = g("joy_topic").value
        self._rate = g("publish_rate").value
        self._deadzone = g("deadzone").value
        self._arm_button = g("arm_button").value
        self._disarm_after = g("disarm_timeout").value
        self._lin_step = g("linear_step").value
        self._ang_step = math.radians(g("angular_step").value)
        self._joint_step = math.radians(g("joint_step").value)
        self._debounce = g("button_debounce").value
        self._forced_layout = g("pad_layout").value
        self._devices_file = g("input_devices_file").value

        self._profiles_file = self._resolve_profiles(g("profiles_file").value)
        self._profiles = self._load_profiles()
        self._write_guide()
        self._signal_topics, problems = parse_signal_buttons(
            [e for e in g("signal_buttons").value if e], BUTTONS)
        for why in problems:
            self.get_logger().error(why)

        # What the pad itself is doing.
        self._armed = False
        self._last_input = 0.0
        self._axes = []
        self._buttons = []
        self._btn_prev = {}
        self._btn_at = {}
        # AN ANALOGUE AXIS COUNTS FOR NOTHING UNTIL IT HAS BEEN SEEN IN MID
        # TRAVEL. A pad that has just connected reports what it has not
        # measured: a trigger reads a flat 0 (half pressed, since it rests at
        # +1), and a stick a flat +1 -- full deflection -- in the messages that
        # carry a button, until that stick is first moved (measured on this
        # pad). Armed, the first button pressed would jog full speed along
        # both sticks and Z. A real movement always passes through values
        # strictly between 0 and 1, and those two are exactly what the pad
        # makes up, so an axis becomes live the first time it is seen between
        # them (_on_joy).
        self._live = {ax: False for ax in
                      (AXIS_LX, AXIS_LY, AXIS_RX, AXIS_RY, AXIS_L2, AXIS_R2)}
        # And again on every reconnection, which makes the same values up.
        # `joy` repeats its message at 20 Hz while the pad is there (the
        # launch file's autorepeat_rate), so a silence longer than this is a
        # pad that went away, and what comes next is a new connection.
        self._joy_at = None
        self._reconnect_gap = 1.0     # [s]
        # The same silence while the pad is in use is a pad that went away
        # with a stick pushed (Bluetooth lost, battery, the Xbox key held):
        # its last message would otherwise keep jogging, and keep the pad
        # armed, since a stick off centre counts as use. _tick drops it
        # (_went_quiet).
        self._quiet = False
        # Which pad, and the layout it is read with (_detect_pad), found
        # again on every connection.
        self._layout = pick_layout([], self._forced_layout)[0]
        self._pad_name = ""

        # What the pad is working in. Its own, not the system's: a GUI jogging
        # at the same time has its own space and its own step.
        self._space = 0
        self._speed = 2               # index into SPEEDS; 1.0
        # The clashes being held right now (_clashes), each said once when it
        # starts and not again until it is let go.
        self._clashing = set()
        # The halves of a pair that was made while they were held: let go,
        # they are not presses of their own (_edge_shared).
        self._in_pair = set()
        # Whether this gesture has sent a step: letting go of the stick after
        # one brakes the step in flight (_brake).
        self._jogging = False
        self._state = None
        self._profile_name = "idle"

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        self._jog_pub = self.create_publisher(JogStep, g("jog_topic").value, 10)
        # What the pad asks of the interface (GUI_ACTIONS).
        self._ui_pub = self.create_publisher(String, "~/ui_request", 10)
        # The pad as it is, in the canonical order: what the GUI's pad map
        # lights up, so it never needs to know which pad is plugged in.
        self._joy_pub = self.create_publisher(Joy, "~/joy", 10)
        self._bind_pub = self.create_publisher(ControllerBindings,
                                               "/controller_bindings", LATCHED)
        self._log = EventLogger(self).log
        self._signal_pubs = {c: self.create_publisher(Bool, t, 10)
                             for c, t in self._signal_topics.items()}
        for control in self._signal_topics:
            bound = [name for name, prof in (self._profiles or {}).items()
                     if isinstance(prof, dict) and control in prof]
            if bound:
                # Both, then: the button is read and it acts. Said, since a
                # dead-man that also pauses the routine is a surprise.
                self._log(EventLog.LEVEL_WARN,
                          f"{control} is a signal ({self._signal_topics[control]}) and is "
                          f"also bound in profile(s) {', '.join(bound)}")
        self._state_file = g("state_file").value
        self._restore_settings()

        self.create_subscription(Joy, self._joy_topic, self._on_joy, 10,
                                 callback_group=cb)
        # Latched like its publisher, mode_manager: a state is what a reader
        # that starts later needs first.
        self.create_subscription(SystemState, "/system_state", self._on_state, LATCHED,
                                 callback_group=cb)

        # THE DOOR. What a press asks of the system leaves through here, exactly
        # as a GUI's would. The jog space and the speed stay in the pad, and the
        # GUI_ACTIONS go out on ~/ui_request.
        self._action_cli = self.create_client(TriggerAction,
                                              g("action_service").value,
                                              callback_group=cb)

        self.create_timer(1.0 / self._rate, self._tick, callback_group=cb)
        self.create_timer(1.0, self._housekeeping, callback_group=cb)

        self._publish_bindings()
        self._log(EventLog.LEVEL_INFO,
                  f"gamepad_driver ready; {len(self._profiles)} profile(s); "
                  f"arm the pad with {self._arm_button}")

    # Responsibilities live in the mixins, one titled block each: profiles.py
    # (profiles, bindings), pad.py (/joy, the pad that goes quiet), buttons.py
    # (presses and where they go), settings.py (jog space and speed), arming.py
    # (arming, `_housekeeping`) and jog.py (`_tick`, the jog steps).


def main(args=None):
    """Run the node on a multithreaded executor until a signal or shutdown."""
    rclpy.init(args=args)
    node = GamepadDriver()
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
