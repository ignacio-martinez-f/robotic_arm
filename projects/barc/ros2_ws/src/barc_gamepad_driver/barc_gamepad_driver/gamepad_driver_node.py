# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The gamepad, and nothing else.

Everything about THIS pad lives here: which axis is which, what each button
does in each state, when it is armed, and how far a thumb has to push before the
arm moves. Nothing else in the system knows any of it.

WHY IT IS ITS OWN NODE
  A separate node, not part of input_router, so the pad is a peer with no
  privilege a GUI lacks. There is no reason for a pad to be closer to the
  system than a screen is: both are peripherals, both ask through the same door.

  So this node is the proof that the door works: everything it does, it does
  through input_router's `~/ui_action` and a jog topic. If something here could
  not be expressed that way, that would be a hole in the vocabulary, not a
  reason to reach around it.

WHAT IT OWNS
  The DEVICE: indices, deadzones, the arming timer, the profiles, and the jog
  space and speed the sticks are working in. Those are properties of how this
  pad is being used, not of the arm, and a GUI jogging at the same time has its
  own.

WHAT IT READS
  /joy (the `joy` package's joy_node) and /system_state (latched), which picks
  the profile and says whether jogging is allowed. /proc/bus/input/devices,
  to know which pad it is.

WHAT IT SERVES
  Nothing. It is a client of input_router/ui_action.

WHAT IT PUBLISHES
  Its jog steps on `jog_topic`, one of input_router's `jog_sources`.
  /controller_bindings (latched): what each control does right now, and
  which pad and layout.
  ~/joy: the pad in the canonical order, for the GUI's pad map.
  /ui/event_log and /node_heartbeat.

THE PENDANT FOLLOWS, IT DOES NOT DECIDE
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
  The AXIS_* indices, BUTTONS, SPACES, SPEEDS, PROFILE_FOR_MODE, ALLOWED_DISARMED
  and DEFAULT_PROFILES below are the whole description of the pendant, each
  written once. Python keeps the LAST assignment to a module-level name, so a
  second copy further down would win in silence. A different pad gets a
  layout in layouts.py, never a second copy of these.

A PAD THAT GOES QUIET IS GONE
  joy repeats its message at 20 Hz while a pad is there. A silence longer
  than a second drops the last message, brakes a jog in flight and disarms
  the pad: a link lost with a stick pushed must not keep the arm moving.

WHAT IT DOES NOT DO
  It owns no authority and cannot move the arm. It reads /system_state like
  everyone else and asks; mode_manager authorises, motion_controller executes.
  Nothing in it calls mode_manager, motion_controller or routine_manager: it does
  not know they exist.
"""

import json
import math
import os
import re
import time

import yaml

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import resolve
from barc_utils.qos import LATCHED
from barc_interfaces.msg import (ControllerBinding, ControllerBindings, EventLog,
                                JogStep, SystemState)
from barc_interfaces.srv import TriggerAction

from barc_gamepad_driver.layouts import (CANONICAL_AXES, CANONICAL_BUTTONS, LAYOUTS,
                                         key_name, parse_input_devices, pick_layout,
                                         to_canonical)


# BUTTONS AS SIGNALS (`signal_buttons`): topics a routine may read, never
# BARC's own (barc_routine_logic.program.FORBIDDEN_PUB_*, kept in step by
# hand: the pad does not depend on the routine logic for a prefix list).
SIGNAL_TOPIC = re.compile(r"^/[A-Za-z0-9_/]+$")
SIGNAL_FORBIDDEN_PREFIXES = ("/arm_", "/ui/", "/barc/", "/gamepad_driver/")
SIGNAL_FORBIDDEN_TOPICS = ("/estop_button", "/jog_step", "/joint_states", "/joy")


def parse_signal_buttons(entries, buttons):
    """`["L1=/pad/deadman", ...]` -> ({control: topic}, [problems]).

    A control is a button of the canonical order (`buttons`); a topic an
    absolute name outside BARC's own."""
    out, problems = {}, []
    for entry in entries or []:
        control, sep, topic = str(entry).partition("=")
        control, topic = control.strip(), topic.strip()
        if not sep or not control or not topic:
            problems.append(f"signal button '{entry}': write it as CONTROL=/topic")
        elif control not in buttons:
            problems.append(f"signal button '{entry}': '{control}' is not a button "
                            f"({', '.join(sorted(buttons))})")
        elif not SIGNAL_TOPIC.match(topic):
            problems.append(f"signal button '{entry}': '{topic}' is not an absolute topic")
        elif topic in SIGNAL_FORBIDDEN_TOPICS or topic.startswith(SIGNAL_FORBIDDEN_PREFIXES):
            problems.append(f"signal button '{entry}': {topic} is one of BARC's own topics")
        elif control in out:
            problems.append(f"signal button '{entry}': {control} is given twice")
        else:
            out[control] = topic
    return out, problems


# The axes and buttons in the CANONICAL order (layouts.py): /joy is read
# through the plugged-in pad's layout into this order first, so nothing below
# knows which pad it is. Read with `joy`, NOT joy_linux: it reconnects over
# Bluetooth and joy_linux does not. A different pad is an entry in
# layouts.LAYOUTS, not a change here.
AXIS_LX, AXIS_LY = CANONICAL_AXES["LX"], CANONICAL_AXES["LY"]
AXIS_RX, AXIS_RY = CANONICAL_AXES["RX"], CANONICAL_AXES["RY"]
AXIS_R2, AXIS_L2 = CANONICAL_AXES["R2"], CANONICAL_AXES["L2"]
AXIS_PADX, AXIS_PADY = CANONICAL_AXES["PADX"], CANONICAL_AXES["PADY"]

# The buttons by the name the profiles use, so a profile file never carries a
# raw index.
BUTTONS = CANONICAL_BUTTONS

# The jog spaces `space_next` switches between, with the word the log shows:
# the two the interface's jog has. Cartesian is where the pad starts. Joints
# stay because the way out of a straight wrist -- where a cartesian turn of
# the tool is refused -- is a jog of J5, and the pad must be able to take it.
# Cylindrical and spherical are frozen, and not offered.
SPACES = [
    (JogStep.SPACE_CARTESIAN, "cartesian"),
    (JogStep.SPACE_JOINT, "joint"),
]

# Multipliers on the steps, stepped by `speed_up` and `speed_down`. At x4 a
# full deflection asks for 4 mm, or 4 degrees, per step; at x10, 10.
SPEEDS = [0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0]

# A minor component of the right stick under this fraction of the major one is
# the thumb's drift, not a second turn: it is dropped, so a turn pushed roughly
# along one axis is a turn about that axis alone (see _tick).
SNAP = 0.35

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

# What works with the pad DISARMED: everything that moves neither the arm nor
# the tool. Arming exists so that a pad knocked or picked up cannot move
# anything; saving a point, walking the points or the steps, switching the
# jog space or the speed, setting a zero, pausing or stopping a routine and
# clearing an alarm move nothing, and making them wait for arming only costs
# the operator a press. An ALLOW list, not a block list: an action added to a
# profile later needs arming until it is put here on purpose. The emergency
# stop is here too, and is not subject to arbitration or to the profile.
ALLOWED_DISARMED = {
    "estop",
    "point_save", "point_prev", "point_next",
    "teach_save", "teach_cursor_prev", "teach_cursor_next",
    "work_space_prev", "work_space_next", "set_zero",
    "space_next", "speed_up", "speed_down",
    "pause", "stop", "clear_alarm",
}

# WHAT THE PAD ASKS OF THE INTERFACE, not of the system. The points of the
# Goals box live in the interface -- they are its session's -- so saving one,
# walking them and going to one are the interface's own buttons, and these
# actions press them: they travel on ~/ui_request, the interface does what its
# button does, and whatever moves the arm goes through the door from there.
# With no interface open they have nothing to press, and say so.
GUI_ACTIONS = {"point_save", "point_prev", "point_next", "point_go"}

# The guide to configuring a new pad and the profiles, in Spanish for the
# operator: installed with the package and copied next to the profiles file
# (_write_guide).
GUIDE_NAME = "NEW_PAD.md"

# The profiles written to the profiles file the first time the node runs, and
# used whenever that file cannot be read.
#
# THE PAD REACHES WHAT THE MENUS ALREADY HAVE; it adds nothing of its own.
# Every binding here is a shortcut to something the interface offers: the
# tool's action, the Goals box's points (GUI_ACTIONS), the zero of the work
# space. TEACH is not entered from the pad: it is entered on purpose, from
# its menu in the interface.
#
# A control named with a "+" is two pressed together ("L3+R3"): the zero is a
# deliberate act, and a stick is clicked by accident while jogging -- two at
# once are not. Each of the two, alone, walks the work spaces, as the d-pad
# walks the points. A control that is also half of a pair acts when it is LET
# GO, and only if the pair was not made meanwhile (_edge_shared): acting on
# the press, every zero would first change the space it was meant for.
#
# HOME goes home, the word on the key. The emergency stop is on SELECT ("-"),
# in every profile: always the same key, whatever the state, armed or not.
# The speed of the sticks is on the d-pad, up and down, and not on the stick
# clicks: pressing a stick while jogging moves it.
DEFAULT_PROFILES = {
    "profiles": {
        "idle": {
            "A":         {"action": "tool",        "label": "Tool"},
            "Y":         {"action": "point_save",  "label": "Save point"},
            "X":         {"action": "point_go",    "label": "Go to the point"},
            "PAD_LEFT":  {"action": "point_prev",  "label": "Previous point"},
            "PAD_RIGHT": {"action": "point_next",  "label": "Next point"},
            "L3":        {"action": "work_space_prev", "label": "Previous work space"},
            "R3":        {"action": "work_space_next", "label": "Next work space"},
            "L3+R3":     {"action": "set_zero",    "label": "Set zero"},
            "B":        {"action": "space_next",   "label": "Cartesian / joints"},
            "HOME":     {"action": "home",         "label": "Home"},
            "PAD_UP":   {"action": "speed_up",     "label": "Speed +"},
            "PAD_DOWN": {"action": "speed_down",   "label": "Speed -"},
            "SELECT":   {"action": "estop",        "label": "Emergency STOP"},
        },
        # THE SAME GESTURES AS IN `idle`, on the routine being taught instead
        # of on the Goals box's points: Y saves, the d-pad walks, X goes, A is
        # the tool. Whoever knows one profile knows the other. Here they go
        # through the door -- the session and its cursor live in the system
        # (routine_manager) -- so they work with no interface open. Starting,
        # finishing, re-teaching and deleting are the menu's: done looking at
        # the table.
        "teach": {
            "A":         {"action": "teach_tool",        "label": "Tool"},
            "Y":         {"action": "teach_save",        "label": "Save point"},
            "X":         {"action": "teach_goto",        "label": "Go to the point"},
            "PAD_LEFT":  {"action": "teach_cursor_prev", "label": "Previous step"},
            "PAD_RIGHT": {"action": "teach_cursor_next", "label": "Next step"},
            "L3":        {"action": "work_space_prev", "label": "Previous work space"},
            "R3":        {"action": "work_space_next", "label": "Next work space"},
            "L3+R3":     {"action": "set_zero",    "label": "Set zero"},
            "B":        {"action": "space_next",   "label": "Cartesian / joints"},
            "HOME":     {"action": "home",         "label": "Home"},
            "PAD_UP":   {"action": "speed_up",     "label": "Speed +"},
            "PAD_DOWN": {"action": "speed_down",   "label": "Speed -"},
            "SELECT":   {"action": "estop",        "label": "Emergency STOP"},
        },
        "auto": {
            "A":        {"action": "pause",        "label": "Pause"},
            "B":        {"action": "play",         "label": "Resume"},
            "X":        {"action": "stop",         "label": "Stop the routine"},
            "SELECT":   {"action": "estop",        "label": "Emergency STOP"},
        },
        "estop": {
            "SELECT":   {"action": "estop",        "label": "Rearm"},
        },
        "alarm": {
            "Y":        {"action": "clear_alarm",  "label": "Clear alarm"},
            "SELECT":   {"action": "estop",        "label": "Emergency STOP"},
        },
    }
}


class GamepadDriver(Node):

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
        # armed, since a stick off centre counts as use. _tick drops it.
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

        # THE DOOR. Every button press leaves through here, exactly as a GUI's
        # would.
        self._action_cli = self.create_client(TriggerAction,
                                              g("action_service").value,
                                              callback_group=cb)

        self.create_timer(1.0 / self._rate, self._tick, callback_group=cb)
        self.create_timer(1.0, self._housekeeping, callback_group=cb)

        self._publish_bindings()
        self._log(EventLog.LEVEL_INFO,
                  f"gamepad_driver ready; {len(self._profiles)} profile(s); "
                  f"arm the pad with {self._arm_button}")

    # ------------------------------------------------------------------
    # Profiles
    # ------------------------------------------------------------------
    def _resolve_profiles(self, param):
        """The parameter, then BARC_CONTROLLER_PROFILES, then the data folder.

        The order barc_utils.paths.resolve() gives every library, which is what keeps
        this node and the launch files naming the same directory. The variable
        lets a second pad be tried against its own bindings without editing a
        launch file.
        """
        return resolve(param, "BARC_CONTROLLER_PROFILES", "controller_profiles.yaml")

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
                self.get_logger().info(f"starter profiles written to {self._profiles_file}")
            except OSError as exc:
                self.get_logger().warning(f"could not write the profiles: {exc}")
                return DEFAULT_PROFILES["profiles"]
        try:
            with open(self._profiles_file, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            return data.get("profiles") or DEFAULT_PROFILES["profiles"]
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().error(f"profiles unreadable ({exc}); using the built-in ones")
            return DEFAULT_PROFILES["profiles"]

    def _write_guide(self):
        """Put the guide to a new pad and to the profiles next to the profiles.

        Where an operator who opens the profiles to rearrange the buttons
        looks next. Written on every start when it differs from the installed
        one, so it always matches the version that runs: it is documentation,
        not the operator's data, and its first lines say not to edit it there.
        """
        try:
            src = os.path.join(get_package_share_directory("barc_gamepad_driver"),
                               GUIDE_NAME)
            with open(src, encoding="utf-8") as fh:
                text = fh.read()
        except (PackageNotFoundError, OSError) as exc:
            self.get_logger().warning(f"the new-pad guide is not installed: {exc}")
            return
        dst = os.path.join(os.path.dirname(self._profiles_file), GUIDE_NAME)
        try:
            if os.path.isfile(dst):
                with open(dst, encoding="utf-8") as fh:
                    if fh.read() == text:
                        return
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with open(dst, "w", encoding="utf-8") as fh:
                fh.write(text)
        except OSError as exc:
            self.get_logger().warning(f"could not write {dst}: {exc}")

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

    def _detect_pad(self):
        """Find the plugged-in pad and the layout to read it with.

        On every connection, not once: a pad swapped for another while the
        driver runs is read with its own table from its first message.
        """
        try:
            with open(self._devices_file, encoding="utf-8", errors="replace") as fh:
                pads = parse_input_devices(fh.read())
        except OSError:
            pads = []
        layout, pad, why = pick_layout(pads, self._forced_layout)
        name = pad["name"] if pad else ""
        ids = f"{pad['bus']}:{pad['vendor']}:{pad['product']}" if pad else ""
        if why == "bad":
            self._log(EventLog.LEVEL_WARN,
                      f"unknown pad_layout '{self._forced_layout}'; using {layout} "
                      f"(known: {', '.join(LAYOUTS)})")
        elif why == "unknown":
            self._log(EventLog.LEVEL_WARN,
                      f"unknown pad '{name}' ({ids}); read with the {layout} layout")
        elif why == "none":
            self._log(EventLog.LEVEL_WARN,
                      f"no pad found in {self._devices_file}; read with the "
                      f"{layout} layout")
        else:
            self._log(EventLog.LEVEL_INFO, f"pad '{name}', {layout} layout")
        changed = (layout, name) != (self._layout, self._pad_name)
        self._layout, self._pad_name = layout, name
        if changed:
            self._publish_bindings()

    def _on_joy(self, msg: Joy):
        now = time.monotonic()
        if self._joy_at is None or now - self._joy_at > self._reconnect_gap:
            self._live = {ax: False for ax in self._live}
            self._detect_pad()
        self._joy_at = now
        self._quiet = False

        self._axes, self._buttons = to_canonical(self._layout, msg.axes, msg.buttons)
        out = Joy()
        out.header = msg.header
        out.axes = self._axes
        out.buttons = self._buttons
        self._joy_pub.publish(out)
        for control, pub in self._signal_pubs.items():
            pub.publish(Bool(data=self._pressed(control)))
        for ax in self._live:
            if not self._live[ax] and ax < len(self._axes) \
                    and 1e-3 < abs(self._axes[ax]) < 0.99:
                self._live[ax] = True

        pairs = [c for c in self._profile() if "+" in c]
        shared = {part for c in pairs for part in c.split("+")}
        for control, idx in BUTTONS.items():
            if idx < len(self._buttons):
                if control in shared:
                    self._edge_shared(control, self._buttons[idx] > 0)
                else:
                    self._edge(control, self._buttons[idx] > 0)
        # The d-pad arrives as two axes but behaves like four buttons, so it is
        # treated as four: pressing a direction is one action, not a stream.
        if len(self._axes) > AXIS_PADY:
            px, py = self._axes[AXIS_PADX], self._axes[AXIS_PADY]
            self._edge("PAD_LEFT", px > 0.5)
            self._edge("PAD_RIGHT", px < -0.5)
            self._edge("PAD_UP", py > 0.5)
            self._edge("PAD_DOWN", py < -0.5)
        # Two controls pressed together, bound as one ("L3+R3"). After the
        # single ones, whose state this reads: the pair is down while every
        # one of its parts is, and its press is the moment the last one lands.
        for control in pairs:
            parts = control.split("+")
            down = all(self._btn_prev.get(part, False) for part in parts)
            if down:
                self._in_pair.update(parts)
            self._edge(control, down)

    def _edge_shared(self, control: str, down: bool):
        """A control that is also half of a pair: it acts on the way UP.

        Pressed, it waits: the other half may be about to land. Let go without
        the pair having been made, it is a press of its own.
        """
        was = self._btn_prev.get(control, False)
        self._btn_prev[control] = down
        if down and not was:
            self._in_pair.discard(control)
        elif was and not down and control not in self._in_pair:
            self._press(control)

    def _edge(self, control: str, down: bool):
        """A press, once: act on the rising edge, debounced, if the profile binds it."""
        was = self._btn_prev.get(control, False)
        self._btn_prev[control] = down
        if not down or was:
            return
        self._press(control)

    def _press(self, control: str):
        """One press of a control: debounced, and done if the profile binds it."""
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

        # Arming guards MOTION: what moves the arm or the tool needs it, and
        # said so when it is pressed disarmed, since a key that does nothing
        # without a word cannot be told from a dead pad. What does not move
        # anything works either way (ALLOWED_DISARMED), the stop above all.
        if not self._armed and action not in ALLOWED_DISARMED:
            self._log(EventLog.LEVEL_WARN,
                      f"'{binding.get('label', action)}' moves the arm: arm the pad "
                      f"first ({key_name(self._layout, self._arm_button)})")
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
        elif action in GUI_ACTIONS:
            self._ask_interface(action, binding.get("label", action))
        else:
            self._ask(action, binding.get("argument", ""))

    # ------------------------------------------------------------------
    # Asking the interface
    # ------------------------------------------------------------------
    def _ask_interface(self, action: str, label: str):
        """Press one of the interface's own buttons (GUI_ACTIONS).

        The interface is the only reader of ~/ui_request. With none, the
        button has nothing to press, and it says so every time: a key that
        does nothing without a word is what an operator cannot tell from a
        dead pad.
        """
        if self._ui_pub.get_subscription_count() == 0:
            self._log(EventLog.LEVEL_WARN,
                      f"'{label}' needs the interface, and it is not open")
            return
        msg = String()
        msg.data = action
        self._ui_pub.publish(msg)

    # ------------------------------------------------------------------
    # Asking, through the door
    # ------------------------------------------------------------------
    def _ask(self, action: str, argument: str = "", quiet: bool = False):
        """Send one action to input_router and forget it.

        Not awaited: this runs in a joy callback at pad rate, and blocking on a
        round trip would stall the next frame of input. The refusal comes back
        on a callback and goes to the event log, so a button that did nothing
        says why -- which is the whole difference between not awaiting a result
        and not reading one. `quiet` keeps a refusal off the log, for what
        the pad asks by itself rather than at a press (_brake).
        """
        if not self._action_cli.service_is_ready():
            if not quiet:
                self._log(EventLog.LEVEL_WARN, "input_router is not answering")
            return

        req = TriggerAction.Request()
        req.action = action
        req.argument = argument

        def done(fut):
            res = fut.result()
            if res is not None and not res.success and not quiet:
                self._log(EventLog.LEVEL_WARN,
                          f"{action} refused: {res.message}" if res.message
                          else f"{action}: refused")

        self._action_cli.call_async(req).add_done_callback(done)

    # ------------------------------------------------------------------
    # The pad's own settings
    # ------------------------------------------------------------------
    def _restore_settings(self):
        """Take the speed and the space the last driver of this session left.

        A file that is not there is a new session; one that cannot be read,
        or that names a speed or a space this driver does not have, is
        ignored whole and said once: half a setting restored is a pad that
        does something nobody chose.
        """
        if not self._state_file or not os.path.exists(self._state_file):
            return
        try:
            with open(self._state_file, encoding="utf-8") as f:
                data = json.load(f)
            speed = SPEEDS.index(float(data["speed"]))
            space = [name for _, name in SPACES].index(data["space"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._log(EventLog.LEVEL_WARN,
                      f"pad settings not restored ({exc}); starting at x1, cartesian")
            return
        self._speed, self._space = speed, space
        self._log(EventLog.LEVEL_INFO,
                  f"pad settings restored: speed x{SPEEDS[speed]:g}, "
                  f"jog {SPACES[space][1]}")

    def _save_settings(self):
        """Write the speed and the space for the next driver of this session."""
        if not self._state_file:
            return
        try:
            with open(self._state_file, "w", encoding="utf-8") as f:
                json.dump({"speed": SPEEDS[self._speed],
                           "space": SPACES[self._space][1]}, f)
        except OSError as exc:
            self.get_logger().warning(f"could not save the pad settings: {exc}",
                                      throttle_duration_sec=30.0)

    def _cycle_space(self):
        self._space = (self._space + 1) % len(SPACES)
        self._log(EventLog.LEVEL_INFO, f"jog {SPACES[self._space][1]}")
        self._save_settings()
        self._publish_bindings()

    def _change_speed(self, step):
        self._speed = min(max(self._speed + step, 0), len(SPEEDS) - 1)
        s = SPEEDS[self._speed]
        self._log(EventLog.LEVEL_INFO,
                  f"speed x{s:g} ({self._lin_step * 1000.0 * s:g} mm, "
                  f"{math.degrees(self._ang_step) * s:g} degrees per step)")
        self._save_settings()
        self._publish_bindings()

    # ------------------------------------------------------------------
    # Arming
    # ------------------------------------------------------------------
    def _toggle_arm(self):
        self._armed = not self._armed
        self._last_input = time.monotonic()
        if self._armed:
            self._log(EventLog.LEVEL_INFO,
                      f"pad armed; it disarms itself after {self._disarm_after:.0f} s "
                      "unused")
        else:
            self._log(EventLog.LEVEL_INFO, "pad disarmed")
        self._publish_bindings()

    def _housekeeping(self):
        if self._armed and time.monotonic() - self._last_input > self._disarm_after:
            self._armed = False
            self._log(EventLog.LEVEL_INFO, "pad disarmed through inactivity")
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
        if idx >= len(self._axes) or not self._live.get(idx, True):
            return 0.0
        v = self._dz(self._axes[idx])
        return -v if invert else v

    def _trigger(self, idx):
        """How far a trigger is pressed, 0..1.

        The pad reports +1 at rest and -1 fully pressed, but a trigger that has
        never been touched since connecting reports a flat 0 -- which would read
        as half pressed. So it counts for nothing until it is live (_on_joy).
        """
        if not self._live.get(idx) or idx >= len(self._axes):
            return 0.0
        return max(0.0, min(1.0, (1.0 - self._axes[idx]) / 2.0))

    def _pressed(self, name):
        i = BUTTONS[name]
        return i < len(self._buttons) and bool(self._buttons[i])

    def _clashes(self, clashes, joint):
        """Say each clash once, when it starts.

        `clashes` is what is being held against itself right now -- "z" for
        both triggers, "yaw" for both bumpers -- and `joint` whether the pad
        is jogging joints, which names the axis differently. Held, it is not
        said again; let go and pressed again, it is a new gesture and it is.
        """
        for c in clashes - self._clashing:
            controls, axis = {
                "z":   ("L2 and R2", "J3" if joint else "Z"),
                "yaw": ("L1 and R1", "J6" if joint else "RZ"),
            }[c]
            self._log(EventLog.LEVEL_WARN,
                      f"{controls} at once ask for +{axis} and -{axis}: "
                      f"that axis is left out")
        # "mixed", a turn held with a translation, is kept: it is only known
        # further on, in the cartesian branch of _tick, which updates it.
        self._clashing = clashes | (self._clashing & {"mixed"})

    def _brake(self):
        """Letting go of the stick stops the arm NOW, not at the end of a step.

        A step is a whole motion that starts and ends at rest, and the arm
        finishes the one in flight: measured at x10, letting go a quarter of
        the way into a step left the arm moving for about half a second and
        10 mm or 10 degrees further. The interface's buttons keep that -- a
        press is a distance, and it is made whole -- but a stick is a hand
        that is holding on, and letting go means stop.

        So the pad asks for `stop`, the same action as the stop button: a hold
        where the arm is, which preempts the step. Through the door, like any
        other action, and nothing new on the way. Only if the system says
        JOG, so a stick let go never stops anything else -- a routine or a goal
        someone else started. Quiet: it is not a press, and a refusal (the
        estop came first) is no news.

        What the hold costs, by port: in the simulator the controller jumps to
        it in 50 ms; on the arm, arm_control sends the firmware a STOP, which
        brakes along the path as hard as each joint's braking acceleration
        allows (a jog step stops in about 0.1 to 0.3 s) and then holds.
        """
        self._jogging = False
        st = self._state
        if st is not None and st.mode == SystemState.MODE_JOG:
            self._ask("stop", quiet=True)

    def _went_quiet(self):
        """No /joy for longer than a reconnection gap: the pad is gone.

        What it last sent is not what it is doing now, so it is dropped: the
        sticks read at rest (a jog in flight is braked below, in _tick) and
        the pad disarms, to be armed again by hand once it is back.
        """
        if self._quiet or self._joy_at is None:
            return self._quiet
        if time.monotonic() - self._joy_at <= self._reconnect_gap:
            return False
        self._quiet = True
        self._axes, self._buttons = [], []
        if self._armed or self._jogging:
            self._armed = False
            self._log(EventLog.LEVEL_WARN,
                      "the pad went quiet: jog stopped and pad disarmed")
            self._publish_bindings()
        return True

    def _tick(self):
        self._went_quiet()
        if not self._armed or not self._axes:
            self._clashing = set()
            if self._jogging:
                self._brake()       # disarmed with the stick still pushed
            return
        st = self._state
        if st is None or not st.allow_jog:
            self._clashing = set()
            self._jogging = False
            return

        scale = SPEEDS[self._speed]
        joint = SPACES[self._space][0] == JogStep.SPACE_JOINT

        # Sticks for the two planes, triggers for the vertical, bumpers for
        # yaw. L1/R1 are buttons on this pad -- there is no third stick -- so
        # yaw is all or nothing, a full step.
        lx = self._axis(AXIS_LX, invert=True)   # joy reads left positive
        ly = self._axis(AXIS_LY)
        rx = self._axis(AXIS_RX)
        ry = self._axis(AXIS_RY)
        l2, r2 = self._trigger(AXIS_L2), self._trigger(AXIS_R2)
        l1, r1 = self._pressed("L1"), self._pressed("R1")

        # TWO CONTROLS PULLING ONE AXIS BOTH WAYS are not a move: they are a
        # hand that does not know which way it wants, and netting them out
        # would move the arm by the difference of two pressures nobody is
        # judging. The axis is left out and the log says why. The sticks
        # cannot clash -- one stick, one axis, one sign -- so only the paired
        # controls can: the triggers and the bumpers.
        clashes = set()
        up = l2 - r2
        if l2 > 0.0 and r2 > 0.0:
            clashes.add("z")
            up = 0.0
        yaw = (1.0 if r1 else 0.0) - (1.0 if l1 else 0.0)
        if l1 and r1:
            clashes.add("yaw")
        self._clashes(clashes, joint)

        if not any((lx, ly, rx, ry, up, yaw)):
            self._clashing.discard("mixed")
            if self._jogging:
                self._brake()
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
            r = self._joint_step * scale
            msg.joint_delta = [lx * r, ly * r, up * r, rx * r, ry * r, yaw * r]
        else:
            lr = self._lin_step * scale
            ar = self._ang_step * scale
            # TURNS COMBINE, AND SO DO TRANSLATIONS, BUT NOT ONE WITH THE
            # OTHER. A turn about one axis alone, with no translation, is a
            # step motion_controller makes by turning the joint whose axis
            # passes through the tip (_jog_per_axis), which keeps working with
            # the wrist straight. Anything else goes to the general IK, which
            # refuses a yaw with the wrist straight and loses its way near it.
            #
            # So the right stick SNAPS: a minor component under SNAP of the
            # major one is the thumb's drift and is dropped, and a turn pushed
            # roughly along one axis is that turn alone. Pushed clearly
            # diagonal, it is the two turns at once, as asked; and the bumpers
            # add yaw on top. A translation held during a turn is left out,
            # and said once: a turn about a point that moves is not a gesture
            # anyone judges by eye.
            if rx and ry:
                if abs(rx) < SNAP * abs(ry):
                    rx = 0.0
                elif abs(ry) < SNAP * abs(rx):
                    ry = 0.0
            turns = [rx, ry, yaw]
            mixed = any(turns) and any((lx, ly, up))
            if mixed:
                lx = ly = up = 0.0
                if "mixed" not in self._clashing:
                    self._log(EventLog.LEVEL_WARN,
                              "a turn and a translation at once: only the turn "
                              "is made")
            self._clashing = (self._clashing | {"mixed"} if mixed
                              else self._clashing - {"mixed"})
            # The left stick as the interface's pad is laid out: up and down
            # is X, left and right is Y, with +Y to the left, as it is seen
            # from behind the arm looking along +X. lx is positive to the
            # right (joy reads it left positive, so it is inverted above).
            msg.linear.x = ly * lr
            msg.linear.y = -lx * lr
            msg.linear.z = up * lr
            msg.angular.x = turns[0] * ar
            msg.angular.y = turns[1] * ar
            msg.angular.z = turns[2] * ar

        self._jog_pub.publish(msg)
        self._jogging = True

    # ------------------------------------------------------------------
    # What the pad does right now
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
        msg.speed = float(SPEEDS[self._speed])
        msg.space = SPACES[self._space][0]
        msg.pad = self._pad_name
        msg.layout = self._layout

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
                ("STICK_L", "Y / X"),
                ("STICK_R", "roll / pitch"),
                ("L2 / R2", "Z up / down"),
                ("L1 / R1", "yaw - / +"),
                (self._arm_button, "arm / disarm the pad")):
            b = ControllerBinding()
            b.control = control
            b.action = ""
            b.label = label
            msg.bindings.append(b)

        self._bind_pub.publish(msg)


def main(args=None):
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
