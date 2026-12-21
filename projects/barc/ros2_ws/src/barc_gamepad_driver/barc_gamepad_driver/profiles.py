# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The profiles: which one serves the state, loading them, and what they bind now.

Finds and loads the profiles file, copies the guide to a new pad next to it,
picks the profile that serves the system state, and publishes
/controller_bindings (what each control does right now).

READS (node attributes)
  _profiles_file, _profiles, _profile_name, _state, _armed, _arm_button,
  _disarm_after, _last_input, _speed, _space, _pad_name, _layout, _bind_pub

WRITES (node attributes)
  _state, _profile_name

CALLS
  get_logger, get_clock (Node)
"""

import os
import time

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from barc_utils.paths import resolve
from barc_interfaces.msg import ControllerBinding, ControllerBindings, SystemState
from barc_gamepad_driver.settings import SPACES, SPEEDS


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

# The guide to configuring a new pad and the profiles, in English and in
# Spanish: installed with the package and copied next to the profiles file
# (_write_guide).
GUIDE_NAMES = ("NEW_PAD.md", "NEW_PAD.es.md")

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


class ProfilesMixin:
    """The profiles: which one serves the state, loading them, and what they bind now."""

    # ---- Finding and loading the profiles ----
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

        Seeding rather than starting empty means the pad works the first time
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
        """Put the guides to a new pad and to the profiles next to the profiles.

        Where an operator who opens the profiles to rearrange the buttons
        looks next: one guide per language (GUIDE_NAMES). Each is written on
        every start when it differs from the installed one, so it always
        matches the version that runs: it is documentation, not the operator's
        data, and its first lines say not to edit it there.
        """
        for name in GUIDE_NAMES:
            self._write_one_guide(name)

    def _write_one_guide(self, name):
        """Copy the installed guide `name` next to the profiles file if it differs."""
        try:
            src = os.path.join(get_package_share_directory("barc_gamepad_driver"), name)
            with open(src, encoding="utf-8") as fh:
                text = fh.read()
        except (PackageNotFoundError, OSError) as exc:
            self.get_logger().warning(f"the new-pad guide {name} is not installed: {exc}")
            return
        dst = os.path.join(os.path.dirname(self._profiles_file), name)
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

    # ---- Which profile serves the state ----
    def _profile(self):
        """The bindings of the current profile: {control: {action, label, ...}}."""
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

    def _on_state(self, msg: SystemState):
        """/system_state callback: keep the state, and republish the bindings if the profile changed."""
        self._state = msg
        name = self._select_profile()
        if name != self._profile_name:
            self._profile_name = name
            self._publish_bindings()

    # ---- What the pad does right now (/controller_bindings) ----
    def _publish_bindings(self):
        """Publish the current profile's bindings and the fixed controls, with the pad's
        armed state, speed, jog space, pad name and layout. Called on every change and
        once a second from `_housekeeping`."""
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
        # bound: the GUI tab should show the whole pad, not only the half an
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
