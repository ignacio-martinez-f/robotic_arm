# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Reading the pad: which pad it is, its input in the canonical order, and its silence.

Detects which pad is plugged in, turns each /joy message into the canonical
order, republishes it on ~/joy and as signal topics, turns the d-pad axes and
the buttons into presses, and drops a pad that stops sending.

READS (node attributes)
  _devices_file, _forced_layout, _reconnect_gap, _joy_pub, _signal_pubs,
  _btn_prev, _jogging, _layout, _pad_name, _joy_at, _live, _axes, _buttons,
  _quiet, _armed

WRITES (node attributes)
  _layout, _pad_name, _joy_at, _quiet, _axes, _buttons, _live, _armed;
  _in_pair (adds to it)

CALLS
  _log (the node's event logger), _profile and _publish_bindings
  (ProfilesMixin), _edge and _edge_shared (ButtonsMixin)
"""

import time

from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

from barc_interfaces.msg import EventLog
from barc_gamepad_driver.controls import AXIS_PADX, AXIS_PADY, BUTTONS
from barc_gamepad_driver.layouts import LAYOUTS, parse_input_devices, pick_layout, to_canonical


class PadMixin:
    """Reading the pad: which pad it is, its input in the canonical order, and its silence."""

    # ---- Which pad is plugged in ----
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

    # ---- Reading /joy ----
    def _on_joy(self, msg: Joy):
        """/joy callback: re-detect the pad after a silence, put the message in the
        canonical order, publish it, mark live axes, and turn buttons, d-pad and
        pairs into presses."""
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

    def _pressed(self, name):
        """Whether the button `name` (a key of BUTTONS) is down in the last message."""
        i = BUTTONS[name]
        return i < len(self._buttons) and bool(self._buttons[i])

    # ---- A pad that goes quiet ----
    def _went_quiet(self):
        """No /joy for longer than a reconnection gap: the pad is gone.

        What it last sent is not what it is doing now, so it is dropped: the
        sticks read at rest (a jog in flight is braked in _tick) and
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
