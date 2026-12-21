# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The two latched messages, built from the node's state: /tool_state (on change,
every 2 s, and while an output moves) and /tool_library.

READS   _busy _ext _fitted _forced _in _last_action _last_msg _last_ok _last_values _lib_dir
        _lib_pub _lock _out _ports _ports_file _sheets _sim _spec _state_pub _was_moving
WRITES  _was_moving
CALLS   _cal (ChannelsMixin), _check_status_age (FirmwareDriverMixin),
        _drive_gz (ModelViewMixin), _inputs (ChannelsMixin), _is_external (FittingMixin),
        _mount (TcpMixin), _out_now (ChannelsMixin), _out_target (ChannelsMixin),
        _outputs (ChannelsMixin), _own_action (OwnActionMixin),
        _publish_joints (ModelViewMixin), _toggle_pair (OwnActionMixin)
"""

import math

from barc_tool_sdk import sheet as ext_sheet

from barc_interfaces.msg import ToolArg, ToolChannel, ToolEntry, ToolLibrary, ToolState

from barc_tool_manager import tool_schema as schema


class MessagesMixin:
    """What the node says about the tool and the library."""

    # ---- /tool_state ----
    def _channel(self, name, ch, direction):
        """One channel of the fitted sheet as a ToolChannel.

        Outputs carry where they are and where they were sent, inputs what
        was read; a stream carries only its topic and type. Called by
        _state_msg for every output, input and stream.
        """
        c = ToolChannel()
        c.name, c.direction = name, direction
        c.description = str(ch.get("description", ""))
        if direction == ToolChannel.STREAM:
            c.topic, c.type = str(ch.get("topic", "")), str(ch.get("type", ""))
            return c
        c.port, c.signal = str(ch.get("port", "")), str(ch.get("signal", ""))
        if direction == ToolChannel.OUTPUT:
            value = self._out_now(name)
            target = self._out_target(name)
            motion = self._out.get(name)
            c.moving = motion is not None and motion.moving()
        else:
            value = self._in.get(name)
            target = value
        c.known = value is not None
        if ch.get("signal") == "digital":
            c.when_active = str(ch.get("when_active", ""))
            c.when_inactive = str(ch.get("when_inactive", ""))
            c.range_min, c.range_max = 0.0, 1.0
            if value is not None:
                c.value = c.raw = 1.0 if value else 0.0
                c.target = 1.0 if target else 0.0
        else:
            c.unit = str(ch.get("unit", ""))
            c.range_min, c.range_max = (float(v) for v in ch["range"])
            if value is not None:
                c.value = float(value)
                c.raw = self._cal(ch).to_raw(value)
                c.target = float(target)
                # What the sheet says at these values (`if`), where it is
                # and where it was sent.
                c.value_says = schema.if_text(ch, value)
                c.target_says = schema.if_text(ch, target)
        c.forced = name in self._forced
        return c

    def _state_msg(self):
        """The ToolState: the fitted tool's mount, channels, actions and last result.

        With no tool fitted only the header, `simulated` and `busy` are filled.
        Called by _publish_state and by the ~/set_tool reply.
        """
        m = ToolState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.simulated = self._sim
        with self._lock:
            m.busy = self._busy
            if not self._fitted:
                return m
            spec = self._spec or {}
            off, rpy, com, mass = self._mount()
            m.name = self._fitted
            info = spec.get("info") or {}
            m.description = str(info.get("description", ""))
            m.supply_v = float(info.get("supply_v", 0.0))
            m.tcp_offset.x, m.tcp_offset.y, m.tcp_offset.z = off
            m.tcp_rotation_rpy.x, m.tcp_rotation_rpy.y, m.tcp_rotation_rpy.z = rpy
            m.mass = mass
            m.com.x, m.com.y, m.com.z = com
            m.com_offset = math.sqrt(sum(v * v for v in com))
            if self._ports is not None and self._ports["payload_kg"]:
                m.payload_left = self._ports["payload_kg"] - mass
            for name, ch in self._outputs().items():
                m.channels.append(self._channel(name, ch, ToolChannel.OUTPUT))
            for name, ch in self._inputs().items():
                m.channels.append(self._channel(name, ch, ToolChannel.INPUT))
            for name, ch in (spec.get("streams") or {}).items():
                m.channels.append(self._channel(name, ch, ToolChannel.STREAM))
            actions = {k: v for k, v in (spec.get("actions") or {}).items()
                       if k not in schema.RESERVED}
            m.actions = list(actions)
            m.action_descriptions = [str((v or {}).get("description", ""))
                                     for v in actions.values()]
            m.action_args = [_arg_msg(v, self._outputs()) for v in actions.values()]
            m.action_saved = [(v or {}).get("saved") is True for v in actions.values()]
            own, _why = self._own_action(actions)
            m.toggle_next = own or ""
            m.toggle_pair = self._toggle_pair(actions)
            m.last_action = self._last_action
            m.last_action_ok = self._last_ok
            m.last_action_message = self._last_msg
            m.last_values = list(self._last_values)
            m.progress = -1.0
            if self._is_external():
                m.external = True
                ext = self._ext
                if ext is None:
                    m.node_status = "waiting for the port to start its node"
                else:
                    m.node_ready = ext.ready
                    m.node_status = ext.status()
                    m.values = ext.values()
                    m.progress = ext.progress
                    m.progress_status = ext.progress_status
        return m

    def _publish_state(self):
        """Publish /tool_state and move the model's joints to where the outputs are."""
        self._state_pub.publish(self._state_msg())
        # The jaws where the outputs have them: an output moving, set by
        # hand or by an action, all come through here. In Gazebo they are
        # sent there too.
        self._drive_gz()
        self._publish_joints()

    def _animate(self):
        """/tool_state while an output moves, and once more when it stops."""
        self._check_status_age()
        moving = any(m is not None and m.moving() for m in list(self._out.values()))
        if moving or self._was_moving:
            self._publish_state()
        self._was_moving = moving

    # ---- /tool_library ----
    def _publish_library(self):
        """Publish /tool_library: the arm's ports and every sheet with its errors.

        Called when the folder is read again (a sheet added, edited or removed).
        """
        m = ToolLibrary()
        m.header.stamp = self.get_clock().now().to_msg()
        m.folder = self._lib_dir
        m.ports_file = self._ports_file
        if self._ports is not None:
            m.outputs = list(self._ports["outputs"])
            m.inputs = list(self._ports["inputs"])
            m.supply_v = list(self._ports["supply"])
            m.payload_kg = self._ports["payload_kg"]
        for name in sorted(self._sheets):
            e = self._sheets[name]
            entry = ToolEntry()
            entry.name, entry.text = name, e["text"]
            entry.valid = not e["errors"]
            entry.errors = list(e["errors"])
            sheet = e["sheet"] if isinstance(e["sheet"], dict) else {}
            info = sheet.get("info") if isinstance(sheet.get("info"), dict) else {}
            mount = sheet.get("mount") if isinstance(sheet.get("mount"), dict) else {}
            entry.description = str(info.get("description", ""))
            mass = mount.get("mass_kg", 0.0)
            entry.mass = float(mass) if isinstance(mass, (int, float)) else 0.0
            tcp = mount.get("tcp_mm")
            if schema._vec(tcp, 3):
                entry.tcp_mm = [float(v) for v in tcp]
                rpy = mount.get("rpy_deg", [0.0, 0.0, 0.0])
                if schema._vec(rpy, 3):
                    entry.rpy_deg = [float(v) for v in rpy]
            # What a routine made for this tool may call (routine_manager
            # checks its tool steps against it, fitted or not).
            acts = sheet.get("actions") if isinstance(sheet.get("actions"), dict) else {}
            entry.actions = [str(k) for k in acts if k not in schema.RESERVED]
            outs = sheet.get("outputs") if isinstance(sheet.get("outputs"), dict) else {}
            entry.action_args = ([_arg_msg(acts[k], outs) for k in entry.actions]
                                 if e["sheet"] is not None and not e["errors"] else [])
            if ext_sheet.is_external(sheet):
                entry.external = True
                if not e["errors"]:
                    entry.start = [f"{x.name}: {x.describe()}"
                                   for x in ext_sheet.start_entries(sheet)]
            m.tools.append(entry)
        self._lib_pub.publish(m)


def _arg_msg(act, outputs):
    """An action's argument as a ToolArg; has_arg false when it takes none."""
    m = ToolArg()
    arg = schema.action_arg(act, outputs)
    if arg is None:
        return m
    m.has_arg, m.unit, m.min, m.max = True, arg["unit"], arg["lo"], arg["hi"]
    if arg["default"] is not None:
        m.has_default, m.default_value = True, arg["default"]
    return m
