# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""probe_node - the probe tower's switches as ROS 2 topics (README.md).

Publishes std_msgs/Bool:
  <prefix>/<name>   each switch, true = pressed (x, y, z by default)
  <prefix>/contact  any of them pressed
  <prefix>/ok       the link is alive and its data fresh
on every change at once, and all of them at publish_rate (a heartbeat, so a
routine's `stale` sees a dead node or link). When the link is lost it
publishes ok = false and stops publishing the switches: they go stale.
<prefix>/status (std_msgs/String, latched) says what it is connected to.

mode = serial:    the board running firmware/probe_tower/probe_tower.ino, on
                  a port under /dev/serial/by-id/ (never a ttyACMn: that
                  name can be the arm's board); reconnects by itself.
mode = simulated: the switches from the tip's position (TF base_frame ->
                  tip_frame) against the tower's discs (tower.py), the tower
                  at a template position. No board.
It is a producer like any other: BARC does not start it, and nothing it
publishes can arm the arm or release a stop.

Touches (record = true, both modes): each capture a routine's guarded move
publishes on /routine_capture is compared with the trip plane of the disc
that was pressed (touch_log.py) and written to a CSV file in record_dir;
<prefix>/touch_error (std_msgs/Float32, mm) and <prefix>/touch (String)
say the result, so the routine can read it. A routine names what it is
touching on <prefix>/label (std_msgs/String), written in each row.
"""
import datetime
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String

from probe_tower import protocol, touch_log, tower

BY_ID = "/dev/serial/by-id/"


class ProbeNode(Node):

    def __init__(self, **kwargs):
        super().__init__("probe", **kwargs)
        p = self.declare_parameter
        self.mode = p("mode", "serial").value
        self.prefix = p("topic_prefix", "/probe").value.rstrip("/")
        self.names = list(p("inputs", ["x", "y", "z"]).value)
        self.rate = float(p("publish_rate", 20.0).value)
        self.timeout = float(p("link_timeout", 0.5).value)
        # serial
        self.port = p("port", "").value
        self.allow_any_port = bool(p("allow_any_port", False).value)
        self.baud = int(p("baud", 115200).value)
        self.active_high = p("active_level", "high").value == "high"
        # simulated
        self.base_frame = p("base_frame", "base_link").value
        self.tip_frame = p("tip_frame", "tcp").value
        self.sim_rate = float(p("sim_rate", 200.0).value)
        position = p("position", "C").value
        xy = list(p("tower_xy_mm", [0.0]).value)
        table_z = float(p("table_z_mm", 0.0).value)
        radius = float(p("disc_radius_mm", 9.0).value)
        trip = float(p("trip_mm", 0.5).value)
        release = float(p("release_mm", 0.3).value)
        over = float(p("overtravel_mm", 1.8).value)
        # switch_<name>: [trip, release, overtravel] mm for one switch, measured
        # on its own; anything but three numbers: the common ones above
        per = {}
        for k in self.names:
            v = [float(x) for x in p(f"switch_{k}", [0.0]).value]
            if len(v) == 3:
                per[k] = tuple(v)
        positions = {k: list(p(f"position_{k}", v).value) for k, v in tower.POSITIONS.items()}
        face_defs = {k: list(p(f"face_{k}", tower.FACES.get(k, [0.0] * 6)).value)
                     for k in self.names}
        record = bool(p("record", True).value)
        record_dir = p("record_dir", "~/.local/share/barc/probe").value
        capture_topic = p("capture_topic", "/routine_capture").value

        if self.mode not in ("serial", "simulated"):
            raise SystemExit(f"probe: mode must be serial or simulated, not {self.mode!r}")
        if not self.names or len(self.names) > 8:
            raise SystemExit("probe: inputs needs 1 to 8 names")
        # Where the tower stands: the simulated discs, and the trip planes a
        # touch is compared with (the real tower is where the operator put it).
        if len(xy) == 2:
            centre = (float(xy[0]), float(xy[1]))
            self.where = f"x={xy[0]:.0f} y={xy[1]:.0f} mm"
            self.position = "xy"
        elif position in positions:
            centre = tuple(float(v) for v in positions[position])
            self.where = f"position {position}"
            self.position = position
        else:
            raise SystemExit(f"probe: position must be C, I or D (got {position!r})")
        self.faces = tower.faces(face_defs, centre, table_z, radius)
        self.per = {k: per.get(k, (trip, release, over)) for k in self.names}
        self.trip_m = {k: v[0] / 1000.0 for k, v in self.per.items()}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = {k: self.create_publisher(Bool, f"{self.prefix}/{k}", 10) for k in self.names}
        self.pub_contact = self.create_publisher(Bool, f"{self.prefix}/contact", 10)
        self.pub_ok = self.create_publisher(Bool, f"{self.prefix}/ok", 10)
        self.pub_status = self.create_publisher(String, f"{self.prefix}/status", latched)

        self.lock = threading.Lock()
        self.state = None            # {name: bool} or None (unknown)
        self.fresh_at = 0.0          # monotonic time of the last good data
        self.status = ""
        self.running = True
        self.create_timer(1.0 / self.rate, self._heartbeat)

        if self.mode == "serial":
            if not self.port:
                raise SystemExit("probe: set port (a /dev/serial/by-id/... path)")
            if not self.port.startswith(BY_ID) and not self.allow_any_port:
                raise SystemExit(f"probe: port must be under {BY_ID} (got {self.port!r}): "
                                 "a ttyACMn name can be the arm's own board")
            self.thread = threading.Thread(target=self._serial_loop, daemon=True)
            self.thread.start()
        else:
            from tf2_ros import Buffer, TransformListener
            self.sim = tower.SimProbe(self.faces, trip, release, over, per)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.create_timer(1.0 / self.sim_rate, self._sim_tick)
            self._set_status(f"simulated, tower at {self.where}")
            self._warned_over = set()

        self.label = ""
        self.rises = []              # (monotonic time, name) of each switch's rising edge
        self.log = None
        if record:
            self._start_recording(record_dir, capture_topic, centre, table_z, face_defs,
                                  trip, release, over)

    # ── shared ──────────────────────────────────────────────────────────────
    def _set_status(self, text):
        if text != self.status:
            self.status = text
            self.pub_status.publish(String(data=text))
            self.get_logger().info(text)

    def _publish(self, state, ok=True):
        for k, v in state.items():
            self.pub[k].publish(Bool(data=v))
        self.pub_contact.publish(Bool(data=any(state.values())))
        self.pub_ok.publish(Bool(data=ok))

    def _update(self, state):
        """New data (from the board or the sim): publish now if it changed."""
        with self.lock:
            changed = state != self.state
            now = time.monotonic()
            for k, v in state.items():
                if v and not (self.state or {}).get(k, False):
                    self.rises.append((now, k))
            del self.rises[:-20]
            self.state = state
            self.fresh_at = now
        if changed:
            self._publish(state)

    def _heartbeat(self):
        with self.lock:
            state, fresh = self.state, time.monotonic() - self.fresh_at <= self.timeout
        if state is not None and fresh:
            self._publish(state)
        else:
            self.pub_ok.publish(Bool(data=False))

    # ── touches ─────────────────────────────────────────────────────────────
    def _start_recording(self, folder, capture_topic, centre, table_z, face_defs,
                         trip, release, over):
        try:
            from barc_interfaces.msg import RoutineCapture
        except ImportError:
            self.get_logger().warning("barc_interfaces has no RoutineCapture: not recording")
            return
        header = [
            f"probe_tower touches, {self.mode}, tower at {self.where} "
            f"(centre {centre[0]:.1f}, {centre[1]:.1f} mm, table z {table_z:.1f} mm)",
        ] + [f"{k}: trip {t} mm, release {r} mm, overtravel {o} mm"
             for k, (t, r, o) in self.per.items()] + [
            f"face_{k}: {v}" for k, v in face_defs.items()] + [
            "error_mm = measured - expected along the disc's press direction "
            "(+ = the arm says it went deeper than where the disc fires)",
        ]
        try:
            self.log = touch_log.TouchLog(folder, header)
        except OSError as e:
            self.get_logger().error(f"cannot write touches to {folder}: {e}")
            return
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_touch = self.create_publisher(String, f"{self.prefix}/touch", latched)
        self.pub_touch_error = self.create_publisher(Float32, f"{self.prefix}/touch_error", 10)
        self.create_subscription(String, f"{self.prefix}/label", self._on_label, 10)
        self.create_subscription(RoutineCapture, capture_topic, self._on_capture, 10)
        self.get_logger().info(f"recording touches to {self.log.path}")

    def _on_label(self, msg):
        self.label = msg.data

    def _on_capture(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self.lock:
            state = dict(self.state) if self.state else {}
            now = time.monotonic()
            recent = [k for t, k in self.rises if now - t <= 1.0]
        row = {
            "time": datetime.datetime.now().isoformat(timespec="milliseconds"),
            "routine": msg.routine, "capture": msg.name, "label": self.label,
            "hit": bool(msg.hit), "position": self.position,
            "x_mm": p.x * 1000.0, "y_mm": p.y * 1000.0, "z_mm": p.z * 1000.0,
            "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w,
            "joint_names": " ".join(msg.joint_names),
            "joints_deg": " ".join(f"{math.degrees(j):.4f}" for j in msg.joints),
        }
        face = touch_log.pressed_face(state, recent) if msg.hit else None
        if face in self.faces:
            exp, meas, err, across = touch_log.compare(self.faces[face], self.trip_m[face],
                                                       (p.x, p.y, p.z))
            row.update(face=face, expected_mm=exp * 1000.0, measured_mm=meas * 1000.0,
                       error_mm=err * 1000.0, across_mm=across * 1000.0)
            text = (f"{self.label or msg.name}: disc {face}, error {err * 1000.0:+.3f} mm "
                    f"({across * 1000.0:.1f} mm off its centre)")
            self.pub_touch_error.publish(Float32(data=float(err * 1000.0)))
        elif msg.hit:
            row["face"] = "?"
            text = (f"{self.label or msg.name}: a touch, but not on one disc "
                    f"(pressed: {[k for k, v in state.items() if v] or recent or 'none'})")
        else:
            text = f"{self.label or msg.name}: no contact"
        self.log.add(row)
        self.pub_touch.publish(String(data=text))
        self.get_logger().info(text)

    # ── serial ──────────────────────────────────────────────────────────────
    def _from_mask(self, mask):
        return {k: bool((mask >> i) & 1) == self.active_high for i, k in enumerate(self.names)}

    def _serial_loop(self):
        import serial
        while self.running and rclpy.ok():
            try:
                link = serial.Serial(self.port, self.baud, timeout=0.05)
            except (serial.SerialException, OSError) as e:
                self._set_status(f"waiting for {self.port}: {e}")
                time.sleep(1.0)
                continue
            try:
                self._talk(link)
            except (serial.SerialException, OSError) as e:
                self._set_status(f"lost {self.port}: {e}")
            finally:
                try:
                    link.close()
                except Exception:  # noqa: BLE001 -- closing a dead port
                    pass
            with self.lock:
                self.state = None
            time.sleep(0.5)

    def _talk(self, link):
        link.reset_input_buffer()
        link.write(b"?\n")
        buf = b""
        last_rx = time.monotonic()
        last_seq = None
        asked = time.monotonic()
        board = None
        while self.running and rclpy.ok():
            data = link.read(256)
            now = time.monotonic()
            if data:
                buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                try:
                    msg = protocol.parse(raw.decode("ascii", errors="replace"))
                except ValueError as e:
                    self.get_logger().warning(f"dropped: {e}")
                    continue
                last_rx = now
                if isinstance(msg, protocol.Hello):
                    if msg.version != protocol.VERSION:
                        self._set_status(f"{self.port}: protocol {msg.version}, "
                                         f"this node speaks {protocol.VERSION}")
                        board = None
                        continue
                    if msg.inputs < len(self.names):
                        self.get_logger().error(
                            f"the board has {msg.inputs} inputs, inputs names {len(self.names)}")
                    board = msg.board
                    self._set_status(f"connected: {board} on {self.port}")
                    continue
                if board is None:
                    continue             # nothing trusted before a good hello
                if msg.kind == "E":
                    if last_seq is not None and protocol.lost_between(last_seq, msg.seq):
                        self.get_logger().warning(
                            f"{protocol.lost_between(last_seq, msg.seq)} edge line(s) lost")
                    last_seq = msg.seq
                elif last_seq is None:
                    last_seq = msg.seq
                self._update(self._from_mask(msg.mask))
            if board is None and now - asked > 1.0:
                link.write(b"?\n")       # no hello yet: ask again
                asked = now
            if now - last_rx > 3 * self.timeout:
                raise OSError("no data")

    def destroy_node(self):
        self.running = False
        return super().destroy_node()

    # ── simulated ───────────────────────────────────────────────────────────
    def _sim_tick(self):
        try:
            t = self.tf.lookup_transform(self.base_frame, self.tip_frame, Time())
        except Exception:  # noqa: BLE001 -- tf2 raises several kinds
            return             # no fresh data: the heartbeat says ok = false
        v = t.transform.translation
        state, over = self.sim.update((v.x, v.y, v.z))
        for k in over:
            if k not in self._warned_over:
                self.get_logger().error(
                    f"tip past {k}'s overtravel: the real disc would hit the head's flange")
        self._warned_over = set(over)
        self._update(state)


def main(args=None):
    rclpy.init(args=args)
    node = ProbeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
