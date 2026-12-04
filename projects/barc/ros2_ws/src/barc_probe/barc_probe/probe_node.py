"""probe_node - the probe tower's switches as ROS 2 topics (README.md).

Publishes std_msgs/Bool:
  <prefix>/<name>   each switch, true = pressed (x, y, z by default)
  <prefix>/contact  any of them pressed
  <prefix>/ok       the link is alive and its data fresh
on every change at once, and all of them at publish_rate (a heartbeat, so a
routine's `stale` sees a dead node or link). When the link is lost it
publishes ok = false and stops publishing the switches: they go stale.
<prefix>/status (std_msgs/String, latched) says what it is connected to.

mode = serial:    the board running firmware/barc_probe/barc_probe.ino, on
                  a port under /dev/serial/by-id/ (never a ttyACMn: that
                  name can be the arm's board); reconnects by itself.
mode = simulated: the switches from the tip's position (TF base_frame ->
                  tip_frame) against the tower's discs (tower.py), the tower
                  at a template position. No board.
It is a producer like any other: BARC does not start it, and nothing it
publishes can arm the arm or release a stop.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String

from barc_probe import protocol, tower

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
        positions = {k: list(p(f"position_{k}", v).value) for k, v in tower.POSITIONS.items()}
        face_defs = {k: list(p(f"face_{k}", tower.FACES.get(k, [0.0] * 6)).value)
                     for k in self.names}

        if self.mode not in ("serial", "simulated"):
            raise SystemExit(f"probe: mode must be serial or simulated, not {self.mode!r}")
        if not self.names or len(self.names) > 8:
            raise SystemExit("probe: inputs needs 1 to 8 names")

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
            if len(xy) == 2:
                centre = (float(xy[0]), float(xy[1]))
                where = f"x={xy[0]:.0f} y={xy[1]:.0f} mm"
            elif position in positions:
                centre = tuple(float(v) for v in positions[position])
                where = f"position {position}"
            else:
                raise SystemExit(f"probe: position must be C, I or D (got {position!r})")
            self.sim = tower.SimProbe(tower.faces(face_defs, centre, table_z, radius),
                                      trip, release, over)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.create_timer(1.0 / self.sim_rate, self._sim_tick)
            self._set_status(f"simulated, tower at {where}")
            self._warned_over = set()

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
            self.state = state
            self.fresh_at = time.monotonic()
        if changed:
            self._publish(state)

    def _heartbeat(self):
        with self.lock:
            state, fresh = self.state, time.monotonic() - self.fresh_at <= self.timeout
        if state is not None and fresh:
            self._publish(state)
        else:
            self.pub_ok.publish(Bool(data=False))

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
