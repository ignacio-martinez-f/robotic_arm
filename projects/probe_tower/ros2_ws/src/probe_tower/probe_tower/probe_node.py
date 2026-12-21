# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""probe_node - the probe tower's switches as ROS 2 topics (docs/en/probe_tower.md).

WHY IT EXISTS
  A routine's guarded move needs to know when the tip touches a disc of the
  probe tower. This node turns the tower's switches (real board or simulated)
  into topics, and checks each touch against the tower's geometry.

WHAT IT READS
  mode = serial: the serial port of the board running
    firmware/probe_tower/probe_tower.ino.
  mode = simulated: TF base_frame -> tip_frame.
  When recording (record = true, both modes): /routine_capture
    (capture_topic) and <prefix>/label (std_msgs/String).

WHAT IT PUBLISHES
  std_msgs/Bool:
    <prefix>/<name>   each switch, true = pressed (x, y, z by default)
    <prefix>/contact  any of them pressed
    <prefix>/ok       the link is alive and its data fresh
  on every change at once, and all of them at publish_rate (a heartbeat, so a
  routine's `stale` sees a dead node or link). When the link is lost it
  publishes ok = false and stops publishing the switches: they go stale.
  <prefix>/status (std_msgs/String, latched) says what it is connected to.
  When recording: <prefix>/touch_error (std_msgs/Float32, mm) and
  <prefix>/touch (std_msgs/String, latched) say the result of each touch, so
  the routine can read it.

TOUCHES
  Each capture a routine's guarded move publishes on /routine_capture is
  compared with the trip plane of the disc that was pressed (touch_log.py) and
  written to a CSV file in record_dir. A routine names what it is touching on
  <prefix>/label, written in each row. The touch topics and the subscriptions
  are created by TouchesMixin._start_recording only when record is true, so
  the wiring in __init__ lists them by that call.

MODES
  mode = serial:    the board running firmware/probe_tower/probe_tower.ino, on
                    a port under /dev/serial/by-id/ (never a ttyACMn: that
                    name can be the arm's board); reconnects by itself.
  mode = simulated: the switches from the tip's position (TF base_frame ->
                    tip_frame) against the tower's discs (tower.py), the tower
                    at a template position. No board.

WHAT IT DOES NOT DO
  It is a producer like any other: BARC does not start it, and nothing it
  publishes can arm the arm or release a stop.

WHERE THINGS ARE (this folder)
  probe_node.py   this file: wiring, shared publishing, simulated probe, main.
  touches.py      TouchesMixin: touch recording and comparison.
  serial_link.py  SerialLinkMixin: the serial board and its line loop.
  tower.py        the tower's geometry, the discs, the simulated switches.
  touch_log.py    the CSV log of touches and the comparison with a disc.
  protocol.py     the board's line protocol (parse, checksum, lost edges).
  fake_device.py  a pseudo-terminal that speaks the protocol, for tests.
  tip_tool.py     writes the probe tip into a copy of the gripper's tool sheet.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String

from probe_tower import tower
from probe_tower.serial_link import SerialLinkMixin
from probe_tower.touches import TouchesMixin

# Serial ports must live under this folder: its names follow the device's
# identity, while a ttyACMn name can be the arm's own board.
BY_ID = "/dev/serial/by-id/"


class ProbeNode(TouchesMixin, SerialLinkMixin, Node):
    """The probe tower node: switch state in, Bool topics out.

    Touch recording lives in TouchesMixin and the serial board in
    SerialLinkMixin; this class holds the wiring, the shared publishing and
    the simulated probe.
    """

    # ---- Wiring: every parameter, publisher, subscription, timer ----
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
        # (monotonic time, name) of each switch's rising edge. The last 20 are
        # kept: _on_capture reads those of the last 1 s to find a disc that
        # already released by the time the capture arrives (see
        # touch_log.pressed_face).
        self.rises = []
        self.log = None
        if record:
            self._start_recording(record_dir, capture_topic, centre, table_z, face_defs,
                                  trip, release, over)

    # ---- Shared state and publishing ----
    def _set_status(self, text):
        """Publish and log the status text, only when it changes."""
        if text != self.status:
            self.status = text
            self.pub_status.publish(String(data=text))
            self.get_logger().info(text)

    def _publish(self, state, ok=True):
        """Publish every switch, contact and ok from `state` {name: bool}."""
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
        """Timer at publish_rate: repeat the state while fresh, else ok = false."""
        with self.lock:
            state, fresh = self.state, time.monotonic() - self.fresh_at <= self.timeout
        if state is not None and fresh:
            self._publish(state)
        else:
            self.pub_ok.publish(Bool(data=False))

    # ---- Lifecycle ----
    def destroy_node(self):
        """Stop the serial loop, then destroy the node."""
        self.running = False
        return super().destroy_node()

    # ---- Simulated probe ----
    def _sim_tick(self):
        """Timer at sim_rate: read the tip from TF and update the switches."""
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
    """Entry point of the `probe_node` executable: spin until interrupted."""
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
