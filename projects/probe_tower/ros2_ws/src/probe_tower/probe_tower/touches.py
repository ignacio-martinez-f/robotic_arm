# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Touch recording of the probe node.

Responsibility: compare each routine capture with the trip plane of the disc
that was pressed, write the CSV row and publish the result.

READS (node attributes)   mode, where, per, prefix, lock, state, rises, label,
                          faces, trip_m, position.
WRITES (node attributes)  log, pub_touch, pub_touch_error, label.
"""
import datetime
import math
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String

from probe_tower import touch_log


class TouchesMixin:
    """Partial class of ProbeNode: touch recording (no constructor of its own)."""

    # ---- Touch recording ----
    def _start_recording(self, folder, capture_topic, centre, table_z, face_defs,
                         trip, release, over):
        """Open the CSV log in `folder` and create the touch topics and subscriptions.

        Called once by ProbeNode.__init__ when record is true. `centre` and
        `table_z` are in mm; `trip`, `release` and `over` are the common
        switch values in mm. Does nothing (with a log message) when
        barc_interfaces has no RoutineCapture or the folder is not writable.
        """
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
        """Keep the label a routine publishes; it is written in the next rows."""
        self.label = msg.data

    def _on_capture(self, msg):
        """Write one CSV row for a routine capture and publish its result.

        Called for each RoutineCapture. The pose arrives in m and is written
        in mm; the error is in mm along the disc's press direction.
        """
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
