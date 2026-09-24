"""The tool: what is fitted, where its TCP is, and what it can be asked to do.

A tool is not an accessory. It decides where the working point is, and its mass
and centre of mass feed the torque budget that sets how much the arm can carry.
Changing tools changes both the geometry every route was taught against and the
payload the arm can lift.

WHAT IT OWNS
  * the tool library: a YAML file describing each tool
  * which one is fitted right now
  * the TCP, published as a static transform end_efector -> tcp
  * the actions the fitted tool declares, exposed as one service

THE TCP IS STATIC, AND IT IS SENT AGAIN WHEN THE TOOL CHANGES (D16)
  It goes out on /tf_static once at startup and once per change of tool, not
  on a 20 Hz timer. Stamped with this node's clock, the dynamic version mixed
  two timelines in every foreign buffer (move_group included) whenever this
  node changed clock on a connection: TF_OLD_DATA for tcp the whole session,
  and a tcp frame that RViz and the planner placed wrong. A static transform
  holds for all time, so the stamp stops mattering and a new session finds
  it already there, latched.
WHAT IT DOES NOT DO
  It never moves the arm and never decides when to act. motion_controller calls
  it between motion segments, because the arm has to be still to close a gripper
  on something.

  It also does not read sensors. Those publish on their own topics in the usual
  ROS way, and whoever needs them subscribes; funnelling telemetry through here
  would turn a device manager into a data logger.

THE DRIVER IS SEPARATE FROM THE DECLARATION
  This node knows what a tool IS and what it CLAIMS to do. Actually doing it is
  a driver's job: simulated here, the microcontroller on the real arm. Keeping
  them apart is what lets the library, the routes and the TCP be finished now
  and the firmware arrive later without any of it changing.
"""

import os
import math
import threading

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from tf2_ros import StaticTransformBroadcaster

from barc.heartbeat import Heartbeat
from barc.rutas import external_path
from barc_interfaces.msg import EventLog, ToolState
from barc_interfaces.srv import SetTool, ToolCommand


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


DEFAULT_LIBRARY = {
    "tools": {
        "ar4_gripper": {
            "description": "AR4 servo gripper, TD-8120MG",
            "tcp_offset": [0.100, 0.0, 0.0],
            "tcp_rotation_rpy": [0.0, 0.0, 0.0],
            # Feeds the torque budget. The value MATLAB uses for the SWL study
            # lives in arm_config.m; keep them in step or the simulated arm and
            # the sized arm stop being the same machine.
            "mass": 0.076,
            "com_offset": 0.015,
            "actions": {
                # Simulated durations. The real gripper reports when it is done;
                # until then this is what "wait_for_completion" waits for.
                "open":  {"duration": 0.6, "description": "servo to 55 deg"},
                "close": {"duration": 0.6, "description": "servo to 0 deg"},
            },
        },
        "probe": {
            "description": "touch probe, no actuation",
            "tcp_offset": [0.060, 0.0, 0.0],
            "tcp_rotation_rpy": [0.0, 0.0, 0.0],
            "mass": 0.030,
            "com_offset": 0.020,
            # Declares nothing: it is read, not commanded. Its reading publishes
            # on its own topic, which is not this node's business.
            "actions": {},
        },
    }
}


class ToolManager(Node):

    def __init__(self):
        super().__init__("tool_manager")

        self.declare_parameter("library_file", "")
        self.declare_parameter("fitted_tool", "")
        self.declare_parameter("flange_frame", "end_efector")
        self.declare_parameter("tcp_frame", "tcp")

        self._flange = self.get_parameter("flange_frame").value
        self._tcp_frame = self.get_parameter("tcp_frame").value
        self._lib_file = self._resolve_library(self.get_parameter("library_file").value)

        self._library = {}
        self._fitted = None            # name, or None
        self._busy = False
        self._last_action = ""
        self._last_ok = True
        self._lock = threading.Lock()

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self._state_pub = self.create_publisher(ToolState, "/tool_state", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)
        # A static broadcaster, sent at startup and on every change of tool
        # (D16). It used to be a dynamic one on a 20 Hz timer because a static
        # TCP "never moved": that was not tf2, which replaces a static
        # transform with the next one for the same child, but rclpy's
        # StaticTransformBroadcaster, which only appends a child_frame_id it
        # has not seen and republishes the FIRST message it got for it.
        # _publish_tcp therefore keeps one TransformStamped for the life of
        # the node and rewrites it in place: the broadcaster holds that same
        # object, so what it republishes is always the current tool.
        self._tf = StaticTransformBroadcaster(self)
        self._tcp_msg = TransformStamped()
        self._tcp_lock = threading.Lock()

        self.create_service(ToolCommand, "~/command", self._srv_command, callback_group=cb)
        self.create_service(SetTool, "~/set_tool", self._srv_set_tool, callback_group=cb)

        self._load_library()
        want = self.get_parameter("fitted_tool").value
        # Both branches send the TCP once: _fit does it, and with no tool it
        # sits on the flange, so the frame exists from the start either way.
        if want:
            self._fit(want)
        else:
            self._publish_tcp()
            self._publish_state()
        self.create_timer(2.0, self._publish_state, callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"tool library: {len(self._library)} tool(s), fitted: "
                  f"{self._fitted or 'none'}")

    # ------------------------------------------------------------------
    # Library
    # ------------------------------------------------------------------
    def _resolve_library(self, param):
        """The parameter, then ARM_TOOL_LIBRARY, then the external tree.

        The library is runtime data an operator edits, so it lives in the
        out-of-git tree beside the repo rather than in the source. The
        parameter is what a launch file sets; the env var sits between the two
        so a second library can be tried without editing one.

        The last step ASKS barc instead of writing the path out here.
        Written out it was a file under one particular home, and because the
        launch files always pass the parameter nothing ever exercised it -- but
        `ros2 run tool_manager tool_manager` lands exactly here, and on any
        other machine that path is in a directory nobody has. _load_library
        then CREATES it and seeds a starter library there, so the node reports
        a tool set that came from nowhere and the file the operator is editing
        is not the one being read."""
        if param:
            return os.path.abspath(os.path.expanduser(param))
        env = os.environ.get("ARM_TOOL_LIBRARY")
        if env:
            return os.path.abspath(os.path.expanduser(env))
        return external_path("barc", "tools.yaml")

    def _load_library(self):
        """Read the library, writing a starter file if there is none.

        Seeding it rather than starting empty means the node is usable the first
        time it runs, and the file that appears is an example of the format."""
        if not os.path.isfile(self._lib_file):
            try:
                os.makedirs(os.path.dirname(self._lib_file), exist_ok=True)
                with open(self._lib_file, "w", encoding="utf-8") as fh:
                    yaml.safe_dump(DEFAULT_LIBRARY, fh, sort_keys=False,
                                   allow_unicode=True, default_flow_style=False)
                self.get_logger().info(f"wrote a starter tool library at {self._lib_file}")
            except Exception as exc:
                self.get_logger().error(f"cannot write {self._lib_file}: {exc}")
                self._library = dict(DEFAULT_LIBRARY["tools"])
                return
        try:
            with open(self._lib_file, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            self._library = dict(data.get("tools", {}) or {})
        except Exception as exc:
            self.get_logger().error(f"cannot read {self._lib_file}: {exc}")
            self._library = {}

    # ------------------------------------------------------------------
    # Fitting
    # ------------------------------------------------------------------
    def _fit(self, name):
        if name and name not in self._library:
            return False, f"no tool '{name}' in the library"
        self._fitted = name or None
        self._publish_tcp()
        self._publish_state()
        return True, (f"fitted '{name}'" if name else "tool removed")

    def _publish_tcp(self):
        """Publish end_efector -> tcp on /tf_static, for the tool fitted now.

        Called at startup and from _fit, so on every fit and every removal;
        nothing else sends it. Going through TF rather than editing the URDF is
        what makes the tool swappable at runtime: jogging in the tool frame and
        tool-relative goals both resolve through TF, so a different tool
        changes where they point without a single line of code changing.

        The message is rewritten in place, never rebuilt: see the broadcaster
        in __init__. The stamp is informative only, a static transform holds
        for all time whatever it says."""
        spec = self._library.get(self._fitted, {}) if self._fitted else {}
        off = spec.get("tcp_offset", [0.0, 0.0, 0.0])
        rpy = spec.get("tcp_rotation_rpy", [0.0, 0.0, 0.0])
        qx, qy, qz, qw = rpy_to_quat(*[float(v) for v in rpy])

        # Two set_tool calls can run at once (reentrant group, multithreaded
        # executor), and they share this one message.
        with self._tcp_lock:
            tf = self._tcp_msg
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = self._flange
            tf.child_frame_id = self._tcp_frame
            tf.transform.translation.x = float(off[0])
            tf.transform.translation.y = float(off[1])
            tf.transform.translation.z = float(off[2])
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw

            # With no tool the TCP sits on the flange, so the frame always
            # exists and nothing downstream has to special-case a bare arm.
            self._tf.sendTransform(tf)

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_set_tool(self, req, res):
        with self._lock:
            if self._busy:
                res.success, res.message = False, "a tool action is running"
                res.state = self._state_msg()
                return res
        ok, msg = self._fit(req.name)
        res.success, res.message = ok, msg
        res.state = self._state_msg()
        if ok:
            self._log(EventLog.LEVEL_INFO, msg)
        return res

    def _srv_command(self, req, res):
        if not self._fitted:
            res.success, res.message = False, "no tool fitted"
            return res

        actions = self._library.get(self._fitted, {}).get("actions", {}) or {}
        if req.action not in actions:
            res.success = False
            res.message = (f"'{self._fitted}' does not support '{req.action}'")
            res.supported = sorted(actions)
            return res

        with self._lock:
            if self._busy:
                res.success, res.message = False, "the tool is still busy"
                return res
            self._busy = True

        try:
            # The simulated driver: wait the declared time and report success.
            # The real one talks to the microcontroller and reports what actually
            # happened. Everything above this line stays the same either way.
            duration = float(actions[req.action].get("duration", 0.5))
            if req.wait_for_completion:
                self.get_clock().sleep_for(rclpy.duration.Duration(
                    seconds=int(duration), nanoseconds=int((duration % 1) * 1e9)))
            self._last_action, self._last_ok = req.action, True
            res.success = True
            res.message = f"'{req.action}' done on '{self._fitted}'"
            self._log(EventLog.LEVEL_INFO, res.message)
        finally:
            with self._lock:
                self._busy = False
            self._publish_state()
        return res

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------
    def _state_msg(self):
        m = ToolState()
        m.header.stamp = self.get_clock().now().to_msg()
        if not self._fitted:
            m.busy = self._busy
            return m
        spec = self._library.get(self._fitted, {})
        m.name = self._fitted
        m.description = spec.get("description", "")
        off = spec.get("tcp_offset", [0.0, 0.0, 0.0])
        rpy = spec.get("tcp_rotation_rpy", [0.0, 0.0, 0.0])
        m.tcp_offset.x, m.tcp_offset.y, m.tcp_offset.z = (float(v) for v in off)
        (m.tcp_rotation_rpy.x, m.tcp_rotation_rpy.y,
         m.tcp_rotation_rpy.z) = (float(v) for v in rpy)
        m.mass = float(spec.get("mass", 0.0))
        m.com_offset = float(spec.get("com_offset", 0.0))
        m.actions = sorted((spec.get("actions", {}) or {}))
        m.busy = self._busy
        m.last_action = self._last_action
        m.last_action_ok = self._last_ok
        return m

    def _publish_state(self):
        self._state_pub.publish(self._state_msg())

    def _log(self, level, text):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "tool_manager"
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
    node = ToolManager()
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
