"""The tool: what is fitted, where its TCP is, and what it can be asked to do.

A tool is not an accessory. It decides where the working point is, and its mass
and centre of mass feed the torque budget that sets how much the arm can carry.
Changing tools changes both the geometry every route was taught against and the
payload the arm can lift.

WHY THE TCP IS STATIC, AND SENT AGAIN WHEN THE TOOL CHANGES
  It goes out on /tf_static once at startup and once per change of tool, not
  on a timer. This node changes clock on every connection, and a dynamic
  transform stamped with its clock would sit on two timelines in every buffer
  that outlives the change (move_group, RViz, the GUI): TF_OLD_DATA for tcp
  the whole session, and a tcp frame the planner and RViz place wrong. A
  static transform holds for all time, so the stamp does not matter, and a
  new session finds it already there, latched.

WHY THE DRIVER IS SEPARATE FROM THE DECLARATION
  This node knows what a tool IS and what it CLAIMS to do. Actually doing it is
  a driver's job: simulated here, the microcontroller on the real arm. Keeping
  them apart is what lets the library, the routes and the TCP be complete
  without the firmware, and the firmware arrive without any of them changing.

WHAT IT OWNS
  * the tool library: a YAML file describing each tool
  * which one is fitted right now
  * the TCP, published as a static transform end_efector -> tcp
  * the actions the fitted tool declares, exposed as one service

READS
  the library file, once at startup; a starter one is written if none exists

SERVES
  ~/set_tool   fit a tool, or remove the fitted one
  ~/command    run one of the fitted tool's actions

PUBLISHES
  /tool_state  ToolState, latched, on every change and every 2 s
  /tf_static   end_efector -> tcp
  /node_heartbeat, /ui/event_log

WHAT IT DOES NOT DO
  It never moves the arm and never decides when to act. motion_controller calls
  it between motion segments, because the arm has to be still to close a gripper
  on something.

  It does not read sensors either. Those publish on their own topics in the
  usual ROS way, and whoever needs them subscribes; funnelling telemetry
  through here would turn a device manager into a data logger.
"""

import os
import threading

import yaml

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from geometry_msgs.msg import TransformStamped

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import resolve
from barc_utils.qos import LATCHED
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.msg import EventLog, ToolState
from barc_interfaces.srv import SetTool, ToolCommand

# The starter library, written where none exists so the node is usable the
# first time it runs and the file that appears is an example of the format.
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
                # Simulated durations: what "wait_for_completion" waits for
                # here. The real gripper reports when it is done instead.
                "open":  {"duration": 0.6, "description": "servo to 55 deg"},
                "close": {"duration": 0.6, "description": "servo to 0 deg"},
            },
            # What one press of "the tool" does, with no action named: the
            # two it alternates between, the first being the one from rest.
            "toggle": ["close", "open"],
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

        # The tool library. Empty falls through to ARM_TOOL_LIBRARY and then
        # the external tree (_resolve_library); the launch file passes it.
        self.declare_parameter("library_file", "")
        # The tool fitted at startup; empty for none. launch_barc.sh fits
        # ar4_gripper, and the restart scripts pass the one /tool_state
        # reported, so a restart comes back with the tool that was on the arm.
        self.declare_parameter("fitted_tool", "")
        # The frame the TCP hangs from: the last link of the model.
        self.declare_parameter("flange_frame", "end_efector")
        # The frame jog and tool-relative goals resolve through TF.
        self.declare_parameter("tcp_frame", "tcp")

        g = self.get_parameter
        self._flange = g("flange_frame").value
        self._tcp_frame = g("tcp_frame").value
        self._lib_file = self._resolve_library(g("library_file").value)

        self._library = {}
        self._fitted = None            # name, or None
        self._busy = False
        self._last_action = ""
        self._last_ok = True
        self._lock = threading.Lock()

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        self._state_pub = self.create_publisher(ToolState, "/tool_state", LATCHED)
        self._log = EventLogger(self).log
        # A static broadcaster, sent at startup and on every change of tool.
        # tf2 replaces a static transform with the next one for the same
        # child, but rclpy's StaticTransformBroadcaster only appends a
        # child_frame_id it has not seen and republishes the FIRST message it
        # got for it. So _publish_tcp keeps one TransformStamped for the life
        # of the node and rewrites it in place: the broadcaster holds that
        # same object, so what it republishes is always the current tool.
        self._tf = StaticTransformBroadcaster(self)
        self._tcp_msg = TransformStamped()
        self._tcp_lock = threading.Lock()

        self.create_service(ToolCommand, "~/command", self._srv_command, callback_group=cb)
        self.create_service(SetTool, "~/set_tool", self._srv_set_tool, callback_group=cb)

        self._load_library()
        want = g("fitted_tool").value
        # Both branches send the TCP once: _fit does it, and with no tool it
        # sits on the flange, so the frame exists from the start either way.
        if want:
            self._fit(want)
        else:
            self._publish_tcp()
            self._publish_state()
        self.create_timer(2.0, self._publish_state, callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"tool_manager ready; library: {len(self._library)} tool(s), "
                  f"fitted: {self._fitted or 'none'}")

    # ------------------------------------------------------------------
    # Library
    # ------------------------------------------------------------------
    def _resolve_library(self, param):
        """The parameter, then ARM_TOOL_LIBRARY, then the external tree.

        The order barc_utils.paths.resolve() gives every library. A wrong answer
        costs more here than a missing file: _load_library seeds a starter
        library wherever it finds none, so the node would report a tool set
        from a file nobody edits while the operator's own goes unread.
        """
        return resolve(param, "ARM_TOOL_LIBRARY", "barc", "tools.yaml")

    def _load_library(self):
        """Read the library, writing DEFAULT_LIBRARY there if there is none."""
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
        """Fit `name`, or remove the tool when it is empty; (ok, message)."""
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
        if not req.action:
            # No action named: the tool's own, chosen HERE. The caller only
            # says "the tool", and which action that is depends on the tool
            # fitted and on what it did last, both of which this node knows.
            own, why = self._own_action(actions)
            if own is None:
                res.success, res.message = False, why
                res.supported = sorted(actions)
                return res
            req.action = own
        if req.action not in actions:
            res.success = False
            res.message = f"'{self._fitted}' does not support '{req.action}'"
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
            # Which one ran: with no action named it was chosen here, and a
            # caller teaching a route has to write down which.
            res.action = req.action
            res.message = f"'{req.action}' done on '{self._fitted}'"
            self._log(EventLog.LEVEL_INFO, res.message)
        finally:
            with self._lock:
                self._busy = False
            self._publish_state()
        return res

    def _own_action(self, actions):
        """The action one press of "the tool" means now: (name, None) or (None, why).

        A tool that declares `toggle` alternates between its two: the other
        one from the last it did, the first one from rest. A tool with a
        single action does that one. A tool with none has nothing to actuate,
        and one with several and no `toggle` cannot be guessed: both refuse
        and say why.
        """
        spec = self._library.get(self._fitted, {}) or {}
        toggle = [a for a in (spec.get("toggle") or []) if a in actions]
        if len(toggle) == 2:
            return (toggle[1] if self._last_action == toggle[0] else toggle[0]), None
        if len(actions) == 1:
            return next(iter(actions)), None
        if not actions:
            return None, f"'{self._fitted}' has nothing to actuate"
        return None, (f"'{self._fitted}' has no action of its own: say which "
                      f"({', '.join(sorted(actions))})")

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
