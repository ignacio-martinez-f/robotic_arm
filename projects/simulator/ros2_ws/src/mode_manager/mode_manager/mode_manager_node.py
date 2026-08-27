"""Operating mode and authority for the arm.

This node decides WHAT THE SYSTEM WILL ACCEPT and publishes that decision on
/system_state. It is the only place where that policy lives, so no other node
has to re-derive it: they read the flags and obey.

It AUTHORISES, it never commands motion. Nothing here publishes a trajectory,
a jog or a goal. motion_controller is the only node that turns an authorised
request into movement, which is what keeps "who moved the arm" answerable with
a single node.

WHAT IT OWNS
  * the operating mode (idle / manual / auto / estop)
  * which input source may drive the arm right now
  * the estop latch
  * the reference frame jog and cartesian goals are expressed in

WHAT IT READS
  * /motion_active  (std_msgs/Bool) from motion_controller: is something running
  * /link_ok        (std_msgs/Bool) from system_watchdog: is the arm reachable

  Both are plain booleans on purpose. They carry one bit each, and keeping them
  out of the interface package means this node can run before those two exist:
  absent publishers just leave the flags at their configured defaults.
"""

from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from sim_interfaces.msg import SystemState, EventLog
from sim_interfaces.srv import SetMode, SetReferenceFrame, RaiseAlarm


MODE_NAMES = {
    SystemState.MODE_IDLE:  "IDLE",
    SystemState.MODE_JOG:   "JOG",
    SystemState.MODE_MOVE:  "MOVE",
    SystemState.MODE_AUTO:  "AUTO",
    SystemState.MODE_ESTOP: "ESTOP",
    SystemState.MODE_ALARM: "ALARM",
}

ALARM_NAMES = {
    SystemState.ALARM_NONE:             "none",
    SystemState.ALARM_TILT:             "base tilt",
    SystemState.ALARM_JOINT_LIMIT:      "joint outside its travel",
    SystemState.ALARM_ENCODER_MISMATCH: "encoder mismatch",
    SystemState.ALARM_HOMING_FAILED:    "homing failed",
    SystemState.ALARM_OTHER:            "fault",
}

# Which source a mode hands the arm to. JOG and MOVE say GUI here; the finer
# arbitration between the GUI and the pendant belongs to input_router, which is
# the node that can see which one is actually being touched.
SOURCE_FOR_MODE = {
    SystemState.MODE_IDLE:  SystemState.SOURCE_NONE,
    SystemState.MODE_JOG:   SystemState.SOURCE_GUI,
    SystemState.MODE_MOVE:  SystemState.SOURCE_GUI,
    SystemState.MODE_AUTO:  SystemState.SOURCE_ROUTE,
    SystemState.MODE_ESTOP: SystemState.SOURCE_NONE,
    SystemState.MODE_ALARM: SystemState.SOURCE_NONE,
}

# Modes an operator may ask for. ESTOP and ALARM are never requested through
# set_mode: the first has its own service, the second is raised by whoever
# detects the fault.
REQUESTABLE = (SystemState.MODE_IDLE, SystemState.MODE_JOG,
               SystemState.MODE_MOVE, SystemState.MODE_AUTO)


@dataclass
class Permissions:
    """What each mode allows. One row per mode, so the policy is readable at a
    glance instead of scattered through conditionals."""
    jog: bool
    goal: bool
    route: bool


PERMISSIONS = {
    SystemState.MODE_IDLE:  Permissions(jog=False, goal=False, route=False),
    SystemState.MODE_JOG:   Permissions(jog=True,  goal=False, route=False),
    SystemState.MODE_MOVE:  Permissions(jog=False, goal=True,  route=False),
    SystemState.MODE_AUTO:  Permissions(jog=False, goal=False, route=True),
    SystemState.MODE_ESTOP: Permissions(jog=False, goal=False, route=False),
    SystemState.MODE_ALARM: Permissions(jog=False, goal=False, route=False),
}


class ModeManager(Node):

    def __init__(self):
        super().__init__("mode_manager")

        self.declare_parameter("publish_rate", 5.0)
        self.declare_parameter("require_link_for_motion", True)
        self.declare_parameter("default_frame", "base_link")
        self.declare_parameter("available_frames", ["base_link", "end_efector"])

        self._rate = self.get_parameter("publish_rate").value
        self._require_link = self.get_parameter("require_link_for_motion").value
        self._frame = self.get_parameter("default_frame").value
        self._frames = list(self.get_parameter("available_frames").value)

        # --- Authority state ---
        # Starts in IDLE: on boot nothing is authorised until an operator asks
        # for a mode. Coming up in MANUAL would mean a stick knocked at the
        # wrong moment could move the arm before anyone looked at it.
        self._mode = SystemState.MODE_IDLE
        self._estop_latched = False
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_detail = ""
        self._status = "waiting for a mode"

        # Reported by other nodes; defaults chosen so this node is useful alone.
        self._motion_active = False
        self._link_ok = not self._require_link

        # "Nobody has reported yet" is not the same as "the link is down", and
        # telling them apart matters: with require_link on and no watchdog
        # running, every request would be refused for a reason that sounds like
        # a hardware fault when it is really a missing node.
        self._link_reported = False

        # /system_state is latched: a GUI or a node that starts later gets the
        # current state immediately instead of sitting blind until the next tick.
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._state_pub = self.create_publisher(SystemState, "/system_state", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self.create_subscription(Bool, "/motion_active", self._on_motion_active, 10)
        self.create_subscription(Bool, "/link_ok", self._on_link_ok, 10)

        self.create_service(SetMode, "~/set_mode", self._srv_set_mode)
        self.create_service(SetReferenceFrame, "~/set_reference_frame", self._srv_set_frame)
        self.create_service(Trigger, "~/estop", self._srv_estop)
        self.create_service(Trigger, "~/rearm", self._srv_rearm)
        self.create_service(RaiseAlarm, "~/raise_alarm", self._srv_raise_alarm)
        self.create_service(Trigger, "~/clear_alarm", self._srv_clear_alarm)

        # Republished on a timer as well as on every change. The steady tick is
        # what lets a watchdog notice that this node died: a latched topic alone
        # would keep serving a stale state forever.
        self.create_timer(1.0 / self._rate, self._publish_state)

        self._publish_state()
        self._log(EventLog.LEVEL_INFO, "mode_manager ready, mode IDLE")

    # ------------------------------------------------------------------
    # Inputs from other nodes
    # ------------------------------------------------------------------
    def _on_motion_active(self, msg: Bool):
        self._motion_active = msg.data

    def _on_link_ok(self, msg: Bool):
        self._link_reported = True
        if self._link_ok and not msg.data:
            # Losing the arm mid-motion is a fault, not a mode change: latch the
            # estop so recovery goes through an explicit rearm and the operator
            # has to look at the arm before it can move again.
            self._link_ok = False
            if self._mode in (SystemState.MODE_MANUAL, SystemState.MODE_AUTO):
                self._enter_estop("link to the arm lost")
            else:
                self._publish_state()
            return
        self._link_ok = msg.data
        self._publish_state()

    def _link_blocks_motion(self):
        """Return a reason string if the link forbids motion, else None."""
        if not self._require_link or self._link_ok:
            return None
        if not self._link_reported:
            return ("no link report yet: system_watchdog is not publishing "
                    "/link_ok. Start it, or set require_link_for_motion:=false")
        return "link to the arm is down"

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_set_mode(self, req, res):
        requested = req.mode

        # ESTOP still answers here for callers that only know set_mode, but it
        # has its own service and that is the path a stop button should take.
        if requested == SystemState.MODE_ESTOP:
            self._enter_estop("estop requested")
            res.success, res.current_mode, res.message = True, self._mode, "estop engaged"
            return res

        if requested not in REQUESTABLE:
            res.success, res.current_mode = False, self._mode
            name = MODE_NAMES.get(requested, str(requested))
            res.message = f"mode {name} cannot be requested"
            return res

        # An alarm outranks an estop: it is a detected fault, not a decision,
        # so it has to be cleared on its own terms before anything else.
        if self._alarm_cause != SystemState.ALARM_NONE:
            res.success, res.current_mode = False, self._mode
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "clear it first")
            return res

        if self._estop_latched:
            res.success, res.current_mode = False, self._mode
            res.message = "estop is latched; call rearm first"
            return res

        blocked = self._link_blocks_motion()
        if blocked and requested != SystemState.MODE_IDLE:
            res.success, res.current_mode = False, self._mode
            res.message = blocked
            return res

        # Switching out of a mode while the arm is moving would strand a running
        # goal under a mode that no longer authorises it. Going to IDLE is
        # allowed anyway: it is how an operator asks the motion to wind down.
        if self._motion_active and requested != SystemState.MODE_IDLE and not req.force:
            res.success, res.current_mode = False, self._mode
            res.message = "motion in progress; go to IDLE first or use force"
            return res

        previous = self._mode
        self._mode = requested
        self._status = f"mode {MODE_NAMES[requested]}"
        self._publish_state()

        note = " (forced)" if req.force else ""
        self._log(EventLog.LEVEL_INFO,
                  f"mode {MODE_NAMES[previous]} -> {MODE_NAMES[requested]}{note}")

        res.success, res.current_mode = True, self._mode
        res.message = f"mode {MODE_NAMES[requested]}"
        return res

    def _srv_set_frame(self, req, res):
        if req.frame_id not in self._frames:
            res.success = False
            res.message = f"unknown frame '{req.frame_id}'"
            res.active_frame, res.available = self._frame, self._frames
            return res

        # Changing the frame mid-motion would move the goalposts under a jog
        # that is already resolving against the old one.
        if self._motion_active:
            res.success = False
            res.message = "motion in progress; cannot change the reference frame"
            res.active_frame, res.available = self._frame, self._frames
            return res

        self._frame = req.frame_id
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, f"reference frame -> {self._frame}")

        res.success = True
        res.message = f"reference frame {self._frame}"
        res.active_frame, res.available = self._frame, self._frames
        return res

    def _srv_estop(self, req, res):
        self._enter_estop("estop requested")
        res.success, res.message = True, "estop engaged"
        return res

    def _srv_rearm(self, req, res):
        # Rearming is for estops. An alarm has its own exit, so that clearing a
        # detected fault is never something that happens by reflex on the way
        # out of a stop.
        if self._alarm_cause != SystemState.ALARM_NONE:
            res.success = False
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "use clear_alarm")
            return res

        if not self._estop_latched:
            res.success, res.message = True, "nothing to rearm"
            return res

        blocked = self._link_blocks_motion()
        if blocked:
            res.success, res.message = False, f"cannot rearm: {blocked}"
            return res

        # Rearming clears the latch and drops to IDLE, never straight back into
        # the mode that was running: resuming motion has to be a separate,
        # deliberate act.
        self._estop_latched = False
        self._mode = SystemState.MODE_IDLE
        self._status = "rearmed, mode IDLE"
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, "estop cleared; mode IDLE")

        res.success, res.message = True, "rearmed; mode IDLE"
        return res

    def _srv_raise_alarm(self, req, res):
        cause = req.cause if req.cause in ALARM_NAMES else SystemState.ALARM_OTHER
        detail = req.detail or ALARM_NAMES[cause]

        # Re-raising the same cause is normal, not an error: the detector keeps
        # reporting while the condition holds, and that is what stops an
        # operator from clearing their way past a fault that is still there.
        repeated = (self._alarm_cause == cause)

        self._alarm_cause = cause
        self._alarm_detail = detail
        self._mode = SystemState.MODE_ALARM
        self._status = f"alarm: {detail}"
        self._publish_state()

        if not repeated:
            self._log(EventLog.LEVEL_ERROR, f"ALARM ({ALARM_NAMES[cause]}): {detail}")

        res.success = True
        res.message = f"alarm raised: {ALARM_NAMES[cause]}"
        return res

    def _srv_clear_alarm(self, req, res):
        if self._alarm_cause == SystemState.ALARM_NONE:
            res.success, res.message = True, "no alarm to clear"
            return res

        # No check that the cause is gone: this node is not the one watching for
        # it. Whatever raised the alarm will raise it again on its next check if
        # the condition still holds, which keeps the fault authoritative without
        # mode_manager having to know how to measure every kind of fault.
        cleared = ALARM_NAMES.get(self._alarm_cause, "fault")
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_detail = ""
        self._mode = SystemState.MODE_IDLE
        self._status = "alarm cleared, mode IDLE"
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, f"alarm cleared ({cleared}); mode IDLE")

        res.success = True
        res.message = f"alarm cleared ({cleared}); mode IDLE"
        return res

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _enter_estop(self, reason: str):
        already = self._estop_latched
        self._estop_latched = True
        # An alarm is the stronger state: latch the estop but leave the mode
        # showing ALARM, so the operator sees the fault and not just the stop.
        if self._alarm_cause == SystemState.ALARM_NONE:
            self._mode = SystemState.MODE_ESTOP
        self._status = reason
        self._publish_state()
        if not already:
            self._log(EventLog.LEVEL_ERROR, f"ESTOP: {reason}")

    def _publish_state(self):
        perms = PERMISSIONS[self._mode]
        link_blocks = self._link_blocks_motion() is not None

        msg = SystemState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = self._mode
        msg.authorised_source = SOURCE_FOR_MODE[self._mode]

        # Every permission is also gated on the link, so a node never has to
        # combine "allowed by mode" with "reachable" itself.
        msg.allow_jog = perms.jog and not link_blocks
        msg.allow_goal = perms.goal and not link_blocks
        msg.allow_route = perms.route and not link_blocks

        msg.alarm_cause = self._alarm_cause
        msg.alarm_detail = self._alarm_detail
        msg.motion_active = self._motion_active
        msg.estop_latched = self._estop_latched
        msg.link_ok = self._link_ok
        msg.active_frame = self._frame
        msg.status_message = self._status

        self._state_pub.publish(msg)

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "mode_manager"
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
    node = ModeManager()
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
