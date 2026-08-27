"""The only node that moves the arm.

Everything else asks. mode_manager authorises, input_router translates, the GUI
requests, route_manager stores. This node is where a permitted request becomes
motion, which is what keeps "who moved the arm" answerable with one name.

WHAT IT SERVES
  * MoveToPosition action  - one destination: joint values or a cartesian pose
  * /jog_step topic        - small increments while an operator holds a gesture

WHAT IT TALKS TO
  * /system_state          - read before every request; no flag, no motion
  * /move_action           - MoveIt plans destinations here (OMPL, collisions)
  * /compute_ik            - poses become joint values before planning
  * arm_controller         - FollowJointTrajectory, the same call in sim and real
  * /motion_active         - so mode_manager knows to refuse mode changes

TWO PATHS ON PURPOSE
  A destination goes through MoveIt: free planning, collision aware, seconds of
  work for a move across the workspace. A jog step does NOT: half a millimetre
  does not need obstacle avoidance, and paying tens of milliseconds of planning
  per stick tick would make jogging feel like wading. Steps resolve through IK
  and go straight to the controller.

NOT YET HERE
  TARGET_WAYPOINT, the ExecuteRoute action and SetPlayback all need
  route_manager to exist first: they are about stored routes, and nothing stores
  them yet. Waypoint goals are refused with a reason rather than silently
  mishandled.
"""

import math
import threading

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             RobotState)
from moveit_msgs.srv import GetPositionIK
from rclpy.duration import Duration as RclDuration
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sim_interfaces.action import MoveToPosition
from sim_interfaces.msg import EventLog, JogStep, SystemState


def quat_to_matrix(q):
    """Rotation matrix from a geometry_msgs Quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(m):
    """Quaternion (x, y, z, w) from a rotation matrix."""
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def cyl_to_cart(rho, phi, z):
    return np.array([rho * math.cos(phi), rho * math.sin(phi), z])


def cart_to_cyl(p):
    return math.hypot(p[0], p[1]), math.atan2(p[1], p[0]), p[2]


def sph_to_cart(r, theta, phi):
    st = math.sin(theta)
    return np.array([r * st * math.cos(phi), r * st * math.sin(phi),
                     r * math.cos(theta)])


def cart_to_sph(p):
    r = float(np.linalg.norm(p))
    if r < 1e-9:
        return 0.0, 0.0, 0.0
    return r, math.acos(max(-1.0, min(1.0, p[2] / r))), math.atan2(p[1], p[0])


def rpy_to_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


class MotionController(Node):

    def __init__(self):
        super().__init__("motion_controller")

        self.declare_parameter("group_name", "arm")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tip_frame", "end_efector")
        self.declare_parameter("controller_action",
                               "/arm_controller/follow_joint_trajectory")
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("planning_attempts", 5)
        self.declare_parameter("default_velocity_scaling", 0.3)
        self.declare_parameter("default_acceleration_scaling", 0.3)
        self.declare_parameter("jog_step_duration", 0.12)
        # Below this radius the cylindrical/spherical angle is ill-conditioned:
        # the TCP sits almost on the waist axis, where a given d_phi moves it by
        # rho*d_phi and the gesture fades to nothing. Reported once rather than
        # silently doing very little.
        self.declare_parameter("jog_min_radius", 0.02)
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])

        g = self.get_parameter
        self._group = g("group_name").value
        self._base = g("base_frame").value
        self._tip = g("tip_frame").value
        self._plan_time = g("planning_time").value
        self._plan_attempts = g("planning_attempts").value
        self._def_vel = g("default_velocity_scaling").value
        self._def_acc = g("default_acceleration_scaling").value
        self._jog_dt = g("jog_step_duration").value
        self._jog_min_r = g("jog_min_radius").value
        self._joint_names = list(g("joint_names").value)

        cb = ReentrantCallbackGroup()

        # --- state read from elsewhere ---
        self._state = None            # last SystemState; None until one arrives
        self._joints = {}             # name -> position, from /joint_states
        self._lock = threading.Lock()

        # A jog step in flight. Steps that arrive meanwhile are DROPPED, never
        # queued: a queue would keep the arm moving after the stick is released,
        # which is exactly the failure incremental jogging exists to avoid.
        self._jog_busy = False
        self._jog_dropped = 0

        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        self.create_subscription(JogStep, "/jog_step", self._on_jog, 10,
                                 callback_group=cb)

        # TF gives the live TCP pose, and it is also what makes the tool frame
        # usable as a jog reference: fitting a different tool publishes a
        # different frame, and the maths below follows it with no code change.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._active_pub = self.create_publisher(Bool, "/motion_active", 10)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self._move_client = ActionClient(self, MoveGroup, "/move_action",
                                         callback_group=cb)
        self._traj_client = ActionClient(self, FollowJointTrajectory,
                                         g("controller_action").value,
                                         callback_group=cb)
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik",
                                             callback_group=cb)

        self._server = ActionServer(
            self, MoveToPosition, "move_to_position",
            execute_callback=self._execute_goal,
            goal_callback=self._accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb)

        self._publish_active(False)
        self.create_timer(1.0, self._republish_active, callback_group=cb)
        self._log(EventLog.LEVEL_INFO, "motion_controller ready")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        self._state = msg

    def _on_joints(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos

    def _current_positions(self):
        with self._lock:
            if not all(n in self._joints for n in self._joint_names):
                return None
            return [self._joints[n] for n in self._joint_names]

    # ------------------------------------------------------------------
    # Authority
    # ------------------------------------------------------------------
    def _permitted(self, what: str):
        """Return None if allowed, else why not. Absence of state is a refusal:
        without mode_manager there is no authority, and no authority means no
        motion rather than free motion."""
        st = self._state
        if st is None:
            return "no system state yet: is mode_manager running?"
        if getattr(st, f"allow_{what}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.estop_latched:
            return "estop latched"
        return f"{what} not allowed in the current mode"

    # ------------------------------------------------------------------
    # MoveToPosition
    # ------------------------------------------------------------------
    def _accept_goal(self, goal):
        why = self._permitted("goal")
        if why:
            self._log(EventLog.LEVEL_WARN, f"goal refused: {why}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_goal(self, handle):
        req = handle.request
        result = MoveToPosition.Result()
        self._publish_active(True)
        try:
            targets = await self._resolve_targets(req, result)
            if targets is None:
                handle.abort()
                return result

            fb = MoveToPosition.Feedback()
            fb.phase = MoveToPosition.Feedback.PHASE_PLANNING
            handle.publish_feedback(fb)

            ok, code, detail = await self._plan_and_move(req, targets)

            result.success = ok
            result.error_code = code
            result.message = detail
            result.final_joint_positions = self._current_positions() or []
            if ok:
                handle.succeed()
                self._log(EventLog.LEVEL_INFO, "goal reached")
            else:
                handle.abort()
                self._log(EventLog.LEVEL_WARN, f"goal failed: {detail}")
            return result
        finally:
            self._publish_active(False)

    async def _resolve_targets(self, req, result):
        """Every target type becomes joint values before planning.

        Doing the IK here rather than handing MoveIt a pose constraint keeps one
        execution path, and it makes an unreachable pose report ERROR_IK_FAILED
        instead of the generic no-plan that a pose constraint would return."""
        if req.target_type == MoveToPosition.Goal.TARGET_JOINTS:
            if len(req.joint_positions) != len(self._joint_names):
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = (f"expected {len(self._joint_names)} joint values, "
                                  f"got {len(req.joint_positions)}")
                return None
            return list(req.joint_positions)

        if req.target_type == MoveToPosition.Goal.TARGET_POSE:
            pose = self._pose_in_cartesian(req)
            if pose is None:
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = f"unknown coordinate system {req.coordinates}"
                return None
            joints = await self._solve_ik(pose)
            if joints is None:
                result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                result.message = "no IK solution for that pose"
                return None
            return joints

        if req.target_type == MoveToPosition.Goal.TARGET_WAYPOINT:
            result.error_code = MoveToPosition.Result.ERROR_UNKNOWN_WAYPOINT
            result.message = ("waypoint goals need route_manager, which does not "
                              "exist yet")
            return None

        result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
        result.message = f"unknown target type {req.target_type}"
        return None

    def _pose_in_cartesian(self, req):
        """Rewrite the goal pose in cartesian coordinates.

        A destination is a point; the coordinate system only decides which three
        numbers were convenient to type. Converting here means the rest of the
        node has one kind of pose to deal with.

        Curvilinear coordinates are about the base, so the frame is forced to it:
        a radius measured from the tool would not be the radius anyone meant."""
        if req.coordinates == MoveToPosition.Goal.COORD_CARTESIAN:
            return req.pose

        p = req.pose.position
        if req.coordinates == MoveToPosition.Goal.COORD_CYLINDRICAL:
            xyz = cyl_to_cart(p.x, p.y, p.z)          # rho, phi, z
        elif req.coordinates == MoveToPosition.Goal.COORD_SPHERICAL:
            xyz = sph_to_cart(p.x, p.y, p.z)          # r, theta, phi
        else:
            return None

        out = PoseStamped()
        out.header.frame_id = self._base
        out.header.stamp = req.pose.header.stamp
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            float(v) for v in xyz)
        out.pose.orientation = req.pose.orientation
        return out

    async def _solve_ik(self, pose_stamped: PoseStamped):
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            return None
        seed = self._current_positions()
        if seed is None:
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(sec=1)
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed

        res = await self._ik_client.call_async(req)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            return None
        return [got[n] for n in self._joint_names]

    async def _plan_and_move(self, req, targets):
        if not self._move_client.wait_for_server(timeout_sec=3.0):
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group not available"

        goal = MoveGroup.Goal()
        goal.request.group_name = self._group
        goal.request.num_planning_attempts = self._plan_attempts
        goal.request.allowed_planning_time = self._plan_time
        goal.request.max_velocity_scaling_factor = req.velocity_scaling or self._def_vel
        goal.request.max_acceleration_scaling_factor = (
            req.acceleration_scaling or self._def_acc)

        c = Constraints()
        for name, pos in zip(self._joint_names, targets):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints = [c]
        goal.planning_options.plan_only = False

        handle = await self._move_client.send_goal_async(goal)
        if not handle.accepted:
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group rejected the goal"

        res = await handle.get_result_async()
        val = res.result.error_code.val
        if val == MoveItErrorCodes.SUCCESS:
            return True, MoveToPosition.Result.ERROR_NONE, "goal reached"
        if val in (MoveItErrorCodes.PLANNING_FAILED,
                   MoveItErrorCodes.INVALID_MOTION_PLAN,
                   MoveItErrorCodes.NO_IK_SOLUTION):
            return False, MoveToPosition.Result.ERROR_NO_PLAN, f"planning failed ({val})"
        return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                f"execution failed ({val})")

    # ------------------------------------------------------------------
    # Jog
    # ------------------------------------------------------------------
    def _on_jog(self, msg: JogStep):
        why = self._permitted("jog")
        if why:
            return                       # silent: the stick emits continuously

        if self._jog_busy:
            # Dropped on purpose. The stick keeps emitting, so the operator
            # never notices a missing step, and the arm cannot outrun the hand.
            self._jog_dropped += 1
            return

        self._jog_busy = True
        threading.Thread(target=self._run_jog, args=(msg,), daemon=True).start()

    def _run_jog(self, msg: JogStep):
        try:
            targets = self._jog_targets(msg)
            if targets is None:
                return
            traj = JointTrajectory()
            traj.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in targets]
            sec = int(self._jog_dt)
            pt.time_from_start = Duration(sec=sec,
                                          nanosec=int((self._jog_dt - sec) * 1e9))
            traj.points = [pt]

            if not self._traj_client.wait_for_server(timeout_sec=1.0):
                return
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            future = self._traj_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        finally:
            self._jog_busy = False

    def _jog_targets(self, msg: JogStep):
        """Joint values for one increment, resolved in the requested frame."""
        if msg.space == JogStep.SPACE_JOINT:
            cur = self._current_positions()
            if cur is None or len(msg.joint_delta) != len(cur):
                return None
            return [c + d for c, d in zip(cur, msg.joint_delta)]

        cur_pose = self._tcp_pose()
        if cur_pose is None:
            return None

        R = quat_to_matrix(cur_pose.orientation)
        cur = np.array([cur_pose.position.x, cur_pose.position.y,
                        cur_pose.position.z])
        d = np.array([msg.linear.x, msg.linear.y, msg.linear.z])
        dR = rpy_to_matrix(msg.angular.x, msg.angular.y, msg.angular.z)
        frame = msg.header.frame_id or self._base

        if msg.space in (JogStep.SPACE_CYLINDRICAL, JogStep.SPACE_SPHERICAL):
            # Curvilinear spaces are defined about the BASE. A cylinder hanging
            # off the TCP describes nothing an operator would recognise, so this
            # is refused rather than computed into something meaningless.
            if frame != self._base:
                self.get_logger().warning(
                    f"curvilinear jog asked for in '{frame}'; only "
                    f"'{self._base}' makes sense", throttle_duration_sec=5.0)
                return None
            new_pos = self._curvilinear_step(msg.space, cur, d)
            if new_pos is None:
                return None
            # Orientation always moves in the world frame here: the position
            # convention is what changes between spaces, not the rotation.
            new_rot = dR @ R
        elif frame == self._base:
            # Absolute: the delta is already world-aligned.
            new_pos = cur + d
            new_rot = dR @ R
        else:
            # Relative: carry the delta through the current orientation, which
            # is what makes jogging follow whatever tool is fitted.
            new_pos = cur + R @ d
            new_rot = R @ dR

        target = PoseStamped()
        target.header.frame_id = self._base
        target.pose.position.x, target.pose.position.y, target.pose.position.z = new_pos
        qx, qy, qz, qw = matrix_to_quat(new_rot)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        future = self._ik_client.call_async(self._ik_request(target))
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.5)
        res = future.result()
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            return None
        return [got[n] for n in self._joint_names]

    def _curvilinear_step(self, space, cur, d):
        """Apply one increment in cylindrical or spherical coordinates.

        The conversion runs on the CURRENT TCP position, not on the delta alone:
        rho and phi only mean something relative to where the arm already is."""
        if space == JogStep.SPACE_CYLINDRICAL:
            rho, phi, z = cart_to_cyl(cur)
            self._warn_near_axis(rho, d[1])
            # A negative radius is the same point mirrored half a turn away, so
            # letting it through would make the arm jump across the base.
            rho = max(0.0, rho + d[0])
            return cyl_to_cart(rho, phi + d[1], z + d[2])

        r, theta, phi = cart_to_sph(cur)
        self._warn_near_axis(r * math.sin(theta), d[2])
        r = max(0.0, r + d[0])
        # Colatitude is clamped instead of wrapped: past a pole the azimuth
        # flips by pi, which would swing the arm around rather than nudge it.
        theta = max(0.0, min(math.pi, theta + d[1]))
        return sph_to_cart(r, theta, phi + d[2])

    def _warn_near_axis(self, radius, d_angle):
        if abs(d_angle) > 1e-9 and radius < self._jog_min_r:
            self.get_logger().warning(
                f"TCP is {radius * 1000:.0f} mm from the waist axis: angular jog "
                "moves it very little there", throttle_duration_sec=5.0)

    def _ik_request(self, pose_stamped):
        seed = self._current_positions() or []
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(nanosec=500_000_000)
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed
        return req

    def _tcp_pose(self):
        """Current TCP pose in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, self._tip, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            self.get_logger().warning(f"no TF {self._base} -> {self._tip}: {exc}",
                                      throttle_duration_sec=5.0)
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    # ------------------------------------------------------------------
    # Housekeeping
    # ------------------------------------------------------------------
    def _publish_active(self, active: bool):
        self._active = active
        self._active_pub.publish(Bool(data=active))

    def _republish_active(self):
        self._active_pub.publish(Bool(data=getattr(self, "_active", False)))

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "motion_controller"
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
    node = MotionController()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
