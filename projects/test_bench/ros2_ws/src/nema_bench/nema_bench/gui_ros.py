# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The panel's ROS side: NemaNode, with every subscription, client and cache.

NemaNode is the ROS node named nema_gui. It is separate from the Qt window
(NemaGui in nema_gui_node.py) so the window imports it and not the other way
round. The callbacks only copy what arrives into attributes; the window reads
those attributes on its 100 Hz tick and does the displaying and the timeouts.
The request helpers (call_safety, call_pos_incr, send_move_goal) are what the
window's controls call.

Names are relative to the node's namespace. Subscriptions: joy, ui/intent/velocity,
joint_states, control_status (latched), controller_state, esp32/link_ping_ms,
ui/event_log, input_router/active_profile (latched). Clients: ui/intent/safety,
ui/intent/pos_incr, ui/intent/refresh_status and the action
ui/intent/move_to_position. It publishes and serves nothing.
"""

import time

from nema_bench_interfaces.action import MoveToPosition
from nema_bench_interfaces.msg import ControllerState, ControlStatus, RouterProfile
from nema_bench_interfaces.srv import PositionIncrement, SafetyAction
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

# Joy axis indices the panel displays: the stick (AXIS_X) and the D-pad (AXIS_DPAD_X).
# They are the xbox_arthos indices; the panel does not read them from the profile.
AXIS_X = 0
AXIS_DPAD_X = 6

# Dead zone [fraction of full deflection] and speed zones as (upper threshold, RPM),
# shown until /input_router/active_profile arrives. Once the first message is
# received, the router's values replace them. They equal the xbox_arthos profile.
FALLBACK_DEADZONE = 0.30
FALLBACK_ZONES = [
    (0.42, 10), (0.53, 20), (0.65, 35),
    (0.77, 45), (0.88, 53), (1.01, 60),
]


class NemaNode(Node):
    """Subscriptions, clients and the caches the window reads. It takes no decision."""

    # ---- Wiring: caches, subscriptions, service clients, action client ----
    def __init__(self):
        super().__init__('nema_gui')

        # Gamepad state (display only)
        self.joy_x = 0.0
        self.dpad_x = 0.0
        self.joy_connected = False
        self.joy_last_seen = 0.0  # monotonic time of the last /joy [s]

        # Motor state
        self.motor_pos_rad = 0.0
        self.motor_connected = False
        self.motor_last_seen = 0.0  # monotonic time of the last /joint_states [s]

        # Encoder state
        self.encoder_connected = False
        self.encoder_agc = 0
        self.encoder_mag = 0
        self.encoder_flags = 0

        # Controller state
        self.ctrl_estop_active = False
        self.ctrl_paused = False
        self.ctrl_mode = 'idle'
        self.ctrl_target_rad = 0.0
        self.ctrl_saved_target_rad = 0.0
        self.ctrl_connected = False
        self.ctrl_last_seen = 0.0  # monotonic time of the last /controller_state [s]

        # Velocity intent (display only; it comes from the router or any other source)
        self.last_vel_rpm = 0.0

        # Active input_router profile (RouterProfile, latched). It starts with the
        # fallbacks and is replaced when the first message arrives.
        self.profile_name = '(no router)'
        self.profile_description = 'waiting for /input_router/active_profile'
        self.profile_deadzone = FALLBACK_DEADZONE
        self.profile_zones = list(FALLBACK_ZONES)

        # Action progress
        self._move_goal_handle = None
        self.last_move_progress = 0.0

        # Subscriptions
        self.create_subscription(Joy, 'joy', self._joy_cb, 10)
        qos_tl = QoSProfile(depth=1,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ControlStatus, 'control_status', self._enc_cb, qos_tl)
        self.create_subscription(JointState, 'joint_states', self._joint_cb, 10)
        self.create_subscription(ControllerState, 'controller_state',
                                 self._ctrl_cb, 10)
        # Passive viewer of the velocity intent
        self.create_subscription(Float32, 'ui/intent/velocity', self._vel_cb, 10)

        # Link health: round trip to the P4 in ms, published by the watchdog.
        # -1.0 = DOWN (timeout), None = no measurement yet. The widget shows
        # value and colour.
        self.last_link_ms = None
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._link_cb, 10)

        # Event bus: any node can publish operator lines on ui/event_log. They are
        # queued here and the window drains the queue on its tick, so the log
        # widget is written from the Qt thread.
        self.event_queue = []  # list[str], drained by the window each tick
        self.create_subscription(String, 'ui/event_log', self._event_cb, 50)

        # Active router profile. TRANSIENT_LOCAL delivers the last sample even if
        # the panel starts after the router published it.
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RouterProfile, 'input_router/active_profile',
                                 self._profile_cb, qos_latched)

        # Service clients (on-screen buttons)
        self.cli_safety = self.create_client(SafetyAction, 'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh = self.create_client(Trigger, 'ui/intent/refresh_status')

        # Action client (slider, HOME, "Go" angle field)
        self.cli_move = ActionClient(self, MoveToPosition, 'ui/intent/move_to_position')

    # ---- Subscription callbacks: copy what arrives into the caches ----

    def _joy_cb(self, msg: Joy):
        """Store the stick and D-pad axes of /joy, sign-flipped, and mark the gamepad seen."""
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()
        if len(msg.axes) > AXIS_X:
            self.joy_x = -msg.axes[AXIS_X]
        if len(msg.axes) > AXIS_DPAD_X:
            self.dpad_x = -msg.axes[AXIS_DPAD_X]

    def _joint_cb(self, msg: JointState):
        """Store the position of nema_joint and mark the motor seen."""
        self.motor_connected = True
        self.motor_last_seen = time.monotonic()
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self.motor_pos_rad = msg.position[idx]

    def _enc_cb(self, msg: ControlStatus):
        """Store the encoder state of joint 0, the only axis of the bench."""
        # Cast to native types (the rosidl arrays are numpy: bool_/uint8/uint16).
        self.encoder_connected = bool(msg.encoder_connected[0])
        self.encoder_agc = int(msg.agc[0])
        self.encoder_mag = int(msg.mag[0])
        self.encoder_flags = int(msg.mag_flags[0])
        # alarm, alarm_source, estop_physical and tilt_deg are not read: the bench
        # has no tilt sensor and no hardware E-stop.

    def _ctrl_cb(self, msg: ControllerState):
        """Store the controller state and mark the controller seen."""
        self.ctrl_connected = True
        self.ctrl_last_seen = time.monotonic()
        self.ctrl_estop_active = msg.estop_active
        self.ctrl_paused = msg.paused
        self.ctrl_mode = msg.mode
        self.ctrl_target_rad = msg.current_target_rad
        self.ctrl_saved_target_rad = msg.saved_target_rad

    def _vel_cb(self, msg: Float32):
        """Store the last velocity intent [RPM] for display."""
        self.last_vel_rpm = float(msg.data)

    def _link_cb(self, msg: Float32):
        """Store the last link round trip [ms]; -1.0 means down."""
        self.last_link_ms = float(msg.data)

    def _event_cb(self, msg: String):
        """Queue an operator line so the window writes it from the Qt thread."""
        self.event_queue.append(str(msg.data))

    def _profile_cb(self, msg: RouterProfile):
        """Store the router's dead zone and speed zones for the stick indicator."""
        self.profile_name = msg.name
        self.profile_description = msg.description
        self.profile_deadzone = float(msg.deadzone)
        self.profile_zones = list(zip(
            [float(t) for t in msg.zone_thresholds],
            [float(r) for r in msg.zone_rpms],
        ))

    # ---- Requests: what the window's controls call ----

    def call_safety(self, action: int, on_done=None):
        """Call ui/intent/safety with a SafetyAction code; on_done(accepted, reason) if given."""
        if not self.cli_safety.service_is_ready():
            if on_done:
                on_done(False, 'service_not_ready')
            return
        req = SafetyAction.Request(action=int(action))
        future = self.cli_safety.call_async(req)
        if on_done:
            future.add_done_callback(lambda f: self._wrap(f, on_done))

    def call_pos_incr(self, delta_rad: float, on_done=None):
        """Call ui/intent/pos_incr with an increment [rad]; on_done(accepted, reason) if set."""
        if not self.cli_pos_incr.service_is_ready():
            if on_done:
                on_done(False, 'service_not_ready')
            return
        req = PositionIncrement.Request(delta_rad=float(delta_rad))
        future = self.cli_pos_incr.call_async(req)
        if on_done:
            future.add_done_callback(lambda f: self._wrap(f, on_done))

    def send_move_goal(self, target_rad: float,
                       on_accepted=None, on_done=None, on_feedback=None):
        """Send a MoveToPosition goal [rad]; the callbacks get acceptance, feedback and result."""
        if not self.cli_move.server_is_ready():
            if on_done:
                on_done(False, 'action_server_not_ready')
            return
        goal = MoveToPosition.Goal(target_rad=float(target_rad))
        send_future = self.cli_move.send_goal_async(
            goal,
            feedback_callback=lambda fb: self._on_move_feedback(fb, on_feedback),
        )
        send_future.add_done_callback(
            lambda f: self._on_move_response(f, on_accepted, on_done))

    def _on_move_response(self, send_future, on_accepted, on_done):
        """Handle the answer to a goal: report a rejection, or wait for the result."""
        try:
            gh = send_future.result()
        except Exception as e:
            if on_done:
                on_done(False, f'send_exc:{e}')
            return
        if not gh.accepted:
            if on_done:
                on_done(False, 'rejected')
            return
        self._move_goal_handle = gh
        if on_accepted:
            on_accepted()
        rf = gh.get_result_async()
        rf.add_done_callback(lambda f: self._on_move_result(f, on_done))

    def _on_move_result(self, result_future, on_done):
        """Handle the end of a goal: clear the progress and report success and reason."""
        try:
            r = result_future.result().result
        except Exception as e:
            if on_done:
                on_done(False, f'result_exc:{e}')
            return
        self._move_goal_handle = None
        self.last_move_progress = 0.0
        if on_done:
            on_done(bool(r.success), str(r.reason))

    def _on_move_feedback(self, fb_msg, on_feedback):
        """Store the goal's progress (the window draws it) and forward the feedback."""
        fb = fb_msg.feedback
        self.last_move_progress = float(fb.progress_pct)
        if on_feedback:
            on_feedback(fb)

    @staticmethod
    def _wrap(future, on_done):
        """Turn a finished service future into on_done(accepted, reason)."""
        try:
            resp = future.result()
            on_done(bool(resp.accepted), str(resp.reason))
        except Exception as e:
            on_done(False, f'exception:{e}')
