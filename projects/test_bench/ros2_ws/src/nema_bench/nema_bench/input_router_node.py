#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The input router: decodes the physical gamepad and sends the same intents as the panel.

WHY IT EXISTS
  The gamepad is hardware and its indices differ from one model to another. This
  node is the only place that knows them: it turns /joy into semantic intents
  (velocity, ESTOP, PLAY, ZERO, HOME, fine steps, STATUS), so the
  motion_controller does not care whether an order came from a gamepad or from
  the panel. The gamepad is described by a profile (gamepad_profiles.py), chosen
  once at start-up.

WHAT IT READS
  joy (Joy): the gamepad axes and buttons.
  controller_state (ControllerState): ESTOP and PAUSED, to know which intents
  are allowed.

WHAT IT PUBLISHES
  ui/intent/velocity (Float32, signed RPM): the stick, on every tick while it is
  out of the dead zone, and one 0 when it returns. Also one 0 when the gamepad
  is lost, unless the controller is in ESTOP.
  input_router/active_profile (RouterProfile, latched): the profile in use, so
  the panel can draw its dead zone and speed zones even if it starts later.

WHAT IT SERVES
  input_router/get_profile (GetRouterProfile): the same profile on demand, for
  scripts and debugging. Nothing in the package calls it.

WHAT IT CALLS
  ui/intent/safety (SafetyAction): ESTOP_TOGGLE (B), PLAY_TOGGLE (Start), ZERO (Y).
  ui/intent/pos_incr (PositionIncrement): the D-pad, one step of the profile's
  fine_step_deg per press, repeated while held.
  ui/intent/refresh_status (Trigger): the A button asks the watchdog for STATUS.
  ui/intent/move_to_position (MoveToPosition action): the HOME button, target 0.
  The button names are those of the xbox_arthos profile.

ROS PARAMETERS
  gamepad_profile (string, default 'xbox_arthos'): the key of GAMEPAD_PROFILES.
  An unknown name logs an error and uses the default. It cannot change while the
  node runs; restart it with another value:
      ros2 run nema_bench input_router --ros-args -p gamepad_profile:=xbox_arthos

WHAT IT DOES NOT DO
  It has no state machine and applies no limits: the motion_controller accepts
  or rejects every intent. It does not talk to the firmware, does not read
  /joint_states and writes no operator events (the motion_controller does, so the
  gamepad and the panel look the same in the log). It only logs to the console.

WHERE THINGS ARE
  gamepad_profiles.py  GamepadProfile and the table of known gamepads, no ROS.
                       To use another gamepad, add a profile there.
"""

import math
import time

from nema_bench_interfaces.action import MoveToPosition
from nema_bench_interfaces.msg import ControllerState, RouterProfile
from nema_bench_interfaces.srv import (
    GetRouterProfile as GetRouterProfileSrv, PositionIncrement, SafetyAction,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from .gamepad_profiles import GAMEPAD_PROFILES

# Rate of the main loop [Hz]. It sets how fast a stick change becomes a velocity
# intent and how finely the D-pad hold and repeat times are resolved.
TICK_HZ = 100.0

# Per-button software debounce [s]: a button does not fire again inside this
# window. It absorbs hardware bounce and duplicated Bluetooth events; 250 ms is
# short for a human and longer than any typical bounce (below 50 ms).
BTN_DEBOUNCE_S = 0.25


class InputRouter(Node):
    """Turns /joy into intents according to the active GamepadProfile."""

    # ---- Wiring: parameter, caches, subscriptions, publishers, clients, service, timer ----
    def __init__(self):
        super().__init__('input_router')

        # ---- Profile selection (ROS parameter) ----
        # A change at run time is not supported: restart the node with another
        # -p gamepad_profile:=...
        profile_name = self.declare_parameter('gamepad_profile', 'xbox_arthos').value
        if profile_name not in GAMEPAD_PROFILES:
            self.get_logger().error(
                f'Profile "{profile_name}" does not exist. '
                f'Available: {list(GAMEPAD_PROFILES.keys())}. '
                f'Using xbox_arthos by default.')
            profile_name = 'xbox_arthos'
        self.p = GAMEPAD_PROFILES[profile_name]

        # ---- Gamepad state (/joy cache) ----
        self.joy_x = 0.0
        self.dpad_x = 0.0
        self.home_btn = 0
        self.b_btn = 0
        self.y_btn = 0
        self.a_btn = 0
        self.play_btn = 0
        self.joy_connected = False
        self.joy_last_seen = 0.0  # monotonic time of the last /joy [s]

        # ---- Controller state (cache) ----
        self.ctrl_estop_active = False
        self.ctrl_paused = False
        self.ctrl_connected = False

        # ---- Router internal state ----
        # The stick must be centred once before it sends speed (armed), and
        # _was_joy_active remembers whether the last tick sent a speed, so the
        # return to the dead zone sends one 0.
        self._joy_armed = False
        self._was_joy_active = False

        # Button values of the previous tick, for rising-edge detection.
        self._prev_b_btn = 0
        self._prev_home_btn = 0
        self._prev_play_btn = 0
        self._prev_y_btn = 0
        self._prev_a_btn = 0

        # D-pad auto-repeat: prev = direction of the last tick, press_t / last_t =
        # monotonic time of the press and of the last step [s].
        self._fine_dpad = {'prev': 0.0, 'press_t': 0.0, 'last_t': 0.0}

        # Per-button cooldown: monotonic time of the last fire [s], for the debounce.
        self._btn_last_fire = {'b': 0.0, 'home': 0.0, 'play': 0.0, 'y': 0.0, 'a': 0.0}

        # ---- Subscriptions ----
        self.create_subscription(Joy, 'joy', self._joy_cb, 10)
        self.create_subscription(ControllerState, 'controller_state',
                                 self._ctrl_cb, 10)

        # ---- Publishers and clients ----
        self.vel_intent_pub = self.create_publisher(Float32, 'ui/intent/velocity', 10)

        # Latched publication of the active profile: the panel learns which zones
        # and dead zone to draw even if it starts after the router.
        # TRANSIENT_LOCAL + RELIABLE delivers the last sample to a new subscriber.
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.profile_pub = self.create_publisher(RouterProfile,
                                                 'input_router/active_profile',
                                                 qos_latched)
        self.cli_safety = self.create_client(SafetyAction, 'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh = self.create_client(Trigger, 'ui/intent/refresh_status')
        self.cli_move = ActionClient(self, MoveToPosition, 'ui/intent/move_to_position')

        # ---- Service: the active profile on demand ----
        # For debugging and scripts; the latched topic input_router/active_profile
        # is the primary path.
        self.create_service(GetRouterProfileSrv,
                            'input_router/get_profile',
                            self._srv_get_profile)

        # ---- Main loop ----
        self.create_timer(1.0 / TICK_HZ, self._tick)

        self._publish_active_profile()
        self.get_logger().info(
            f'input_router ready — profile "{self.p.name}" ({self.p.description})')

    # ---- Gamepad and controller callbacks ----

    def _joy_cb(self, msg: Joy):
        """Cache the profile's axes and buttons from /joy; a missing index reads as 0."""
        p = self.p
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()

        sx = -1.0 if p.axis_vel_x_invert else 1.0
        sd = -1.0 if p.axis_fine_x_invert else 1.0
        if len(msg.axes) > p.axis_vel_x:
            self.joy_x = sx * msg.axes[p.axis_vel_x]
        if len(msg.axes) > p.axis_fine_x:
            self.dpad_x = sd * msg.axes[p.axis_fine_x]

        self.home_btn = msg.buttons[p.btn_home] if len(msg.buttons) > p.btn_home else 0
        self.b_btn = msg.buttons[p.btn_estop] if len(msg.buttons) > p.btn_estop else 0
        self.y_btn = msg.buttons[p.btn_zero] if len(msg.buttons) > p.btn_zero else 0
        self.a_btn = msg.buttons[p.btn_status] if len(msg.buttons) > p.btn_status else 0
        self.play_btn = msg.buttons[p.btn_play] if len(msg.buttons) > p.btn_play else 0

    def _ctrl_cb(self, msg: ControllerState):
        """Cache ESTOP and PAUSED from /controller_state."""
        self.ctrl_connected = True
        self.ctrl_estop_active = msg.estop_active
        self.ctrl_paused = msg.paused

    # ---- Decoding (uses the profile) ----

    def _joy_to_vel(self, joy_x: float) -> float:
        """Map a stick deflection to a signed speed [RPM] through the profile's zones."""
        abs_x = abs(joy_x)
        sign = 1.0 if joy_x > 0 else -1.0
        for thresh, vel in self.p.velocity_zones:
            if abs_x < thresh:
                return sign * vel
        return sign * self.p.velocity_zones[-1][1]

    # ---- Intent emitters ----

    def _publish_velocity(self, rpm: float):
        """Publish a signed speed [RPM] on ui/intent/velocity."""
        self.vel_intent_pub.publish(Float32(data=float(rpm)))

    def _call_safety(self, action_code: int):
        """Call ui/intent/safety with a SafetyAction code; the answer is only logged."""
        if not self.cli_safety.service_is_ready():
            return
        req = SafetyAction.Request(action=int(action_code))
        future = self.cli_safety.call_async(req)
        future.add_done_callback(lambda f: self._log_safety_response(f, action_code))

    def _call_refresh_status(self):
        """Ask the watchdog for the STATUS line; its answer goes to the operator log."""
        if not self.cli_refresh.service_is_ready():
            return
        self.cli_refresh.call_async(Trigger.Request())

    def _log_safety_response(self, future, action_code):
        """Log the controller's answer to a safety call on the console."""
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'REJECTED'
            self.get_logger().info(
                f'  -> safety action={action_code} {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'safety action={action_code} exception: {e}')

    def _send_increment(self, sign: float):
        """Call ui/intent/pos_incr with one fine step of the profile, +1 CW or -1 CCW."""
        if not self.cli_pos_incr.service_is_ready():
            return
        req = PositionIncrement.Request(
            delta_rad=sign * math.radians(self.p.fine_step_deg))
        future = self.cli_pos_incr.call_async(req)
        future.add_done_callback(lambda f: self._log_incr_response(f, sign))

    def _log_incr_response(self, future, sign):
        """Log the controller's answer to a fine step on the console."""
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'REJECTED'
            self.get_logger().info(
                f'  -> pos_incr (sign={sign:+.0f}) {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'pos_incr exception: {e}')

    def _send_home(self):
        """Send a MoveToPosition goal with target 0 (HOME button)."""
        if not self.cli_move.server_is_ready():
            self.get_logger().warn('action server unavailable — HOME ignored')
            return
        goal = MoveToPosition.Goal(target_rad=0.0)
        send_future = self.cli_move.send_goal_async(goal)
        send_future.add_done_callback(self._on_home_response)

    def _on_home_response(self, send_future):
        """Log a HOME goal that failed to send or that the controller rejected."""
        try:
            gh = send_future.result()
        except Exception as e:
            self.get_logger().error(f'HOME send_goal exception: {e}')
            return
        if not gh.accepted:
            self.get_logger().warn('HOME goal rejected by the controller')

    # ---- Debounce and arming ----

    def _btn_can_fire(self, key: str, now: float) -> bool:
        """Return True, and record the time, if BTN_DEBOUNCE_S has passed since the last fire."""
        if now - self._btn_last_fire[key] < BTN_DEBOUNCE_S:
            return False
        self._btn_last_fire[key] = now
        return True

    def _disarm_joystick(self):
        """Require the stick to be centred again before it sends speed; reset the D-pad timers."""
        self._joy_armed = False
        self._was_joy_active = False
        self._fine_dpad['press_t'] = 0.0
        self._fine_dpad['last_t'] = 0.0

    # ---- Main loop (TICK_HZ) ----

    def _tick(self):
        """Run one cycle: gamepad timeout, arming, buttons, then stick and D-pad."""
        p = self.p
        now = time.monotonic()

        # Gamepad timeout
        if self.joy_connected and (now - self.joy_last_seen > p.joy_timeout_s):
            self.joy_connected = False
            self.joy_x = self.dpad_x = 0.0
            self._joy_armed = False
            if not self.ctrl_estop_active:
                self._publish_velocity(0.0)
            self.get_logger().info('Gamepad disconnected — vel=0 sent')

        # Arm the joystick (it must be centred before operating)
        if self.joy_connected and not self._joy_armed and not self.ctrl_estop_active:
            if abs(self.joy_x) <= p.deadzone:
                self._joy_armed = True
                self.get_logger().info('Joystick armed')

        # ---- ESTOP button: highest priority ----
        # The operator-visible events are published by the motion_controller when
        # it runs the action, so the panel and the gamepad look the same in the
        # log. Here only the console logs.
        if self.b_btn and not self._prev_b_btn and self._btn_can_fire('b', now):
            self.get_logger().info('Btn B -> ESTOP_TOGGLE')
            self._call_safety(SafetyAction.Request.ESTOP_TOGGLE)
        self._prev_b_btn = self.b_btn

        if not self.ctrl_estop_active:
            if self.home_btn and not self._prev_home_btn and self._btn_can_fire('home', now):
                self.get_logger().info('Btn HOME -> MoveToPosition(0)')
                self._send_home()
                self._disarm_joystick()
            if self.play_btn and not self._prev_play_btn and self._btn_can_fire('play', now):
                self.get_logger().info('Btn PLAY -> PLAY_TOGGLE')
                self._call_safety(SafetyAction.Request.PLAY_TOGGLE)
            if self.y_btn and not self._prev_y_btn and self._btn_can_fire('y', now):
                self.get_logger().info('Btn Y -> ZERO')
                self._call_safety(SafetyAction.Request.ZERO)
            if self.a_btn and not self._prev_a_btn and self._btn_can_fire('a', now):
                self.get_logger().info('Btn A -> refresh_status (watchdog)')
                self._call_refresh_status()
            self._prev_home_btn = self.home_btn
            self._prev_play_btn = self.play_btn
            self._prev_y_btn = self.y_btn
            self._prev_a_btn = self.a_btn

            # ---- Stick -> ui/intent/velocity ----
            joy_fresh = (now - self.joy_last_seen) < p.joy_stale_s
            joy_active = (self._joy_armed and joy_fresh
                          and abs(self.joy_x) > p.deadzone)
            if joy_active:
                self._publish_velocity(self._joy_to_vel(self.joy_x))
            elif self._was_joy_active:
                self._publish_velocity(0.0)
            self._was_joy_active = joy_active

            # ---- D-pad -> ui/intent/pos_incr (only with the stick released) ----
            if not joy_active and not self.ctrl_paused:
                self._tick_fine_dpad(now)
        else:
            # In ESTOP only the ESTOP button acts. The other buttons only update
            # their previous values, so one held through the release does not
            # count as a new press.
            self._prev_home_btn = self.home_btn
            self._prev_play_btn = self.play_btn
            self._prev_y_btn = self.y_btn
            self._prev_a_btn = self.a_btn
            self._was_joy_active = False

    def _tick_fine_dpad(self, now: float):
        """Send one fine step on the D-pad press, then repeat while it is held."""
        p = self.p
        f = self._fine_dpad
        d = self.dpad_x
        if d != 0.0 and f['prev'] == 0.0:
            self._send_increment(math.copysign(1.0, d))
            f['press_t'] = now
            f['last_t'] = now
        elif d != 0.0:
            if now - f['press_t'] > p.fine_hold_s and now - f['last_t'] > p.fine_repeat_s:
                self._send_increment(math.copysign(1.0, d))
                f['last_t'] = now
        f['prev'] = d

    # ---- Active profile: latched topic and service ----

    def _build_profile_msg(self) -> RouterProfile:
        """Build a RouterProfile message from the active profile."""
        msg = RouterProfile()
        msg.name = self.p.name
        msg.description = self.p.description
        msg.deadzone = float(self.p.deadzone)
        msg.zone_thresholds = [float(t) for t, _ in self.p.velocity_zones]
        msg.zone_rpms = [float(r) for _, r in self.p.velocity_zones]
        return msg

    def _publish_active_profile(self):
        """Publish the active profile on the latched topic; called once, at the end of __init__."""
        self.profile_pub.publish(self._build_profile_msg())

    def _srv_get_profile(self, request, response):
        """Answer input_router/get_profile with the active profile."""
        response.profile = self._build_profile_msg()
        return response


def main(args=None):
    """Create the node and spin it until interrupted."""
    rclpy.init(args=args)
    node = InputRouter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
