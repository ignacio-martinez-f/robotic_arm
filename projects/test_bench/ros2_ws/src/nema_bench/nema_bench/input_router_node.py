#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
input_router_node.py — Hardware -> semantics adapter for the bench.

Decodes the physical gamepad (/joy) and translates it into semantic intents.
Supports multiple gamepad profiles — the active profile is chosen at startup
via a ROS parameter:

    ros2 run nema_bench input_router \\
         --ros-args -p gamepad_profile:=xbox_arthos

To use a different gamepad, add a new GamepadProfile to GAMEPAD_PROFILES below
and select it with the parameter.

ARCHITECTURE:
  Subs:
    /joy              (sensor_msgs/Joy)              physical input
    /controller_state (ControllerState)              state feedback
  Pubs:
    /ui/intent/velocity (Float32, signed RPM)        X-axis stream
  Service clients:
    /ui/intent/safety         (SafetyAction)         ESTOP/PLAY/ZERO
    /ui/intent/pos_incr       (PositionIncrement)    horizontal D-pad +/-15 deg
    /ui/intent/refresh_status (Trigger)              Btn A -> ask the watchdog for STATUS
  Action clients:
    /ui/intent/move_to_position (MoveToPosition)     HOME button -> target=0
"""

import math
import time
from dataclasses import dataclass
from typing import Tuple, Dict

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from nema_bench_interfaces.msg import ControllerState, RouterProfile
from nema_bench_interfaces.srv import GetRouterProfile as GetRouterProfileSrv
from nema_bench_interfaces.srv import (
    SafetyAction, PositionIncrement,
)
from nema_bench_interfaces.action import MoveToPosition

TICK_HZ = 100.0

# Per-button software debounce — blocks repeated firing within a short window.
# Fixes double triggers from hardware bounce or duplicated BT events.
# 250 ms is enough for humans and blocks any typical bounce (<50 ms).
BTN_DEBOUNCE_S = 0.25


# ═════════════════════════════════════════════════════════════════════════════
# GAMEPAD PROFILE
# ═════════════════════════════════════════════════════════════════════════════

@dataclass(frozen=True)
class GamepadProfile:
    """Mapping and tuning for a specific gamepad.

    To add a new gamepad:
      1. Launch joy_node and check the indices with `ros2 topic echo /joy`.
      2. Copy the xbox_arthos block in GAMEPAD_PROFILES, rename and adjust.
      3. Launch the router with `-p gamepad_profile:=your_profile`.
    """
    name: str
    description: str

    # ── Axis mapping ─────────────────────────────────────────────────────────
    axis_vel_x: int            # main axis: stick that drives velocity
    axis_vel_x_invert: bool    # True if "physical right" = negative axes[i]
    axis_fine_x: int           # secondary axis: D-pad or trigger for increments
    axis_fine_x_invert: bool

    # ── Button mapping ───────────────────────────────────────────────────────
    btn_estop:  int            # toggle ESTOP (highest priority, never blocked)
    btn_home:   int            # action MoveToPosition(target=0)
    btn_play:   int            # toggle PLAY/PAUSE
    btn_zero:   int            # service ZERO (re-zero the encoder)
    btn_status: int            # service REQ_STATUS

    # ── Velocity tuning ──────────────────────────────────────────────────────
    deadzone: float            # |joy_x| <= this → no velocity published
    velocity_zones: Tuple[Tuple[float, float], ...]
                              # ((threshold_abs, rpm), ...) ascending order

    # ── Fine-control tuning (D-pad) ──────────────────────────────────────────
    fine_step_deg: float       # degrees per D-pad press
    fine_hold_s:   float       # hold time before auto-repeat
    fine_repeat_s: float       # interval between auto-repeats

    # ── Connection ───────────────────────────────────────────────────────────
    joy_timeout_s: float       # no /joy for longer than this → "gamepad disconnected"
    joy_stale_s:   float       # frame older than this → stick treated as centered


GAMEPAD_PROFILES: Dict[str, GamepadProfile] = {
    # ─────────────────────────────────────────────────────────────────────────
    # Xbox/8BitDo bluetooth gamepad — the one currently used on Arthos-VI/IX.
    # Validated against the project's physical gamepad.
    # ─────────────────────────────────────────────────────────────────────────
    'xbox_arthos': GamepadProfile(
        name='xbox_arthos',
        description='Project Xbox/8BitDo BT gamepad (validated mapping)',
        axis_vel_x=0,
        axis_vel_x_invert=True,    # stick right → axes[0] negative
        axis_fine_x=6,
        axis_fine_x_invert=True,
        btn_estop=1,    # B
        btn_home=15,    # HOME (Guide)
        btn_play=11,    # Start
        btn_zero=4,     # Y
        btn_status=0,   # A
        deadzone=0.30,
        velocity_zones=(
            (0.42, 10),   # Z1 — min
            (0.53, 20),   # Z2
            (0.65, 35),   # Z3
            (0.77, 45),   # Z4
            (0.88, 53),   # Z5
            (1.01, 60),   # Z6 — max
        ),
        fine_step_deg=15.0,
        fine_hold_s=0.40,
        fine_repeat_s=0.30,
        joy_timeout_s=1.0,
        joy_stale_s=0.15,
    ),

    # ─────────────────────────────────────────────────────────────────────────
    # Template — uncomment and adjust when connecting a new gamepad.
    # The indices are typical examples for a Logitech F710 in XInput mode; NOT
    # validated yet on Arthos. Capture with `ros2 topic echo /joy` before trusting.
    # ─────────────────────────────────────────────────────────────────────────
    # 'logitech_f710_xinput': GamepadProfile(
    #     name='logitech_f710_xinput',
    #     description='Logitech F710 (XInput, switch on X) — INDICES TO VALIDATE',
    #     axis_vel_x=0, axis_vel_x_invert=False,
    #     axis_fine_x=4, axis_fine_x_invert=False,
    #     btn_estop=1, btn_home=8, btn_play=9, btn_zero=3, btn_status=0,
    #     deadzone=0.20,
    #     velocity_zones=(
    #         (0.30, 10), (0.45, 20), (0.60, 35),
    #         (0.75, 45), (0.88, 53), (1.01, 60),
    #     ),
    #     fine_step_deg=15.0, fine_hold_s=0.40, fine_repeat_s=0.30,
    #     joy_timeout_s=1.0, joy_stale_s=0.15,
    # ),
}


# ═════════════════════════════════════════════════════════════════════════════
# Node
# ═════════════════════════════════════════════════════════════════════════════

class InputRouter(Node):

    def __init__(self):
        super().__init__('input_router')

        # ── Profile selection via ROS parameter ──────────────────────────────
        # Runtime change unsupported — restart the node with another -p gamepad_profile:=...
        profile_name = self.declare_parameter('gamepad_profile', 'xbox_arthos').value
        if profile_name not in GAMEPAD_PROFILES:
            self.get_logger().error(
                f'Profile "{profile_name}" does not exist. '
                f'Available: {list(GAMEPAD_PROFILES.keys())}. '
                f'Using xbox_arthos by default.')
            profile_name = 'xbox_arthos'
        self.p = GAMEPAD_PROFILES[profile_name]

        # ── Gamepad state (/joy cache) ───────────────────────────────────────
        self.joy_x         = 0.0
        self.dpad_x        = 0.0
        self.home_btn      = 0
        self.b_btn         = 0
        self.y_btn         = 0
        self.a_btn         = 0
        self.play_btn      = 0
        self.joy_connected = False
        self.joy_last_seen = 0.0

        # ── Controller state (cache) ─────────────────────────────────────────
        self.ctrl_estop_active = False
        self.ctrl_paused       = False
        self.ctrl_connected    = False

        # ── Router internal state ────────────────────────────────────────────
        self._joy_armed      = False
        self._was_joy_active = False

        self._prev_b_btn    = 0
        self._prev_home_btn = 0
        self._prev_play_btn = 0
        self._prev_y_btn    = 0
        self._prev_a_btn    = 0

        self._fine_dpad = {'prev': 0.0, 'press_t': 0.0, 'last_t': 0.0}

        # Per-button cooldown — last fire timestamp, for debounce
        self._btn_last_fire = {'b': 0.0, 'home': 0.0, 'play': 0.0, 'y': 0.0, 'a': 0.0}

        # ── Subs ─────────────────────────────────────────────────────────────
        self.create_subscription(Joy, 'joy', self._joy_cb, 10)
        self.create_subscription(ControllerState, 'controller_state',
                                 self._ctrl_cb, 10)

        # ── Pub / clients ────────────────────────────────────────────────────
        self.vel_intent_pub = self.create_publisher(Float32,
                                                     'ui/intent/velocity', 10)


        # Latched publication of the active profile — lets the GUI know which
        # zones / deadzone to use for its indicators even if it starts after the
        # router. TRANSIENT_LOCAL + RELIABLE = the last sample is delivered to
        # new subscribers.
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.profile_pub = self.create_publisher(RouterProfile,
                                                 'input_router/active_profile',
                                                 qos_latched)
        self.cli_safety   = self.create_client(SafetyAction,      'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh  = self.create_client(Trigger,           'ui/intent/refresh_status')
        self.cli_move     = ActionClient(self, MoveToPosition,    'ui/intent/move_to_position')

        # ── Complementary service: pull-on-demand of the active profile ──────
        # Mainly for debugging and scripts; the latched topic
        # /input_router/active_profile remains the primary path.
        self.create_service(GetRouterProfileSrv,
                            'input_router/get_profile',
                            self._srv_get_profile)

        # ── 100 Hz loop ──────────────────────────────────────────────────────
        self.create_timer(1.0 / TICK_HZ, self._tick)

        self._publish_active_profile()
        self.get_logger().info(
            f'input_router ready — profile "{self.p.name}" ({self.p.description})')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _joy_cb(self, msg: Joy):
        p = self.p
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()

        sx = -1.0 if p.axis_vel_x_invert  else 1.0
        sd = -1.0 if p.axis_fine_x_invert else 1.0
        if len(msg.axes) > p.axis_vel_x:
            self.joy_x  = sx * msg.axes[p.axis_vel_x]
        if len(msg.axes) > p.axis_fine_x:
            self.dpad_x = sd * msg.axes[p.axis_fine_x]

        self.home_btn = msg.buttons[p.btn_home]   if len(msg.buttons) > p.btn_home   else 0
        self.b_btn    = msg.buttons[p.btn_estop]  if len(msg.buttons) > p.btn_estop  else 0
        self.y_btn    = msg.buttons[p.btn_zero]   if len(msg.buttons) > p.btn_zero   else 0
        self.a_btn    = msg.buttons[p.btn_status] if len(msg.buttons) > p.btn_status else 0
        self.play_btn = msg.buttons[p.btn_play]   if len(msg.buttons) > p.btn_play   else 0

    def _ctrl_cb(self, msg: ControllerState):
        self.ctrl_connected    = True
        self.ctrl_estop_active = msg.estop_active
        self.ctrl_paused       = msg.paused

    # ── Decoding helpers (use the profile) ───────────────────────────────────

    def _joy_to_vel(self, joy_x: float) -> float:
        abs_x = abs(joy_x)
        sign  = 1.0 if joy_x > 0 else -1.0
        for thresh, vel in self.p.velocity_zones:
            if abs_x < thresh:
                return sign * vel
        return sign * self.p.velocity_zones[-1][1]

    # ── Intent emitters ────────────────────────────────────────────────────────

    def _publish_velocity(self, rpm: float):
        self.vel_intent_pub.publish(Float32(data=float(rpm)))

    def _call_safety(self, action_code: int):
        if not self.cli_safety.service_is_ready():
            return
        req = SafetyAction.Request(action=int(action_code))
        future = self.cli_safety.call_async(req)
        future.add_done_callback(lambda f: self._log_safety_response(f, action_code))

    def _call_refresh_status(self):
        if not self.cli_refresh.service_is_ready():
            return
        self.cli_refresh.call_async(Trigger.Request())

    def _log_safety_response(self, future, action_code):
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'REJECTED'
            self.get_logger().info(
                f'  -> safety action={action_code} {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'safety action={action_code} exception: {e}')

    def _send_increment(self, sign: float):
        if not self.cli_pos_incr.service_is_ready():
            return
        req = PositionIncrement.Request(
            delta_rad=sign * math.radians(self.p.fine_step_deg))
        future = self.cli_pos_incr.call_async(req)
        future.add_done_callback(lambda f: self._log_incr_response(f, sign))

    def _log_incr_response(self, future, sign):
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'REJECTED'
            self.get_logger().info(
                f'  -> pos_incr (sign={sign:+.0f}) {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'pos_incr exception: {e}')

    def _send_home(self):
        if not self.cli_move.server_is_ready():
            self.get_logger().warn('action server unavailable — HOME ignored')
            return
        goal = MoveToPosition.Goal(target_rad=0.0)
        send_future = self.cli_move.send_goal_async(goal)
        send_future.add_done_callback(self._on_home_response)

    def _on_home_response(self, send_future):
        try:
            gh = send_future.result()
        except Exception as e:
            self.get_logger().error(f'HOME send_goal exception: {e}')
            return
        if not gh.accepted:
            self.get_logger().warn('HOME goal rejected by the controller')

    def _btn_can_fire(self, key: str, now: float) -> bool:
        """True if >= BTN_DEBOUNCE_S has passed since this button last fired."""
        if now - self._btn_last_fire[key] < BTN_DEBOUNCE_S:
            return False
        self._btn_last_fire[key] = now
        return True

    def _disarm_joystick(self):
        self._joy_armed      = False
        self._was_joy_active = False
        self._fine_dpad['press_t'] = 0.0
        self._fine_dpad['last_t']  = 0.0

    # ── Main 100 Hz tick ─────────────────────────────────────────────────────

    def _tick(self):
        p = self.p
        now = time.monotonic()

        # Joystick timeout
        if self.joy_connected and (now - self.joy_last_seen > p.joy_timeout_s):
            self.joy_connected = False
            self.joy_x = self.dpad_x = 0.0
            self._joy_armed = False
            if not self.ctrl_estop_active:
                self._publish_velocity(0.0)
            self.get_logger().info('Gamepad disconnected — vel=0 sent')

        # Arm the joystick (must be centered before operating)
        if self.joy_connected and not self._joy_armed and not self.ctrl_estop_active:
            if abs(self.joy_x) <= p.deadzone:
                self._joy_armed = True
                self.get_logger().info('Joystick armed')

        # ── ESTOP button — highest priority ──────────────────────────────────
        # The operator-visible events are published by the motion_controller
        # when it runs the corresponding action — so GUI and gamepad are
        # indistinguishable. Here we only log to console for debugging.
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
            self._prev_y_btn    = self.y_btn
            self._prev_a_btn    = self.a_btn

            # ── Joystick → /ui/intent/velocity ───────────────────────────────
            joy_fresh  = (now - self.joy_last_seen) < p.joy_stale_s
            joy_active = (self._joy_armed and joy_fresh
                          and abs(self.joy_x) > p.deadzone)
            if joy_active:
                self._publish_velocity(self._joy_to_vel(self.joy_x))
            elif self._was_joy_active:
                self._publish_velocity(0.0)
            self._was_joy_active = joy_active

            # ── D-Pad → /ui/intent/pos_incr (only if stick released) ─────────
            if not joy_active and not self.ctrl_paused:
                self._tick_fine_dpad(now)
        else:
            self._prev_home_btn = self.home_btn
            self._prev_play_btn = self.play_btn
            self._prev_y_btn    = self.y_btn
            self._prev_a_btn    = self.a_btn
            self._was_joy_active = False

    def _tick_fine_dpad(self, now: float):
        p = self.p
        f = self._fine_dpad
        d = self.dpad_x
        if d != 0.0 and f['prev'] == 0.0:
            self._send_increment(math.copysign(1.0, d))
            f['press_t'] = now
            f['last_t']  = now
        elif d != 0.0:
            if now - f['press_t'] > p.fine_hold_s and now - f['last_t'] > p.fine_repeat_s:
                self._send_increment(math.copysign(1.0, d))
                f['last_t'] = now
        f['prev'] = d


    def _build_profile_msg(self) -> RouterProfile:
        """Build a RouterProfile from the active profile."""
        msg = RouterProfile()
        msg.name             = self.p.name
        msg.description      = self.p.description
        msg.deadzone         = float(self.p.deadzone)
        msg.zone_thresholds  = [float(t) for t, _ in self.p.velocity_zones]
        msg.zone_rpms        = [float(r) for _, r in self.p.velocity_zones]
        return msg

    def _publish_active_profile(self):
        """Publish the active profile on the latched topic. Call at startup and after reload."""
        self.profile_pub.publish(self._build_profile_msg())

    def _srv_get_profile(self, request, response):
        response.profile = self._build_profile_msg()
        return response


def main(args=None):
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
