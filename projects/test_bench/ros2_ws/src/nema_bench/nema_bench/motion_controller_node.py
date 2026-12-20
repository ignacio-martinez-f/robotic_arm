#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
motion_controller_node.py — High-level brain of the NEMA digital twin.

The only node with authority over the ESP32 firmware. It holds the state
machine (ESTOP latch, PLAY pause, velocity/position mutex), validates intents
received from the GUI or future clients (input_router, scripts), and
translates them into simple commands for the firmware.

ARCHITECTURE:
  Subs (input):
    /joint_states        (sensor_msgs/JointState)  — current pos from firmware
    /control_status      (std_msgs/String, TL)     — encoder/AGC/MAG state
    /ui/intent/velocity  (std_msgs/Float32)        — signed RPM, ~50Hz stream

  Services (server):
    /ui/intent/safety    (SafetyAction)            — ESTOP/RELEASE/PLAY/ZERO/STATUS
    /ui/intent/pos_incr  (PositionIncrement)       — delta rad over current target

  Action server:
    /ui/intent/move_to_position (MoveToPosition)   — absolute move in rad
                                                     with feedback (% progress)
                                                     and cancel/preempt support.

  Pub (output to firmware):
    /cmd_vel_target      (std_msgs/Float32)        — RPM to firmware (stream)

  Firmware service clients:
    /esp32/set_position_target (Esp32SetPositionTarget)  — target rad, accepted/rejected
    /esp32/set_estop           (std_srvs/SetBool)         — engage/release latch
    /esp32/zero_encoder        (std_srvs/Trigger)         — re-zero the Pico encoder
    /esp32/refresh_status      (std_srvs/Empty)           — force re-pub of /control_status

  Pubs (output to GUI / operator log):
    /controller_state    (ControllerState)         — replicated state, ~20Hz
    /ui/event_log        (std_msgs/String)         — user-friendly events published
                                                     in each operational handler
                                                     (single source of
                                                     operator-visible messages)

  Pull-on-demand:
    /motion_controller/get_state (GetControllerState)  — atomic state snapshot
"""
import math
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Empty as EmptySrv, Trigger, SetBool

import json
from nema_bench_interfaces.msg import ControllerState, ConfigChange, ControlStatus
from nema_bench_interfaces.srv import (
    SafetyAction, PositionIncrement, GetControllerState,
    Esp32SetPositionTarget, GetConfig, SetConfig,
)
from nema_bench_interfaces.action import MoveToPosition

from nema_bench.i18n import tr

# Motor modes (what kind of command is being executed)
MODE_IDLE     = 'idle'
MODE_VELOCITY = 'velocity'
MODE_POSITION = 'position'

# System states (ESTOP/PAUSE state machine).
# 3 explicit states. ESTOP_RELEASE always goes to PAUSED — the operator decides
# whether to resume with PLAY (saved_target) or override with a new command.
ST_OPERATIONAL = 'operational'  # ready, no restrictions
ST_PAUSED      = 'paused'       # braked; saved_target ready. PLAY resumes; a new cmd overrides
ST_ESTOP       = 'estop'        # full lockout; rejects vel/pos/incr. ESTOP toggle releases to PAUSED

# Fallback defaults if the config_server does not respond at boot.
# Internally we work in rad. The config_server exposes the values in degrees
# (the *_deg fields in YAML) and this node converts on read.
# Schema: per-joint tunables live under joints.<J>; system_tuning holds the
# globals (feedback_period_s, state_pub_period_s).
DEFAULT_TUNABLES = {
    'goal_tolerance_rad':      0.02,    # ~1.15 deg
    'goal_timeout_s':          15.0,
    'encoder_alive_timeout_s': 2.0,
    'feedback_period_s':       0.1,
    'state_pub_period_s':      0.05,
}
# Movement-range limits for J1 (defaults if config_server does not respond).
# limit_neg_rad = negative side of the range from zero (always <= 0).
# limit_pos_rad = positive side (always >= 0). Asymmetric on purpose:
# the arm joints are not symmetric about zero (e.g. J2: -45 to +90).
DEFAULT_LIMIT_NEG_RAD = -math.pi
DEFAULT_LIMIT_POS_RAD =  math.pi


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        # Operator language for /ui/event_log messages (ui.language from
        # system_config; read below at config load, English fallback).
        self._lang = 'en'

        # Tunables and limits — defaults; overwritten at boot from config_server
        # via /system_config/get. Soft hot-reload: changes via
        # /system_config/changes update these variables, but a goal in flight
        # uses the snapshot it took when _execute_move started.
        self._tunables      = dict(DEFAULT_TUNABLES)
        self._limit_neg_rad = DEFAULT_LIMIT_NEG_RAD
        self._limit_pos_rad = DEFAULT_LIMIT_POS_RAD

        # System state (single source of truth — 3-state state machine)
        self._state              = ST_OPERATIONAL
        self._mode               = MODE_IDLE
        self._current_target_rad = 0.0
        self._saved_target_rad   = 0.0
        self._motor_pos_rad      = 0.0

        # Link health — comes from the watchdog via /esp32/link_ping_ms.
        # last_link_ms: None=no measurement, -1.0=DOWN, >0=round-trip ms.
        # last_link_ms_t: monotonic of the last message (to detect staleness
        # if the watchdog is down, not if the firmware is down).
        self._last_link_ms   = None
        self._last_link_ms_t = 0.0

        # MINIMAL cache of /control_status — only what the calibration sync to
        # the config_server needs. The rest (agc/mag/flags/enc) and the
        # composition + emission of STATUS to the operator live in the watchdog.
        # Mirrored Pico calibration. None = no value received yet. When it
        # changes, it is synced to calibration.J1 in the config_server.
        self._enc_zero      = None
        self._enc_zsrc      = None

        # Cache of the last event published to /ui/event_log, to suppress
        # identical repetitions (avoids spamming N identical STATUS lines while
        # the XRCE connection is warming up at startup)
        self._last_event_text = None

        # Action goal coordination
        self._goal_lock           = threading.Lock()
        self._current_goal_handle = None  # type: ServerGoalHandle | None

        # Callback groups: services and subs in MUTUALLY_EXCLUSIVE to avoid a
        # MultiThreadedExecutor race that invoked the handler twice for a single
        # request. The action server keeps its own Reentrant group below.
        self._cg_main = MutuallyExclusiveCallbackGroup()

        # Firmware subs
        self.create_subscription(JointState, 'joint_states',
                                 self._on_joint_state, 10,
                                 callback_group=self._cg_main)
        qos_tl = QoSProfile(depth=1,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ControlStatus, 'control_status',
                                 self._on_status, qos_tl,
                                 callback_group=self._cg_main)
        # Link health from the watchdog — single source for _motor_is_connected.
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._on_link_ping_ms, 10,
                                 callback_group=self._cg_main)

        # Velocity intent sub (topic, high frequency)
        self.create_subscription(Float32, 'ui/intent/velocity',
                                 self._on_velocity_intent, 10,
                                 callback_group=self._cg_main)

        # Firmware pub: only /cmd_vel_target stays a topic (continuous stream).
        self.pub_vel = self.create_publisher(Float32, 'cmd_vel_target', 10)

        # Firmware service clients: position target, estop, zero encoder.
        self.cli_esp32_set_pos = self.create_client(Esp32SetPositionTarget,
                                                    'esp32/set_position_target')
        self.cli_esp32_estop   = self.create_client(SetBool, 'esp32/set_estop')
        self.cli_esp32_zero    = self.create_client(Trigger, 'esp32/zero_encoder')
        # The /esp32/refresh_status service is driven by the watchdog (the
        # /ui/intent/refresh_status pipeline), not from here.

        # State pub for the GUI
        self.pub_state = self.create_publisher(ControllerState,
                                               'controller_state', 10)

        # Pub user-friendly events so the GUI shows them in its log widget
        self.pub_event_log = self.create_publisher(String, 'ui/event_log', 10)

        # Services — all in MutuallyExclusiveCallbackGroup to serialize them.
        self.create_service(SafetyAction,
                            'ui/intent/safety',  self._srv_safety,
                            callback_group=self._cg_main)
        self.create_service(PositionIncrement,
                            'ui/intent/pos_incr', self._srv_pos_incr,
                            callback_group=self._cg_main)
        self.create_service(GetControllerState,
                            'motion_controller/get_state',
                            self._srv_get_state,
                            callback_group=self._cg_main)

        # Action server (reentrant callback group so feedback/timer do not block
        # while execute_callback is in its loop)
        cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            MoveToPosition,
            'ui/intent/move_to_position',
            execute_callback=self._execute_move,
            callback_group=cb_group,
            goal_callback=self._goal_callback,
            handle_accepted_callback=self._handle_accepted,
            cancel_callback=self._cancel_callback,
        )

        # config_server client — short blocking wait at boot, falls back to
        # defaults if it does not respond (system_config may not have started).
        self._cfg_client = self.create_client(
            GetConfig, '/system_config/get', callback_group=self._cg_main)
        # Write client — used to mirror the Pico's raw_zero into the config.
        self._cfg_set_client = self.create_client(
            SetConfig, '/system_config/set', callback_group=self._cg_main)
        self._load_initial_config()

        # Subscription to config_server changes — soft hot-reload of tunables.
        # Changes are reflected in self._tunables / self._limit_neg_rad /
        # self._limit_pos_rad immediately, but a MoveToPosition goal in flight
        # already took a snapshot at start and is unaffected.
        qos_changes = QoSProfile(depth=10,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ConfigChange,
                                 '/system_config/changes',
                                 self._on_config_change, qos_changes,
                                 callback_group=self._cg_main)

        # State publication — period comes from config_server (default 0.05s = 20Hz)
        self.create_timer(self._tunables['state_pub_period_s'],
                          self._publish_state, callback_group=self._cg_main)

        self.get_logger().info(
            f'motion_controller ready — initial state: {self._state}')

    # ── Config server: initial read + soft hot-reload ─────────────────────────

    def _load_initial_config(self):
        """Read from the config_server at boot. If unavailable, use defaults
        silently (with a warning). The system works even if config_server has
        not started: it just does not benefit from the persisted tunables.

        Expected schema:
          - joints.J1.{limit_neg_deg, limit_pos_deg, goal_tolerance_deg,
                       goal_timeout_s, encoder_alive_timeout_s, ...}
          - system_tuning.{feedback_period_s, state_pub_period_s}
        Converts degrees -> rad at the client boundary."""
        # 5 s to tolerate DDS discovery when both nodes start in parallel from
        # the launch file (needs more than the natural latency of
        # _load_or_init_config + create_service in system_config)
        if not self._cfg_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warning(
                'config_server did not respond in 5s — using defaults')
            return

        # System globals
        st = self._fetch_value('system_tuning', 'feedback_period_s')
        if isinstance(st, (int, float)):
            self._tunables['feedback_period_s'] = float(st)
        st = self._fetch_value('system_tuning', 'state_pub_period_s')
        if isinstance(st, (int, float)):
            self._tunables['state_pub_period_s'] = float(st)

        # Per-joint J1 (limits + tunables) — deg->rad conversion
        self._apply_joint_config('J1', self._fetch_value('joints', 'J1'))

        # Operator language for /ui/event_log (reuses the same config client)
        lang = self._fetch_value('ui', 'language')
        if lang in ('en', 'es'):
            self._lang = lang

        self.get_logger().info(
            f'config loaded: tunables={self._tunables} '
            f'limits=[{math.degrees(self._limit_neg_rad):+.1f}°, '
            f'{math.degrees(self._limit_pos_rad):+.1f}°]')

    def _apply_joint_config(self, joint_key: str, v):
        """Apply a joint's dict to the internal variables, converting deg->rad
        on the angular fields. joint_key is informational (today only J1)."""
        if not isinstance(v, dict):
            return
        if 'limit_neg_deg' in v:
            self._limit_neg_rad = math.radians(float(v['limit_neg_deg']))
        if 'limit_pos_deg' in v:
            self._limit_pos_rad = math.radians(float(v['limit_pos_deg']))
        if 'goal_tolerance_deg' in v:
            self._tunables['goal_tolerance_rad'] = math.radians(
                float(v['goal_tolerance_deg']))
        if 'goal_timeout_s' in v:
            self._tunables['goal_timeout_s'] = float(v['goal_timeout_s'])
        if 'encoder_alive_timeout_s' in v:
            self._tunables['encoder_alive_timeout_s'] = float(
                v['encoder_alive_timeout_s'])

    def _fetch_value(self, category: str, key: str):
        """Blocking helper to read one key. Returns the value (deserialized from
        JSON) or None on failure."""
        req = GetConfig.Request()
        req.category = category
        req.key = key
        future = self._cfg_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not future.done():
            self.get_logger().warning(f'timeout reading {category}.{key}')
            return None
        resp = future.result()
        if not resp.success:
            self.get_logger().warning(
                f'config_server: {resp.error or "no value"} ({category}.{key})')
            return None
        try:
            return json.loads(resp.value_json)
        except json.JSONDecodeError:
            self.get_logger().warning(
                f'config_server returned invalid JSON for {category}.{key}')
            return None

    def _fetch_tunable(self, category: str, key: str, into: dict):
        """Read a scalar from config_server and store it in into[key].
        On failure, into[key] keeps its current value (default)."""
        v = self._fetch_value(category, key)
        if v is not None:
            into[key] = v

    def _on_config_change(self, msg: ConfigChange):
        """Callback for the /system_config/changes topic. Applies tunable
        updates for the motion_controller. Does NOT affect goals in flight
        (they take a snapshot)."""
        try:
            value = json.loads(msg.value_json)
        except json.JSONDecodeError:
            return

        if msg.category == 'system_tuning':
            if msg.key in ('feedback_period_s', 'state_pub_period_s'):
                if isinstance(value, (int, float)) and value > 0:
                    self._tunables[msg.key] = float(value)
                    self.get_logger().info(
                        f'global tunable updated: {msg.key}={value} '
                        f'(applies to next goal/cycle)')

        elif msg.category == 'joints' and msg.key == 'J1':
            if isinstance(value, dict):
                old_neg, old_pos = self._limit_neg_rad, self._limit_pos_rad
                self._apply_joint_config('J1', value)
                self.get_logger().info(
                    f'J1 config updated: '
                    f'limits=[{math.degrees(self._limit_neg_rad):+.1f}°, '
                    f'{math.degrees(self._limit_pos_rad):+.1f}°] '
                    f'(prev=[{math.degrees(old_neg):+.1f}°, '
                    f'{math.degrees(old_pos):+.1f}°]) '
                    f'(applies to next goal)')

    # ── State derivations (stable public interface) ───────────────────────────
    @property
    def _estop_active(self) -> bool:
        return self._state == ST_ESTOP

    @property
    def _paused(self) -> bool:
        return self._state == ST_PAUSED

    def _set_state(self, new_state: str, reason: str = ''):
        if new_state != self._state:
            msg_txt = f'STATE: {self._state} → {new_state}' + (f' ({reason})' if reason else '')
            self.get_logger().info(msg_txt)
            self._publish_event(msg_txt)
            self._state = new_state

    def _publish_event(self, text: str, force: bool = False):
        """Publish a user-friendly event to the /ui/event_log bus for the GUI.

        De-dup by text (default): suppresses consecutive publications with the
        same text. Avoids spam during XRCE warm-up or polling — the GUI only
        sees the real state changes.

        force=True: bypass the de-dup. Use for events that ARE explicit feedback
        of an operator action (typically STATUS, where the user expects to see a
        line in the log every time the button is pressed, even if the content is
        identical to the previous one)."""
        if not force and text == self._last_event_text:
            return
        self._last_event_text = text
        self.pub_event_log.publish(String(data=text))

    def _motor_is_connected(self) -> bool:
        """True if the watchdog reported link OK recently.

        Single source of truth: /esp32/link_ping_ms published by the
        system_watchdog. -1.0 = DOWN (watchdog detected a timeout). If we do
        not receive updates from the watchdog in >encoder_alive_timeout_s, we
        assume the watchdog died and report disconnected.
        """
        if self._last_link_ms_t == 0.0:
            return False  # boot, no measurement yet
        stale = (time.monotonic() - self._last_link_ms_t
                 > self._tunables['encoder_alive_timeout_s'])
        if stale:
            return False
        return self._last_link_ms is not None and self._last_link_ms > 0

    def _call_esp32(self, client, request, label: str):
        """Fire-and-forget async call to a firmware service, logging failures."""
        if not client.service_is_ready():
            self.get_logger().warn(f'service {label} unavailable — command lost')
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._log_esp32_response(f, label))

    def _log_esp32_response(self, future, label: str):
        try:
            resp = future.result()
            ok = getattr(resp, 'accepted', None)
            if ok is None:
                ok = getattr(resp, 'success', True)
            if not ok:
                msg = getattr(resp, 'reason', None) or getattr(resp, 'message', '?')
                self.get_logger().warn(f'firmware {label} rejected: {msg}')
        except Exception as e:
            self.get_logger().error(f'firmware {label} exception: {e}')

    # ── Subs ──────────────────────────────────────────────────────────────────

    def _on_joint_state(self, msg: JointState):
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self._motor_pos_rad = msg.position[idx]

    def _on_link_ping_ms(self, msg: Float32):
        self._last_link_ms   = float(msg.data)
        self._last_link_ms_t = time.monotonic()

    def _on_status(self, msg: ControlStatus):
        """Uses ONLY the calibration fields (raw_zero/calib_source) to mirror
        them to the config_server. The rest of the encoder state
        (agc/mag/flags/connected) is consumed by the watchdog to compose STATUS.
        Inertial-safety fields (alarm/alarm_source/estop_physical/tilt_deg) are
        available but not yet consumed.
        Multi-axis schema: index 0 = J1 (single-axis bench)."""
        # int() is mandatory: the rosidl arrays deserialize to numpy (int32/uint8)
        # and json.dumps cannot serialize numpy types (it broke
        # _sync_calibration_to_config).
        zero = int(msg.raw_zero[0])
        zsrc = int(msg.calib_source[0])
        if zero != self._enc_zero or zsrc != self._enc_zsrc:
            self._enc_zero = zero
            self._enc_zsrc = zsrc
            self._sync_calibration_to_config('J1', zero, zsrc)

    def _sync_calibration_to_config(self, joint_key: str, raw_zero: int, source_int: int):
        """Mirror to the config_server the raw_zero+source received from the Pico
        via MSG_CALIB. The Pico is authoritative; this sync keeps the YAML
        readable for the operator and for external tools (backup, git diff,
        future wizards)."""
        from datetime import datetime, timezone
        src_str = {0: 'btn', 1: 'ser', 0xFF: 'none'}.get(source_int, f'unknown({source_int})')
        if not self._cfg_set_client.service_is_ready():
            self.get_logger().debug(
                f'sync calibration {joint_key}: config_server not ready, skipping')
            return
        req = SetConfig.Request()
        req.category   = 'calibration'
        req.key        = joint_key
        req.value_json = json.dumps({
            'raw_zero':  raw_zero,
            'source':    src_str,
            'timestamp': datetime.now(timezone.utc).isoformat(),
        })
        req.persist    = True
        future = self._cfg_set_client.call_async(req)
        future.add_done_callback(
            lambda f, jk=joint_key, rz=raw_zero, ss=src_str:
                self._on_calib_synced(f, jk, rz, ss))

    def _on_calib_synced(self, future, jk: str, rz: int, ss: str):
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().warning(f'sync calibration {jk} failed: {e}')
            return
        if getattr(resp, 'success', False):
            self.get_logger().info(
                f'calibration.{jk} synced: raw_zero={rz} source={ss}')
        else:
            err = getattr(resp, 'error', 'no detail')
            self.get_logger().warning(
                f'calibration.{jk} sync rejected by config_server: {err}')

    def _on_velocity_intent(self, msg: Float32):
        if self._estop_active:
            return
        rpm = float(msg.data)
        if rpm == 0.0:
            self.pub_vel.publish(Float32(data=0.0))
            if self._mode == MODE_VELOCITY:
                self._mode = MODE_IDLE
            return
        # An active velocity cancels any position goal in flight — the operator
        # took manual control.
        self._abort_active_goal()
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'velocity intent')
        self.pub_vel.publish(Float32(data=rpm))
        self._current_target_rad = self._motor_pos_rad
        self._mode = MODE_VELOCITY

    # ── Services ──────────────────────────────────────────────────────────────

    def _srv_safety(self, request, response):
        a = request.action
        Req = SafetyAction.Request
        if a == Req.ESTOP_ENGAGE:   return self._do_estop_engage(response)
        if a == Req.ESTOP_RELEASE:  return self._do_estop_release(response)
        if a == Req.ESTOP_TOGGLE:
            return (self._do_estop_release(response) if self._estop_active
                    else self._do_estop_engage(response))
        if a == Req.PLAY_TOGGLE:    return self._do_play_toggle(response)
        if a == Req.ZERO:           return self._do_zero(response)
        if a == Req.REQ_STATUS:
            # Status refresh is served by the watchdog's /ui/intent/refresh_status
            # service. Reject it here with a reason that points the caller there.
            response.accepted = False
            response.reason = 'use_/ui/intent/refresh_status'
            return response
        response.accepted = False
        response.reason = f'unknown_action_{a}'
        return response

    def _srv_pos_incr(self, request, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            response.effective_target_rad = self._current_target_rad
            return response
        self._abort_active_goal()

        cur = self._motor_pos_rad
        delta = float(request.delta_rad)
        delta_deg = math.degrees(delta)

        # Post-overshoot safety: if the motor ended up outside the operational
        # range (brake inertia or any residual bug), only allow a delta that
        # points toward the nearest limit. Reject "outward" deltas with an
        # explanatory event. Once back in range, everything is normal.
        if cur > self._limit_pos_rad and delta > 0.0:
            response.accepted = False
            response.reason = 'over_pos_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(tr(self._lang, 'ev_incr_reject_pos').format(
                d=delta_deg, lim=math.degrees(self._limit_pos_rad),
                cur=math.degrees(cur)))
            return response
        if cur < self._limit_neg_rad and delta < 0.0:
            response.accepted = False
            response.reason = 'over_neg_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(tr(self._lang, 'ev_incr_reject_neg').format(
                d=delta_deg, lim=math.degrees(self._limit_neg_rad),
                cur=math.degrees(cur)))
            return response

        target = self._current_target_rad + delta
        target = max(self._limit_neg_rad, min(self._limit_pos_rad, target))
        # force=True: same criterion as the MoveToPosition action — the D-pad is
        # an explicit operator command and must be able to override an active
        # velocity or the post-overshoot braking that can leave g_motor_moving=1
        # for a few ticks.
        self._set_position_target(target, force=True)
        self._publish_event(tr(self._lang, 'ev_incr_target').format(
            d=delta_deg, t=math.degrees(target)))
        response.accepted = True
        response.reason = 'ok'
        response.effective_target_rad = target
        return response

    # ── Internal actions (state machine) ──────────────────────────────────────

    def _do_estop_engage(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'already_engaged'
            return response
        # If we came from OPERATIONAL, capture the current target as saved.
        # If we came from PAUSED, saved_target was already set by the prior PLAY.
        if self._state == ST_OPERATIONAL:
            self._saved_target_rad = self._current_target_rad
        self._set_state(ST_ESTOP, 'engage')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=True),
                         'set_estop(true)')
        self.pub_vel.publish(Float32(data=0.0))
        self._abort_active_goal()
        self.get_logger().warn('ESTOP engaged')
        self._publish_event(tr(self._lang, 'ev_estop_engaged'))
        response.accepted = True
        response.reason = 'engaged'
        return response

    def _do_estop_release(self, response):
        if not self._estop_active:
            response.accepted = False
            response.reason = 'not_engaged'
            return response
        # By design, ESTOP always releases to PAUSED — the operator decides
        # explicitly with PLAY (resume saved_target) or a new command (override).
        self._set_state(ST_PAUSED, 'release → paused')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=False),
                         'set_estop(false)')
        self.get_logger().info('ESTOP released (now PAUSED — PLAY or new cmd to resume)')
        self._publish_event(tr(self._lang, 'ev_estop_released'))
        response.accepted = True
        response.reason = 'released_to_paused'
        return response

    def _do_play_toggle(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'PLAY resume')
            target = self._saved_target_rad
            if abs(target - self._motor_pos_rad) > 0.01:
                self._set_position_target(target)
                self._publish_event(tr(self._lang, 'ev_play_resume').format(
                    t=math.degrees(target)))
            else:
                self._publish_event(tr(self._lang, 'ev_play_at_target'))
            response.accepted = True
            response.reason = 'resumed'
        else:
            self._saved_target_rad = self._current_target_rad
            self._set_state(ST_PAUSED, 'PLAY pause')
            self._abort_active_goal()
            self.pub_vel.publish(Float32(data=0.0))
            req = Esp32SetPositionTarget.Request()
            req.target_rad = float(self._motor_pos_rad)
            req.force      = True
            self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(pause_anchor)')
            self._mode = MODE_IDLE
            self._publish_event(tr(self._lang, 'ev_pause_anchored').format(
                cur=math.degrees(self._motor_pos_rad),
                prev=math.degrees(self._saved_target_rad)))
            response.accepted = True
            response.reason = 'paused'
        return response

    def _do_zero(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        self._abort_active_goal()
        self.pub_vel.publish(Float32(data=0.0))
        self._call_esp32(self.cli_esp32_zero, Trigger.Request(), 'zero_encoder')
        self._current_target_rad = 0.0
        self._mode = MODE_IDLE
        self._publish_event(tr(self._lang, 'ev_zero'))
        response.accepted = True
        response.reason = 'ok'
        return response

    # ── Action callbacks ──────────────────────────────────────────────────────

    def _goal_callback(self, goal_request):
        if self._estop_active:
            self.get_logger().warn(
                f'Goal REJECT (estop): target={goal_request.target_rad:+.3f} rad')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _handle_accepted(self, goal_handle):
        # Preemption: if there is an active goal, abort it before starting the new one.
        with self._goal_lock:
            prev = self._current_goal_handle
            if prev is not None and prev.is_active:
                self.get_logger().info('Preempting previous MoveToPosition goal')
                prev.abort()
            self._current_goal_handle = goal_handle
        # execute() runs _execute_move in another thread (thanks to the
        # ReentrantCBGroup + MultiThreadedExecutor in main()).
        goal_handle.execute()

    def _cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def _execute_move(self, goal_handle):
        # Snapshot at start: this goal uses the tunables and limits in effect at
        # this moment. Changes via /system_config/changes during execution do
        # NOT affect this goal — they apply to the next one. Soft hot-reload.
        snap_lim_neg   = self._limit_neg_rad
        snap_lim_pos   = self._limit_pos_rad
        snap_tolerance = self._tunables['goal_tolerance_rad']
        snap_timeout   = self._tunables['goal_timeout_s']
        snap_feedback  = self._tunables['feedback_period_s']

        target = max(snap_lim_neg, min(snap_lim_pos,
                                       float(goal_handle.request.target_rad)))
        initial_pos = self._motor_pos_rad
        total_distance = abs(target - initial_pos)

        # Push to the firmware with force=True: the MoveToPosition action is an
        # explicit operator command (HOME, slider, Go degrees) that must take
        # priority over any active joystick or velocity in flight. Without
        # force=True, the firmware rejects the set_pos when g_motor_moving=1
        # (e.g. after passing the limit in MODE_VELOCITY) and the goal waits
        # until timeout.
        self._set_position_target(target, force=True)
        self.get_logger().info(
            f'Goal accepted: target={math.degrees(target):+.1f}° '
            f'(dist {math.degrees(total_distance):.1f}°)')
        self._publish_event(tr(self._lang, 'ev_move_started').format(
            t=math.degrees(target), dist=math.degrees(total_distance)))

        feedback = MoveToPosition.Feedback()
        start_t = time.monotonic()
        success = False
        reason = 'unknown'

        while True:
            # Early exits, in priority order
            if self._estop_active:
                reason = 'estop'
                self._stop_at_current()
                break
            if self._paused:
                reason = 'paused'
                # _do_play_toggle already braked the motor — do not re-stop
                break
            if goal_handle.is_cancel_requested:
                reason = 'canceled'
                self._stop_at_current()
                break
            if not goal_handle.is_active:
                # Externally aborted (preemption by a new goal)
                reason = 'preempted'
                break
            if time.monotonic() - start_t > snap_timeout:
                reason = 'timeout'
                self._stop_at_current()
                break

            cur = self._motor_pos_rad
            distance = abs(target - cur)

            if distance < snap_tolerance:
                success = True
                reason = 'completed'
                break

            feedback.current_pos_rad        = cur
            feedback.distance_remaining_rad = distance
            feedback.progress_pct = (
                max(0.0, min(1.0, (total_distance - distance) / total_distance))
                if total_distance > 1e-6 else 1.0
            )
            goal_handle.publish_feedback(feedback)
            time.sleep(snap_feedback)

        result = MoveToPosition.Result()
        result.success       = success
        result.reason        = reason
        result.final_pos_rad = self._motor_pos_rad
        result.elapsed_s     = time.monotonic() - start_t

        # Mark the goal with the correct state. Only if it is still active —
        # if it was already aborted externally, we cannot transition again.
        if goal_handle.is_active:
            if success:
                goal_handle.succeed()
            elif reason == 'canceled':
                goal_handle.canceled()
            else:
                goal_handle.abort()

        self.get_logger().info(
            f'Goal {reason}: pos={math.degrees(result.final_pos_rad):+.1f}° '
            f'in {result.elapsed_s:.2f}s')
        self._publish_event(tr(self._lang, 'ev_move_done').format(
            reason=tr(self._lang, 'reason_' + reason),
            pos=math.degrees(result.final_pos_rad), secs=result.elapsed_s))
        return result

    def _abort_active_goal(self):
        """Abort the active MoveToPosition goal if there is one (no waiting)."""
        with self._goal_lock:
            gh = self._current_goal_handle
            if gh is not None and gh.is_active:
                gh.abort()

    def _stop_at_current(self):
        """Soft brake: vel=0 + pos_target=current_pos. Does not touch the state machine."""
        cur = self._motor_pos_rad
        self.pub_vel.publish(Float32(data=0.0))
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(cur)
        req.force      = True
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(stop_anchor)')
        self._current_target_rad = cur

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _set_position_target(self, target_rad: float, force: bool = False):
        """Send set_position_target to the firmware.

        force=True: the firmware resets velocity and enters POSITION MODE
        immediately, overriding any active joystick. Use for explicit operator
        actions (HOME, slider, Go degrees via the MoveToPosition action).

        force=False (default): the firmware rejects when g_motor_moving=1. Use
        for fine increments via the D-pad (_srv_pos_incr) that assume the motor
        is stopped.

        Why: if the operator overshoots the limit in MODE_VELOCITY, motor.c does
        s_vel_rpm=0; continue without switching to POSITION MODE (g_motor_moving
        stays 1). A subsequent HOME action with force=False would be rejected →
        the action waits for a target that never applies → timeout. force=True
        avoids this.
        """
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'new pos target')
        self._current_target_rad = target_rad
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(target_rad)
        req.force      = bool(force)
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos')
        self._mode = MODE_POSITION

    def _build_state_msg(self) -> ControllerState:
        """Build a ControllerState snapshot with the current state."""
        msg = ControllerState()
        msg.estop_active = self._estop_active
        msg.paused = self._paused
        msg.mode = self._mode
        msg.current_target_rad = self._current_target_rad
        msg.saved_target_rad = self._saved_target_rad
        msg.stamp = self.get_clock().now().to_msg()
        return msg

    def _publish_state(self):
        self.pub_state.publish(self._build_state_msg())

    def _srv_get_state(self, request, response):
        response.state = self._build_state_msg()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    # MultiThreadedExecutor lets the action's execute_callback avoid blocking
    # other callbacks (services, the /controller_state timer, subs).
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
