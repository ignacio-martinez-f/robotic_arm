#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
nema_gui_node.py — PyQt5 control panel for the NEMA digital twin.

This GUI is a **pure View**:
  - It does not process the joystick to make decisions (that is input_router's job)
  - It has no state machine (that is motion_controller's job)
  - It only subscribes to state and emits intents from its own widgets (slider,
    on-screen buttons, "Go degrees", on-screen CW/CCW buttons)

ARCHITECTURE:
  NemaNode  — ROS2 node:
    Subs:
      /joy                        (sensor_msgs/Joy)       — display only (passive)
      /ui/intent/velocity         (Float32)               — display only (RPM)
      /joint_states               (sensor_msgs/JointState)— real motor position
      /control_status             (std_msgs/String, TL)   — encoder state
      /controller_state           (ControllerState)       — ESTOP/PAUSED/MODE/target
      /input_router/active_profile(RouterProfile, TL)     — gamepad profile (zones/deadzone)
      /ui/event_log               (std_msgs/String)       — event bus: drained to
                                                            the log widget each tick
    Service clients (on-screen buttons):
      /ui/intent/safety   (SafetyAction)        — ESTOP, PLAY, ZERO, STATUS
      /ui/intent/pos_incr (PositionIncrement)   — on-screen CW/CCW buttons ±15°
    Action client:
      /ui/intent/move_to_position (MoveToPosition) — slider, "Go degrees", HOME

MOTOR CONTROL FROM THE GUI:
  Slider (on release) and "Go degrees" → MoveToPosition action
  HOME (on-screen button)              → MoveToPosition(0)
  CW/CCW on-screen (with hold/repeat)  → pos_incr service ±15°
  ESTOP / PLAY / ZERO / STATUS         → safety service

  The joystick is NOT processed here — input_router does it and emits the same
  intents independently.
"""

import sys
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from nema_bench_interfaces.msg import ControllerState, RouterProfile, ControlStatus
from nema_bench_interfaces.srv import (
    SafetyAction, PositionIncrement,
)
from nema_bench_interfaces.action import MoveToPosition

from nema_bench.i18n import tr, read_language

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QSlider, QPushButton, QFrame, QTextEdit, QProgressBar,
    QLineEdit
)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont

MAX_POS_RAD = math.pi   # ±π rad

# Joy axis indices (they do not vary between gamepads for the display)
AXIS_X      = 0
AXIS_DPAD_X = 6

# Defaults used only until /input_router/active_profile arrives.
# Once the first message is received, the router values are used.
FALLBACK_DEADZONE   = 0.30
FALLBACK_ZONES      = [
    (0.42, 10), (0.53, 20), (0.65, 35),
    (0.77, 45), (0.88, 53), (1.01, 60),
]

# On-screen CW/CCW buttons (not the gamepad)
FINE_STEP_DEG  = 15.0
FINE_HOLD_S    = 0.40
FINE_REPEAT_S  = 0.30

MOTOR_TIMEOUT = 2.0
JOY_TIMEOUT   = 1.0


# ── ROS2 node ───────────────────────────────────────────────────────────────

class NemaNode(Node):
    """Cache of subs + clients/publishers. No logic."""

    def __init__(self):
        super().__init__('nema_gui')

        # Gamepad state (display only)
        self.joy_x           = 0.0
        self.dpad_x          = 0.0
        self.joy_connected   = False
        self.joy_last_seen   = 0.0

        # Motor state
        self.motor_pos_rad   = 0.0
        self.motor_connected = False
        self.motor_last_seen = 0.0

        # Encoder state
        self.encoder_connected = False
        self.encoder_agc       = 0
        self.encoder_mag       = 0
        self.encoder_flags     = 0

        # Controller state
        self.ctrl_estop_active     = False
        self.ctrl_paused           = False
        self.ctrl_mode             = 'idle'
        self.ctrl_target_rad       = 0.0
        self.ctrl_saved_target_rad = 0.0
        self.ctrl_connected        = False
        self.ctrl_last_seen        = 0.0

        # Velocity intent (display only — comes from the router or whoever)
        self.last_vel_rpm = 0.0

        # Active input_router profile (RouterProfile latched).
        # Initialized with the fallbacks; replaced when the first message arrives.
        self.profile_name        = '(no router)'
        self.profile_description = 'waiting for /input_router/active_profile'
        self.profile_deadzone    = FALLBACK_DEADZONE
        self.profile_zones       = list(FALLBACK_ZONES)

        # Action progress
        self._move_goal_handle  = None
        self.last_move_progress = 0.0

        # Subs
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

        # Link health (ms round-trip to the P4, published by the watchdog).
        # -1.0 = DOWN (timeout). The widget shows value + color.
        self.last_link_ms = None
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._link_cb, 10)

        # User-friendly event bus: any node (router/controller) can publish;
        # here we receive them and push them to a queue that the GUI drains from
        # its _tick to write into the log widget.
        self.event_queue = []  # list[str], drained by the GUI each tick
        self.create_subscription(String, 'ui/event_log', self._event_cb, 50)

        # Active router profile (TRANSIENT_LOCAL: receives the last one even if
        # we start after the router published it).
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RouterProfile, 'input_router/active_profile',
                                 self._profile_cb, qos_latched)

        # Service clients (on-screen buttons)
        self.cli_safety   = self.create_client(SafetyAction,      'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh  = self.create_client(Trigger,           'ui/intent/refresh_status')

        # Action client (slider, HOME, "Go degrees")
        self.cli_move = ActionClient(self, MoveToPosition, 'ui/intent/move_to_position')

    def _joy_cb(self, msg: Joy):
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()
        if len(msg.axes) > AXIS_X:
            self.joy_x  = -msg.axes[AXIS_X]
        if len(msg.axes) > AXIS_DPAD_X:
            self.dpad_x = -msg.axes[AXIS_DPAD_X]

    def _joint_cb(self, msg: JointState):
        self.motor_connected = True
        self.motor_last_seen = time.monotonic()
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self.motor_pos_rad = msg.position[idx]

    def _enc_cb(self, msg: ControlStatus):
        # Multi-axis schema: index 0 = J1 (single-axis bench)
        # cast to native types (the rosidl arrays are numpy: bool_/uint8/uint16)
        self.encoder_connected = bool(msg.encoder_connected[0])
        self.encoder_agc       = int(msg.agc[0])
        self.encoder_mag       = int(msg.mag[0])
        self.encoder_flags     = int(msg.mag_flags[0])
        # Inertial-safety placeholder: msg.alarm, msg.alarm_source, msg.estop_physical, msg.tilt_deg

    def _ctrl_cb(self, msg: ControllerState):
        self.ctrl_connected        = True
        self.ctrl_last_seen        = time.monotonic()
        self.ctrl_estop_active     = msg.estop_active
        self.ctrl_paused           = msg.paused
        self.ctrl_mode             = msg.mode
        self.ctrl_target_rad       = msg.current_target_rad
        self.ctrl_saved_target_rad = msg.saved_target_rad


    def _vel_cb(self, msg: Float32):
        self.last_vel_rpm = float(msg.data)

    def _link_cb(self, msg: Float32):
        self.last_link_ms = float(msg.data)

    def _event_cb(self, msg: String):
        # Enqueue so the GUI writes it to its log widget from the Qt thread.
        self.event_queue.append(str(msg.data))

    def _profile_cb(self, msg: RouterProfile):
        self.profile_name        = msg.name
        self.profile_description = msg.description
        self.profile_deadzone    = float(msg.deadzone)
        self.profile_zones       = list(zip(
            [float(t) for t in msg.zone_thresholds],
            [float(r) for r in msg.zone_rpms],
        ))

    # ── Emitters ────────────────────────────────────────────────────────────

    def call_safety(self, action: int, on_done=None):
        if not self.cli_safety.service_is_ready():
            if on_done:
                on_done(False, 'service_not_ready')
            return
        req = SafetyAction.Request(action=int(action))
        future = self.cli_safety.call_async(req)
        if on_done:
            future.add_done_callback(lambda f: self._wrap(f, on_done))

    def call_pos_incr(self, delta_rad: float, on_done=None):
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
        try:
            gh = send_future.result()
        except Exception as e:
            if on_done: on_done(False, f'send_exc:{e}')
            return
        if not gh.accepted:
            if on_done: on_done(False, 'rejected')
            return
        self._move_goal_handle = gh
        if on_accepted: on_accepted()
        rf = gh.get_result_async()
        rf.add_done_callback(lambda f: self._on_move_result(f, on_done))

    def _on_move_result(self, result_future, on_done):
        try:
            r = result_future.result().result
        except Exception as e:
            if on_done: on_done(False, f'result_exc:{e}')
            return
        self._move_goal_handle = None
        self.last_move_progress = 0.0
        if on_done: on_done(bool(r.success), str(r.reason))

    def _on_move_feedback(self, fb_msg, on_feedback):
        fb = fb_msg.feedback
        self.last_move_progress = float(fb.progress_pct)
        if on_feedback: on_feedback(fb)

    @staticmethod
    def _wrap(future, on_done):
        try:
            resp = future.result()
            on_done(bool(resp.accepted), str(resp.reason))
        except Exception as e:
            on_done(False, f'exception:{e}')


# ── PyQt5 window ──────────────────────────────────────────────────────────────

class NemaGui(QMainWindow):

    def __init__(self, node: NemaNode):
        super().__init__()
        self.node = node

        # Operator language (ui.language from system_config, English fallback).
        # Read once at startup; relaunch to change.
        self._lang = read_language(self.node)

        self._motor_log_sent = False
        self._ctrl_log_sent  = False
        self._joy_log_sent   = False

        # Only the on-screen CW/CCW buttons stay here (the gamepad D-pad lives in input_router)
        self._fine: dict[str, dict] = {
            'cw':  {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
            'ccw': {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
        }

        self._build_ui()
        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self._tick)
        self.ros_timer.start(10)  # 100 Hz

    # ── UI helpers ────────────────────────────────────────────────────────────

    def _t(self, key):
        """Translate a string key into the active language."""
        return tr(self._lang, key)

    def _sep(self):
        f = QFrame(); f.setFrameShape(QFrame.HLine); f.setFrameShadow(QFrame.Sunken)
        return f

    def _header(self, text):
        l = QLabel(text); l.setFont(QFont('Monospace', 8, QFont.Bold)); return l

    def _log(self, msg):
        self.log.append(f'> {msg}')
        if self.log.document().blockCount() > 50:
            cur = self.log.textCursor()
            cur.movePosition(cur.Start)
            cur.select(cur.BlockUnderCursor)
            cur.removeSelectedText(); cur.deleteChar()
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    def _status_html(self, label: str, connected: bool) -> str:
        color = '#00cc00' if connected else '#cc0000'
        text  = self._t('st_ok') if connected else self._t('st_disconnected')
        return f'{label}:&nbsp;<font color="{color}">●</font>&nbsp;{text}'

    @staticmethod
    def _fmt_pos(rad: float) -> str:
        return f'{math.degrees(rad):+7.1f}°&nbsp;({rad:+.3f} rad)'

    def _zone_html(self, joy_x: float) -> str:
        """Render the stick zone using the active profile's deadzone+zones."""
        n = self.node
        abs_x = abs(joy_x)
        if abs_x < n.profile_deadzone:
            return f'<font color="#888">{self._t("zone_deadzone")}</font>'
        colors = ['#aacc00', '#ffcc00', '#ff9900', '#ff6600', '#ff3300', '#cc0000']
        arrows = ['▸', '▸▸', '▸▸▸', '▸▸▸▸', '▸▸▸▸▸', '▸▸▸▸▸▸']
        zones = n.profile_zones if n.profile_zones else FALLBACK_ZONES
        n_zones = len(zones)
        for i, (thresh, vel) in enumerate(zones):
            if abs_x < thresh:
                color = colors[min(i, len(colors) - 1)]
                arrow = arrows[min(i, len(arrows) - 1)]
                return f'<font color="{color}">{arrow} Z{i+1} — {int(vel)} RPM</font>'
        last_vel = int(zones[-1][1]) if zones else 0
        return f'<font color="{colors[-1]}">{arrows[-1]} Z{n_zones} — {last_vel} RPM</font>'

    # ── UI ────────────────────────────────────────────────────────────────────

    def _build_ui(self):
        self.setWindowTitle(self._t('win_title'))
        central = QWidget()
        self.setCentralWidget(central)
        lay = QVBoxLayout(central)
        lay.setSpacing(5)
        lay.setContentsMargins(8, 8, 8, 8)

        title = QLabel('NEMA Digital Twin')
        title.setFont(QFont('Monospace', 10, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        lay.addWidget(title)
        lay.addWidget(self._sep())

        # ── SAFETY ─────────────────────────────────────────────────────────────
        lay.addWidget(self._header(self._t('hdr_safety')))

        self.lbl_estop_banner = QLabel(self._t('banner_operational'))
        self.lbl_estop_banner.setFont(QFont('Monospace', 9, QFont.Bold))
        self.lbl_estop_banner.setAlignment(Qt.AlignCenter)
        self.lbl_estop_banner.setFixedHeight(26)
        self.lbl_estop_banner.setStyleSheet(
            'background: #003300; color: #00cc00; '
            'border: 1px solid #00aa00; border-radius: 3px;'
        )
        lay.addWidget(self.lbl_estop_banner)

        safety_row = QHBoxLayout()
        self.btn_estop = QPushButton(self._t('btn_estop'))
        self.btn_estop.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_estop.setFixedHeight(42)
        self.btn_estop.clicked.connect(self._on_estop_clicked)

        self.btn_play = QPushButton(self._t('btn_play'))
        self.btn_play.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_play.setFixedHeight(42)
        self.btn_play.clicked.connect(self._on_play_clicked)

        safety_row.addWidget(self.btn_estop)
        safety_row.addWidget(self.btn_play)
        lay.addLayout(safety_row)
        lay.addWidget(self._sep())

        # ── STATUS ──────────────────────────────────────────────────────────────
        # Header with a link indicator on the right: "STATUS    ping: ● 44 ms"
        status_row = QHBoxLayout()
        status_row.addWidget(self._header(self._t('hdr_status')))
        self.lbl_link = QLabel('ping: <font color="#888">●</font> --')
        self.lbl_link.setTextFormat(Qt.RichText)
        self.lbl_link.setFont(QFont('Monospace', 8))
        status_row.addStretch(1)
        status_row.addWidget(self.lbl_link)
        lay.addLayout(status_row)

        status_row1 = QHBoxLayout()
        self.lbl_joy   = QLabel(); self.lbl_joy.setTextFormat(Qt.RichText)
        self.lbl_motor = QLabel(); self.lbl_motor.setTextFormat(Qt.RichText)
        self.lbl_joy.setFont(QFont('Monospace', 8))
        self.lbl_motor.setFont(QFont('Monospace', 8))
        status_row1.addWidget(self.lbl_joy)
        status_row1.addWidget(self.lbl_motor)
        lay.addLayout(status_row1)

        status_row2 = QHBoxLayout()
        self.lbl_encoder = QLabel(); self.lbl_encoder.setTextFormat(Qt.RichText)
        self.lbl_mag     = QLabel(); self.lbl_mag.setTextFormat(Qt.RichText)
        self.lbl_encoder.setFont(QFont('Monospace', 8))
        self.lbl_mag.setFont(QFont('Monospace', 8))
        status_row2.addWidget(self.lbl_encoder)
        status_row2.addWidget(self.lbl_mag)
        lay.addLayout(status_row2)

        self.lbl_ctrl_mode = QLabel()
        self.lbl_ctrl_mode.setTextFormat(Qt.RichText)
        self.lbl_ctrl_mode.setFont(QFont('Monospace', 8))
        lay.addWidget(self.lbl_ctrl_mode)

        self.move_progress = QProgressBar()
        self.move_progress.setRange(0, 100)
        self.move_progress.setValue(0)
        self.move_progress.setFixedHeight(10)
        self.move_progress.setTextVisible(False)
        self.move_progress.setStyleSheet(
            'QProgressBar { border: 1px solid #444; border-radius: 2px; background: #1a1a1a; }'
            'QProgressBar::chunk { background: #00aa44; border-radius: 1px; }'
        )
        lay.addWidget(self.move_progress)
        lay.addWidget(self._sep())

        # ── GAMEPAD (passive display) ────────────────────────────────────────
        lay.addWidget(self._header(self._t('hdr_gamepad')))
        self.lbl_profile = QLabel()
        self.lbl_profile.setFont(QFont('Monospace', 7))
        self.lbl_profile.setStyleSheet('color: #888;')
        lay.addWidget(self.lbl_profile)
        self.lbl_joy_x    = QLabel()
        self.lbl_joy_zone = QLabel()
        self.lbl_dpad     = QLabel()
        self.lbl_vel_cmd  = QLabel()
        self.lbl_joy_zone.setTextFormat(Qt.RichText)
        for w in [self.lbl_joy_x, self.lbl_joy_zone, self.lbl_dpad, self.lbl_vel_cmd]:
            w.setFont(QFont('Monospace', 8))
            lay.addWidget(w)
        lay.addWidget(self._sep())

        # ── MOTOR ─────────────────────────────────────────────────────────────
        lay.addWidget(self._header(self._t('hdr_motor')))
        self.lbl_pos_actual = QLabel(); self.lbl_pos_actual.setTextFormat(Qt.RichText)
        self.lbl_pos_target = QLabel(); self.lbl_pos_target.setTextFormat(Qt.RichText)
        self.lbl_pos_error  = QLabel()
        for w in [self.lbl_pos_actual, self.lbl_pos_target, self.lbl_pos_error]:
            w.setFont(QFont('Monospace', 8))
            lay.addWidget(w)

        self.pos_bar = QProgressBar()
        self.pos_bar.setRange(-100, 100)
        self.pos_bar.setValue(0)
        self.pos_bar.setTextVisible(False)
        self.pos_bar.setFixedHeight(12)
        self.pos_bar.setStyleSheet(
            'QProgressBar { border: 1px solid #555; border-radius: 3px; background: #222; }'
            'QProgressBar::chunk { background: #0088ff; border-radius: 2px; }'
        )
        lay.addWidget(self.pos_bar)

        bar_labels = QHBoxLayout()
        for txt in ['−180°', '0°', '+180°']:
            lbl = QLabel(txt)
            lbl.setFont(QFont('Monospace', 7))
            lbl.setStyleSheet('color: #888;')
            bar_labels.addWidget(lbl)
            if txt != '+180°':
                bar_labels.addStretch()
        lay.addLayout(bar_labels)
        lay.addWidget(self._sep())

        # ── MANUAL CONTROL ──────────────────────────────────────────────────────
        lay.addWidget(self._header(self._t('hdr_manual')))

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(-100, 100)
        self.slider.setValue(0)
        self.slider.setTickPosition(QSlider.TicksBelow)
        self.slider.setTickInterval(25)
        self.slider.valueChanged.connect(self._on_slider_dragged)
        self.slider.sliderReleased.connect(self._on_slider_committed)
        lay.addWidget(self.slider)

        self.lbl_slider = QLabel('  0.0°  (0.000 rad)')
        self.lbl_slider.setFont(QFont('Monospace', 8))
        self.lbl_slider.setAlignment(Qt.AlignCenter)
        lay.addWidget(self.lbl_slider)

        angle_row = QHBoxLayout()
        angle_row.addWidget(QLabel(self._t('lbl_angle')))
        self.angle_input = QLineEdit()
        self.angle_input.setPlaceholderText(self._t('ph_degrees'))
        self.angle_input.setFixedWidth(70)
        self.angle_input.returnPressed.connect(self._on_angle_input)
        btn_go = QPushButton(self._t('btn_go'))
        btn_go.setFixedWidth(38)
        btn_go.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_go.clicked.connect(self._on_angle_input)
        angle_row.addWidget(self.angle_input)
        angle_row.addWidget(btn_go)
        angle_row.addStretch()
        lay.addLayout(angle_row)

        cw_ccw_row = QHBoxLayout()
        self.btn_ccw = QPushButton(self._t('btn_ccw'))
        self.btn_ccw.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_ccw.setFixedHeight(34)
        self.btn_ccw.pressed.connect( lambda: self._on_fine_press('ccw'))
        self.btn_ccw.released.connect(lambda: self._on_fine_release('ccw'))
        self.btn_cw  = QPushButton(self._t('btn_cw'))
        self.btn_cw.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_cw.setFixedHeight(34)
        self.btn_cw.pressed.connect( lambda: self._on_fine_press('cw'))
        self.btn_cw.released.connect(lambda: self._on_fine_release('cw'))
        cw_ccw_row.addWidget(self.btn_ccw)
        cw_ccw_row.addWidget(self.btn_cw)
        lay.addLayout(cw_ccw_row)

        action_row = QHBoxLayout()
        btn_home = QPushButton(self._t('btn_home'))
        btn_home.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_home.setFixedHeight(32)
        btn_home.clicked.connect(self._on_home)
        btn_zero = QPushButton(self._t('btn_zero'))
        btn_zero.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_zero.setFixedHeight(32)
        btn_zero.clicked.connect(self._on_zero)
        btn_status = QPushButton(self._t('btn_status'))
        btn_status.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_status.setFixedHeight(32)
        btn_status.clicked.connect(self._on_req_status)
        action_row.addWidget(btn_home)
        action_row.addWidget(btn_zero)
        action_row.addWidget(btn_status)
        lay.addLayout(action_row)
        lay.addWidget(self._sep())

        lay.addWidget(self._header(self._t('hdr_log')))
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QFont('Monospace', 8))
        lay.addWidget(self.log)
        self._log(self._t('log_started'))

    # ── Service calls ─────────────────────────────────────────────────────────

    def _on_estop_clicked(self):
        # Only fires the service. The motion_controller publishes the
        # user-friendly event to /ui/event_log that the GUI shows in its widget.
        self.node.call_safety(SafetyAction.Request.ESTOP_TOGGLE)

    def _on_play_clicked(self):
        self.node.call_safety(SafetyAction.Request.PLAY_TOGGLE)

    def _on_zero(self):
        self.node.call_safety(SafetyAction.Request.ZERO)

    def _on_req_status(self):
        # The watchdog composes the STATUS line and publishes it to /ui/event_log.
        # Identical flow for the on-screen button and the gamepad's A button.
        if self.node.cli_refresh.service_is_ready():
            self.node.cli_refresh.call_async(Trigger.Request())

    # ── Action calls ──────────────────────────────────────────────────────────

    def _on_home(self):
        self._send_move(0.0)

    def _on_slider_dragged(self, value: int):
        pos = (value / 100.0) * MAX_POS_RAD
        self.lbl_slider.setText(f'  {math.degrees(pos):+.1f}°  ({pos:+.3f} rad)')

    def _on_slider_committed(self):
        pos = (self.slider.value() / 100.0) * MAX_POS_RAD
        self._send_move(pos)

    def _on_angle_input(self):
        try:
            deg = float(self.angle_input.text())
        except ValueError:
            self._log(self._t('log_invalid_input'))
            return
        deg = max(-180.0, min(180.0, deg))
        self._send_move(math.radians(deg))
        self.angle_input.clear()

    def _send_move(self, target_rad: float):
        # The motion_controller publishes the action goal events to
        # /ui/event_log (Move started, Move completed, etc).
        self.node.send_move_goal(target_rad)

    # ── On-screen CW/CCW buttons (with hold/repeat) ──────────────────────────

    def _on_fine_press(self, key: str):
        self._fine[key]['held'] = True

    def _on_fine_release(self, key: str):
        self._fine[key]['held'] = False

    def _send_increment(self, sign: float):
        # The motion_controller publishes the "Increment ±X° → target Y°" event
        # to /ui/event_log that the GUI shows. We do not log locally here.
        self.node.call_pos_incr(sign * math.radians(FINE_STEP_DEG))

    def _tick_fine_gui(self, key: str, direction_sign: float):
        f   = self._fine[key]
        now = time.monotonic()
        if f['held'] and not f['prev']:
            self._send_increment(direction_sign)
            f['press_t'] = now
            f['last_t']  = now
        elif f['held']:
            if now - f['press_t'] > FINE_HOLD_S and now - f['last_t'] > FINE_REPEAT_S:
                self._send_increment(direction_sign)
                f['last_t'] = now
        f['prev'] = f['held']

    # ── Main loop 100Hz (pure spin + render) ─────────────────────────────────

    def _tick(self):
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0)

        # Drain pending events from the /ui/event_log bus into the log widget.
        # Done here because _log() touches Qt widgets and must run on the main thread.
        n_events = len(self.node.event_queue)
        if n_events:
            for evt in self.node.event_queue[:n_events]:
                self._log(evt)
            del self.node.event_queue[:n_events]

        n   = self.node
        now = time.monotonic()

        # Timeouts (display only — no action)
        if n.joy_connected and (now - n.joy_last_seen > JOY_TIMEOUT):
            n.joy_connected = False
            n.joy_x = n.dpad_x = 0.0
            self._joy_log_sent = False

        if n.motor_connected and (now - n.motor_last_seen > MOTOR_TIMEOUT):
            n.motor_connected    = False
            self._motor_log_sent = False
            self._log(self._t('log_motor_disc'))

        if n.ctrl_connected and (now - n.ctrl_last_seen > 1.0):
            n.ctrl_connected   = False
            self._ctrl_log_sent = False
            self._log(self._t('log_mc_disc'))

        # Connection logs
        if n.joy_connected and not self._joy_log_sent:
            self._log(self._t('log_gamepad_conn'))
            self._joy_log_sent = True
        if n.motor_connected and not self._motor_log_sent:
            self._log(self._t('log_motor_conn'))
            self._motor_log_sent = True
        if n.ctrl_connected and not self._ctrl_log_sent:
            self._log(self._t('log_mc_conn'))
            self._ctrl_log_sent = True

        # On-screen CW/CCW buttons (the only control logic still in the GUI)
        if not n.ctrl_estop_active and not n.ctrl_paused:
            self._tick_fine_gui('cw',  +1.0)
            self._tick_fine_gui('ccw', -1.0)

        # ── Render UI ────────────────────────────────────────────────────────
        self._render_safety(n)
        self._render_status(n)
        self._render_motor(n)
        self._sync_slider_with_target(n)
        self.move_progress.setValue(int(n.last_move_progress * 100))

    # ── Renderers ─────────────────────────────────────────────────────────────

    def _render_safety(self, n):
        if n.ctrl_estop_active:
            self.lbl_estop_banner.setText(self._t('banner_estop'))
            self.lbl_estop_banner.setStyleSheet(
                'background: #550000; color: #ff4444; '
                'border: 2px solid #cc0000; border-radius: 3px;')
            self.btn_estop.setStyleSheet(
                'QPushButton { background: #cc0000; color: white; '
                'border: 3px solid #ff4444; border-radius: 4px; }'
                'QPushButton:hover { background: #ee0000; }')
            self.btn_play.setStyleSheet(
                'QPushButton { background: #1a1a1a; color: #555; '
                'border: 2px solid #333; border-radius: 4px; }')
        elif n.ctrl_paused:
            self.lbl_estop_banner.setText(self._t('banner_paused'))
            self.lbl_estop_banner.setStyleSheet(
                'background: #332200; color: #ffaa00; '
                'border: 1px solid #ff8800; border-radius: 3px;')
            self.btn_estop.setStyleSheet(
                'QPushButton { background: #880000; color: white; '
                'border: 2px solid #cc0000; border-radius: 4px; }'
                'QPushButton:hover { background: #aa0000; }')
            self.btn_play.setStyleSheet(
                'QPushButton { background: #003300; color: #00ff44; '
                'border: 2px solid #00aa00; border-radius: 4px; }'
                'QPushButton:hover { background: #004400; }')
        else:
            self.lbl_estop_banner.setText(self._t('banner_operational'))
            self.lbl_estop_banner.setStyleSheet(
                'background: #003300; color: #00cc00; '
                'border: 1px solid #00aa00; border-radius: 3px;')
            self.btn_estop.setStyleSheet(
                'QPushButton { background: #880000; color: white; '
                'border: 2px solid #cc0000; border-radius: 4px; }'
                'QPushButton:hover { background: #aa0000; }')
            self.btn_play.setStyleSheet(
                'QPushButton { background: #1a1a1a; color: #888; '
                'border: 2px solid #444; border-radius: 4px; }')

    def _render_link(self, link_ms):
        """Link indicator (consistent with _status_html: dot + value).

        link_ms  None = no measurement yet (boot)
        link_ms  -1.0 = DOWN (timeout)
        link_ms  >0   = round-trip ms; green/yellow/orange/red dot by range.
        """
        if link_ms is None:
            color, value = '#888', '--'
        elif link_ms < 0:
            color, value = '#cc0000', self._t('link_down')
        elif link_ms < 50:
            color, value = '#00cc00', f'{link_ms:.0f}&nbsp;ms'
        elif link_ms < 200:
            color, value = '#dddd00', f'{link_ms:.0f}&nbsp;ms'
        elif link_ms < 500:
            color, value = '#ff9900', f'{link_ms:.0f}&nbsp;ms'
        else:
            color, value = '#cc0000', f'{link_ms:.0f}&nbsp;ms'
        self.lbl_link.setText(
            f'ping:&nbsp;<font color="{color}">●</font>&nbsp;{value}')

    def _render_status(self, n):
        self.lbl_joy.setText(    self._status_html(self._t('st_gamepad'), n.joy_connected))
        self.lbl_motor.setText(  self._status_html(self._t('st_motor'),   n.motor_connected))
        self.lbl_encoder.setText(self._status_html(self._t('st_encoder'), n.encoder_connected))
        self._render_link(n.last_link_ms)

        flags = n.encoder_flags
        md = bool(flags & 0x04); mh = bool(flags & 0x02); ml = bool(flags & 0x01)
        if not n.encoder_connected:
            mag_html = '<font color="#888">—</font>'
        elif md and not ml and not mh:
            mag_html = f'<font color="#00cc00">{self._t("mag_ok")}</font> AGC={n.encoder_agc}'
        elif ml:
            mag_html = f'<font color="#ff4400">{self._t("mag_weak")}</font> AGC={n.encoder_agc}'
        elif mh:
            mag_html = f'<font color="#ff8800">{self._t("mag_strong")}</font> AGC={n.encoder_agc}'
        else:
            mag_html = f'<font color="#cc0000">{self._t("mag_none")}</font>'
        self.lbl_mag.setText(mag_html)

        ctrl_color = '#00cc00' if n.ctrl_connected else '#cc0000'
        self.lbl_ctrl_mode.setText(
            f'{self._t("lbl_controller")}:&nbsp;<font color="{ctrl_color}">●</font>'
            f'&nbsp;{self._t("lbl_mode")}&nbsp;<b>{n.ctrl_mode}</b>')

        self.lbl_profile.setText(f'  {self._t("lbl_profile")}: {n.profile_name}')

        # Passive display of the joystick (not acted on, only shown)
        dz = n.profile_deadzone
        dir_str = 'CW►' if n.joy_x > dz else ('◄CCW' if n.joy_x < -dz else '—')
        self.lbl_joy_x.setText(   f'  {self._t("lbl_stick")}: {n.joy_x:+.2f}  {dir_str}')
        self.lbl_joy_zone.setText(f'  {self._zone_html(n.joy_x)}')
        dpad_str = '◄CCW' if n.dpad_x < -0.5 else ('CW►' if n.dpad_x > 0.5 else '—')
        self.lbl_dpad.setText(    f'  {self._t("lbl_dpad")}: {dpad_str}')
        # Received velocity intent (published by the router; echoed for the operator)
        vel_sign = '+' if n.last_vel_rpm >= 0 else ''
        self.lbl_vel_cmd.setText( f'  {self._t("lbl_vel")}:   {vel_sign}{n.last_vel_rpm:.0f} RPM')

    def _render_motor(self, n):
        target_rad = n.ctrl_target_rad if n.ctrl_connected else 0.0
        error_deg = math.degrees(target_rad - n.motor_pos_rad)
        self.lbl_pos_actual.setText(f'  {self._t("mtr_current")}: {self._fmt_pos(n.motor_pos_rad)}')
        self.lbl_pos_target.setText(f'  {self._t("mtr_target")}:  {self._fmt_pos(target_rad)}')
        self.lbl_pos_error.setText( f'  {self._t("mtr_error")}:   {error_deg:+.1f}°')

        bar_val   = max(-100, min(100, int(n.motor_pos_rad / MAX_POS_RAD * 100)))
        abs_pct   = abs(bar_val)
        bar_color = '#00aa44' if abs_pct < 50 else ('#ff8800' if abs_pct < 80 else '#cc2200')
        self.pos_bar.setStyleSheet(
            'QProgressBar { border: 1px solid #555; border-radius: 3px; background: #222; }'
            f'QProgressBar::chunk {{ background: {bar_color}; border-radius: 2px; }}')
        self.pos_bar.setValue(bar_val)

    def _sync_slider_with_target(self, n):
        if not self.slider.isSliderDown() and n.ctrl_connected:
            t = n.ctrl_target_rad
            self.slider.blockSignals(True)
            self.slider.setValue(int(t / MAX_POS_RAD * 100))
            self.slider.blockSignals(False)
            self.lbl_slider.setText(
                f'  {math.degrees(t):+.1f}°  ({t:+.3f} rad)')

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def closeEvent(self, event):
        self.ros_timer.stop()
        self.node.destroy_node()
        rclpy.shutdown()
        event.accept()


# ── Main entry point ──────────────────────────────────────────────────────────

def main(args=None):
    import os
    rclpy.init(args=args)
    node = NemaNode()
    app  = QApplication(sys.argv)
    win  = NemaGui(node)

    x = int(os.environ.get('NEMA_GUI_X', '0'))
    y = int(os.environ.get('NEMA_GUI_Y', '0'))
    w = int(os.environ.get('NEMA_GUI_W', '420'))
    h = int(os.environ.get('NEMA_GUI_H', '1080'))
    win.setGeometry(x, y, w, h)
    win.setFixedWidth(w)
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
