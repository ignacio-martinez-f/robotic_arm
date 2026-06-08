#!/usr/bin/env python3
"""
nema_gui_node.py — Panel de control PyQt5 para el NEMA digital twin V2.

[V2] Versión de refactor — descomposición en múltiples nodos. Esta GUI es
ahora una **View pura**:
  - No procesa joystick para tomar decisiones (eso es trabajo de input_router)
  - No tiene state machine (eso es trabajo de motion_controller)
  - Solo subscribe estado y emite intents de los widgets propios (slider,
    botones de pantalla, "Go grados", botones CW/CCW screen)

ARQUITECTURA:
  NemaNode  — nodo ROS2:
    Subs:
      /joy                        (sensor_msgs/Joy)       — solo display (passive)
      /ui/intent/velocity         (Float32)               — solo display (RPM)
      /joint_states               (sensor_msgs/JointState)— posición real del motor
      /control_status             (std_msgs/String, TL)   — estado encoder
      /controller_state           (ControllerState)       — ESTOP/PAUSED/MODE/target
      /input_router/active_profile(RouterProfile, TL)     — perfil mando (zonas/deadzone)
      /ui/event_log               (std_msgs/String)       — bus de eventos: drenado al
                                                            log widget cada tick
    Service clients (botones de pantalla):
      /ui/intent/safety   (SafetyAction)        — ESTOP, PLAY, ZERO, STATUS
      /ui/intent/pos_incr (PositionIncrement)   — botones CW/CCW screen ±15°
    Action client:
      /ui/intent/move_to_position (MoveToPosition) — slider, "Go grados", HOME

CONTROL DEL MOTOR DESDE LA GUI:
  Slider (al soltar) y "Go grados"   → action MoveToPosition
  HOME (botón pantalla)              → action MoveToPosition(0)
  CW/CCW screen (con hold/repeat)    → service pos_incr ±15°
  ESTOP / PLAY / ZERO / STATUS       → service safety

  El joystick NO se procesa aquí — input_router lo hace y emite los mismos
  intents independientemente.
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

from my_robot_controller_v2_interfaces.msg import ControllerState, RouterProfile, ControlStatus
from my_robot_controller_v2_interfaces.srv import (
    SafetyAction, PositionIncrement,
)
from my_robot_controller_v2_interfaces.action import MoveToPosition

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QSlider, QPushButton, QFrame, QTextEdit, QProgressBar,
    QLineEdit
)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont

MAX_POS_RAD = math.pi   # ±π rad

# Indices de ejes del Joy (no varian entre mandos para el display)
EJE_X      = 0
EJE_DPAD_X = 6

# Defaults usados solo si /input_router/active_profile aun no llego.
# Una vez recibido el primer mensaje, se usan los valores del router.
FALLBACK_DEADZONE   = 0.30
FALLBACK_ZONES      = [
    (0.42, 10), (0.53, 20), (0.65, 35),
    (0.77, 45), (0.88, 53), (1.01, 60),
]

# Botones CW/CCW de pantalla (no del mando)
FINE_STEP_DEG  = 15.0
FINE_HOLD_S    = 0.40
FINE_REPEAT_S  = 0.30

MOTOR_TIMEOUT = 2.0
JOY_TIMEOUT   = 1.0


# ── Nodo ROS2 ─────────────────────────────────────────────────────────────────

class NemaNode(Node):
    """Caché de subs + clients/publishers. Sin lógica."""

    def __init__(self):
        super().__init__('nema_gui')

        # Estado mando (display only)
        self.joy_x           = 0.0
        self.dpad_x          = 0.0
        self.joy_connected   = False
        self.joy_last_seen   = 0.0

        # Estado motor
        self.motor_pos_rad   = 0.0
        self.motor_connected = False
        self.motor_last_seen = 0.0

        # Estado encoder
        self.encoder_connected = False
        self.encoder_agc       = 0
        self.encoder_mag       = 0
        self.encoder_flags     = 0

        # Estado controller
        self.ctrl_estop_active     = False
        self.ctrl_paused           = False
        self.ctrl_mode             = 'idle'
        self.ctrl_target_rad       = 0.0
        self.ctrl_saved_target_rad = 0.0
        self.ctrl_connected        = False
        self.ctrl_last_seen        = 0.0

        # Vel intent (solo display — viene del router o de quien sea)
        self.last_vel_rpm = 0.0

        # Perfil activo del input_router (RouterProfile latched).
        # Se inicializa con los fallbacks; al llegar el primer mensaje, se reemplaza.
        self.profile_name        = '(sin router)'
        self.profile_description = 'esperando /input_router/active_profile'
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
        # Passive viewer del intent de velocidad
        self.create_subscription(Float32, 'ui/intent/velocity', self._vel_cb, 10)

        # Link health (ms round-trip al P4, publicado por el watchdog).
        # -1.0 = DOWN (timeout). El widget muestra valor + color.
        self.last_link_ms = None
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._link_cb, 10)

        # Bus de eventos user-friendly: cualquier nodo (router/controller) puede
        # publicar; aqui los recibimos y los pusheamos a una cola que la GUI
        # consume desde su _tick para escribirlos en el log widget.
        self.event_queue = []  # list[str], drenada por la GUI cada tick
        self.create_subscription(String, 'ui/event_log', self._event_cb, 50)

        # Perfil activo del router (TRANSIENT_LOCAL: recibe el ultimo aunque
        # arranquemos despues que el router lo publique).
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RouterProfile, 'input_router/active_profile',
                                 self._profile_cb, qos_latched)

        # Service clients (botones de pantalla)
        self.cli_safety   = self.create_client(SafetyAction,      'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh  = self.create_client(Trigger,           'ui/intent/refresh_status')

        # Action client (slider, HOME, "Go grados")
        self.cli_move = ActionClient(self, MoveToPosition, 'ui/intent/move_to_position')

    def _joy_cb(self, msg: Joy):
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()
        if len(msg.axes) > EJE_X:
            self.joy_x  = -msg.axes[EJE_X]
        if len(msg.axes) > EJE_DPAD_X:
            self.dpad_x = -msg.axes[EJE_DPAD_X]

    def _joint_cb(self, msg: JointState):
        self.motor_connected = True
        self.motor_last_seen = time.monotonic()
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self.motor_pos_rad = msg.position[idx]

    def _enc_cb(self, msg: ControlStatus):
        # Esquema multi-eje: indice 0 = J1 (banco single-axis)
        # cast a tipos nativos (los arrays rosidl son numpy: bool_/uint8/uint16)
        self.encoder_connected = bool(msg.encoder_connected[0])
        self.encoder_agc       = int(msg.agc[0])
        self.encoder_mag       = int(msg.mag[0])
        self.encoder_flags     = int(msg.mag_flags[0])
        # Fase 7 (placeholder): msg.alarm, msg.alarm_source, msg.estop_physical, msg.tilt_deg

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
        # Encolamos para que el GUI lo escriba en su log widget desde el hilo Qt.
        self.event_queue.append(str(msg.data))

    def _profile_cb(self, msg: RouterProfile):
        self.profile_name        = msg.name
        self.profile_description = msg.description
        self.profile_deadzone    = float(msg.deadzone)
        self.profile_zones       = list(zip(
            [float(t) for t in msg.zone_thresholds],
            [float(r) for r in msg.zone_rpms],
        ))

    # ── Emisores ──────────────────────────────────────────────────────────────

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


# ── Ventana PyQt5 ─────────────────────────────────────────────────────────────

class NemaGui(QMainWindow):

    def __init__(self, node: NemaNode):
        super().__init__()
        self.node = node

        self._motor_log_sent = False
        self._ctrl_log_sent  = False
        self._joy_log_sent   = False

        # Solo CW/CCW de pantalla siguen aquí (D-pad del mando vive en input_router)
        self._fine: dict[str, dict] = {
            'cw':  {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
            'ccw': {'prev': False, 'press_t': 0.0, 'last_t': 0.0, 'held': False},
        }

        self._build_ui()
        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self._tick)
        self.ros_timer.start(10)  # 100 Hz

    # ── Helpers UI ────────────────────────────────────────────────────────────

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

    @staticmethod
    def _status_html(label: str, connected: bool) -> str:
        color = '#00cc00' if connected else '#cc0000'
        text  = 'OK' if connected else 'Desconectado'
        return f'{label}:&nbsp;<font color="{color}">●</font>&nbsp;{text}'

    @staticmethod
    def _fmt_pos(rad: float) -> str:
        return f'{math.degrees(rad):+7.1f}°&nbsp;({rad:+.3f} rad)'

    def _zone_html(self, joy_x: float) -> str:
        """Renderiza la zona del stick usando deadzone+zones del perfil activo."""
        n = self.node
        abs_x = abs(joy_x)
        if abs_x < n.profile_deadzone:
            return '<font color="#888">— zona muerta</font>'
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
        self.setWindowTitle('Panel de Control')
        central = QWidget()
        self.setCentralWidget(central)
        lay = QVBoxLayout(central)
        lay.setSpacing(5)
        lay.setContentsMargins(8, 8, 8, 8)

        title = QLabel('NEMA Digital Twin V2')
        title.setFont(QFont('Monospace', 10, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        lay.addWidget(title)
        lay.addWidget(self._sep())

        # ── SEGURIDAD ─────────────────────────────────────────────────────────
        lay.addWidget(self._header('SEGURIDAD'))

        self.lbl_estop_banner = QLabel('  SISTEMA OPERATIVO')
        self.lbl_estop_banner.setFont(QFont('Monospace', 9, QFont.Bold))
        self.lbl_estop_banner.setAlignment(Qt.AlignCenter)
        self.lbl_estop_banner.setFixedHeight(26)
        self.lbl_estop_banner.setStyleSheet(
            'background: #003300; color: #00cc00; '
            'border: 1px solid #00aa00; border-radius: 3px;'
        )
        lay.addWidget(self.lbl_estop_banner)

        safety_row = QHBoxLayout()
        self.btn_estop = QPushButton('■  ESTOP')
        self.btn_estop.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_estop.setFixedHeight(42)
        self.btn_estop.clicked.connect(self._on_estop_clicked)

        self.btn_play = QPushButton('▶  PLAY')
        self.btn_play.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_play.setFixedHeight(42)
        self.btn_play.clicked.connect(self._on_play_clicked)

        safety_row.addWidget(self.btn_estop)
        safety_row.addWidget(self.btn_play)
        lay.addLayout(safety_row)
        lay.addWidget(self._sep())

        # ── ESTADO ────────────────────────────────────────────────────────────
        # Header con indicador de link a la derecha: "ESTADO    ping: ● 44 ms"
        estado_row = QHBoxLayout()
        estado_row.addWidget(self._header('ESTADO'))
        self.lbl_link = QLabel('ping: <font color="#888">●</font> --')
        self.lbl_link.setTextFormat(Qt.RichText)
        self.lbl_link.setFont(QFont('Monospace', 8))
        estado_row.addStretch(1)
        estado_row.addWidget(self.lbl_link)
        lay.addLayout(estado_row)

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

        # ── MANDO (display passive) ──────────────────────────────────────────
        lay.addWidget(self._header('MANDO'))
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
        lay.addWidget(self._header('MOTOR'))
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

        # ── CONTROL MANUAL ────────────────────────────────────────────────────
        lay.addWidget(self._header('CONTROL MANUAL'))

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
        angle_row.addWidget(QLabel('  Ángulo:'))
        self.angle_input = QLineEdit()
        self.angle_input.setPlaceholderText('grados')
        self.angle_input.setFixedWidth(70)
        self.angle_input.returnPressed.connect(self._on_angle_input)
        btn_go = QPushButton('Go')
        btn_go.setFixedWidth(38)
        btn_go.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_go.clicked.connect(self._on_angle_input)
        angle_row.addWidget(self.angle_input)
        angle_row.addWidget(btn_go)
        angle_row.addStretch()
        lay.addLayout(angle_row)

        cw_ccw_row = QHBoxLayout()
        self.btn_ccw = QPushButton('◄  CCW')
        self.btn_ccw.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_ccw.setFixedHeight(34)
        self.btn_ccw.pressed.connect( lambda: self._on_fine_press('ccw'))
        self.btn_ccw.released.connect(lambda: self._on_fine_release('ccw'))
        self.btn_cw  = QPushButton('CW  ►')
        self.btn_cw.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_cw.setFixedHeight(34)
        self.btn_cw.pressed.connect( lambda: self._on_fine_press('cw'))
        self.btn_cw.released.connect(lambda: self._on_fine_release('cw'))
        cw_ccw_row.addWidget(self.btn_ccw)
        cw_ccw_row.addWidget(self.btn_cw)
        lay.addLayout(cw_ccw_row)

        action_row = QHBoxLayout()
        btn_home = QPushButton('⌂ HOME')
        btn_home.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_home.setFixedHeight(32)
        btn_home.clicked.connect(self._on_home)
        btn_zero = QPushButton('⊙ ZERO')
        btn_zero.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_zero.setFixedHeight(32)
        btn_zero.clicked.connect(self._on_zero)
        btn_status = QPushButton('? STATUS')
        btn_status.setFont(QFont('Monospace', 9, QFont.Bold))
        btn_status.setFixedHeight(32)
        btn_status.clicked.connect(self._on_req_status)
        action_row.addWidget(btn_home)
        action_row.addWidget(btn_zero)
        action_row.addWidget(btn_status)
        lay.addLayout(action_row)
        lay.addWidget(self._sep())

        lay.addWidget(self._header('LOG'))
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(QFont('Monospace', 8))
        lay.addWidget(self.log)
        self._log('Sistema iniciado (V2 — GUI 100% View, joystick lo procesa input_router).')

    # ── Service calls ─────────────────────────────────────────────────────────

    def _on_estop_clicked(self):
        # Solo dispara el service. El motion_controller publica el evento
        # user-friendly al /ui/event_log que la GUI muestra en su widget.
        self.node.call_safety(SafetyAction.Request.ESTOP_TOGGLE)

    def _on_play_clicked(self):
        self.node.call_safety(SafetyAction.Request.PLAY_TOGGLE)

    def _on_zero(self):
        self.node.call_safety(SafetyAction.Request.ZERO)

    def _on_req_status(self):
        # El watchdog compone la linea STATUS y la publica al /ui/event_log.
        # Identico flujo para boton de pantalla y boton A del mando.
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
            self._log('Entrada inválida — ingresa un número en grados.')
            return
        deg = max(-180.0, min(180.0, deg))
        self._send_move(math.radians(deg))
        self.angle_input.clear()

    def _send_move(self, target_rad: float):
        # El motion_controller publica los eventos del action goal a
        # /ui/event_log (Movimiento iniciado, Movimiento completado, etc).
        self.node.send_move_goal(target_rad)

    # ── CW/CCW screen buttons (con hold/repeat) ──────────────────────────────

    def _on_fine_press(self, key: str):
        self._fine[key]['held'] = True

    def _on_fine_release(self, key: str):
        self._fine[key]['held'] = False

    def _send_increment(self, sign: float):
        # El motion_controller publica el evento "Incremento ±X° → target Y°"
        # al /ui/event_log que la GUI muestra. Aqui no logueamos local.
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

    # ── Loop principal 100Hz (puro spin + render) ────────────────────────────

    def _tick(self):
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0)

        # Drenar eventos pendientes del bus /ui/event_log al log widget.
        # Se hacen aqui porque _log() toca widgets Qt y debe correr en main thread.
        n_events = len(self.node.event_queue)
        if n_events:
            for evt in self.node.event_queue[:n_events]:
                self._log(evt)
            del self.node.event_queue[:n_events]

        n   = self.node
        now = time.monotonic()

        # Timeouts (display only — no acción)
        if n.joy_connected and (now - n.joy_last_seen > JOY_TIMEOUT):
            n.joy_connected = False
            n.joy_x = n.dpad_x = 0.0
            self._joy_log_sent = False

        if n.motor_connected and (now - n.motor_last_seen > MOTOR_TIMEOUT):
            n.motor_connected    = False
            self._motor_log_sent = False
            self._log('Motor / ESP32 desconectado.')

        if n.ctrl_connected and (now - n.ctrl_last_seen > 1.0):
            n.ctrl_connected   = False
            self._ctrl_log_sent = False
            self._log('motion_controller desconectado.')

        # Logs de conexión
        if n.joy_connected and not self._joy_log_sent:
            self._log('Mando conectado.')
            self._joy_log_sent = True
        if n.motor_connected and not self._motor_log_sent:
            self._log('Motor / ESP32 conectado.')
            self._motor_log_sent = True
        if n.ctrl_connected and not self._ctrl_log_sent:
            self._log('motion_controller conectado.')
            self._ctrl_log_sent = True

        # CW/CCW screen buttons (la única lógica de control que sigue en GUI)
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
            self.lbl_estop_banner.setText('  ■ ESTOP ACTIVO — PRESIONAR PARA LIBERAR')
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
            self.lbl_estop_banner.setText('  ⏸ EN PAUSA — PLAY PARA REANUDAR')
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
            self.lbl_estop_banner.setText('  ● SISTEMA OPERATIVO')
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
        """Indicador de link (consistente con _status_html: dot + valor).

        link_ms  None = aún sin medición (boot)
        link_ms  -1.0 = DOWN (timeout)
        link_ms  >0   = round-trip ms; dot verde/amarillo/naranja/rojo segun rango.
        """
        if link_ms is None:
            color, value = '#888', '--'
        elif link_ms < 0:
            color, value = '#cc0000', 'DOWN'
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
        self.lbl_joy.setText(    self._status_html('Mando',   n.joy_connected))
        self.lbl_motor.setText(  self._status_html('Motor',   n.motor_connected))
        self.lbl_encoder.setText(self._status_html('Encoder', n.encoder_connected))
        self._render_link(n.last_link_ms)

        flags = n.encoder_flags
        md = bool(flags & 0x04); mh = bool(flags & 0x02); ml = bool(flags & 0x01)
        if not n.encoder_connected:
            mag_html = '<font color="#888">—</font>'
        elif md and not ml and not mh:
            mag_html = f'<font color="#00cc00">Imán OK</font> AGC={n.encoder_agc}'
        elif ml:
            mag_html = f'<font color="#ff4400">Débil</font> AGC={n.encoder_agc}'
        elif mh:
            mag_html = f'<font color="#ff8800">Fuerte</font> AGC={n.encoder_agc}'
        else:
            mag_html = '<font color="#cc0000">Sin imán</font>'
        self.lbl_mag.setText(mag_html)

        ctrl_color = '#00cc00' if n.ctrl_connected else '#cc0000'
        self.lbl_ctrl_mode.setText(
            f'Controller:&nbsp;<font color="{ctrl_color}">●</font>'
            f'&nbsp;modo&nbsp;<b>{n.ctrl_mode}</b>')

        self.lbl_profile.setText(f'  Perfil: {n.profile_name}')

        # Display passive del joystick (no se actúa, solo se muestra)
        dz = n.profile_deadzone
        dir_str = 'CW►' if n.joy_x > dz else ('◄CCW' if n.joy_x < -dz else '—')
        self.lbl_joy_x.setText(   f'  Stick: {n.joy_x:+.2f}  {dir_str}')
        self.lbl_joy_zone.setText(f'  {self._zone_html(n.joy_x)}')
        dpad_str = '◄CCW' if n.dpad_x < -0.5 else ('CW►' if n.dpad_x > 0.5 else '—')
        self.lbl_dpad.setText(    f'  D-Pad: {dpad_str}')
        # Vel intent recibido (publicado por el router; eco para el operario)
        vel_sign = '+' if n.last_vel_rpm >= 0 else ''
        self.lbl_vel_cmd.setText( f'  Vel:   {vel_sign}{n.last_vel_rpm:.0f} RPM')

    def _render_motor(self, n):
        target_rad = n.ctrl_target_rad if n.ctrl_connected else 0.0
        error_deg = math.degrees(target_rad - n.motor_pos_rad)
        self.lbl_pos_actual.setText(f'  Actual: {self._fmt_pos(n.motor_pos_rad)}')
        self.lbl_pos_target.setText(f'  Obj:    {self._fmt_pos(target_rad)}')
        self.lbl_pos_error.setText( f'  Error:  {error_deg:+.1f}°')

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

    # ── Ciclo de vida ─────────────────────────────────────────────────────────

    def closeEvent(self, event):
        self.ros_timer.stop()
        self.node.destroy_node()
        rclpy.shutdown()
        event.accept()


# ── Entrada principal ─────────────────────────────────────────────────────────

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
