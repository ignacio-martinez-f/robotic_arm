# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Building the widgets of the window.

The window is one column: title, SAFETY (banner, ESTOP, PLAY), STATUS (link,
connections, encoder, magnet, controller mode, move progress), GAMEPAD (the
passive display), MOTOR (positions and the position bar), MANUAL CONTROL
(slider, angle field, CW/CCW, HOME/ZERO/STATUS) and the LOG. Every text goes
through self._t.

READS: none of its own state. It configures the widgets it has just created.
WRITES: self.angle_input, self.btn_ccw, self.btn_cw, self.btn_estop,
  self.btn_play, self.lbl_ctrl_mode, self.lbl_dpad, self.lbl_encoder,
  self.lbl_estop_banner, self.lbl_joy, self.lbl_joy_x, self.lbl_joy_zone,
  self.lbl_link, self.lbl_mag, self.lbl_motor, self.lbl_pos_actual,
  self.lbl_pos_error, self.lbl_pos_target, self.lbl_profile, self.lbl_slider,
  self.lbl_vel_cmd, self.log, self.move_progress, self.pos_bar, self.slider
CALLS: self._log (NemaGui), self._t (NemaGui), self.setCentralWidget and
  self.setWindowTitle (QMainWindow); the handlers of CommandsMixin as signal
  targets: self._on_angle_input, self._on_estop_clicked, self._on_fine_press,
  self._on_fine_release, self._on_home, self._on_play_clicked,
  self._on_req_status, self._on_slider_committed, self._on_slider_dragged,
  self._on_zero
"""

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QFrame, QHBoxLayout, QLabel, QLineEdit, QProgressBar, QPushButton, QSlider,
    QTextEdit, QVBoxLayout, QWidget,
)


class LayoutMixin:
    """Builds the widgets of the window once, at start-up."""

    # ---- Small builders ----

    def _sep(self):
        """Return a horizontal separator line."""
        f = QFrame()
        f.setFrameShape(QFrame.HLine)
        f.setFrameShadow(QFrame.Sunken)
        return f

    def _header(self, text):
        """Return a bold section header label."""
        label = QLabel(text)
        label.setFont(QFont('Monospace', 8, QFont.Bold))
        return label

    # ---- The window ----

    def _build_ui(self):
        """Create every widget and layout of the window and connect its signals."""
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

        # ---- SAFETY ----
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

        # ---- STATUS ----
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
        self.lbl_joy = QLabel()
        self.lbl_joy.setTextFormat(Qt.RichText)
        self.lbl_motor = QLabel()
        self.lbl_motor.setTextFormat(Qt.RichText)
        self.lbl_joy.setFont(QFont('Monospace', 8))
        self.lbl_motor.setFont(QFont('Monospace', 8))
        status_row1.addWidget(self.lbl_joy)
        status_row1.addWidget(self.lbl_motor)
        lay.addLayout(status_row1)

        status_row2 = QHBoxLayout()
        self.lbl_encoder = QLabel()
        self.lbl_encoder.setTextFormat(Qt.RichText)
        self.lbl_mag = QLabel()
        self.lbl_mag.setTextFormat(Qt.RichText)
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

        # ---- GAMEPAD (passive display) ----
        lay.addWidget(self._header(self._t('hdr_gamepad')))
        self.lbl_profile = QLabel()
        self.lbl_profile.setFont(QFont('Monospace', 7))
        self.lbl_profile.setStyleSheet('color: #888;')
        lay.addWidget(self.lbl_profile)
        self.lbl_joy_x = QLabel()
        self.lbl_joy_zone = QLabel()
        self.lbl_dpad = QLabel()
        self.lbl_vel_cmd = QLabel()
        self.lbl_joy_zone.setTextFormat(Qt.RichText)
        for w in [self.lbl_joy_x, self.lbl_joy_zone, self.lbl_dpad, self.lbl_vel_cmd]:
            w.setFont(QFont('Monospace', 8))
            lay.addWidget(w)
        lay.addWidget(self._sep())

        # ---- MOTOR ----
        lay.addWidget(self._header(self._t('hdr_motor')))
        self.lbl_pos_actual = QLabel()
        self.lbl_pos_actual.setTextFormat(Qt.RichText)
        self.lbl_pos_target = QLabel()
        self.lbl_pos_target.setTextFormat(Qt.RichText)
        self.lbl_pos_error = QLabel()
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

        # ---- MANUAL CONTROL ----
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
        self.btn_ccw.pressed.connect(lambda: self._on_fine_press('ccw'))
        self.btn_ccw.released.connect(lambda: self._on_fine_release('ccw'))
        self.btn_cw = QPushButton(self._t('btn_cw'))
        self.btn_cw.setFont(QFont('Monospace', 10, QFont.Bold))
        self.btn_cw.setFixedHeight(34)
        self.btn_cw.pressed.connect(lambda: self._on_fine_press('cw'))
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
