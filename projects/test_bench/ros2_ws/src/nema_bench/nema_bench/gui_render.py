# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Painting the cached state on the widgets, once per tick.

Every method reads what NemaNode cached (passed in as `n`, or self.node) and
sets text, colours and values on widgets; nothing is sent and nothing is stored.
Colours: green is healthy, yellow/orange is degraded, red is down or ESTOP,
grey is unknown.

READS: self.btn_estop, self.btn_play, self.lbl_ctrl_mode, self.lbl_dpad,
  self.lbl_encoder, self.lbl_estop_banner, self.lbl_joy, self.lbl_joy_x,
  self.lbl_joy_zone, self.lbl_link, self.lbl_mag, self.lbl_motor,
  self.lbl_pos_actual, self.lbl_pos_error, self.lbl_pos_target,
  self.lbl_profile, self.lbl_slider, self.lbl_vel_cmd, self.node, self.pos_bar,
  self.slider
WRITES: none
CALLS: self._t (NemaGui)
"""

import math

from .gui_range import MAX_POS_RAD
from .gui_ros import FALLBACK_ZONES


class RenderMixin:
    """Paints the cached state on the widgets."""

    # ---- Text builders ----

    def _status_html(self, label: str, connected: bool) -> str:
        """Return "label: dot OK/Disconnected" as rich text, green or red."""
        color = '#00cc00' if connected else '#cc0000'
        text = self._t('st_ok') if connected else self._t('st_disconnected')
        return f'{label}:&nbsp;<font color="{color}">●</font>&nbsp;{text}'

    @staticmethod
    def _fmt_pos(rad: float) -> str:
        """Format an angle as degrees and radians."""
        return f'{math.degrees(rad):+7.1f}°&nbsp;({rad:+.3f} rad)'

    def _zone_html(self, joy_x: float) -> str:
        """
        Return the stick zone (dead zone, or Z1 to Z6 with its speed) as rich text.

        It uses the dead zone and the zones of the active router profile, or the
        fallback zones while the profile has none.
        """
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

    # ---- Safety banner and buttons ----

    def _render_safety(self, n):
        """Paint the banner and the ESTOP and PLAY buttons for ESTOP, paused or operational."""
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

    # ---- Link, connections, encoder, controller and gamepad ----

    def _render_link(self, link_ms):
        """
        Paint the link indicator: a dot and the round trip, like _status_html.

        link_ms is None before the first measurement, -1.0 when the link is down
        (ping timeout), otherwise the round trip [ms]. The dot is green below
        50 ms, yellow below 200 ms, orange below 500 ms and red above.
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
        """Paint the connection labels, the magnet, the controller mode and the gamepad."""
        self.lbl_joy.setText(self._status_html(self._t('st_gamepad'), n.joy_connected))
        self.lbl_motor.setText(self._status_html(self._t('st_motor'), n.motor_connected))
        self.lbl_encoder.setText(self._status_html(self._t('st_encoder'), n.encoder_connected))
        self._render_link(n.last_link_ms)

        flags = n.encoder_flags
        # AS5600 status bits: 0x04 magnet detected, 0x02 too strong, 0x01 too weak.
        md = bool(flags & 0x04)
        mh = bool(flags & 0x02)
        ml = bool(flags & 0x01)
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

        # Passive display of the joystick (shown, never acted on)
        dz = n.profile_deadzone
        dir_str = 'CW►' if n.joy_x > dz else ('◄CCW' if n.joy_x < -dz else '—')
        self.lbl_joy_x.setText(f'  {self._t("lbl_stick")}: {n.joy_x:+.2f}  {dir_str}')
        self.lbl_joy_zone.setText(f'  {self._zone_html(n.joy_x)}')
        dpad_str = '◄CCW' if n.dpad_x < -0.5 else ('CW►' if n.dpad_x > 0.5 else '—')
        self.lbl_dpad.setText(f'  {self._t("lbl_dpad")}: {dpad_str}')
        # Last velocity intent received (published by the router), echoed for the operator
        vel_sign = '+' if n.last_vel_rpm >= 0 else ''
        self.lbl_vel_cmd.setText(f'  {self._t("lbl_vel")}:   {vel_sign}{n.last_vel_rpm:.0f} RPM')

    # ---- Motor position and slider ----

    def _render_motor(self, n):
        """Paint the actual and target positions, the error and the position bar."""
        target_rad = n.ctrl_target_rad if n.ctrl_connected else 0.0
        error_deg = math.degrees(target_rad - n.motor_pos_rad)
        self.lbl_pos_actual.setText(
            f'  {self._t("mtr_current")}: {self._fmt_pos(n.motor_pos_rad)}')
        self.lbl_pos_target.setText(f'  {self._t("mtr_target")}:  {self._fmt_pos(target_rad)}')
        self.lbl_pos_error.setText(f'  {self._t("mtr_error")}:   {error_deg:+.1f}°')

        bar_val = max(-100, min(100, int(n.motor_pos_rad / MAX_POS_RAD * 100)))
        abs_pct = abs(bar_val)
        bar_color = '#00aa44' if abs_pct < 50 else ('#ff8800' if abs_pct < 80 else '#cc2200')
        self.pos_bar.setStyleSheet(
            'QProgressBar { border: 1px solid #555; border-radius: 3px; background: #222; }'
            f'QProgressBar::chunk {{ background: {bar_color}; border-radius: 2px; }}')
        self.pos_bar.setValue(bar_val)

    def _sync_slider_with_target(self, n):
        """Move the slider to the controller's target unless the operator is dragging it."""
        if not self.slider.isSliderDown() and n.ctrl_connected:
            t = n.ctrl_target_rad
            self.slider.blockSignals(True)
            self.slider.setValue(int(t / MAX_POS_RAD * 100))
            self.slider.blockSignals(False)
            self.lbl_slider.setText(
                f'  {math.degrees(t):+.1f}°  ({t:+.3f} rad)')
