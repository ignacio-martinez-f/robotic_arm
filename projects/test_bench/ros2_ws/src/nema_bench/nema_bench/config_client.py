# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Tunables and limits from system_config: start-up read, deg to rad, hot reload.

READS: self._cfg_client, self._limit_neg_rad, self._limit_pos_rad
WRITES: self._lang, self._limit_neg_rad, self._limit_pos_rad, self._tunables
  (items)
CALLS: self.get_logger (Node), rclpy.spin_until_future_complete
"""

import json
import math

from nema_bench_interfaces.msg import ConfigChange
from nema_bench_interfaces.srv import GetConfig
import rclpy


class ConfigClientMixin:
    """Reads the tunables and limits from system_config and applies hot reloads."""

    # ---- Start-up read ----

    def _load_initial_config(self):
        """
        Read the tunables, the J1 limits and the language from system_config.

        Called once from __init__. If system_config does not answer, the
        defaults stay and a warning is logged: the controller works without it,
        it only loses the persisted values. Expected schema:
          - joints.J1.{limit_neg_deg, limit_pos_deg, goal_tolerance_deg,
                       goal_timeout_s, encoder_alive_timeout_s, ...}
          - system_tuning.{feedback_period_s, state_pub_period_s}
          - ui.language
        Angles are converted from degrees to rad here, at the client boundary.
        """
        # 5 s to tolerate DDS discovery when both nodes start in parallel from the
        # launch file: the service appears after system_config has loaded its file.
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

        # Per-joint J1 (limits and tunables), degrees to rad
        self._apply_joint_config('J1', self._fetch_value('joints', 'J1'))

        # Operator language for /ui/event_log, through the same client
        lang = self._fetch_value('ui', 'language')
        if lang in ('en', 'es'):
            self._lang = lang

        self.get_logger().info(
            f'config loaded: tunables={self._tunables} '
            f'limits=[{math.degrees(self._limit_neg_rad):+.1f}°, '
            f'{math.degrees(self._limit_pos_rad):+.1f}°]')

    def _apply_joint_config(self, joint_key: str, v):
        """
        Copy a joint's dictionary into the limits and tunables, degrees to rad.

        Called by the start-up read and by the hot reload. Only the fields present
        in the dictionary are applied. `joint_key` is informational: only J1 is
        used.
        """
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
        """
        Read one key from system_config, blocking up to 1 s.

        Returns the value decoded from JSON, or None on a timeout, a refusal or
        invalid JSON (each logs a warning). Called only by the start-up read,
        before the executor spins.
        """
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

    # NOT WIRED IN. Nothing calls this. It was meant to read one scalar from
    # system_config straight into a dictionary of tunables, keeping the default
    # when the read fails. Missing: a caller; the start-up read applies each
    # value itself with _fetch_value.
    def _fetch_tunable(self, category: str, key: str, into: dict):
        """Read a scalar from system_config into into[key]; keep it on failure."""
        v = self._fetch_value(category, key)
        if v is not None:
            into[key] = v

    # ---- Hot reload ----

    def _on_config_change(self, msg: ConfigChange):
        """
        Apply a change announced on /system_config/changes.

        Handles system_tuning.{feedback_period_s, state_pub_period_s} and
        joints.J1. A goal in flight is not affected, it holds a snapshot; the
        change applies to the next goal.
        """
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
