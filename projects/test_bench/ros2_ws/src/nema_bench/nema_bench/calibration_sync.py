# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Mirror the encoder zero reported in /control_status into system_config.

READS: self._cfg_set_client, self._enc_zero, self._enc_zsrc
WRITES: self._enc_zero, self._enc_zsrc
CALLS: self.get_logger (Node)
"""

import json

from nema_bench_interfaces.msg import ControlStatus
from nema_bench_interfaces.srv import SetConfig


class CalibrationSyncMixin:
    """Reads /control_status and writes the encoder zero to system_config."""

    # ---- Encoder zero mirror ----

    def _on_status(self, msg: ControlStatus):
        """
        Mirror a change of the encoder zero from /control_status; called per message.

        Uses only `raw_zero` and `calib_source`. The rest of the encoder state
        (agc, mag, flags, connected) is the watchdog's, for the STATUS line. The
        alarm, alarm_source, estop_physical and tilt_deg fields are not read. The
        arrays are per axis: index 0 is J1, the only axis of the bench.
        """
        # int() is required: the rosidl arrays deserialize to numpy types, and
        # json.dumps in _sync_calibration_to_config cannot serialize them.
        zero = int(msg.raw_zero[0])
        zsrc = int(msg.calib_source[0])
        if zero != self._enc_zero or zsrc != self._enc_zsrc:
            self._enc_zero = zero
            self._enc_zsrc = zsrc
            self._sync_calibration_to_config('J1', zero, zsrc)

    def _sync_calibration_to_config(self, joint_key: str, raw_zero: int,
                                    source_int: int):
        """
        Write calibration.<joint_key> to system_config, persisted.

        `source_int` is 0 (button), 1 (serial) or 0xFF (none). The Pico's flash is
        the authority; the YAML is a readable copy for the operator and for tools
        (backup, git diff). Skipped, with a debug line, if /system_config/set is
        not ready.
        """
        from datetime import datetime, timezone
        src_str = {0: 'btn', 1: 'ser', 0xFF: 'none'}.get(
            source_int, f'unknown({source_int})')
        if not self._cfg_set_client.service_is_ready():
            self.get_logger().debug(
                f'sync calibration {joint_key}: config_server not ready, skipping')
            return
        req = SetConfig.Request()
        req.category = 'calibration'
        req.key = joint_key
        req.value_json = json.dumps({
            'raw_zero': raw_zero,
            'source': src_str,
            'timestamp': datetime.now(timezone.utc).isoformat(),
        })
        req.persist = True
        future = self._cfg_set_client.call_async(req)
        future.add_done_callback(
            lambda f, jk=joint_key, rz=raw_zero, ss=src_str:
                self._on_calib_synced(f, jk, rz, ss))

    def _on_calib_synced(self, future, jk: str, rz: int, ss: str):
        """Log the answer of system_config to the calibration write; a callback."""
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
