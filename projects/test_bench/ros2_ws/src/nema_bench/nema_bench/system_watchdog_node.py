#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
system_watchdog_node.py — Bench supervision and recovery.

No control state. Observation + alerts + recovery + STATUS pipeline.

RESPONSIBILITIES:
  1. Initial convergence timing: on the first sign of life from the
     motion_controller (first /controller_state), it fires a REQ_STATUS to beat
     the micro-ROS transient-local QoS race at agent startup, and times how long
     until valid encoder data arrives. Reports "Connection successful — X.XXs"
     to /ui/event_log.
     NOTE: the firmware reset at system boot is NOT here — it is done by
     reset_p4.sh, invoked from the launcher BEFORE starting the agent. That is
     uniform across USB+WiFi and robust to a stuck XRCE session from a previous
     firmware run.
  2. Link ping (host <-> P4): at 1 Hz it publishes a counter on
     /esp32/link_ping_req; the firmware echoes it back on /esp32/link_ping_resp.
     Measures round-trip and publishes the result (ms) on /esp32/link_ping_ms
     for the GUI. If no reply within LINK_PING_TIMEOUT_S, publishes -1.0
     (link DOWN). Transport-agnostic: works the same over USB serial and WiFi UDP.
  3. STATUS pipeline (intent /ui/intent/refresh_status, Trigger): when the
     operator asks to see the state, the watchdog calls the firmware
     /esp32/refresh_status, waits for the next /control_status with fresh values,
     and emits a STATUS line to /ui/event_log. Falls back after 1 s with cached
     values if the new /control_status does not arrive (Pico stuck or CAN dead).
  4. Auto-recovery on link DOWN: if link_ping_ms reports DOWN for more than
     LINK_DOWN_THRESHOLD_S seconds, it invokes reset_p4.sh with the configured
     transport (parameter 'transport' = usb|wifi). An internal _reset_in_progress
     guard prevents cascading resets during the firmware reboot. A
     RESET_COOLDOWN_S cooldown allows another attempt if recovery fails, without
     manual intervention.

PARAMETERS:
  transport (str, default 'usb'): which mode to pass to reset_p4.sh — 'usb'
    drives DTR/RTS over the serial port, 'wifi' sends a UDP magic packet to the
    P4. Set by the launcher according to the user's transport choice.

ARCHITECTURE:
  Subs (passive observation):
    /controller_state     (ControllerState) — first sign of life from the controller
    /control_status       (ControlStatus)   — encoder state (cache + convergence)
    /esp32/link_ping_resp (std_msgs/UInt32) — counter echo from the P4

  Pub:
    /ui/event_log         (std_msgs/String)  — operator-visible events
    /esp32/link_ping_req  (std_msgs/UInt32)  — periodic counter to the P4
    /esp32/link_ping_ms   (std_msgs/Float32) — round-trip ms for the GUI

  Service client:
    /esp32/refresh_status (std_srvs/Empty)   — force the firmware to re-publish

  Service server:
    /ui/intent/refresh_status (std_srvs/Trigger) — operator asks to see STATUS

  External subprocess:
    reset_p4.sh {usb|wifi}  — the single firmware-reset path
"""
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt32, Float32
from std_srvs.srv import Trigger, Empty as EmptySrv

from nema_bench_interfaces.msg import ControllerState, ControlStatus

from nema_bench.i18n import tr, read_language


# Link ping
LINK_PING_PERIOD_S  = 1.0
LINK_PING_TIMEOUT_S = 2.0

# STATUS pipeline: max time waiting for a fresh /control_status after refresh
STATUS_FRESH_TIMEOUT_S = 1.0

# Auto-recovery. The firmware self-heals the common link failures on its own:
# it rebuilds its micro-ROS session when the agent/ROS 2 nodes restart, and
# re-creates the session at boot. So a reset is the LAST RESORT, only for a P4
# that is genuinely hung (its task is not running, so it cannot self-heal).
# LINK_DOWN_THRESHOLD_S is the grace period that lets the firmware reconnect on
# its own before resorting to a reset; it must be longer than a self-heal cycle
# (stale-session detection + rebuild + DDS rediscovery).
LINK_DOWN_THRESHOLD_S = 10.0   # grace for firmware self-recovery before a reset
RESET_COOLDOWN_S      = 20.0   # max patience for recovery after a reset (>= reboot+reconnect cycle)

class SystemWatchdog(Node):

    def __init__(self):
        super().__init__('system_watchdog')

        # Parameter: active transport (set by the launch file from the
        # launcher's transport menu). 'usb' or 'wifi'.
        self.declare_parameter('transport', 'usb')
        self._transport = self.get_parameter(
            'transport').get_parameter_value().string_value
        if self._transport not in ('usb', 'wifi'):
            self.get_logger().warn(
                f"invalid transport '{self._transport}' — using 'usb'")
            self._transport = 'usb'

        # Parameter: firmware-reset script path. The repo launcher sets this to
        # the repo's own reset_p4.sh (from projects/test_bench/config/paths.env), so auto-recovery
        # uses exactly that one script. Empty (e.g. a bare 'ros2 launch') leaves
        # auto-recovery reset disabled rather than calling a second copy.
        self.declare_parameter('reset_script', '')
        rs = self.get_parameter(
            'reset_script').get_parameter_value().string_value
        self._reset_script = os.path.expanduser(rs) if rs else ''
        if not self._reset_script:
            self.get_logger().warn(
                "no 'reset_script' parameter — auto-recovery reset disabled")

        # Observation subscriptions
        self.create_subscription(ControllerState, 'controller_state',
                                 self._on_controller_state, 10)
        self.create_subscription(ControlStatus, 'control_status',
                                 self._on_control_status, 10)

        # Operator event bus
        self.pub_event_log = self.create_publisher(String, 'ui/event_log', 10)

        # Operator language for the event/STATUS strings (ui.language from
        # system_config; read once at startup, English fallback).
        self._lang = read_language(self)

        # Client to force a firmware /control_status refresh
        self.cli_esp32_refresh = self.create_client(EmptySrv, 'esp32/refresh_status')

        # Service: operator asks to see STATUS (semantic intent)
        self.create_service(Trigger, 'ui/intent/refresh_status',
                            self._srv_refresh_status)

        # Initial sync state
        self._sync_sent      = False
        self._sync_t0        = 0.0
        self._sync_completed = False

        # Encoder cache (parsed from /control_status) to compose STATUS
        self._enc_connected = False
        self._enc_agc       = 0
        self._enc_mag       = 0
        self._enc_flags     = 0

        # STATUS pipeline
        self._status_event_pending = False
        self._status_event_timeout_timer = None

        # Link ping + auto-recovery
        self.pub_ping_req  = self.create_publisher(UInt32,  'esp32/link_ping_req',  10)
        self.pub_ping_ms   = self.create_publisher(Float32, 'esp32/link_ping_ms',   10)
        self.create_subscription(UInt32, 'esp32/link_ping_resp',
                                 self._on_ping_resp, 10)
        self._ping_counter      = 0
        self._ping_pending      = {}
        self._link_down_since   = None      # monotonic time since DOWN began
        self._link_down_notified = False    # "link lost" event already emitted
        self._reset_in_progress = False     # guard during firmware reboot
        self._reset_attempt     = 0         # reconnect attempt counter
        self._reset_t0          = 0.0       # when the last reset was triggered
        self._reset_cooldown_timer = None
        self.create_timer(LINK_PING_PERIOD_S, self._tick_ping)

        self.get_logger().info(
            f'system_watchdog ready — transport={self._transport}, '
            f'reset script={self._reset_script or "(disabled)"}')

    def _publish_event(self, text: str):
        self.pub_event_log.publish(String(data=text))

    def _compose_status_line(self) -> str:
        """Compose the rich STATUS line — Motor:X Enc:Y Magnet:Z AGC=N.
        Motor=OK is inferred from the link being alive (the inverse of DOWN)."""
        f = self._enc_flags
        md, mh, ml = bool(f & 0x04), bool(f & 0x02), bool(f & 0x01)
        if md and not ml and not mh:
            mag_str = tr(self._lang, 'wd_mag_ok')
        elif ml:
            mag_str = tr(self._lang, 'wd_mag_weak')
        elif mh:
            mag_str = tr(self._lang, 'wd_mag_strong')
        else:
            mag_str = tr(self._lang, 'wd_mag_none')
        enc_str = (tr(self._lang, 'wd_enc_ok') if self._enc_connected
                   else tr(self._lang, 'wd_enc_disc'))
        mot_str = (tr(self._lang, 'wd_mot_ok') if not self._reset_in_progress
                   else tr(self._lang, 'wd_mot_reset'))
        return tr(self._lang, 'wd_status').format(
            mot=mot_str, enc=enc_str, mag=mag_str, agc=self._enc_agc)

    # ── Task 1: initial sync (REQ_STATUS) on the first /controller_state ─────

    def _on_controller_state(self, msg: ControllerState):
        if not self._sync_sent and self.cli_esp32_refresh.service_is_ready():
            self._sync_sent = True
            self._sync_t0 = time.monotonic()
            self._publish_event(tr(self._lang, 'wd_syncing'))
            self._do_req_status()

    # ── Task 2: encoder cache + convergence + pending STATUS ─────────────────

    def _on_control_status(self, msg: ControlStatus):
        # Multi-axis schema: index 0 = J1 (single-axis bench).
        # Cast to native types (rosidl arrays are numpy: bool_/uint8/uint16).
        self._enc_connected = bool(msg.encoder_connected[0])
        self._enc_agc       = int(msg.agc[0])
        self._enc_mag       = int(msg.mag[0])
        self._enc_flags     = int(msg.mag_flags[0])
        # placeholder: msg.alarm, msg.alarm_source, msg.estop_physical, msg.tilt_deg

        # Initial convergence
        if (self._sync_sent and not self._sync_completed
                and self._enc_connected):
            self._sync_completed = True
            elapsed = time.monotonic() - self._sync_t0
            self._publish_event(tr(self._lang, 'wd_conn_ok').format(secs=elapsed))

        # STATUS pipeline: fresh caches → emit
        if self._status_event_pending:
            self._status_event_pending = False
            if self._status_event_timeout_timer is not None:
                self._status_event_timeout_timer.cancel()
                self._status_event_timeout_timer = None
            self._publish_event(self._compose_status_line())

    # ── Task 3: link ping + auto-recovery on sustained DOWN ──────────────────

    def _tick_ping(self):
        """Emit a counter and drop expired pendings. Detect a sustained link
        DOWN and trigger auto-recovery via reset_p4.sh."""
        now = time.monotonic()
        stale = [n for n, t in self._ping_pending.items()
                 if (now - t) > LINK_PING_TIMEOUT_S]
        if stale:
            for n in stale:
                del self._ping_pending[n]
            self.pub_ping_ms.publish(Float32(data=-1.0))
            # Give the firmware time to self-heal first (it rebuilds its session
            # on agent/node restarts). Only if the link stays DOWN past the grace
            # period — meaning the P4 is genuinely hung and cannot self-heal — do
            # we fall back to a reset.
            if not self._reset_in_progress:
                if self._link_down_since is None:
                    self._link_down_since = now
                    if not self._link_down_notified:
                        self._link_down_notified = True
                        self._publish_event(tr(self._lang, 'wd_link_lost').format(
                            secs=LINK_DOWN_THRESHOLD_S))
                elif (now - self._link_down_since) > LINK_DOWN_THRESHOLD_S:
                    self._link_down_since = None
                    self._trigger_auto_reset()

        # Send a new request
        self._ping_counter = (self._ping_counter + 1) & 0xFFFFFFFF
        self._ping_pending[self._ping_counter] = now
        self.pub_ping_req.publish(UInt32(data=self._ping_counter))

    def _on_ping_resp(self, msg: UInt32):
        t_sent = self._ping_pending.pop(msg.data, None)
        if t_sent is None:
            return
        dt_ms = (time.monotonic() - t_sent) * 1000.0
        self.pub_ping_ms.publish(Float32(data=dt_ms))
        # Link recovered: clear auto-recovery state + notify
        self._link_down_since = None
        if self._link_down_notified:
            self._link_down_notified = False
            if not self._reset_in_progress:
                # Recovered on its own (no reset was triggered)
                self._publish_event(tr(self._lang, 'wd_link_recovered'))
        if self._reset_in_progress:
            self._reset_in_progress = False
            if self._reset_cooldown_timer is not None:
                self._reset_cooldown_timer.cancel()
                self._reset_cooldown_timer = None
            recovery_s = time.monotonic() - self._reset_t0
            self._publish_event(tr(self._lang, 'wd_link_recov_reset').format(
                n=self._reset_attempt, secs=recovery_s))

    def _trigger_auto_reset(self):
        """Last-resort recovery for a genuinely hung P4: invoke reset_p4.sh with
        the configured transport (non-blocking). Reached only after the firmware
        failed to self-heal within the grace period. No-op if no reset_script was
        configured (then a hung P4 is reported but not reset)."""
        if not self._reset_script:
            return
        self._reset_in_progress = True
        self._reset_attempt += 1
        self._reset_t0 = time.monotonic()
        self._sync_sent      = False   # re-arm the initial sync after recovery
        self._sync_completed = False
        self._publish_event(tr(self._lang, 'wd_auto_reconnect').format(
            n=self._reset_attempt, transport=self._transport))
        self.get_logger().warn(
            f'Auto-recovery #{self._reset_attempt}: '
            f'invoking {self._reset_script} {self._transport}')
        try:
            subprocess.Popen([self._reset_script, self._transport],
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            self.get_logger().error(
                f'reset_p4.sh not found at {self._reset_script}')
            self._publish_event(tr(self._lang, 'wd_reset_notfound'))
            self._reset_in_progress = False
            return
        # Cooldown: if the link does not recover within RESET_COOLDOWN_S, allow
        # another attempt (degradation, not a permanent lock).
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
        self._reset_cooldown_timer = self.create_timer(
            RESET_COOLDOWN_S, self._clear_reset_in_progress)

    def _clear_reset_in_progress(self):
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
            self._reset_cooldown_timer = None
        if self._reset_in_progress:
            self._reset_in_progress = False
            self._publish_event(tr(self._lang, 'wd_reconnect_failed').format(
                n=self._reset_attempt, secs=RESET_COOLDOWN_S))

    # ── Task 4: STATUS pipeline (operator intent) ────────────────────────────

    def _srv_refresh_status(self, request, response):
        self._do_req_status()
        response.success = True
        response.message = 'requested'
        return response

    def _do_req_status(self):
        if self.cli_esp32_refresh.service_is_ready():
            self.cli_esp32_refresh.call_async(EmptySrv.Request())
        self._status_event_pending = True
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
        self._status_event_timeout_timer = self.create_timer(
            STATUS_FRESH_TIMEOUT_S, self._status_event_timeout_cb)

    def _status_event_timeout_cb(self):
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
            self._status_event_timeout_timer = None
        if self._status_event_pending:
            self._status_event_pending = False
            self._publish_event(
                self._compose_status_line() + ' [cached, no refresh]')


def main(args=None):
    rclpy.init(args=args)
    node = SystemWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
