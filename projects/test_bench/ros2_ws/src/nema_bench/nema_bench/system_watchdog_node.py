#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
system_watchdog: link supervision, automatic firmware reset and the STATUS line.

It holds no control state: it observes, warns and recovers.

WHY IT EXISTS
  Supervision must not depend on the controller or on the firmware being alive,
  so it is a node of its own. It is the only caller of the firmware reset
  (reset_p4.sh), and the only place that composes the STATUS line for the
  operator. The launcher does not reset the firmware.

WHAT IT READS
  /controller_state      (ControllerState)  the first message is the first sign of
                         life of the controller; it starts the connection timing.
  /control_status        (ControlStatus, default QoS)  encoder connected, AGC and
                         magnet flags, cached to compose the STATUS line.
  /esp32/link_ping_resp  (std_msgs/UInt32)  the counter the firmware echoes.

WHAT IT PUBLISHES
  /esp32/link_ping_req   (std_msgs/UInt32)  a counter, every LINK_PING_PERIOD_S.
  /esp32/link_ping_ms    (std_msgs/Float32) round trip in ms; -1.0 while a request
                         goes unanswered. The controller and the panel read it.
  /ui/event_log          (std_msgs/String)  link lost and recovered, automatic
                         reset, "Connection successful" and the STATUS line.

WHAT IT SERVES
  /ui/intent/refresh_status (std_srvs/Trigger)  the operator asks for the STATUS
                         line. It always answers success; the line comes later.

WHAT IT CALLS
  /esp32/refresh_status  (std_srvs/Empty)  makes the firmware publish
                         /control_status again.
  /system_config/get     (GetConfig)  once at start-up, through read_language
                         (i18n.py), for ui.language.
  reset_p4.sh <transport>  a subprocess, started without waiting for it, when the
                         link has been down for more than LINK_DOWN_THRESHOLD_S.

ROS PARAMETERS
  transport     (string, default 'usb')  'usb' or 'wifi': the mode passed to the
                reset script. 'usb' drives DTR/RTS over the serial port, 'wifi'
                sends a UDP magic packet. Anything else logs a warning and uses
                'usb'. The launch file sets it from the launcher's choice.
  reset_script  (string, default empty)  path of reset_p4.sh. Empty disables the
                automatic reset and a warning says so. The launch file sets it
                from RESET_SCRIPT of config/paths.env.

WHAT IT DOES NOT DO
  It does not stop the motor and does not engage the ESTOP when the link drops:
  that decision is not made anywhere. It does not reset the firmware at start-up.
"""

import os
import subprocess
import time

from nema_bench.i18n import read_language, tr
from nema_bench_interfaces.msg import ControllerState, ControlStatus
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String, UInt32
from std_srvs.srv import Empty as EmptySrv, Trigger

# Period of the link ping request [s]. A short period keeps the detection of a
# lost link fast; it must stay well under LINK_PING_TIMEOUT_S.
LINK_PING_PERIOD_S = 1.0
# Time after which a request without an answer is dropped and -1.0 published [s].
LINK_PING_TIMEOUT_S = 2.0

# Longest wait for a fresh /control_status after a STATUS refresh [s]. After it
# the line is composed from the cached values.
STATUS_FRESH_TIMEOUT_S = 1.0

# Automatic recovery. The firmware repairs the common link failures by itself: it
# rebuilds its micro-ROS session when the agent or the ROS 2 nodes restart, and
# creates the session at boot. A reset is therefore the last resort, for a P4
# that is hung (its task does not run, so it cannot repair itself).
# Grace period before a reset [s]. It must be longer than one repair cycle
# (stale-session detection, rebuild and DDS rediscovery).
LINK_DOWN_THRESHOLD_S = 10.0
# After a reset, time to wait for the link before another attempt is allowed [s].
# It must cover the reboot plus the reconnection.
RESET_COOLDOWN_S = 20.0


class SystemWatchdog(Node):
    """The watchdog node: wiring here, then one titled block per responsibility."""

    # ---- Wiring: parameters, subscriptions, publishers, service, clients, timer ----
    def __init__(self):
        super().__init__('system_watchdog')

        # Parameter: active transport, set by the launch file from the launcher's
        # transport menu. 'usb' or 'wifi'.
        self.declare_parameter('transport', 'usb')
        self._transport = self.get_parameter(
            'transport').get_parameter_value().string_value
        if self._transport not in ('usb', 'wifi'):
            self.get_logger().warn(
                f"invalid transport '{self._transport}' — using 'usb'")
            self._transport = 'usb'

        # Parameter: path of the firmware-reset script. The launcher sets it to the
        # bench's own reset_p4.sh (RESET_SCRIPT in projects/test_bench/config/
        # paths.env), so the automatic reset uses exactly that script. Empty (a
        # bare 'ros2 launch') disables the reset instead of guessing a path.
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

        # Operator language for the event and STATUS lines (ui.language of
        # system_config; read once at start-up, English if it cannot be read).
        self._lang = read_language(self)

        # Client that makes the firmware publish /control_status again
        self.cli_esp32_refresh = self.create_client(EmptySrv, 'esp32/refresh_status')

        # Service: the operator asks for the STATUS line
        self.create_service(Trigger, 'ui/intent/refresh_status',
                            self._srv_refresh_status)

        # Connection timing state: request sent, when, and whether it completed
        self._sync_sent = False
        self._sync_t0 = 0.0
        self._sync_completed = False

        # Encoder cache, filled from /control_status to compose the STATUS line
        self._enc_connected = False
        self._enc_agc = 0
        self._enc_mag = 0
        self._enc_flags = 0

        # STATUS line: waiting for a fresh /control_status, and the timer that
        # gives up after STATUS_FRESH_TIMEOUT_S
        self._status_event_pending = False
        self._status_event_timeout_timer = None

        # Link ping and automatic recovery
        self.pub_ping_req = self.create_publisher(UInt32, 'esp32/link_ping_req', 10)
        self.pub_ping_ms = self.create_publisher(Float32, 'esp32/link_ping_ms', 10)
        self.create_subscription(UInt32, 'esp32/link_ping_resp',
                                 self._on_ping_resp, 10)
        self._ping_counter = 0
        self._ping_pending = {}  # counter -> monotonic time the request was sent
        self._link_down_since = None  # monotonic time the link went down
        self._link_down_notified = False  # "link lost" already announced
        self._reset_in_progress = False  # guard while the firmware reboots
        self._reset_attempt = 0  # number of the reconnect attempt
        self._reset_t0 = 0.0  # monotonic time of the last reset
        self._reset_cooldown_timer = None
        self.create_timer(LINK_PING_PERIOD_S, self._tick_ping)

        self.get_logger().info(
            f'system_watchdog ready — transport={self._transport}, '
            f'reset script={self._reset_script or "(disabled)"}')

    # ---- Operator events ----

    def _publish_event(self, text: str):
        """Publish one operator-facing line on /ui/event_log."""
        self.pub_event_log.publish(String(data=text))

    def _compose_status_line(self) -> str:
        """
        Compose the STATUS line: motor, encoder, magnet and AGC.

        The motor shows OK unless a reset is in progress. The magnet comes from the
        AS5600 flags (0x04 detected, 0x02 too strong, 0x01 too weak).
        """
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

    # ---- Connection timing: first /controller_state ----

    def _on_controller_state(self, msg: ControllerState):
        """
        Start the connection timing on the first /controller_state.

        Called for every message; acts once, when /esp32/refresh_status is ready.
        It asks for a STATUS refresh, which beats the transient-local QoS race of
        micro-ROS at agent start-up, and logs that it is syncing.
        """
        if not self._sync_sent and self.cli_esp32_refresh.service_is_ready():
            self._sync_sent = True
            self._sync_t0 = time.monotonic()
            self._publish_event(tr(self._lang, 'wd_syncing'))
            self._do_req_status()

    # ---- Encoder cache, connection time and pending STATUS ----

    def _on_control_status(self, msg: ControlStatus):
        """
        Cache the encoder state and finish what waits for a fresh /control_status.

        Called for every message. It logs "Connection successful" with the elapsed
        time the first time the encoder shows connected after the timing started,
        and emits the STATUS line if one is pending.
        """
        # The arrays are per axis: index 0 is J1, the only axis of the bench.
        # They are cast to native types because the rosidl arrays are numpy.
        self._enc_connected = bool(msg.encoder_connected[0])
        self._enc_agc = int(msg.agc[0])
        self._enc_mag = int(msg.mag[0])
        self._enc_flags = int(msg.mag_flags[0])
        # msg.alarm, msg.alarm_source, msg.estop_physical and msg.tilt_deg are not
        # read.

        # Connection timing
        if (self._sync_sent and not self._sync_completed
                and self._enc_connected):
            self._sync_completed = True
            elapsed = time.monotonic() - self._sync_t0
            self._publish_event(tr(self._lang, 'wd_conn_ok').format(secs=elapsed))

        # A STATUS line is pending: the cache is fresh now, so emit it
        if self._status_event_pending:
            self._status_event_pending = False
            if self._status_event_timeout_timer is not None:
                self._status_event_timeout_timer.cancel()
                self._status_event_timeout_timer = None
            self._publish_event(self._compose_status_line())

    # ---- Link ping ----

    def _tick_ping(self):
        """
        Send one ping request and drop the expired ones; timer, every LINK_PING_PERIOD_S.

        Each request that went unanswered for LINK_PING_TIMEOUT_S publishes -1.0
        and counts toward a sustained DOWN, which starts the automatic reset.
        """
        now = time.monotonic()
        stale = [n for n, t in self._ping_pending.items()
                 if (now - t) > LINK_PING_TIMEOUT_S]
        if stale:
            for n in stale:
                del self._ping_pending[n]
            self.pub_ping_ms.publish(Float32(data=-1.0))
            # The firmware gets time to repair itself first (it rebuilds its
            # session when the agent or the nodes restart). Only if the link
            # stays down past the grace period, which means the P4 is hung and
            # cannot repair itself, is a reset triggered.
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
        """
        Publish the round trip [ms] of an answered ping and clear the DOWN state.

        Called for every /esp32/link_ping_resp. An unknown counter (already
        dropped) is ignored. It logs the recovery, either on its own or after a
        reset.
        """
        t_sent = self._ping_pending.pop(msg.data, None)
        if t_sent is None:
            return
        dt_ms = (time.monotonic() - t_sent) * 1000.0
        self.pub_ping_ms.publish(Float32(data=dt_ms))
        # The link answered: clear the recovery state and tell the operator
        self._link_down_since = None
        if self._link_down_notified:
            self._link_down_notified = False
            if not self._reset_in_progress:
                # Recovered on its own, no reset was triggered
                self._publish_event(tr(self._lang, 'wd_link_recovered'))
        if self._reset_in_progress:
            self._reset_in_progress = False
            if self._reset_cooldown_timer is not None:
                self._reset_cooldown_timer.cancel()
                self._reset_cooldown_timer = None
            recovery_s = time.monotonic() - self._reset_t0
            self._publish_event(tr(self._lang, 'wd_link_recov_reset').format(
                n=self._reset_attempt, secs=recovery_s))

    # ---- Automatic reset ----

    def _trigger_auto_reset(self):
        """
        Run reset_p4.sh <transport> without waiting; the last resort for a hung P4.

        Called by `_tick_ping` after LINK_DOWN_THRESHOLD_S of link down. Does
        nothing if no reset_script was configured: a hung P4 is then reported but
        not reset. It re-arms the connection timing and starts the cooldown.
        """
        if not self._reset_script:
            return
        self._reset_in_progress = True
        self._reset_attempt += 1
        self._reset_t0 = time.monotonic()
        self._sync_sent = False  # re-arm the connection timing for the recovery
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
        # Cooldown: if the link does not recover within RESET_COOLDOWN_S, another
        # attempt is allowed. A failed reset degrades, it does not lock the guard.
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
        self._reset_cooldown_timer = self.create_timer(
            RESET_COOLDOWN_S, self._clear_reset_in_progress)

    def _clear_reset_in_progress(self):
        """Lift the reset guard when the cooldown ends without a recovery; a timer."""
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
            self._reset_cooldown_timer = None
        if self._reset_in_progress:
            self._reset_in_progress = False
            self._publish_event(tr(self._lang, 'wd_reconnect_failed').format(
                n=self._reset_attempt, secs=RESET_COOLDOWN_S))

    # ---- STATUS line ----

    def _srv_refresh_status(self, request, response):
        """Serve /ui/intent/refresh_status: ask for a refresh; always answers success."""
        self._do_req_status()
        response.success = True
        response.message = 'requested'
        return response

    def _do_req_status(self):
        """
        Ask the firmware for a /control_status refresh and arm the STATUS line.

        Called by the service and by the connection timing. The line is emitted by
        `_on_control_status`, or by `_status_event_timeout_cb` if the refresh does
        not arrive.
        """
        if self.cli_esp32_refresh.service_is_ready():
            self.cli_esp32_refresh.call_async(EmptySrv.Request())
        self._status_event_pending = True
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
        self._status_event_timeout_timer = self.create_timer(
            STATUS_FRESH_TIMEOUT_S, self._status_event_timeout_cb)

    def _status_event_timeout_cb(self):
        """Emit the STATUS line from the cache, marked, when no refresh arrived."""
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
            self._status_event_timeout_timer = None
        if self._status_event_pending:
            self._status_event_pending = False
            self._publish_event(
                self._compose_status_line() + ' [cached, no refresh]')


def main(args=None):
    """Start the node and spin it until shutdown."""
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
