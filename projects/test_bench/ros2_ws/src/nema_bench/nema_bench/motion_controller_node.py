#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
motion_controller: the only node that gives commands to the NEMA23 firmware.

It holds the ESTOP / PAUSE / OPERATIONAL state machine, the velocity/position
mutex and the move limits. It checks the intents that the panel and the gamepad
send, and turns them into plain commands for the firmware.

WHY IT EXISTS
  The panel and the input router are only clients: they decide nothing. One node
  owns the state and the limits, so every client sees the same ESTOP, the same
  PAUSE and the same refusal reasons, and the firmware gets a single command
  source.

WHAT IT READS
  /joint_states           (sensor_msgs/JointState)  motor angle, from the firmware.
  /control_status         (ControlStatus, transient local, depth 1)  only the
                          encoder zero and its source, to mirror them (see
                          calibration_sync.py).
  /esp32/link_ping_ms     (std_msgs/Float32)  round trip of the link ping from
                          the watchdog, -1.0 when the link is down. Cached only;
                          nothing reads the cache (see firmware_link.py).
  /ui/intent/velocity     (std_msgs/Float32)  signed RPM, about 50 Hz while the
                          stick is out of its dead zone.
  /system_config/changes  (ConfigChange, transient local, depth 10)  tunables and
                          J1 limits, applied to the next goal.

WHAT IT PUBLISHES
  /cmd_vel_target  (std_msgs/Float32)  RPM for the firmware, a stream.
  /controller_state  (ControllerState)  estop, paused, mode and the two targets,
                     every state_pub_period_s (20 Hz by default).
  /ui/event_log    (std_msgs/String)  the operator-facing line of each handler,
                   in the language of ui.language; a line equal to the previous
                   one is dropped.

WHAT IT SERVES
  /ui/intent/safety           (SafetyAction)  ESTOP engage/release/toggle, PLAY
                              toggle, ZERO. REQ_STATUS is refused: the STATUS line
                              belongs to the watchdog.
  /ui/intent/pos_incr         (PositionIncrement)  move by a delta from the current
                              target, clamped to the limits.
  /ui/intent/move_to_position (MoveToPosition action)  absolute move in rad, with
                              feedback, cancel and preemption.
  /motion_controller/get_state (GetControllerState)  snapshot of the state, for
                              tests and debugging.

WHAT IT CALLS
  /esp32/set_position_target  (Esp32SetPositionTarget)  target in rad.
  /esp32/set_estop            (std_srvs/SetBool)        engage or release the latch.
  /esp32/zero_encoder         (std_srvs/Trigger)        re-zero the encoder.
  /system_config/get          (GetConfig)  tunables, limits and language at start.
  /system_config/set          (SetConfig)  writes calibration.J1.

ROS PARAMETERS
  None. Tunables and limits come from system_config (config_client.py).

WHAT IT DOES NOT DO
  It does not compose the STATUS line, ping the link or reset the firmware: that
  is system_watchdog. It does not read the gamepad: that is input_router. It does
  not react to a lost link, and it does not apply the move limits to the velocity
  stream; the firmware has its own limit.

WHERE THINGS ARE
  controller_states.py   names of the motor modes and of the three system states.
  config_client.py       tunables and limits from system_config: read, hot reload.
  safety.py              the state machine and the ui/intent/safety service.
  jog.py                 the velocity stream and the ui/intent/pos_incr service.
  move_action.py         the MoveToPosition action: accept, preempt, run, brake.
  firmware_link.py       calls to the firmware, position target, link caches.
  calibration_sync.py    mirrors the encoder zero from /control_status.
  state_report.py        /controller_state, its pull service and /ui/event_log.
"""

import math
import threading

from nema_bench_interfaces.action import MoveToPosition
from nema_bench_interfaces.msg import ConfigChange, ControllerState, ControlStatus
from nema_bench_interfaces.srv import (
    Esp32SetPositionTarget, GetConfig, GetControllerState, PositionIncrement,
    SafetyAction, SetConfig,
)
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger

from .calibration_sync import CalibrationSyncMixin
from .config_client import ConfigClientMixin
from .controller_states import MODE_IDLE, ST_OPERATIONAL
from .firmware_link import FirmwareLinkMixin
from .jog import JogMixin
from .move_action import MoveActionMixin
from .safety import SafetyMixin
from .state_report import StateReportMixin


# Values used when system_config does not answer at start-up. They are in rad and
# seconds: system_config stores angles in degrees and config_client.py converts.
# The per-joint ones are read from joints.J1, the two periods from system_tuning.
DEFAULT_TUNABLES = {
    # Distance to the target below which a move counts as completed [rad].
    # About 1.15 deg: the encoder resolution is finer, the motor settles within it.
    'goal_tolerance_rad': 0.02,
    # Time after which a move gives up [s]. Long enough for a full-range move.
    'goal_timeout_s': 15.0,
    # Time without a link ping after which the motor would count as
    # disconnected [s]. Read by _motor_is_connected, which nothing calls.
    'encoder_alive_timeout_s': 2.0,
    # Period of the move loop and of its feedback [s] (10 Hz).
    'feedback_period_s': 0.1,
    # Period of /controller_state [s] (20 Hz). Read once, when the node starts.
    'state_pub_period_s': 0.05,
}

# Range of J1 when system_config does not answer [rad].
# limit_neg_rad is the negative side from zero (always <= 0); limit_pos_rad the
# positive side (always >= 0). They are asymmetric on purpose: the arm joints are
# not symmetric about zero (J2 goes from -45 to +90 deg).
DEFAULT_LIMIT_NEG_RAD = -math.pi
DEFAULT_LIMIT_POS_RAD = math.pi


class MotionController(ConfigClientMixin, SafetyMixin, JogMixin,
                       MoveActionMixin, FirmwareLinkMixin, CalibrationSyncMixin,
                       StateReportMixin, Node):
    """The controller node: wiring here, behaviour in the mixins."""

    # ---- Wiring: every state variable, publisher, subscription, client, service ----
    def __init__(self):
        super().__init__('motion_controller')

        # Operator language for the /ui/event_log lines (ui.language of
        # system_config; read at config load, English if it cannot be read).
        self._lang = 'en'

        # Tunables and limits. They start as the defaults and are overwritten at
        # start-up from system_config (/system_config/get). A change announced on
        # /system_config/changes updates them too, but a goal in flight keeps the
        # snapshot it took when _execute_move started.
        self._tunables = dict(DEFAULT_TUNABLES)
        self._limit_neg_rad = DEFAULT_LIMIT_NEG_RAD
        self._limit_pos_rad = DEFAULT_LIMIT_POS_RAD

        # System state: the single source of truth, a three-state machine.
        self._state = ST_OPERATIONAL
        self._mode = MODE_IDLE
        self._current_target_rad = 0.0
        self._saved_target_rad = 0.0
        self._motor_pos_rad = 0.0

        # Link health, as the watchdog reports it on /esp32/link_ping_ms.
        # _last_link_ms: None = no measurement, -1.0 = DOWN, > 0 = round trip [ms].
        # _last_link_ms_t: monotonic time of the last message, to tell a silent
        # watchdog from a down firmware. Only _motor_is_connected would read
        # these, and nothing calls it (see firmware_link.py).
        self._last_link_ms = None
        self._last_link_ms_t = 0.0

        # Minimal cache of /control_status: only what the calibration sync needs.
        # The rest (agc, mag, flags, encoder) and the STATUS line belong to the
        # watchdog. These two are the encoder zero and its source last mirrored
        # to calibration.J1; None means nothing received yet.
        self._enc_zero = None
        self._enc_zsrc = None

        # Text of the last line sent to /ui/event_log, to drop identical repeats
        # (for example the STATUS lines while the XRCE session warms up).
        self._last_event_text = None

        # Goal in flight. _goal_lock protects the handle, which the action thread,
        # the preemption and the abort calls from the service handlers all touch.
        self._goal_lock = threading.Lock()
        self._current_goal_handle = None  # type: ServerGoalHandle | None

        # Callback groups. Services and subscriptions share one mutually exclusive
        # group, which avoids a MultiThreadedExecutor race in which a handler is
        # invoked twice for a single request. The action server has its own
        # reentrant group, created below.
        self._cg_main = MutuallyExclusiveCallbackGroup()

        # ---- Subscriptions ----
        self.create_subscription(JointState, 'joint_states',
                                 self._on_joint_state, 10,
                                 callback_group=self._cg_main)
        qos_tl = QoSProfile(depth=1,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ControlStatus, 'control_status',
                                 self._on_status, qos_tl,
                                 callback_group=self._cg_main)
        # Link health from the watchdog; cached by _on_link_ping_ms.
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._on_link_ping_ms, 10,
                                 callback_group=self._cg_main)
        # Velocity intent: a topic, because it is a high-rate stream.
        self.create_subscription(Float32, 'ui/intent/velocity',
                                 self._on_velocity_intent, 10,
                                 callback_group=self._cg_main)

        # ---- Publishers and firmware clients ----
        # The velocity is the only firmware command that is a topic (a stream).
        self.pub_vel = self.create_publisher(Float32, 'cmd_vel_target', 10)

        # Firmware service clients: position target, ESTOP latch and encoder zero.
        # /esp32/refresh_status is called by the watchdog, not from here.
        self.cli_esp32_set_pos = self.create_client(Esp32SetPositionTarget,
                                                    'esp32/set_position_target')
        self.cli_esp32_estop = self.create_client(SetBool, 'esp32/set_estop')
        self.cli_esp32_zero = self.create_client(Trigger, 'esp32/zero_encoder')

        # Controller state for the panel, the router and the watchdog.
        self.pub_state = self.create_publisher(ControllerState,
                                               'controller_state', 10)

        # Operator lines for the panel's log widget.
        self.pub_event_log = self.create_publisher(String, 'ui/event_log', 10)

        # ---- Services ----
        # All in the mutually exclusive group, so the handlers run one at a time.
        self.create_service(SafetyAction,
                            'ui/intent/safety', self._srv_safety,
                            callback_group=self._cg_main)
        self.create_service(PositionIncrement,
                            'ui/intent/pos_incr', self._srv_pos_incr,
                            callback_group=self._cg_main)
        self.create_service(GetControllerState,
                            'motion_controller/get_state',
                            self._srv_get_state,
                            callback_group=self._cg_main)

        # ---- Action server ----
        # Reentrant group, so the feedback loop of a move does not block the other
        # callbacks while _execute_move runs.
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

        # ---- system_config clients and boot read ----
        # The read waits briefly for the service and keeps the defaults if
        # system_config has not started.
        self._cfg_client = self.create_client(
            GetConfig, '/system_config/get', callback_group=self._cg_main)
        # Write client: mirrors the encoder zero of the Pico into the config.
        self._cfg_set_client = self.create_client(
            SetConfig, '/system_config/set', callback_group=self._cg_main)
        self._load_initial_config()

        # Hot reload of the tunables. A change is applied to self._tunables and to
        # the limits at once, but a MoveToPosition goal in flight took its
        # snapshot at the start and is not affected.
        qos_changes = QoSProfile(depth=10,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ConfigChange,
                                 '/system_config/changes',
                                 self._on_config_change, qos_changes,
                                 callback_group=self._cg_main)

        # ---- Timer ----
        # State publication. The period is read once, after the config load.
        self.create_timer(self._tunables['state_pub_period_s'],
                          self._publish_state, callback_group=self._cg_main)

        self.get_logger().info(
            f'motion_controller ready — initial state: {self._state}')

    # Behaviour lives in the mixin modules listed in WHERE THINGS ARE above.


def main(args=None):
    """Start the node and spin it on a multi-threaded executor until shutdown."""
    rclpy.init(args=args)
    node = MotionController()
    # A multi-threaded executor lets the action's execute callback run without
    # blocking the other callbacks (services, the /controller_state timer, subs).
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
