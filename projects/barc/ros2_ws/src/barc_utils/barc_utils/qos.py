# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The one QoS profile a STATE topic travels with in this system.

Usage::

    from barc_utils.qos import LATCHED

    self._state_pub = self.create_publisher(SystemState, "/system_state", LATCHED)
    self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED)

WHY
  A state topic is read by whoever arrives later: a GUI opened after the port
  was connected, a layer restarted with the e-stop button down. Several of
  them are published only when they change, so the only news a late reader
  can get is the sample the publisher kept. That takes TRANSIENT_LOCAL on BOTH
  ends -- a VOLATILE reader never receives the kept sample -- and RELIABLE,
  because a best-effort sample may simply not arrive. Depth 1 because a state
  has one current value; older ones are history, not state.

  One constant rather than the same four arguments in every node: a profile
  typed by hand drifts one argument at a time, and a mismatch does not raise.
  Durability that does not match makes the two ends incompatible and the
  subscription never connects; nothing is logged but a QoS warning.

WHAT IT OWNS
  LATCHED    KEEP_LAST 1, RELIABLE, TRANSIENT_LOCAL

WHAT IT DOES NOT DO
  Cover the event topics. /link_ok is republished every watchdog cycle from a
  VOLATILE publisher and /ui/event_log is a stream of lines: both stay on the
  default VOLATILE profile with a queue, and asking TRANSIENT_LOCAL of either
  would make the reader incompatible with its publisher.
"""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

LATCHED = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
