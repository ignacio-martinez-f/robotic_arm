# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What a node tells the operator, on /ui/event_log and in its own log.

Usage::

    from barc_utils.eventlog import EventLogger

    self._log = EventLogger(self).log                  # in __init__
    self._log(EventLog.LEVEL_WARN, "goal refused: ...")

WHY
  The GUI's event panel and barc_translator read every node's lines alike:
  `source` says who spoke and `level` picks the colour and whether the line
  counts as a warning. A node that filled them its own way would show up under
  the wrong name or in the wrong colour, and nothing would raise. One class
  fills them the same way for every node.

  The same text goes to the node's own logger at the matching severity, so
  the terminal and arm_launch.log hold what the operator was told, in the
  order it was told, next to what only a developer needs to see.

WHAT IT OWNS
  The publisher of barc_interfaces/EventLog on /ui/event_log for its node.
  `source` is the node's name, the same name its heartbeat carries, so the
  watchdog's view and the event panel name a node identically.

PUBLISHES
  /ui/event_log   EventLog, VOLATILE, queue of 20. A stream of lines, not a
                  state: a kept sample would replay an old warning to a reader
                  that joins later as if it had just happened.

WHAT IT DOES NOT DO
  Translate. Lines go out in English, exactly as the node wrote them;
  barc_translator matches that text to give the operator the other language.
  Decide what is worth saying. get_logger() stays the channel for what the
  operator should not see.
"""

from rclpy.node import Node

from barc_interfaces.msg import EventLog

# Queue depth of the publisher [messages]: room for a burst of lines from one
# node while a reader is busy, without holding on to lines nobody will read.
_DEPTH = 20


class EventLogger:
    """Publishes a node's operator lines and mirrors them in its logger."""

    def __init__(self, node: Node):
        self._node = node
        self._source = node.get_name()
        self._pub = node.create_publisher(EventLog, "/ui/event_log", _DEPTH)

    def log(self, level: int, text: str):
        """One line for the operator, at EventLog.LEVEL_INFO, _WARN or _ERROR."""
        msg = EventLog()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.level = level
        msg.source = self._source
        msg.text = text
        self._pub.publish(msg)
        if level == EventLog.LEVEL_ERROR:
            self._node.get_logger().error(text)
        elif level == EventLog.LEVEL_WARN:
            self._node.get_logger().warning(text)
        else:
            self._node.get_logger().info(text)
