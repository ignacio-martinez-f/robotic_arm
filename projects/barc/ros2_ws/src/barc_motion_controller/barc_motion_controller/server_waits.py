# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Waiting on a server without hanging.

rclpy's client does not see a server go. A wait whose server has been
missing for SERVER_TIMEOUT, or that has not answered a stop in that time,
is given up with ServerLost, so the request ends and releases the arm.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _log _wait_lock
WRITES _wait
CALLS  _send_hold
"""

import time

from barc_interfaces.msg import EventLog


# How long a server may be missing from the graph, or silent after a stop,
# before the request waiting on it is given up [s]. Wall time: it measures the
# graph, and a paused Gazebo must not freeze it. Long enough that a discovery
# blink does not drop a healthy goal.
SERVER_TIMEOUT = 2.0


class ServerLost(Exception):
    """The server being waited on disappeared with the answer pending.

    Raised by the `await` of a wait that _watch_wait gives up on. It is caught
    where the wait was, and turned into that place's usual failure with the
    reason inside; it never leaves the node.
    """


class ServerWaitsMixin:
    """Waiting on a server without hanging."""

    # ---- Waiting on a server without hanging ----

    async def _await_server(self, future, ready, who):
        """`await future`, with the wait in view of _watch_wait.

        `ready` says whether the server is still in the graph (server_is_ready
        of an action, service_is_ready of a service) and `who` is the name the
        failure gives. If the server is missing for more than SERVER_TIMEOUT,
        the future is resolved with ServerLost and this await raises it.

        One wait at a time, like _inflight: the node serves one goal or one
        routine at a time, and inside them the steps go one after another.

        The entry is [future, ready, who, since when the server is missing,
        since when a stop was asked]; both marks from time.monotonic().
        """
        with self._wait_lock:
            self._wait = [future, ready, who, None, None]
        try:
            return await future
        finally:
            with self._wait_lock:
                if self._wait is not None and self._wait[0] is future:
                    self._wait = None

    def _same_server(self, action, client):
        """A `ready` for _await_server that only accepts the server there at the start.

        An action is served by publishing its `_action/status`, and every
        publisher carries a GID that is not repeated between processes. The
        ones present before the goal is sent are noted, and the wait stays
        alive while any of them remains: a relaunched move_group serves the
        same name with another GID, so it does not cover the dead one.

        If none is in sight at the start -- the graph lags behind
        wait_for_server -- it falls back on server_is_ready(), which is all
        there is.
        """
        topic = f"{action}/_action/status"

        def gids():
            return {tuple(i.endpoint_gid)
                    for i in self.get_publishers_info_by_topic(topic)}

        at_start = gids()
        if not at_start:
            return client.server_is_ready
        return lambda: client.server_is_ready() and bool(at_start & gids())

    def _watch_wait(self):
        """Give up the wait whose server has been missing for SERVER_TIMEOUT,
        or silent after a stop.

        It runs with the heartbeat of _publish_activity, at 1 Hz: the dead goal
        ends between two and three seconds after the server leaves the graph.
        """
        self._give_up_if_server_gone(immediate=False)

    def _give_up_if_server_gone(self, immediate):
        """Resolve the wait in progress with ServerLost if its server is missing.

        With `immediate` it is enough that it is missing now (a stop: nobody
        will answer the cancel); without it, it has to have been missing for
        SERVER_TIMEOUT, or that long must have passed since a stop with no
        answer. Returns True if it gave the wait up.
        """
        with self._wait_lock:
            wait = self._wait
            if wait is None:
                return False
            future, ready, who, missing_since, stop_at = wait
            if future.done():
                return False
            now = time.monotonic()
            silent = (not immediate and stop_at is not None
                      and now - stop_at >= SERVER_TIMEOUT)
            if not silent:
                if ready():
                    wait[3] = None
                    return False
                if not immediate:
                    if missing_since is None:
                        wait[3] = now
                        return False
                    if now - missing_since < SERVER_TIMEOUT:
                        return False
            self._wait = None
            missing = 0.0 if missing_since is None else now - missing_since

        if silent:
            reason = f"{who} did not answer the stop"
            self._log(EventLog.LEVEL_ERROR,
                      f"{reason} in {now - stop_at:.1f} s: given up as failed")
        else:
            reason = f"{who} disappeared"
            self._log(EventLog.LEVEL_ERROR,
                      f"{reason} with the answer pending "
                      f"({missing:.1f} s missing from the graph): given up as failed")
        # THE ORDER TO HOLD, like any stop: whichever server went, whatever
        # the controller already had must not carry on with the system saying
        # there is no motion. Only from the heartbeat: from _interrupt the
        # order has already gone out.
        if not immediate:
            self._send_hold()
        future.set_exception(ServerLost(reason))
        return True
