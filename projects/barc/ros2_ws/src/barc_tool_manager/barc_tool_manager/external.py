# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A fitted external tool, as tool_manager drives it: its start entries, its node, its actions.

A tool whose sheet says `driver: external` has no pins for tool_manager to
drive. Its logic runs in its own node, and BARC talks to it through the
contract (barc_interfaces ToolAction and ExternalToolState; config/tools/
README.md, "External tools"). This is tool_manager's side of that:

  * FITTED: the sheet's `start` entries are brought up in order, each when
    the one before is ready (barc_tool_sdk.processes, the same code `check`
    uses), with `simulated` true on the simulator's port; then it waits for
    <node>/state to say ready, and checks that the node serves the sheet's
    actions. All of it in a thread: fitting answers at once, and the state
    says "starting" until it is up. Anything that does not come up leaves
    the tool fitted and not ready: its actions are refused, with why.
  * AN ACTION is a goal on <node>/execute, with the sheet's `timeout`: past
    it (and a little grace) the goal is cancelled and the action failed. Its
    progress and its results go to /tool_state.
  * THE STOP cancels the running goal. The node stops by itself too, from
    /system_state, in case tool_manager is the part that failed.
  * SILENCE: a node whose state stops coming for more than 1 s is not
    ready, and it is said once in the log; when it comes back, that too.
  * REMOVED: the running goal cancelled, the entries stopped in reverse,
    SIGINT to each one's process group (then SIGTERM, then SIGKILL).

The process groups are written down (processes.record) while they run, so
that stop.sh, or the next tool_manager, brings them down if this one is
killed before it can.
"""

import os
import tempfile
import threading
import time

from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from barc_interfaces.action import ToolAction
from barc_interfaces.msg import EventLog, ExternalToolState
from barc_tool_sdk import processes
from barc_tool_sdk import sheet as sheet_mod
from barc_utils.qos import LATCHED

SILENCE = 1.0          # [s] without its state, the node is taken as gone
ACTION_GRACE = 2.0     # [s] beyond an action's timeout before it is cancelled
ANSWER_WAIT = 5.0      # [s] for a goal to be accepted
WATCH_PERIOD = 0.5     # [s]


class ExternalTool:
    """One fitted external tool; close() before letting it go."""

    STARTING, UP, FAILED, CLOSED = "starting", "up", "failed", "closed"

    def __init__(self, node, name, sheet, simulated, log, on_change):
        """Fit the tool: read its sheet, wire the node's action and state, and
        start bringing it up in a thread.

        `simulated` goes to the entries' launch arguments; `log` is the event
        logger; `on_change` is called whenever the tool's state changes, so
        tool_manager publishes /tool_state again.
        """
        self._node = node
        self.name = name
        self.simulated = simulated
        self._log = log
        self._on_change = on_change
        self.node_name = sheet_mod.node_name(sheet)
        self._entries = sheet_mod.start_entries(sheet)
        self._timeout = sheet_mod.ready_timeout(sheet)
        self._specs, _ = sheet_mod.actions(sheet)

        self._lock = threading.Lock()
        self.phase = self.STARTING
        self.problem = ""
        self._up = []
        self._state = None
        self._heard = None
        self._silent = False
        self._goal = None
        self.progress = -1.0
        self.progress_status = ""

        group = ReentrantCallbackGroup()
        self._client = ActionClient(node, ToolAction, f"{self.node_name}/execute",
                                    callback_group=group)
        self._sub = node.create_subscription(ExternalToolState, f"{self.node_name}/state",
                                             self._on_state, LATCHED, callback_group=group)
        self._timer = node.create_timer(WATCH_PERIOD, self._watch, callback_group=group)
        self._log_dir = os.path.join(tempfile.gettempdir(), f"barc_tool_{name}")
        threading.Thread(target=self._start, daemon=True).start()

    # ------------------------------------------------------------------
    # Up
    # ------------------------------------------------------------------
    def _start(self):
        """Thread body: bring up the start entries, then wait for the node.

        Ends in UP (the node said ready and serves the sheet's actions) or in
        FAILED, with the reason in `problem`; a tool removed meanwhile is
        stopped again at once.
        """
        deadline = time.monotonic() + self._timeout
        what = "starting " + ", ".join(e.name for e in self._entries) if self._entries \
            else "waiting for its node (nothing to start)"
        self._log(EventLog.LEVEL_INFO, f"'{self.name}': {what}")
        try:
            up = processes.start(
                self._entries, processes.Graph(self._node), simulated=self.simulated,
                tool=self.name, deadline=deadline, log_dir=self._log_dir,
                report=lambda line: self._log(EventLog.LEVEL_INFO, f"'{self.name}': {line}"))
        except processes.StartError as exc:
            self._fail(str(exc))
            return
        with self._lock:
            if self.phase == self.CLOSED:      # removed while it was starting
                processes.stop(up)
                return
            self._up = up
            processes.record(up)
        while time.monotonic() < deadline and self.phase == self.STARTING:
            if self._fresh() and self._state.ready:
                break
            time.sleep(0.1)
        if self.phase != self.STARTING:
            return
        s = self._state
        if not (self._fresh() and s.ready):
            why = (f"its node {self.node_name} did not say ready within "
                   f"{self._timeout:g} s")
            if s is not None and s.fault:
                why += f": {s.fault}"
            elif s is None:
                why += f" (nothing on {self.node_name}/state)"
            self._fail(why)
            return
        missing = [a for a in self._specs if a not in s.actions]
        if missing:
            self._fail(f"its node does not serve {', '.join(missing)}, which the sheet has")
            return
        with self._lock:
            if self.phase == self.STARTING:
                self.phase = self.UP
        self._log(EventLog.LEVEL_INFO, f"'{self.name}': ready")
        self._on_change()

    def _fail(self, why):
        """Leave the tool fitted and not ready, with `why`, unless it was removed."""
        with self._lock:
            if self.phase == self.CLOSED:
                return
            self.phase = self.FAILED
            self.problem = why
        self._log(EventLog.LEVEL_WARN, f"'{self.name}' is fitted and NOT ready: {why}")
        self._on_change()

    # ------------------------------------------------------------------
    # Its state
    # ------------------------------------------------------------------
    def _on_state(self, msg):
        """<node>/state callback: keep the latest state and when it came."""
        first = self._state is None
        self._state = msg
        self._heard = time.monotonic()
        if self._silent:
            self._silent = False
            self._log(EventLog.LEVEL_INFO, f"'{self.name}': its node answers again")
        if first or self.phase == self.UP:
            self._on_change()

    def _fresh(self):
        """Whether the node's state came within the last SILENCE seconds."""
        return self._heard is not None and time.monotonic() - self._heard < SILENCE

    def _watch(self):
        """Timer: say once in the log that the node went silent."""
        if self.phase == self.UP and not self._fresh() and not self._silent:
            self._silent = True
            self._log(EventLog.LEVEL_WARN,
                      f"'{self.name}': its node {self.node_name} went silent: not ready")
            self._on_change()

    @property
    def ready(self):
        """Whether the tool can take an action: up, its state fresh, and the
        node itself saying it is ready."""
        s = self._state
        return self.phase == self.UP and self._fresh() and s is not None and s.ready

    def status(self):
        """One line for the operator: how the tool's node is."""
        s = self._state
        if self.phase == self.STARTING:
            return "starting"
        if self.phase == self.FAILED:
            return f"not ready: {self.problem}"
        if self.phase == self.CLOSED:
            return "removed"
        if not self._fresh():
            return f"not answering ({self.node_name})"
        if s.fault:
            return f"fault: {s.fault}"
        if not s.ready:
            return f"not ready: {s.status}" if s.status else "not ready"
        return s.status or "ready"

    def values(self):
        """The values the node reports, or [] when its state is not fresh."""
        s = self._state
        return list(s.values) if s is not None and self._fresh() else []

    def why_not_ready(self):
        """The refusal text for an action asked while the tool is not ready."""
        return f"'{self.name}' is not ready ({self.status()})"

    # ------------------------------------------------------------------
    # Actions
    # ------------------------------------------------------------------
    def run(self, action, value):
        """(ok, message, values): one action, waited for."""
        if not self.ready:
            return False, self.why_not_ready(), []
        timeout = float(self._specs.get(action, {}).get("timeout", 0.0))
        goal = ToolAction.Goal()
        goal.action = action
        goal.has_value = value is not None
        goal.value = float(value) if value is not None else 0.0
        goal.timeout = timeout
        self.progress, self.progress_status = -1.0, ""
        sent = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        if not _wait(sent, ANSWER_WAIT):
            return False, f"'{self.name}' did not answer '{action}'", []
        handle = sent.result()
        if not handle.accepted:
            return False, f"'{self.name}' refused '{action}'", []
        self._goal = handle
        try:
            result = handle.get_result_async()
            if not _wait(result, timeout + ACTION_GRACE if timeout > 0 else None):
                handle.cancel_goal_async()
                _wait(result, ACTION_GRACE)
                return False, (f"'{action}' on '{self.name}' gave up after its timeout "
                               f"({timeout:g} s)"), []
        finally:
            self._goal = None
            self.progress, self.progress_status = -1.0, ""
            self._on_change()
        r = result.result().result
        if r.success:
            return True, f"'{action}' done on '{self.name}'", list(r.values)
        return False, f"'{action}' failed on '{self.name}': {r.message or 'no reason given'}", \
            list(r.values)

    def _on_feedback(self, msg):
        """Goal feedback callback: keep the running action's progress and status."""
        self.progress = float(msg.feedback.progress)
        self.progress_status = msg.feedback.status
        self._on_change()

    def cancel(self):
        """The running goal, cancelled (the stop, or the tool removed)."""
        goal = self._goal
        if goal is not None:
            goal.cancel_goal_async()

    # ------------------------------------------------------------------
    # Down
    # ------------------------------------------------------------------
    def close(self):
        """Removed: the running goal cancelled, the entries stopped in reverse."""
        with self._lock:
            self.phase = self.CLOSED
            up, self._up = self._up, []
        self.cancel()
        killed = processes.stop(
            up, report=lambda line: self._log(EventLog.LEVEL_INFO, f"'{self.name}': {line}"))
        processes.forget()
        if killed:
            self._log(EventLog.LEVEL_WARN,
                      f"'{self.name}': had to be killed, not ending on SIGINT: "
                      + ", ".join(killed))
        self._node.destroy_timer(self._timer)
        self._node.destroy_subscription(self._sub)
        self._client.destroy()


def _wait(future, timeout):
    """Wait for a future; False if `timeout` seconds pass first (None: no limit)."""
    end = None if timeout is None else time.monotonic() + timeout
    while not future.done():
        if end is not None and time.monotonic() > end:
            return False
        time.sleep(0.02)
    return True
