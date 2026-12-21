# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""CONNECTING: the bring-up steps, a start that fails, and the exits CONNECTED and FAILED.

READS
  _adopted, _attempt, _beat_at, _clock_heard, _clock_pending, _clock_proc,
  _clock_sub, _clock_sub_at, _clock_try, _clock_why, _down, _had_tool,
  _last_detail_at, _link_up_timeout, _log, _max_attempts, _motion_wait_at,
  _phase, _recovering, _silent_at, _stack, _stack_fault, _stack_timeout, _step,
  _step_at, _up, _wait_clock_nodes, _wait_until.

WRITES
  _adopted, _clock_failed, _clock_pending, _clock_proc, _clock_try, _clock_why,
  _degraded, _down, _had_tool, _last_detail_at, _listen, _lost_at,
  _motion_wait_at, _recovering, _reload, _silent_at, _stack_fault, _step,
  _step_at, _up, _wait_clock_nodes, _wait_until.

CALLS (methods in other mixins or in the node file)
  _clock_cmd, _clock_detail, _clock_fail, _clock_nodes_on, _exhausted,
  _expect_restart, _link, _link_heard, _listen_clock, _motion_up, _set,
  _start_up, _stop_clock.
"""

from barc_interfaces.msg import (EventLog, LinkState)

from barc_link_manager import processes
from barc_link_manager.clock_restart import (CLOCK_LISTEN, BEATS_TIMEOUT,
                                             CLOCK_FAIL, CLOCK_RC_NO_CLOCK,
                                             CLOCK_WHY_NO_CLOCK, CLOCK_TRIES)


# Only the watchdog publishes /link_ok, and the clock restart waits for it.
# The launcher starts the watchdog before this node, so it is there long
# before the stack is; while it is not, `detail` says WAIT_WATCHDOG -- not
# WAIT_JOINTS, which would send the operator after /joint_states while they
# are already flowing -- and a stack_timeout spent that way fails as
# NO_WATCHDOG, not as "the simulator did not come up". No fresh sample at all
# is the watchdog missing; a fresh false is /joint_states not flowing.
WAIT_WATCHDOG = "waiting for the watchdog (/link_ok)"
WAIT_JOINTS = "waiting for /joint_states"
WAIT_CLOCK = "waiting for /clock"
# The watchdog is the one node the launcher leaves on its own terminal, not in
# /tmp/arm_launch.log: this text sends the operator there.
NO_WATCHDOG = ("the watchdog (system_watchdog) is not publishing /link_ok; "
               "it writes to the launcher's terminal")

WAIT_MOTION = "waiting for motion_controller"
# The launcher sends the nodes' output to processes.NODES_LOG.
NO_MOTION = "motion_controller did not appear in {:.0f} s; its output is in {}"

# Steps of a bring-up, shared by CONNECTING and by a full relaunch in
# LINK_LOST: [down ->] up -> ready -> clock -> beats.
BRINGUP = ("down", "up", "ready", "clock", "beats")
RUNNING, DONE = "running", "done"
# Steps of a start that failed, before it runs BRINGUP again from "up":
# lowering the stack, then waiting grace x attempt.
RETRY = ("retry_down", "retry_wait")


class BringupMixin:
    """CONNECTING: the bring-up steps, a start that fails, and the exits CONNECTED and FAILED."""

    # ------------------------------------------------------------------
    # Bring-up
    # ------------------------------------------------------------------
    def _bringup(self, now):
        """One step of [down ->] up -> ready -> clock -> beats.

        Returns RUNNING, DONE, or the text of the failure.

        "ready" is the stack serving what motion needs and /link_ok true.
        Two things end it early as a failure of the stack: a piece of the
        stack found dead once up() is done (it does not come back by
        waiting), and a stack that is ready with the watchdog saying false
        for link_up_timeout s (move_action served and no /joint_states: a
        controller that never became active). Every failure that is the
        stack's own sets _stack_fault, which is what a start retries (see
        _start_failed); the watchdog, motion_controller and the clock step
        are not the stack, and relaunching it would not bring them.
        When the clock nodes come up after this node (initial_port), "ready"
        also waits for motion_controller -- for it alone: tool_manager is
        optional, and waiting for both would hang CONNECTING forever
        without it. That wait has its own stack_timeout, counted from the
        moment the stack is ready: NO_MOTION. "clock" is the clock restart,
        run up to CLOCK_TRIES times while the script hears no /clock, saying
        so in `detail`. "beats" waits for the restarted nodes to beat again.
        """
        s = self._stack
        self._stack_fault = False
        if self._step == "down":
            if self._down is not None and self._down.poll() is None:
                return RUNNING
            self._down = None
            self._start_up()
        if self._step == "up":
            up = self._up
            rc = up.poll() if up is not None else 0
            if rc is None:
                if now - self._step_at > self._stack_timeout:
                    return self._stack_failed(up, None, now)
                return RUNNING
            self._up = None
            if rc != 0:
                return self._stack_failed(up, rc, now)
            self._step, self._step_at = "ready", now
            self._silent_at = 0.0
        if self._step == "ready":
            if s.check()[0] != "ok":
                return self._stack_failed(None, None, now)
            ready = s.ready(self)
            if not (ready and self._link()):
                if ready and self._link_heard():
                    # Ready, and the watchdog there saying false.
                    if not self._silent_at:
                        self._silent_at = now
                    elif now - self._silent_at > self._link_up_timeout:
                        return self._stack_failed(None, None, now)
                else:
                    self._silent_at = 0.0
                if now - self._step_at > self._stack_timeout:
                    if ready and not self._link_heard():
                        # The stack is fine; who is missing is the watchdog.
                        # Not a clock failure: a late /link_ok is still
                        # listened for from FAILED.
                        return NO_WATCHDOG
                    return self._stack_failed(None, None, now)
                return RUNNING
            self._silent_at = 0.0
            if self._wait_clock_nodes and not self._motion_up():
                # motion_controller alone: tool_manager is optional, and the
                # launcher starts it BEFORE motion_controller, so when there
                # is one it is already up by now. The wait is bounded,
                # counted from the stack being ready.
                if not self._motion_wait_at:
                    self._motion_wait_at = now
                elif now - self._motion_wait_at > self._stack_timeout:
                    return NO_MOTION.format(now - self._motion_wait_at,
                                            processes.NODES_LOG)
                return RUNNING
            self._motion_wait_at = 0.0
            if not self._clock_pending:
                return DONE
            if self._adopted:
                # An adopted stack, and the clock nodes may or may not be on
                # its clock already. Ask; restart them only if they are not.
                on = self._clock_nodes_on(now, s.clock == "sim")
                if on is None:
                    return RUNNING
                self._adopted = False
                if on:
                    self.get_logger().info(
                        "adopted stack: the clock nodes already run on its "
                        "clock; not restarting them")
                    self._clock_pending = False
                    self._wait_clock_nodes = False
                    return DONE
                self.get_logger().info(
                    "adopted stack: the clock nodes do not run on its clock; "
                    "restarting them")
            # A /clock message before the restart, when the port's clock is
            # simulated: heard, the script does not wait for it again; not
            # heard in CLOCK_LISTEN s, the script waits for it itself.
            heard = False
            if s.clock == "sim":
                self._listen_clock(now)
                heard = self._clock_heard
                if not heard and now - self._clock_sub_at < CLOCK_LISTEN:
                    return RUNNING
                self._stop_clock()
            # The clock restart: the clock nodes restart on this port's
            # clock. Every run tells the watchdog again: a retry comes up to
            # 30 s after the last warning, near the end of its restart
            # window. The script does not tell it a second time (FLAG_WARNED).
            self._clock_try += 1
            self._had_tool = "tool_manager" in self.get_node_names()
            self._expect_restart()
            self._clock_proc = processes.launch(self._clock_cmd(s.clock, heard))
            self._step, self._step_at = "clock", now
            self._set(detail=self._attempt_detail(self._clock_detail()))
            return RUNNING
        if self._step == "clock":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return RUNNING
            self._clock_proc = None
            if rc == CLOCK_RC_NO_CLOCK:
                # Retryable: nothing was touched, and a /clock that was not
                # heard may still be heard. Back to "ready", which checks the
                # stack again and runs the clock restart once more.
                self._clock_why = CLOCK_WHY_NO_CLOCK
                if self._clock_try < CLOCK_TRIES:
                    self._log(EventLog.LEVEL_WARN,
                              f"clock: {CLOCK_WHY_NO_CLOCK}, try "
                              f"{self._clock_try} of {CLOCK_TRIES}; "
                              "asking again")
                    self._step, self._step_at = "ready", now
                    return RUNNING
                return self._clock_fail(
                    f"{CLOCK_WHY_NO_CLOCK} ({self._clock_try} tries)")
            if rc != 0:
                # What the script said last names the node that did not come
                # back and where that node wrote.
                self._clock_why = ("motion_controller or tool_manager did not "
                                   f"start: {processes.failure(proc, rc)}")
                return self._clock_fail(self._clock_why)
            self._step, self._step_at = "beats", now
        if self._step == "beats":
            need = ["motion_controller"] + (["tool_manager"]
                                            if self._had_tool else [])
            if all(self._beat_at.get(n, 0.0) > self._step_at for n in need):
                self._clock_pending = False
                self._wait_clock_nodes = False
                self._clock_try = 0
                self._clock_why = self._clock_failed = ""
                return DONE
            if now - self._step_at > BEATS_TIMEOUT:
                missing = [n for n in need
                           if self._beat_at.get(n, 0.0) <= self._step_at]
                self._clock_why = (f"no heartbeat from {' or '.join(missing)} "
                                   "after the restart")
                return self._clock_fail(self._clock_why)
            return RUNNING
        return RUNNING

    def _stack_failed(self, proc, rc, now):
        """The stack's own failure, as the stack words it; marks _stack_fault."""
        self._stack_fault = True
        return self._stack.why_failed(self, proc, rc, now - self._step_at)

    # ---- Detail and tick of CONNECTING ----
    def _connecting_detail(self):
        """The `detail` text of the current step of CONNECTING: what is still
        missing.
        """
        s = self._stack
        if self._step in ("down", "up"):
            return s.progress(self)
        if self._step == "ready":
            if not s.ready(self):
                return s.progress(self)
            if not self._link():
                return WAIT_JOINTS if self._link_heard() else WAIT_WATCHDOG
            if self._wait_clock_nodes and not self._motion_up():
                return WAIT_MOTION
            if self._clock_sub is not None:
                return WAIT_CLOCK
        return self._clock_detail()

    def _tick_connecting(self, now):
        """CONNECTING tick: run one step of the bring-up; CONNECTED when done,
        _start_failed when it fails, else refresh `detail` once a second.
        """
        if self._step in RETRY:
            self._tick_retry(now)
            return
        r = self._bringup(now)
        if r == DONE:
            self._connected()
        elif r != RUNNING:
            self._start_failed(now, r)
        elif now - self._last_detail_at >= 1.0:
            self._last_detail_at = now
            self._set(detail=self._attempt_detail(self._connecting_detail()))

    def _attempt_detail(self, text):
        """`detail` of a start past its first try: "attempt N of M: ...".

        Only in CONNECTING: in LINK_LOST the screen puts the attempt in front
        of `detail` itself, from `attempt`.
        """
        if not self._attempt or self._phase != LinkState.PHASE_CONNECTING:
            return text
        return f"attempt {self._attempt} of {self._max_attempts}: {text}"

    # ------------------------------------------------------------------
    # A start that fails: the ladder, from CONNECTING
    # ------------------------------------------------------------------
    def _start_failed(self, now, text):
        """The stack did not come up: the reconnection ladder, not FAILED at once.

        The same ladder as LINK_LOST's, for a start: lower the stack, wait
        grace x attempt, raise it again, "attempt N of M" in `detail` and in
        /ui/event_log, up to max_attempts or give_up_after (counted from the
        first failure of this start); then FAILED with the reason of the last
        attempt, stack left up, listening as ever. A start fails the way a
        link is lost -- a spawner that died in a loaded Gazebo, an agent that
        fell while the arm opened its session -- and one more start is what
        brings it back.

        Only the stack's own failures (_stack_fault) climb it. The watchdog
        missing, motion_controller not appearing and a failed clock step go
        to FAILED at once: relaunching the stack would not bring any of them.
        """
        if not self._stack_fault:
            self._fail(text)
            return
        if not self._attempt:
            self._lost_at = now
        if self._exhausted(now):
            self._fail(text)
            return
        s = self._stack
        attempt = self._attempt + 1
        relaunch = (f"attempt {attempt} of {self._max_attempts}: relaunching "
                    f"the {s.name} stack")
        self._log(EventLog.LEVEL_WARN, text)
        self._log(EventLog.LEVEL_WARN, relaunch)
        self._stop_clock()
        processes.terminate(self._up)
        self._up = None
        self._down = s.down()
        self._step, self._step_at = RETRY[0], now
        self._set(attempt=attempt, detail=relaunch)

    def _tick_retry(self, now):
        """Lower the stack, wait grace x attempt, raise it again."""
        s = self._stack
        if self._step == RETRY[0]:
            if self._down is not None and self._down.poll() is None:
                return
            self._down = None
            self._wait_until = now + s.grace * self._attempt
            self._step = RETRY[1]
        if now < self._wait_until:
            return
        self._start_up()
        self._set(detail=self._attempt_detail(s.progress(self)))

    # ---- The two exits ----
    def _connected(self):
        """Enter CONNECTED, logging "connected over X" or "link recovered", and
        clear the transient state.
        """
        text = ("link recovered" if self._recovering
                else f"connected over {self._stack.name}")
        self._recovering = False
        self._degraded = ""
        self._step = ""
        # A relaunch for the tool cut short by a loss or a Close is not
        # carried into the new connection: its move_group is new anyway.
        self._reload = None
        self._log(EventLog.LEVEL_INFO, text)
        self._set(phase=LinkState.PHASE_CONNECTED, detail="", attempt=0)

    def _fail(self, text):
        """Enter FAILED with `text` as detail, the stack left up. It keeps
        listening for a late arrival unless the clock step itself failed.
        """
        self._step = ""
        # What gives up is the attempt, not the listening... except when what
        # failed was the clock restart itself: the stack is fine and
        # "arriving late" would be true at once, and listening would turn into
        # retrying from FAILED, which the ladder never does. The retries of
        # the clock step happen BEFORE this (CLOCK_TRIES), not after it.
        self._listen = not text.startswith(CLOCK_FAIL)
        self._log(EventLog.LEVEL_ERROR, text)
        self._set(phase=LinkState.PHASE_FAILED, detail=text)
