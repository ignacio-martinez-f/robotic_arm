# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""LINK_LOST and FAILED: losing the link, the reconnection ladder, giving up, a late arrival.

READS
  _attempt, _clock_failed, _clock_pending, _give_up_after, _listen, _log,
  _lost_at, _max_attempts, _part, _stack, _stack_timeout, _step, _step_at, _up,
  _wait_clock_nodes, _wait_until.

WRITES
  _clock_try, _degraded, _down, _lost_at, _motion_wait_at, _part, _recovering,
  _step, _step_at, _up, _wait_until.

CALLS (methods in other mixins or in the node file)
  _bringup, _clock_fail, _connected, _expect_restart, _fail, _link, _motion_up,
  _set.
"""

from barc_interfaces.msg import (EventLog, LinkState)

from barc_link_manager import processes
from barc_link_manager.bringup import BRINGUP, RUNNING, DONE
from barc_link_manager.clock_restart import CLOCK_DETAIL


class LadderMixin:
    """LINK_LOST and FAILED: losing the link, the reconnection ladder, giving up, a late arrival."""

    # ---- Losing the link ----
    def _lose(self, now, kind, detail, action):
        """Enter LINK_LOST. A silent link waits `grace` (rung 1); a dead piece
        goes straight to _repair (rung 2). Called by the CONNECTED tick and by
        an adopted stack whose /link_ok is false.
        """
        s = self._stack
        self._lost_at = now
        self._recovering = True
        self._step = "wait"
        self._log(EventLog.LEVEL_WARN, f"link lost over {s.name}")
        if kind == "ok":
            # Rung 1: a blink or a pause comes back by itself.
            self._wait_until = now + s.grace
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail=f"link lost over {s.name}, waiting")
        else:
            # A dead process does not come back by waiting: straight to rung 2.
            self._wait_until = now
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail=detail)
            self._repair(now, kind, detail, action)

    # ------------------------------------------------------------------
    # The reconnection ladder
    # ------------------------------------------------------------------
    def _exhausted(self, now):
        """True when the ladder is out of attempts (max_attempts) or of time
        (give_up_after since the loss).
        """
        return (self._attempt >= self._max_attempts
                or now - self._lost_at >= self._give_up_after)

    def _give_up(self):
        """Go to FAILED, the ladder being exhausted."""
        # Word for word what mode_manager takes as the generic text of FAILED,
        # so it does not repeat it after a colon.
        self._fail(f"no answer over {self._stack.name}; close the port and "
                   "try another")

    def _repair(self, now, kind, detail, action):
        """Rung 2: relaunch the piece that died, and count the attempt."""
        if self._exhausted(now):
            self._give_up()
            return
        s = self._stack
        attempt = self._attempt + 1
        self._log(EventLog.LEVEL_WARN,
                  f"attempt {attempt} of {self._max_attempts}: {action}")
        if kind == "part":
            self._degraded = detail
            self._part = s.repair_part()
            self._step, self._step_at = "part", now
        else:
            # The source of the clock is gone: the nodes on it are about to go
            # quiet and will be restarted. Tell the watchdog before it notices.
            self._expect_restart()
            processes.terminate(self._part)
            self._part = None
            processes.terminate(self._up)
            self._up = None
            self._down = s.down()
            self._step, self._step_at = "down", now
        self._set(attempt=attempt, detail=detail)

    def _tick_lost(self, now):
        """LINK_LOST: the reconnection ladder, by layers.

          1. wait `grace`; /link_ok back -> CONNECTED, nothing touched
          2. diagnose: processes alive and silent -> keep waiting (a paused
             simulator); a dead piece -> relaunch that piece (the clock
             source: the whole stack plus the clock restart)
          3. attempt++, waiting grace x attempt between attempts; a stack
             that is back on a clock nobody moved to yet (its clock restart
             failed) is not CONNECTED: the clock restart again is the next
             attempt
          4. FAILED at max_attempts or give_up_after
        """
        s = self._stack
        if self._step == "wait":
            kind, detail, action = s.check()
            if kind != "ok":
                if now >= self._wait_until:
                    self._repair(now, kind, detail, action)
                return
            if self._link() and s.ready(self):
                if self._clock_pending:
                    # The stack is back but its /clock is new and the clock
                    # nodes never moved to it (the clock restart failed after
                    # a relaunch). That is not "link recovered": it is the
                    # clock restart again, as one more attempt of the ladder.
                    self._clock_attempt(now)
                else:
                    self._connected()
                return
            if now < self._wait_until:
                return
            # Alive and silent past the wait: not relaunched (a paused
            # simulator and a hung one look the same; closing the port is
            # what clears a hang).
            if self._exhausted(now):
                self._give_up()
                return
            attempt = self._attempt + 1
            self._log(EventLog.LEVEL_WARN,
                      f"attempt {attempt} of {self._max_attempts}: "
                      f"{s.silent_detail}, waiting")
            self._wait_until = now + s.grace * attempt
            self._set(attempt=attempt, detail=s.silent_detail)
        elif self._step == "part":
            kind, detail, action = s.check()
            if kind == "clock":
                # The clock source went too: the whole stack, not the piece.
                self._repair(now, kind, detail, action)
            elif kind == "ok" and s.ready(self) and self._link():
                self._part = None
                if self._clock_pending:
                    # Same as in "wait"; the attempt was already counted by
                    # the repair of the piece.
                    self._rerun_clock(now)
                else:
                    self._connected()
            elif ((self._part is not None and self._part.poll() is not None)
                  or now - self._step_at > self._stack_timeout):
                self._part = None
                self._step = "wait"
                self._wait_until = now + s.grace * self._attempt
        elif self._step in BRINGUP:
            r = self._bringup(now)
            if r == DONE:
                self._connected()
            elif r != RUNNING:
                self._log(EventLog.LEVEL_WARN, r)
                self._step = "wait"
                self._wait_until = now + s.grace * self._attempt
                self._set(detail=r)

    def _clock_attempt(self, now):
        """One more attempt of the ladder, to run the clock restart again."""
        if now < self._wait_until:
            return
        if self._exhausted(now):
            self._fail(self._clock_failed or self._clock_fail(
                "the stack came back and the clock did not move"))
            return
        attempt = self._attempt + 1
        self._log(EventLog.LEVEL_WARN,
                  f"attempt {attempt} of {self._max_attempts}: "
                  f"{CLOCK_DETAIL} again")
        self._rerun_clock(now, attempt)

    def _rerun_clock(self, now, attempt=None):
        """Back to "ready" with a fresh count of CLOCK_TRIES: the clock restart again."""
        self._clock_try = 0
        self._motion_wait_at = 0.0
        self._step, self._step_at = "ready", now
        self._set(attempt=attempt, detail=CLOCK_DETAIL)

    # ------------------------------------------------------------------
    # Failed
    # ------------------------------------------------------------------
    def _tick_failed(self, now):
        """No more attempts, but a late arrival still counts.

        What gives up is the attempt, not the listening: a late /link_ok
        counts, and so does a late motion_controller after NO_MOTION. Such an
        arrival goes back to CONNECTING with a fresh count of CLOCK_TRIES: it
        is a new clock restart, not the tail of the old one.
        """
        s = self._stack
        if not self._listen:
            return
        if self._up is not None and self._up.poll() is None:
            return
        if not (s.check()[0] == "ok" and s.ready(self) and self._link()):
            return
        if self._clock_pending and self._wait_clock_nodes \
                and not self._motion_up():
            # Failed for NO_MOTION: the stack is fine and "ready" would only
            # wait for motion_controller again. What counts as arriving late
            # here is motion_controller itself.
            return
        if self._clock_pending:
            # The stack arrived after all, on a clock nobody has moved to yet.
            # A new clock restart with a count of its own: the runs spent
            # before the failure were on another attempt, and carrying them
            # over would leave this one fewer than CLOCK_TRIES, or none.
            self._clock_try = 0
            self._motion_wait_at = 0.0
            self._step, self._step_at = "ready", now
            self._set(phase=LinkState.PHASE_CONNECTING, detail=CLOCK_DETAIL,
                      attempt=0)
        else:
            self._recovering = True
            self._connected()
