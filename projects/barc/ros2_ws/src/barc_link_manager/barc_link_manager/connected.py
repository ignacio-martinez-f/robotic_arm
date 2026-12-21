# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""CONNECTED: watching for a loss, the planner's fitted tool, the simulated world put back.

READS
  _body_gap, _body_proc, _log, _model, _model_detail, _motion_active, _part,
  _phase, _reload, _reload_at, _reload_body, _reload_tries, _stack,
  _stack_timeout, _stale_at.

WRITES
  _body_gap, _body_proc, _model, _model_detail, _part, _reload, _reload_at,
  _reload_body, _reload_tries, _stale_at.

CALLS (methods in other mixins or in the node file)
  _link, _lose, _publish, _refuse.
"""

import time

from barc_interfaces.msg import (EventLog, ExecutionState, LinkState)

from barc_link_manager import processes


# How long move_group has to answer with another TCP before it is relaunched:
# the tool's new TF and the planner's answer cross on the way, and a single
# answer in between is not a verdict.
RELOAD_AFTER = 1.5
# How long a stopped move_group gets to go before it is killed.
RELOAD_KILL_AFTER = 10.0
# Relaunches in a row for the same tool before giving up on doing it alone:
# a move_group that comes back with the old TCP again will keep doing so, and
# mode_manager's tool_change_timeout turns that into an alarm.
RELOAD_TRIES = 2
# A simulated arm spawned again (_tick_reload) is back when its joints are
# heard again AFTER the old one's stopped: /link_ok, which the watchdog keeps
# true a moment past the last /joint_states, has to drop and come back. If it
# never drops within this long [s] the gap was shorter than the watchdog's
# timeout, and the link counts as continuous.
RELOAD_BODY_GAP = 10.0


class ConnectedMixin:
    """CONNECTED: watching for a loss, the planner's fitted tool, the simulated world put back."""

    # ------------------------------------------------------------------
    # Connected
    # ------------------------------------------------------------------
    def _tick_connected(self, now):
        """CONNECTED tick: follow a reload under way; otherwise check the stack
        and /link_ok (a loss goes to _lose) and start a reload when the planner
        has another tool and nothing moves.
        """
        if self._reload is not None:
            self._tick_reload(now)
            return
        kind, detail, action = self._stack.check()
        if kind != "ok":
            # A dead clock source is repaired, expect_restart included, in
            # this very tick: see _lose and _repair.
            self._lose(now, kind, detail, action)
        elif not self._link():
            self._lose(now, "ok", "", "")
        elif (self._model == ExecutionState.MODEL_STALE
              and now - self._stale_at >= RELOAD_AFTER
              and not self._motion_active
              and self._reload_tries < RELOAD_TRIES):
            self._start_reload(now)

    # ---- Inputs: /execution_state ----
    def _on_execution(self, msg):
        """Callback of /execution_state: keep whether move_group plans for the
        fitted tool, and since when it does not.
        """
        if msg.model == ExecutionState.MODEL_STALE:
            if self._model != ExecutionState.MODEL_STALE:
                self._stale_at = time.monotonic()
        elif msg.model == ExecutionState.MODEL_OK:
            self._reload_tries = 0
        self._model = msg.model
        self._model_detail = msg.model_detail

    # ------------------------------------------------------------------
    # Giving the planner the fitted tool
    # ------------------------------------------------------------------
    def _start_reload(self, now):
        """Stop move_group, so that it starts again with the fitted tool's TCP.

        move_group's model is a parameter read once, when it starts, and its
        tcp link is the tool fitted then (barc_utils.fitted, written by
        tool_manager on every change). So a tool changed with the port open
        reaches the planner only through a new move_group. It is the 'part'
        relaunch of the reconnection ladder, done on purpose: the stack's own
        repair_part() starts it again, and nothing else of the stack is
        touched -- not Gazebo, not the clock, not the agent.

        It is not a loss of the link, so the phase stays CONNECTED and the
        session does not change: what tells everybody is mode_manager's
        TOOL_CHANGE, which holds from the planner's first answer with the old
        TCP to its first with the new one. Nothing is moving: the stale
        planner withdrew every permission, and a motion still running is
        waited for (motion_active).
        """
        self._reload_tries += 1
        # In the simulator the arm carries its tool in Gazebo's physics: if
        # that one is not the fitted tool, the arm is spawned again too, where
        # it was, as the real arm stays (barc_gazebo/sim_respawn.launch.py).
        # The world is kept. Nothing holds a part: a tool is changed by hand.
        differs = getattr(self._stack, "body_differs", None)
        self._reload_body = bool(differs and differs())
        self._log(EventLog.LEVEL_INFO,
                  f"the planner has another tool ({self._model_detail}); "
                  "relaunching move_group with the fitted one"
                  + (", and the simulated arm with it" if self._reload_body else ""))
        processes.kill(self._stack.planner)
        if self._reload_body:
            processes.kill(self._stack.body)
        self._reload, self._reload_at = "stop", now
        self._publish()

    def _tick_reload(self, now):
        """One tick of the move_group relaunch: wait for it (and the simulated
        arm, if respawned) to stop, start it again, and finish when the stack
        is ready. A failure or stack_timeout counts as a lost 'part'.
        """
        s = self._stack
        if self._reload == "stop":
            body_gone = not self._reload_body or not processes.alive(s.body)
            if not processes.alive(s.planner) and body_gone:
                self._part = s.repair_part()
                self._body_proc = s.respawn_body() if self._reload_body else None
                self._body_gap = False
                self._reload, self._reload_at = "start", now
            elif now - self._reload_at > RELOAD_KILL_AFTER:
                processes.kill(s.planner, "KILL")
                if self._reload_body:
                    processes.kill(s.body, "KILL")
            return
        # "start": back when the stack serves motion again and, with a new
        # arm, its joints are heard again. Whether it has the right tool is
        # motion_controller's to say, on its next answer.
        if self._reload_body and not self._link():
            self._body_gap = True
        body_back = (not self._reload_body
                     or (self._link() and (self._body_gap
                                           or now - self._reload_at > RELOAD_BODY_GAP)))
        if s.ready(self) and body_back:
            self._reload, self._part = None, None
            self._log(EventLog.LEVEL_INFO, "move_group relaunched with the fitted tool"
                      + ("; the simulated arm spawned again with it" if self._reload_body
                         else ""))
            self._reload_body, self._body_proc = False, None
            self._publish()
            return
        body = getattr(self, "_body_proc", None)
        failed = ((self._part is not None and self._part.poll() not in (None, 0))
                  or (body is not None and body.poll() not in (None, 0)))
        if failed or now - self._reload_at > self._stack_timeout:
            self._reload, self._part = None, None
            self._reload_body, self._body_proc = False, None
            self._publish()
            self._lose(now, "part", "move_group did not come back with the fitted tool",
                       "relaunching move_group")

    # ---- The ~/reset_world service ----
    def _srv_reset_world(self, req, res):
        """Put the simulator's loose objects back (stack_sim.reset_world).

        Only with the simulator connected, nothing moving and no tool change
        under way: an object put back under a moving arm, or under one being
        spawned again, is a collision nobody asked for.
        """
        reset = getattr(self._stack, "reset_world", None)
        if self._phase != LinkState.PHASE_CONNECTED or reset is None:
            return self._refuse(res, "reset_world", "only with the simulator connected")
        if self._motion_active:
            return self._refuse(res, "reset_world", "stop first")
        if self._reload is not None:
            return self._refuse(res, "reset_world", "the tool is being changed: wait")
        ok, msg = reset()
        if not ok:
            return self._refuse(res, "reset_world", msg)
        self._log(EventLog.LEVEL_INFO, msg)
        res.success, res.message = True, msg
        return res
