# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Opening a port: the rules of ~/set_port, the initial port, starting the stack, adopting one found up.

READS
  _adopt_until, _link_seen, _log, _option, _phase, _stack, _stacks.

WRITES
  _adopt_until, _adopted, _clock_failed, _clock_pending, _clock_try,
  _clock_why, _degraded, _motion_wait_at, _option, _phase, _port, _recovering,
  _silent_at, _stack, _step, _step_at, _up, _wait_clock_nodes.

CALLS (methods in other mixins or in the node file)
  _connecting_detail, _drop_ask, _enter_no_port, _link, _link_heard, _lose,
  _refuse, _set, _stop_clock.
"""

import time

from barc_interfaces.msg import (EventLog, LinkState)
from barc_utils.base_correction import correction_path, read_correction, report


# The first seconds of an adoption, until the first /link_ok sample.
ADOPT_WINDOW = 3.0
ADOPTING = "wait: adopting the stack"


class OpeningMixin:
    """Opening a port: the rules of ~/set_port, the initial port, starting the stack, adopting one found up."""

    # ---- Adopting a stack found up at birth ----
    def _adopt(self, stack):
        """A stack found up at birth: adopted, never duplicated.

        A link_manager that dies and comes back must not take the arm with
        it, so it starts by LOOKING, not assuming. Adopting is not trusting
        the clock nodes, though. A stack found up has two stories behind it,
        and they look the same from here: this node died and came back, with
        the clock nodes on the stack's clock since the connection that raised
        it; or the stack was raised by hand (sim_stack.sh up) or survived a
        partial stop, and then the launcher starts the clock nodes on the
        wall clock, always. CONNECTED straight away would be right for the
        first and would leave the second with motion_controller on wall time
        next to a simulated move_group, where every plan fails. So an adopted
        stack is CONNECTING, with the clock pending, like any other:
          - for up to ADOPT_WINDOW s, until the first /link_ok sample, it is
            "adopting the stack" (_tick_adopting), and set_port and
            disconnect are refused with ADOPTING;
          - then "ready", which waits for motion_controller (it may not exist
            yet) and ASKS the clock nodes that are up for use_sim_time,
            asynchronously (_clock_nodes_on). All of them already on the
            port's clock: the first story, CONNECTED without touching them --
            a clock restart there would take motion_controller down in the
            middle of whatever it was doing. Any other answer, or none in
            ASK_TIMEOUT s: the second story, and the clock restart as usual.
        """
        self._stack = stack
        self._port = stack.port
        self._clock_pending = True
        self._wait_clock_nodes = True
        self._adopted = True
        self._adopt_until = time.monotonic() + ADOPT_WINDOW
        self.get_logger().info(f"{stack.name} stack up at start: adopting it")
        # Published at once: the phase is never None once the node takes
        # requests, because a message with phase None does not serialise and
        # the exception would take the node down.
        self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                  detail=f"adopting the {stack.name} stack found up")

    # ---- The rules of ~/set_port ----
    def _refusal(self, stack, option, port_number):
        """Why opening `stack` with `option` is refused, or '' if it can be
        opened. Shared by ~/set_port and the initial port.
        """
        if self._adopt_until:
            return ADOPTING
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return "wait: the port is closing"
        if self._phase != LinkState.PHASE_NO_PORT:
            return "close the port first"
        if stack is None:
            return f"unknown port: {port_number}"
        if not stack.entry().available:
            return stack.entry().unavailable_reason
        return stack.option_error(option)

    def _srv_set_port(self, req, res):
        """~/set_port: open the chosen port and option, or refuse with the
        reason from _refusal.
        """
        stack = self._stacks.get(req.port)
        option = req.option.strip()
        why = self._refusal(stack, option, req.port)
        if why:
            return self._refuse(res, "connect", why)
        self._open(stack, option, wait_clock_nodes=False)
        res.success = True
        res.message = f"opening the {stack.name} port ({stack.label(option)})"
        return res

    # ------------------------------------------------------------------
    # Opening
    # ------------------------------------------------------------------
    def _open_initial(self, key, option):
        """Open the initial_port parameter at birth under the rules of
        ~/set_port; if refused, log it and stay in NO_PORT.
        """
        stack = next((s for s in self._stacks.values() if s.key == key), None)
        option = option.strip()
        self._phase = LinkState.PHASE_NO_PORT     # the rules, as for anybody
        why = self._refusal(stack, option, key)
        self._phase = None
        if why:
            self._log(EventLog.LEVEL_WARN, f"connect refused: {why}")
            self._enter_no_port()
            return
        self._open(stack, option, wait_clock_nodes=True)

    def _open(self, stack, option, wait_clock_nodes):
        """Opening: the port is set, the stack starts, the rest happens in the tick.

        With initial_port the clock nodes come up AFTER this node (the
        launcher starts it right after mode_manager and the watchdog, so
        Gazebo loads in parallel with everything else), and the clock
        restart must wait until they exist.
        """
        self._stack = stack
        self._port = stack.port
        # Resolved here, once: empty is "the default", and the stack is who
        # knows which one that is. /link_state then says what is open --
        # "arm_world.sdf" -- and the screen does not have to know the
        # default to show it, nor paint "-- choose --" with a port open.
        self._option = stack.label(option)
        self._wait_clock_nodes = wait_clock_nodes
        self._recovering = False
        self._degraded = ""
        self._log(EventLog.LEVEL_INFO,
                  f"opening the {stack.name} port ({self._option})")
        self._start_up()
        self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                  detail=stack.progress(self))

    def _start_up(self):
        """Run the stack's `up` and reset the clock-restart state for a fresh
        run. Called when a port opens and when the stack is raised again. Says in
        the event log which base correction the stack's models were built with.
        """
        self._up = self._stack.up(self._option)
        # The stack's launch files build the arm's model with the data
        # folder's base correction (barc_utils.base_correction): say which.
        xyz, problem = read_correction()
        said = report(xyz, problem, correction_path())
        if said:
            self._log(EventLog.LEVEL_WARN if said[0] else EventLog.LEVEL_INFO, said[1])
        self._stop_clock()            # what it heard was the old /clock
        self._clock_pending = True
        self._clock_try = 0
        self._clock_why = self._clock_failed = ""
        # A stack this node raised has a /clock nobody is on yet: nothing to
        # ask, the clock restart always (asking is only for an adoption).
        self._adopted = False
        self._drop_ask()
        self._motion_wait_at = 0.0
        self._silent_at = 0.0
        self._step, self._step_at = "up", time.monotonic()

    # ---- Adopting: the first seconds ----
    def _tick_adopting(self, now):
        """First /link_ok sample decides: on to "ready", or LINK_LOST.

        Not CONNECTED straight away: "ready" asks the clock nodes for
        use_sim_time and runs the clock restart unless all of them already
        run on this port's clock (see _adopt). A /link_ok that says false is
        LINK_LOST, with the clock still pending for the ladder. No sample at
        all in the window is not a lost link but a watchdog that is not
        publishing yet -- at the launcher's start its first /link_ok can come
        after the window, and reading that as lost would log "link lost" and
        "link recovered" with nothing lost -- so that is "ready" too, which
        waits for it (WAIT_WATCHDOG) with stack_timeout, as any connection
        does.
        """
        if not self._link_seen and now < self._adopt_until:
            return
        self._adopt_until = 0.0
        if self._link() or not self._link_heard():
            self._clock_try = 0
            self._motion_wait_at = 0.0
            self._step, self._step_at = "ready", now
            self._set(detail=self._connecting_detail())
        else:
            self._lose(now, "ok", "", "")
