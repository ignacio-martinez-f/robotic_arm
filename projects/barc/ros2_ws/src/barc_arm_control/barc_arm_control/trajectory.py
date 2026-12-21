# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Executing a FollowJointTrajectory goal on the firmware's ring.

ONE RESPONSIBILITY
  Take a goal of the action, put it on the arm, keep the ring fed as it
  empties, and report how it ended: accept or refuse it, preempt the goal
  executing, resample and cut it into chunks, follow the firmware's status,
  and answer the action client with feedback and a result.

WHY A PARTIAL CLASS
  TrajectoryMixin is part of ArmControl, not an object of its own: it shares
  the node's state (the status, the position, the goal on the arm, the
  publishers) with the other blocks, and the tests reach into that state
  through the node. It has no constructor; ArmControl creates every attribute.

WHAT LANDS HERE FROM THE WIRING
  /joint_states subscription          _on_joints
  action server                       _on_goal, _on_cancel, _execute
  0.02 s timer, and _on_status        _pump

NODE ATTRIBUTES IT READS
  _names, _period, _period_ms         the arm's joints and the sample period
  _status, _status_at                 the firmware's last ExecStatus and when
  _status_timeout, _resend_after,
  _stop_timeout, _stop_repeat,
  _start_tolerance                    the timing and tolerance parameters
  _chunk_pub, _command_pub            publishers of chunks and STOP commands
  _hb, _log                           heartbeat and event log
  get_logger(), get_clock()           the node's logger and clock

NODE ATTRIBUTES IT WRITES
  _position, _velocity, _position_at  where the arm is (from /joint_states)
  _run, _waiting                      the goal on the arm, the goal waiting
  _next_id                            the next trajectory id
  _orphan_stop                        the last STOP for a trajectory no goal owns

CALLS INTO OTHER BLOCKS
  EstopDrivesMixin._stop_why          whether the arm is stopped, and by whom
"""

import time

import numpy as np

from rclpy.action import CancelResponse, GoalResponse
from rclpy.task import Future

from arm_interfaces.msg import Drives, ExecCommand, ExecStatus, TrajectoryChunk
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory

from barc_interfaces.msg import EventLog

from barc_arm_control import readiness
from barc_arm_control.contract import BUSY, ID_MAX, SPC
from barc_arm_control.resample import BadTrajectory, Trajectory

# Results, as _finish() takes them.
SUCCEEDED, CANCELED, ABORTED = "succeeded", "canceled", "aborted"


class Run:
    """One goal, from the moment it is accepted until its result."""

    def __init__(self, handle, trajectory, queued_at):
        self.handle = handle
        self.trajectory = trajectory
        self.done = Future()
        self.queued_at = queued_at
        # Set when it starts on the arm.
        self.id = 0
        self.pos = None
        self.vel = None
        self.n = 0
        # The next sample to send, and when each chunk went out (by its
        # first_index).
        self.next = 0
        self.sent_at = {}
        # The firmware has reported this id: until then it may still be
        # showing the trajectory before, and only the first chunk goes out.
        self.seen = False
        # loaded_index as last seen, and when it last moved.
        self.loaded = -1
        self.loaded_at = 0.0
        self.executed = 0
        self.resent = 0
        # Why it is being stopped ("cancel" or "preempt"), and when the last
        # STOP went out.
        self.stopping = None
        self.stop_sent = 0.0
        # When it went on the arm, and the last status its feedback was
        # published for.
        self.started_at = 0.0
        self.fed = None
        # Queued while another trajectory was executing: see _start().
        self.preempts = False


class TrajectoryMixin:
    """The trajectory server's logic: see the module docstring."""

    # ---- Where the arm is (/joint_states) ----
    def _on_joints(self, msg):
        """Keep the arm's position and velocity in the node's joint order.

        Called by the /joint_states subscription. A message that does not
        carry every joint of the arm is ignored.
        """
        try:
            idx = [list(msg.name).index(n) for n in self._names]
        except ValueError:
            return
        self._position = np.array([msg.position[i] for i in idx])
        if len(msg.velocity) == len(msg.name):
            self._velocity = np.array([msg.velocity[i] for i in idx])
        self._position_at = time.monotonic()

    # ---- The action: accept, cancel, queue ----
    def _on_goal(self, request):
        """Refuse a goal that is not a motion of this arm's joints.

        Refused here, before it preempts anything: a malformed goal must not
        stop the one executing.
        """
        try:
            Trajectory(self._names, request.trajectory)
        except BadTrajectory as exc:
            self._log(EventLog.LEVEL_WARN, f"trajectory refused: {exc}")
            return GoalResponse.REJECT
        # The firmware drops every chunk while it is stopped, so a goal
        # accepted now could only wait and fail. Refused, it says why at once.
        if self._stop_why(time.monotonic()) is not None:
            self._log(EventLog.LEVEL_WARN,
                      "trajectory refused: the arm is stopped: rearm first")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        """Accept every cancel; stop the trajectory on the arm if it is this goal's.

        Called by the action server. A goal that is only waiting ends when
        _start sees the cancel request.
        """
        for run in (self._run, self._waiting):
            if run is not None and run.handle is handle:
                if run is self._run:
                    self._stop(run, "cancel")
                break
        return CancelResponse.ACCEPT

    async def _execute(self, handle):
        """Queue an accepted goal and wait for its result.

        Called by the action server. The goal replaces one still waiting, and
        preempts the one executing by stopping it; _pump starts it once the
        arm is still.
        """
        now = time.monotonic()
        run = Run(handle, Trajectory(self._names, handle.request.trajectory), now)
        if self._waiting is not None:
            self._finish(self._waiting, ABORTED,
                         "replaced by a newer trajectory before it started")
        self._waiting = run
        if self._run is not None:
            run.preempts = True
            self._stop(self._run, "preempt")
        self._pump()
        return await run.done

    # ---- The loop: one pass over everything that can happen ----
    def _pump(self):
        """One pass of the trajectory logic: stop, silence, follow, start, heartbeat.

        Called by the 0.02 s timer, by every status, and by the stop service,
        so a stop ends the goals at once and not at the next status.
        """
        now = time.monotonic()
        silent = self._status is None or now - self._status_at > self._status_timeout
        why = self._stop_why(now)
        if why is not None:
            # Stopped: the firmware has emptied the ring, or is about to, and
            # drops every chunk until the stop is released. Both goals end
            # here, saying so; the arm is still, or braking on its own.
            for run in (self._run, self._waiting):
                if run is not None:
                    self._finish(run, ABORTED, f"the arm is stopped ({why})")
        run = self._run
        if run is not None:
            if silent:
                age = now - self._status_at if self._status is not None else 0.0
                self._send_stop(run.id, now)
                self._finish(run, ABORTED,
                             f"the arm's status went quiet for {age:.1f} s at sample "
                             f"{run.executed} of {run.n}")
            else:
                self._step(run, now)
        if not silent:
            # A trajectory playing that no goal owns is stopped: one whose
            # first chunk arrived after its goal had already ended, or one
            # left playing by an earlier run of this node. Nothing here would
            # ever end it, and the arm must not move with nobody answering
            # for it.
            st = self._status
            owned = self._run is not None and self._run.id == st.trajectory_id
            if st.state in (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING) \
                    and not owned:
                self._send_stop(st.trajectory_id, now)
        if self._run is None and self._waiting is not None:
            self._start(self._waiting, now, silent)
        if why is not None:
            self._hb.degraded(f"the arm is stopped ({why})")
        elif not silent and self._status.drives != Drives.DRIVES_ALL:
            off = readiness.driver_words(~self._status.drives & Drives.DRIVES_ALL)
            self._hb.degraded("the arm's drives are de-energised" if off == "all"
                              else f"the arm's drivers {off} are de-energised")
        elif self._run is not None:
            self._hb.busy(f"executing trajectory {self._run.id}")
        else:
            self._hb.ok()

    # ---- Putting a goal on the arm ----
    def _start(self, run, now, silent):
        """Put the waiting goal on the arm, once the arm is still."""
        waited = now - run.queued_at
        if run.handle.is_cancel_requested:
            self._finish(run, CANCELED, "cancelled before it started")
            return
        if silent:
            if waited > self._status_timeout:
                self._finish(run, ABORTED,
                             f"no status from the arm in {self._status_timeout:.1f} s: "
                             "is its session open?")
            return
        st = self._status
        if st.state in BUSY:
            # Still stopping the previous trajectory (_pump stops one that no
            # goal owns).
            if waited > self._stop_timeout:
                self._finish(run, ABORTED,
                             f"the arm did not stop the trajectory it held in "
                             f"{self._stop_timeout:.1f} s")
            return
        # A hold that preempted a trajectory is done: the firmware has already
        # brought the arm to rest along its path, and going back to where the
        # hold was asked would undo that braking.
        if run.preempts and run.trajectory.is_hold():
            self._finish(run, SUCCEEDED, "held where the stop left the arm")
            return
        if self._position is None or now - self._position_at > self._status_timeout:
            self._finish(run, ABORTED, "no /joint_states from the arm: where it is "
                         "is unknown")
            return
        if run.trajectory.starts_at_zero:
            gap = float(np.max(np.abs(run.trajectory.positions[0] - self._position)))
            if gap > self._start_tolerance:
                self._finish(run, ABORTED,
                             f"the trajectory starts {gap:.3f} rad from where the arm "
                             f"is; the most allowed is {self._start_tolerance:.3f}",
                             FollowJointTrajectory.Result.INVALID_GOAL)
                return
        run.pos, run.vel = run.trajectory.samples(self._position, self._period)
        run.n = len(run.pos)
        # Never an id the firmware holds: one it still holds with the same
        # number would take the new chunks as repeats.
        run.id = max(self._next_id, st.trajectory_id + 1)
        if run.id > ID_MAX:
            run.id = 1
        self._next_id = run.id + 1
        self._waiting = None
        self._run = run
        run.started_at = now
        self._step(run, now)

    # ---- Following the firmware: step, upload, end ----
    def _step(self, run, now):
        """Follow the firmware's status for the trajectory on the arm."""
        st = self._status
        if st.trajectory_id == run.id:
            run.seen = True
        elif run.seen:
            self._finish(run, ABORTED,
                         f"the arm dropped the trajectory at sample {run.executed} of "
                         f"{run.n}: it now reports trajectory {st.trajectory_id}")
            return
        if not run.seen:
            # The firmware still shows the previous trajectory, which is still.
            # Only the first chunk goes out until it takes this one: a later
            # chunk of a new id that arrived first would be REJECTED.
            if run.stopping is not None:
                if run.stopping == "cancel":
                    self._finish(run, CANCELED, "cancelled before it started")
                else:
                    self._finish(run, ABORTED,
                                 "preempted by a new trajectory before it started")
                return
            if st.state in BUSY:
                # One nobody owns, being stopped (_pump); the first chunk is
                # sent again once the arm is still.
                if now - run.started_at > self._stop_timeout:
                    self._finish(run, ABORTED, "another trajectory is playing on "
                                 "the arm and does not stop")
                return
            first = run.sent_at.get(0)
            if first is None or now - first > self._resend_after:
                self._send_chunk(run, 0, now)
                run.next = min(SPC, run.n)
            return

        run.executed = min(st.executed_index, run.n)
        if st.state in (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING):
            if run.stopping is not None:
                if now - run.stop_sent > self._stop_repeat:
                    self._send_stop(run.id, now)
                    run.stop_sent = now
            else:
                self._upload(run, st, now)
            self._feedback(run)
        elif st.state == ExecStatus.STATE_STOPPING:
            self._feedback(run)
        elif st.state == ExecStatus.STATE_HOLDING:
            self._feedback(run)
            self._ended(run, st)

    def _upload(self, run, st, now):
        """Send chunks while the ring has room for a whole one."""
        loaded = st.loaded_index
        if loaded != run.loaded:
            run.loaded, run.loaded_at = loaded, now
        # A chunk lost on the way: loaded_index stands still behind what went
        # out, and the chunk it waits for left long enough ago. The firmware
        # drops everything after it, so everything after it goes again.
        sent = run.sent_at.get(loaded)
        if (loaded < run.next and sent is not None
                and now - sent > self._resend_after
                and now - run.loaded_at > self._resend_after):
            run.next = loaded
            run.resent += 1
            self.get_logger().info(
                f"trajectory {run.id}: sample {loaded} not loaded, sending again from it")
        room = st.free_slots - (run.next - loaded)
        while run.next < run.n and room >= SPC:
            count = self._send_chunk(run, run.next, now)
            run.next += count
            room -= count

    def _ended(self, run, st):
        """The firmware holds: say how the trajectory ended."""
        where = f"at sample {run.executed} of {run.n}"
        error = st.error
        if error == ExecStatus.ERROR_NONE and run.executed >= run.n - 1:
            self._finish(run, SUCCEEDED, "")
        elif error == ExecStatus.ERROR_STOPPED and run.handle.is_cancel_requested:
            self._finish(run, CANCELED, f"cancelled {where}")
        elif error == ExecStatus.ERROR_STOPPED and run.stopping == "preempt":
            self._finish(run, ABORTED, f"preempted by a new trajectory {where}")
        elif error == ExecStatus.ERROR_STOPPED:
            self._finish(run, ABORTED,
                         f"the arm stopped {where} on a stop this node did not send")
        elif error == ExecStatus.ERROR_UNDERRUN:
            self._finish(run, ABORTED,
                         f"the arm's ring ran dry {where}: the chunks did not arrive "
                         "in time")
        elif error == ExecStatus.ERROR_ESTOP:
            self._finish(run, ABORTED, f"the arm's physical stop was pressed {where}")
        elif error == ExecStatus.ERROR_REJECTED:
            self._finish(run, ABORTED, f"the arm refused a chunk {where}")
        else:
            self._finish(run, ABORTED, f"the arm holds {where} with error {error}")

    # ---- To the firmware: chunks and STOP ----
    def _send_chunk(self, run, first, now):
        """Publish one chunk of the trajectory from sample `first`; return its sample count.

        Called by _step for the first chunk and by _upload for the rest. The
        chunk is padded to the fixed size of the message.
        """
        count = min(SPC, run.n - first)
        msg = TrajectoryChunk()
        msg.trajectory_id = run.id
        msg.first_index = first
        msg.period_ms = self._period_ms
        msg.last = first + count >= run.n
        msg.count = count
        joints = len(self._names)
        position = np.zeros(SPC * joints, dtype=np.float32)
        velocity = np.zeros(SPC * joints, dtype=np.float32)
        position[:count * joints] = run.pos[first:first + count].reshape(-1)
        velocity[:count * joints] = run.vel[first:first + count].reshape(-1)
        msg.position = position
        msg.velocity = velocity
        self._chunk_pub.publish(msg)
        run.sent_at[first] = now
        return count

    def _send_stop(self, trajectory_id, now):
        """Publish a STOP for one trajectory id.

        Called whenever a trajectory must end: a cancel, a preempt, a silent
        status, a trajectory no goal owns. Id 0 means none and is not sent.
        """
        if trajectory_id == 0:
            return
        if self._run is None or self._run.id != trajectory_id:
            # One nobody here owns: not more often than a goal's own.
            last_id, last_at = self._orphan_stop
            if last_id == trajectory_id and now - last_at < self._stop_repeat:
                return
            self._orphan_stop = (trajectory_id, now)
        self._command_pub.publish(ExecCommand(command=ExecCommand.COMMAND_STOP,
                                              trajectory_id=trajectory_id))

    def _stop(self, run, why):
        """Stop the trajectory on the arm; its result comes when it holds."""
        if run.stopping is None:
            run.stopping = why
        if run.seen:
            now = time.monotonic()
            self._send_stop(run.id, now)
            run.stop_sent = now

    # ---- To the action client: feedback and result ----
    def _feedback(self, run):
        """Publish the action's feedback: where the firmware is, against where the arm is.

        Called by _step on every status of a goal on the arm.
        """
        # Once per status: the timer calls in between with nothing new.
        if run.fed is self._status:
            return
        run.fed = self._status
        k = min(run.executed, run.n - 1)
        fb = FollowJointTrajectory.Feedback()
        fb.header.stamp = self.get_clock().now().to_msg()
        fb.joint_names = list(self._names)
        fb.desired.positions = [float(x) for x in run.pos[k]]
        fb.desired.velocities = [float(x) for x in run.vel[k]]
        t = k * self._period
        fb.desired.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        if self._position is not None:
            fb.actual.positions = [float(x) for x in self._position]
            fb.error.positions = [float(d - a) for d, a in zip(run.pos[k], self._position)]
            if self._velocity is not None:
                fb.actual.velocities = [float(x) for x in self._velocity]
        run.handle.publish_feedback(fb)

    def _finish(self, run, outcome, text,
                code=FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED):
        """End a goal: its state, its result, and a line if it did not succeed."""
        if run.done.done():
            return
        result = FollowJointTrajectory.Result()
        result.error_string = text
        if outcome == SUCCEEDED:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            run.handle.succeed()
        elif outcome == CANCELED and run.handle.is_cancel_requested:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            run.handle.canceled()
            self._log(EventLog.LEVEL_INFO, f"trajectory {text}")
        else:
            result.error_code = code
            run.handle.abort()
            self._log(EventLog.LEVEL_WARN, f"trajectory aborted: {text}")
        if run.resent:
            self.get_logger().info(
                f"trajectory {run.id}: sent again from a lost chunk {run.resent} time(s)")
        if self._run is run:
            self._run = None
        if self._waiting is run:
            self._waiting = None
        run.done.set_result(result)
