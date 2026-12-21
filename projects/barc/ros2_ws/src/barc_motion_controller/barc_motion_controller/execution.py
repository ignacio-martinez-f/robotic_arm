# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The trajectory on the controller: sending it, waiting for it, stopping it.

Every planned trajectory goes to the FollowJointTrajectory action from here.
A stop or a pause is a hold goal sent to the same action; the deceleration
ramp belongs to the driver. After a hold the arm is waited for until it
is at rest.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _controller_action _cut _joint_names _pb_paused _pb_stop _traj_client
       _wait_lock
WRITES _act_base _act_dur _exec_t0 _executing _holds _inflight _last_hold _wait
CALLS  _act_progress _await_server _current_positions _duration
       _give_up_if_server_gone _same_server
"""

import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_motion_controller.server_waits import ServerLost


# THE ARM AT REST AFTER A HOLD: no joint moving more than SETTLE_TOL [rad] for
# SETTLE_WINDOW [s], waited for at most SETTLE_TIMEOUT [s]. A pause is worked
# out from where the arm ends up, not from where it was when the pause was
# asked for: the real arm brakes along its path for a while after the order,
# and a plan made while it still moves starts from the wrong place. Wall
# time, like SERVER_TIMEOUT.
SETTLE_TOL = 5e-4
SETTLE_WINDOW = 0.2
SETTLE_TIMEOUT = 3.0

# A trajectory the controller aborted within this long after one of this
# node's holds went out was ended by that hold, not by a fault (see
# hold_preempted).
HOLD_LOOKBACK = 1.0           # [s]


def hold_preempted(last_hold, sent_at, lookback=HOLD_LOOKBACK):
    """Whether an aborted trajectory was preempted by this node's own hold.

    A pause sends a hold goal with send_goal_async, and the controller
    aborts the running trajectory for it ("preempted by new incoming
    action"). Two ways the abort can be read wrong if only the playback
    state is looked at when the result comes back:
      - the pause is already lifted (a dead-man let go and pressed again
        within a few tens of ms): nothing says "paused" any more;
      - the hold of a pause reaches the controller AFTER the trajectory sent
        on the resume, and preempts that one instead.
    Both are a hold of ours sent since shortly before this trajectory went
    out. Read as "preempted", the caller replans the rest from where the arm
    is, as after any pause.
    """
    return last_hold is not None and last_hold >= sent_at - lookback


class ExecutionMixin:
    """The trajectory on the controller: sending it, waiting for it, stopping it."""

    # ---- The trajectory on the controller ----

    def _wait_still(self):
        """Wait for the arm to come to rest; its joint positions then.

        See SETTLE_TOL. Polled like the jog: the executor completes the
        joint_states callbacks on its other threads meanwhile.
        """
        ref = self._current_positions()
        since = end = time.monotonic()
        end += SETTLE_TIMEOUT
        while time.monotonic() < end:
            time.sleep(0.02)
            cur = self._current_positions()
            if cur is None:
                continue
            if ref is None or max(abs(a - b) for a, b in zip(cur, ref)) > SETTLE_TOL:
                ref, since = cur, time.monotonic()
            elif time.monotonic() - since >= SETTLE_WINDOW:
                break
        return self._current_positions() or ref

    async def _execute(self, traj):
        """Hand a planned trajectory to the controller and wait for its end.

        Returns (outcome, text): "done"; "preempted" when a pause, a stop or
        an estop from here ended it; "failed" with the sentence the operator
        reads, which carries the controller's own reason when it gave one.
        """
        if not self._traj_client.wait_for_server(timeout_sec=3.0):
            return "failed", "arm_controller not available"
        # A zero stamp means "start now": a stamp from the planner's clock
        # could be the wall clock against a controller on simulated time.
        traj.header.stamp = Time()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        ready = self._same_server(self._controller_action, self._traj_client)
        sent_at = time.monotonic()
        try:
            gh = await self._await_server(
                self._traj_client.send_goal_async(goal), ready, "arm_controller")
        except ServerLost as exc:
            return "failed", str(exc)
        if not gh.accepted:
            return "failed", "arm_controller refused the trajectory"

        self._inflight = gh
        self._exec_t0 = self.get_clock().now()
        self._act_dur = self._duration(traj)
        self._executing = True
        # A pause or a stop that came while the goal was on its way found
        # nothing executing to hold: it is acted on now.
        if self._pb_stop or not self._pb_paused.is_set() or self._cut is not None:
            self._interrupt()
        try:
            res = await self._await_server(gh.get_result_async(), ready, "arm_controller")
        except ServerLost as exc:
            return "failed", str(exc)
        finally:
            # What this trajectory made of the action stays in the base: a
            # pause replans the rest, and the new plan starts from here.
            self._act_base = self._act_progress()
            self._act_dur = 0.0
            self._executing = False
            self._inflight = None
        if (res.status == GoalStatus.STATUS_SUCCEEDED
                and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL):
            return "done", ""
        if self._pb_stop or not self._pb_paused.is_set() or self._cut is not None:
            return "preempted", ""
        if hold_preempted(self._last_hold, sent_at):
            return "preempted", ""
        return "failed", self._controller_failure(res.result)

    @staticmethod
    def _controller_failure(result):
        """The sentence for a trajectory the controller gave up on, its reason inside."""
        if result.error_string:
            return f"arm_controller aborted the trajectory: {result.error_string}"
        return f"arm_controller aborted the trajectory ({result.error_code})"

    def _interrupt(self):
        """Stop what is running, now.

        It issues the order and no more. Bringing the arm down along a
        deceleration ramp is the DRIVER's job, and on this arm that means the
        firmware: it owns a playback clock it can scale from one to zero, which
        holds the programmed path exactly instead of braking off it.

        The ramp is not built here. A ramp computed in this node extrapolates
        the current joint velocities and therefore leaves the path: a paused
        arm would come to rest off the line or the circle it was on, and the
        rest of it could not be flown from there. It would also be code that
        only ever runs in the simulator, in the node whose whole purpose is
        to behave the same in both.

        So the simulated arm stops abruptly: the controller holds position and
        Gazebo does the rest. That is honest about where the ramp lives rather
        than hiding a firmware responsibility inside the application layer.
        """
        # "Hold where you are" is the stop order in the dialect this driver
        # speaks. One point, at the position the arm is at: no deceleration
        # profile, no limits, nothing this node has to know about how the arm
        # comes to rest. The driver decides that -- the JTC here, the firmware
        # and its playback clock on the real arm.
        #
        # It has to go as an ACTION goal, and that is not a style choice.
        # ros2_control's JTC ignores its topic interface while an action goal is
        # active, so the empty trajectory that normally means "stop" is dropped
        # on the floor mid-motion; only a new goal preempts the running one.
        #
        # And it goes whoever sent the trajectory running. Cancelling the one
        # this node sent would do on its own, but cancelling a planner does
        # not always stop what it sent: measured against Gazebo, a cancelled
        # /sequence_move_group execution carried on for six seconds. The hold
        # stops the arm whatever put it in motion.
        self._send_hold()

        # NO SERVER, NOBODY TO CANCEL. If move_group is gone the cancel goes out
        # to nobody and its answer, like the result, never arrives: the wait is
        # given up right here instead of letting _watch_wait collect it seconds
        # later.
        if self._give_up_if_server_gone(immediate=True):
            return

        gh = self._inflight
        if gh is None:
            return
        try:
            gh.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warning(f"could not cancel the motion: {exc}")
        # AND IF IT IS THERE BUT SILENT, it is not waited for forever either.
        # Measured: a SIGTERM to move_group with a Pilz segment running leaves
        # it hung in its own shutdown, the process alive and its action in the
        # graph, answering neither the result nor the cancel. Neither
        # link_manager nor the graph sees it die, and without this Stop -- or
        # the estop -- would not release the routine. The time of the stop is
        # noted and _watch_wait gives up after SERVER_TIMEOUT; the order to the
        # controller has already gone out above.
        with self._wait_lock:
            if self._wait is not None and self._wait[4] is None:
                self._wait[4] = time.monotonic()

    def _send_hold(self):
        """The hold goal of _interrupt, on its own: see the comments there.

        Apart so that a wait given up on can stop the arm without also
        cancelling on a server that is not there.
        """
        cur = self._current_positions()
        if cur is not None and self._traj_client.wait_for_server(timeout_sec=0.5):
            hold = JointTrajectory()
            hold.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in cur]
            pt.velocities = [0.0] * len(cur)
            pt.time_from_start = Duration(sec=0, nanosec=int(0.05 * 1e9))
            hold.points = [pt]
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = hold
            self._holds += 1
            self._last_hold = time.monotonic()
            self._traj_client.send_goal_async(goal)
