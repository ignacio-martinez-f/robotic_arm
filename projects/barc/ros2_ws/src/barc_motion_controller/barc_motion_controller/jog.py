# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The jog: a stream of small steps from input_router.

Each step is accepted with the authority and the arm free, resolved and sent
in a worker thread, one at a time (steps that arrive meanwhile are dropped).
Its duration comes from the jog's speed and accelerations. A refusal is
logged once per gesture; the JOG state ends after jog_idle_timeout of quiet.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _activity _holds _jog_a _jog_a_fallback _jog_a_fraction _jog_linger
       _jog_min_dt _jog_notice _jog_refusal_lock _jog_refused _jog_v _jog_why
       _joint_names _limits_file _log _traj_client
WRITES _jog_a_joint _jog_busy _jog_deadline _jog_dropped _jog_notice_t
       _jog_refusal_key _jog_refusal_t
CALLS  _claim _controller_failure _current_positions _jog_targets _permitted
       _release
"""

import math
import os
import re
import threading
import time

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import EventLog, JogStep


# One jog notice every this many seconds at most [s]. A notice says a step
# went ahead not quite as asked, and the stick would repeat it at 25 Hz. Only
# notices: a REFUSAL is never braked by time (see _jog_refuse), because a
# refusal that does not reach the log is a press that did nothing for no
# reason anyone can see.
JOG_NOTICE_INTERVAL = 2.0


class JogMixin:
    """The jog: a stream of small steps from input_router."""

    # ---- Jog ----

    def _expire_jog(self):
        """Drop the JOG state once the stick has been quiet long enough.

        A jog is a stream of increments, not one motion, so it has no natural
        end to report. The quiet period is what distinguishes a released stick
        from the gap between two steps, and it is why letting go produces one
        transition back to IDLE instead of one per increment.
        """
        if self._activity != ExecutionState.ACTIVITY_JOG or self._jog_busy:
            return
        # Wall clock, deliberately, not the node clock. This measures how long
        # a hand has been off a stick, which has nothing to do with simulation
        # time: under use_sim_time a paused Gazebo would freeze the deadline and
        # leave the system reporting JOG for as long as the pause lasted.
        if time.monotonic() < self._jog_deadline:
            return
        self._release()

    def _on_jog(self, msg: JogStep):
        """Subscription callback of the jog stream: run the step in a thread, or
        refuse or drop it."""
        asked_at = time.monotonic()
        # input_router refuses a jog the flags do not allow before it gets
        # here; this one is the step that crossed a change of state on the way.
        why = self._permitted("jog")
        if why:
            self._jog_refuse(f"jog refused: {why}", asked_at)
            return

        if self._jog_busy:
            # Dropped on purpose, and not a refusal: the stick keeps emitting,
            # so the operator never notices a missing step, and the arm cannot
            # outrun the hand.
            self._jog_dropped += 1
            return

        if not self._claim(ExecutionState.ACTIVITY_JOG, "jog"):
            self._jog_refuse("jog refused: the arm is already busy", asked_at)
            return

        self._jog_deadline = time.monotonic() + self._jog_linger
        self._jog_busy = True
        threading.Thread(target=self._run_jog, args=(msg, asked_at),
                         daemon=True).start()

    def _jog_refuse(self, text: str, asked_at: float):
        """Tell the operator a jog step was not made. Every time, once per gesture.

        EVERY TIME, and not once every so many seconds: a brake by time eats
        the refusal of the press that follows another within it, and that
        press looks like one that did nothing. That is exactly what an
        operator cannot tell apart from a dead system.

        ONCE PER GESTURE, because a stick held against the same wall asks
        again at 25 Hz and the log would fill faster than it can be read. A
        refusal is the same gesture as the one before when it says the same
        thing -- the sentence with its numbers taken out, which drift with
        the settling of the arm -- and its step was asked for less than
        jog_idle_timeout after that refusal: the stick never let go. Two
        presses of a button are two gestures, and each one gets its line.
        """
        key = re.sub(r"[-+]?\d+(?:\.\d+)?", "#", text)
        with self._jog_refusal_lock:
            same = (key == self._jog_refusal_key
                    and asked_at - self._jog_refusal_t < self._jog_linger)
            self._jog_refusal_key = key
            self._jog_refusal_t = time.monotonic()
        if not same:
            self._log(EventLog.LEVEL_WARN, text)

    def _run_jog(self, msg: JogStep, asked_at: float):
        """One jog step, in a worker thread: resolve, send, wait for the end.

        A step that is not made says why, through _jog_refuse; a notice, at
        most once every JOG_NOTICE_INTERVAL. The step is released when the
        controller reports the end of the motion, or when its computed
        duration plus a margin has passed.
        """
        try:
            targets = self._jog_targets(msg)
            if targets is None:
                self._jog_refuse(self._jog_why if self._jog_refused else
                                 f"could not work out the jog ({self._jog_why})",
                                 asked_at)
                return
            if self._jog_notice:
                now = time.monotonic()
                if now - self._jog_notice_t > JOG_NOTICE_INTERVAL:
                    self._jog_notice_t = now
                    self._log(EventLog.LEVEL_WARN, self._jog_notice)
            cur = self._current_positions() or targets
            dt = self._jog_duration([abs(t - c) for t, c in zip(targets, cur)])

            traj = JointTrajectory()
            traj.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in targets]
            sec = int(dt)
            pt.time_from_start = Duration(sec=sec, nanosec=int((dt - sec) * 1e9))
            traj.points = [pt]

            if not self._traj_client.wait_for_server(timeout_sec=1.0):
                self._jog_refuse("could not send the jog: the trajectory "
                                 "controller is not answering", asked_at)
                return
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            holds = self._holds
            future = self._traj_client.send_goal_async(goal)

            # Polled, never spun. rclpy.spin_until_future_complete() would add
            # this node to the GLOBAL executor while the MultiThreadedExecutor
            # in main() already owns it, and two executors competing for one
            # node's callbacks deadlock it. A single jog step spaced well apart
            # can survive that; a real stick burst wedges the node outright.
            # The executor thread completes the future either way, so waiting
            # for it is all this thread has to do.
            t0 = time.monotonic()
            while not future.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.01)

            # AND THEN THE END IS WAITED FOR, not just the acceptance.
            #
            # `send_goal_async` completes when the controller ACCEPTS the
            # trajectory, which is almost at once. Releasing there would leave
            # the system saying JOG only for the linger and going back to IDLE
            # with the arm still moving: invisible with 1 mm increments -- the
            # motion ends before the linger -- and obvious with a 100 mm one.
            #
            # The bound is the computed duration plus a margin: if the result
            # does not arrive, the step is released anyway. A jog that stays
            # stuck blocks every following one, and that is worse than a sign
            # that goes out early.
            handle = future.result() if future.done() else None
            if handle is not None and getattr(handle, "accepted", False):
                result = handle.get_result_async()
                t1 = time.monotonic()
                while not result.done() and time.monotonic() - t1 < dt + 2.0:
                    time.sleep(0.01)
                # A step the controller gave up on says why -- the arm's ring
                # ran dry, its status went quiet -- unless a hold from here
                # ended it, which is a stop and not a failure.
                res = result.result() if result.done() else None
                if (res is not None and res.status == GoalStatus.STATUS_ABORTED
                        and holds == self._holds):
                    self._log(EventLog.LEVEL_WARN,
                              f"jog step failed: {self._controller_failure(res.result)}")
        finally:
            # Counted from the END of the step, not its start: the operator has
            # not let go until the arm has finished the increment they asked for.
            self._jog_deadline = time.monotonic() + self._jog_linger
            self._jog_busy = False

    def _jog_duration(self, reaches):
        """How long the slowest joint needs, given the speed and acceleration.

        `reaches` [rad] is how far each joint goes, in the order of
        joint_names. Each joint has its own acceleration (_jog_accels); the
        step takes the longest of their times, so no joint is asked for more
        than its own.

        For one joint, the shortest time that honours BOTH bounds, starting
        and ending at rest. Short moves never reach the speed limit and are
        ruled by acceleration alone; long ones cruise:

            d <= v^2/a     triangular    t = 2*sqrt(d/a)
            otherwise      trapezoidal   t = d/v + v/a

        This is a TIME, not a profile. Shaping the motion inside it belongs to
        the driver -- the controller here, the firmware on the real arm -- for
        the same reason the braking ramp is not built in this node (see
        _interrupt). What this must not do is hand the driver a deadline it
        can only meet by exceeding the limits, which is exactly what a fixed
        duration does.
        """
        v = max(self._jog_v, 1e-6)
        worst = 0.0
        for reach, a in zip(reaches, self._jog_accels()):
            a = max(a, 1e-6)
            if reach <= v * v / a:
                t = 2.0 * math.sqrt(reach / a)
            else:
                t = reach / v + v / a
            worst = max(worst, t)
        return max(worst, self._jog_min_dt)

    def _jog_accels(self):
        """The jog acceleration of each joint [rad/s^2], in joint_names order.

        Read once, the first time a jog needs it: jog_max_joint_accel, capped
        at jog_accel_fraction of the joint's studied limit (joint_limits.yaml).
        A joint the file does not limit, or no file at all, gets
        jog_accel_fallback: a jog never runs on a limit nobody wrote down.
        """
        if getattr(self, "_jog_a_joint", None) is not None:
            return self._jog_a_joint
        limits = {}
        path = self._limits_file
        try:
            if not path:
                path = os.path.join(get_package_share_directory("barc_moveit_config"),
                                    "config", "joint_limits.yaml")
            with open(path, encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            for name, lim in (data.get("joint_limits") or {}).items():
                if lim.get("has_acceleration_limits") and lim.get("max_acceleration"):
                    limits[name] = float(lim["max_acceleration"])
        except (OSError, PackageNotFoundError, yaml.YAMLError, AttributeError) as exc:
            self._log(EventLog.LEVEL_WARN,
                      f"no joint limits for the jog ({exc}); every joint jogs at "
                      f"{self._jog_a_fallback} rad/s^2")
        accels = []
        for name in self._joint_names:
            if name in limits:
                accels.append(min(self._jog_a, self._jog_a_fraction * limits[name]))
            else:
                accels.append(min(self._jog_a, self._jog_a_fallback))
        self.get_logger().info(
            "jog acceleration per joint: " + ", ".join(
                f"{n} {a:.2f}" for n, a in zip(self._joint_names, accels)))
        self._jog_a_joint = accels
        return accels
