# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Goals: one joint, HOME, a taught point and a point written as numbers.

Every action that sends the arm somewhere, and the helper that sends a
joint goal.

READS
  self._base_frame, self._flange_frame, self._goal_cli, self._home,
  self._joints, self._limits, self._state, self.get_clock.
WRITES
  (none)
CALLS
  self._call (door.py), self._log (the node), self._motion_refused (door.py).
"""

from std_srvs.srv import Trigger
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.action import MoveToPosition
from barc_interfaces.msg import EventLog, SystemState

from .arguments import DEG


class GoalsMixin:
    """Every action that sends the arm to a goal: a joint, HOME, a point, numbers."""

    # ---- One joint and the joint-goal helper ----
    def _act_joint(self, source, argument=""):
        """Take ONE joint to an angle: `j3:45`, in degrees.

        Not a jog. A jog says how far to move and this says WHERE to go, which
        is what is needed when the number is known -- a posture off a drawing,
        a manufacturer's zero -- and counting it out in increments would ask
        the operator to do the subtraction.

        It goes as a joint goal: no inverse kinematics and no ambiguity. The
        other five joints stay where they are, read from /joint_states rather
        than assumed: assuming them would move five joints to place one.

        THE LIMITS ARE CHECKED HERE, and stated. Sending it and letting it fail
        below gives a refusal with no numbers ("could not plan") when what the
        operator needs to know is how far they can ask.
        """
        raw = argument.strip().lower()
        name, _, value = raw.partition(":")
        if not name.startswith("j") or not value:
            return False, "use j1..j6 and the angle, e.g. j3:45"
        try:
            index = int(name[1:])
        except ValueError:
            return False, f"'{name}' is not a joint; use j1..j6"
        try:
            degrees = float(value)
        except ValueError:
            return False, f"'{value}' is not an angle"

        # Before the joint readings: with no arm connected there are none, and
        # "not known yet" would hide the reason that matters.
        why = self._motion_refused("goal")
        if why:
            return False, why
        msg = self._joints
        if msg is None or not msg.name:
            return False, "joint positions not known yet"
        if not 1 <= index <= len(msg.name):
            return False, f"there is no joint {index}; there are {len(msg.name)}"

        target = degrees * DEG
        joint = msg.name[index - 1]
        lim = self._limits.get(joint)
        if lim is not None and not lim[0] <= target <= lim[1]:
            return False, (f"{joint} reaches from {lim[0] / DEG:.1f} to "
                           f"{lim[1] / DEG:.1f} degrees; {degrees:.1f} is outside")

        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        positions = list(msg.position)
        positions[index - 1] = target
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(v) for v in positions]
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"{joint} to {degrees:.1f} degrees")
        return True, f"{joint} to {degrees:.1f}"

    def _send_joints(self, targets, what, unplanned=False, then=None):
        """Send a joint goal and, if it is reached, call `then` (no arguments).

        Not awaited, like every call of this door: the outcome comes on
        callbacks, and a goal refused or failed is logged with `what`.
        """
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(x) for x in targets]
        goal.unplanned = unplanned

        def ended(fut):
            res = fut.result()
            if res is not None and res.result.success:
                if then is not None:
                    then()
                return
            why = res.result.message if res is not None else "no answer"
            self._log(EventLog.LEVEL_WARN, f"{what} did not end: {why}")

        def accepted(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                self._log(EventLog.LEVEL_WARN, f"{what} refused by motion_controller")
                return
            handle.get_result_async().add_done_callback(ended)

        self._goal_cli.send_goal_async(goal).add_done_callback(accepted)
        self._log(EventLog.LEVEL_INFO, f"going to {what}")

    # ---- HOME, a taught point and a point written as numbers ----
    def _act_home(self, source, argument=""):
        """Go back to the origin THE OPERATOR IS WORKING FROM.

        Which origin that is depends on the work space selected, and the two
        cases are really different, not a variant of one another:

          fixed       the rest posture, `home_position`: the joint zeros
                      with the forearm 8 degrees down and the wrist 8 up,
                      the tool level. A POSTURE, sent in
                      joint space: no inverse kinematics and no ambiguity.
          space N     the zero marked in that space. A POINT, sent as a
                      cartesian goal; the tool keeps its orientation, because
                      a work zero stores translation and nothing else.

        It makes sense this way because "home" means "the place I am measuring
        from". With a relative space selected, the machine's rest posture is
        not where the numbers on screen hang from, and going there would be
        leaving the part.

        WHAT THIS COSTS. The joint home is a way out of a stop: against one
        the cartesian jog stops working -- the inverse kinematics has no
        neighbouring solution, every increment is refused and the arm looks
        frozen for no visible reason -- and getting out takes a joint move.
        With a relative space selected, HOME is not that move. `joint jN:0` is:
        it takes one joint to an angle in joint space, and the screen has it
        next to every joint.
        """
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"

        st = self._state
        if st is not None and st.drives_enabled and not st.homed:
            # THE FIRST HOME since enabling: in joints, unplanned and without
            # the soft limits, from wherever the arm came to rest with its
            # drives off (MoveToPosition.unplanned). Always the fixed home,
            # whatever the work space: it is the machine finding itself. Its
            # success is what makes the soft limits hold (mode_manager ~/homed).
            self._send_joints(self._home, "the first HOME", unplanned=True,
                              then=lambda: self._call("homed", Trigger.Request()))
            return True, "first HOME"

        # The TCP origin, MPos and BPos are fixed: HOME is the rest posture.
        relative = (st is not None
                    and 1 <= st.active_work_space <= SystemState.WORK_SPACES)

        goal = MoveToPosition.Goal()
        if not relative:
            goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
            goal.joint_positions = [float(x) for x in self._home]
            self._goal_cli.send_goal_async(goal)
            self._log(EventLog.LEVEL_INFO, "going to the rest pose")
            return True, "rest pose"

        if not st.work_origin_set:
            return False, (f"work space {st.active_work_space} has no zero set; "
                           "set it with set_zero or switch to abs")
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = MoveToPosition.Goal.COORD_CARTESIAN
        goal.specified = [True, True, True, False, False, False]
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        # The space's own frame, at its origin: the TCP goes onto the zero and
        # keeps its orientation (only the position is specified).
        goal.pose.header.frame_id = st.work_frame
        goal.pose.pose.orientation.w = 1.0
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO,
                  f"going to the zero of work space {st.active_work_space}")
        return True, f"zero of work space {st.active_work_space}"

    def _act_goto(self, source, argument=""):
        """Send the arm to a taught point, named `routine/point`.

        Only stored waypoints, deliberately: a name is something an operator can
        pick from a list and a pad can carry, while raw coordinates are not.
        Arbitrary numbers are what `move` is for.

        The routine half is required and checked HERE rather than left to fail
        downstream, because the failure there is silent: the goal is refused,
        the arm does not move, and nothing says why.
        """
        if not argument:
            return False, "the point is missing, as routine/point"
        if "/" not in argument:
            return False, (f"'{argument}' does not say which routine; use routine/point, "
                           "because two routines can have a point with that name")
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_WAYPOINT
        goal.waypoint_name = argument
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"going to point '{argument}'")
        return True, f"point '{argument}'"

    def _act_move(self, source, argument=""):
        """Go to a point written as numbers, in the system it was thought in.

            move cart:100,200,300            mm, in the active frame and work space
            move cart:100,200,300;rpy:0,90,0 and hold the tool like this
            move cart:100,200,300;lin        straight line instead of the
                                             default free path
            move cart:150,,                  only X; the empty fields are not asked for

        WHY THIS EXISTS ALONGSIDE `goto`. `goto` reaches a point somebody taught
        and named, which is what a pad and a routine need. This one reaches a
        point somebody can measure off a drawing, which is what a screen with
        numbers on it needs. Neither replaces the other: a name survives the
        part moving on the bench, and coordinates survive nobody having taught
        anything yet.

        UNITS ARE THE OPERATOR'S -- mm and degrees -- like the rest of this
        node's surface. The action underneath speaks metres and radians, and the
        conversion belongs on this side of the door so that a number typed on a
        screen means the same as a number typed in a terminal.

        WITHOUT `rpy:` THE TOOL IS LEFT AS IT IS, which is what three numbers
        mean. It is not a default chosen here: the goal carries `specified` and
        motion_controller applies the same rule a taught point gets.

        There is no CIRC: the arc is frozen, because from the rest posture the
        wrist is singular and no arc leaves it.
        """
        SYSTEMS = {"cart": MoveToPosition.Goal.COORD_CARTESIAN}
        # Which components are angles, per system. Without this an angle in
        # degrees would arrive below as metres and the arm would go somewhere
        # else with nothing warning.
        # NOT WIRED IN. The degree branch below (`n * DEG if i in angular`)
        # never runs: the only system is `cart`, which has no angular field. It
        # is there for the curvilinear systems (cyl, sph), which are frozen.
        # Missing to use it: such a system in SYSTEMS, with the indices of its
        # angular fields here.
        ANGULAR = {"cart": ()}

        chunks = [t.strip() for t in argument.strip().lower().split(";") if t.strip()]
        if not chunks:
            return False, "the point is missing, e.g. move cart:100,200,300 (in mm)"

        system, _, raw = chunks[0].partition(":")
        if system not in SYSTEMS:
            # cyl and sph are frozen with the rest of the curvilinear systems.
            return False, f"'{system}' is not a coordinate system; only cart is supported"
        # AN EMPTY FIELD IS NOT AN ERROR: it means "not asked for". `cart:150,,`
        # says where X has to end up and says nothing about the other two. The
        # more fields are filled, the more constrained the move, and all three
        # is the ordinary point.
        fields = raw.split(",")
        if len(fields) != 3:
            return False, f"three fields are needed, not {len(fields)}"
        nums = []
        for f in fields:
            text = f.strip()
            if not text:
                nums.append(None)
                continue
            try:
                nums.append(float(text))
            except ValueError:
                return False, f"'{text}' is not a number"

        rpy = None
        path = MoveToPosition.Goal.PATH_PTP
        for extra in chunks[1:]:
            if extra in ("cw", "ccw"):
                # They only qualify an arc; the circ: that comes with them is
                # what gets refused, with its reason.
                continue
            elif extra == "lin":
                path = MoveToPosition.Goal.PATH_LIN
            elif extra in ("ptp", "rapid"):
                path = MoveToPosition.Goal.PATH_PTP
            elif extra.startswith("circ:"):
                # Frozen: from the rest posture the wrist is singular and no arc leaves it.
                return False, "the arc is frozen; use ptp or lin"
            elif extra.startswith("rpy:"):
                rpy_fields = extra[4:].split(",")
                if len(rpy_fields) != 3:
                    return False, "rpy takes three fields, in degrees"
                rpy = []
                for t in rpy_fields:
                    text = t.strip()
                    if not text:
                        rpy.append(None)
                        continue
                    try:
                        rpy.append(float(text))
                    except ValueError:
                        return False, f"'{text}' is not an angle"
            else:
                return False, f"unknown option '{extra}'; use rpy:, lin or ptp"

        st = self._state
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"

        if rpy is None:
            rpy = [None, None, None]
        mask = [v is not None for v in nums] + [v is not None for v in rpy]
        if not any(mask):
            return False, "no coordinate was given"

        angular = ANGULAR[system]
        # What was not asked for goes as zero and is not looked at: the mask
        # says which count, and motion_controller fills the rest with where the
        # arm is.
        values = [0.0 if n is None else (n * DEG if i in angular else n / 1000.0)
                  for i, n in enumerate(nums)]

        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = SYSTEMS[system]
        goal.path_type = path
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        # WRITTEN IN THE ACTIVE WORK SPACE, the one WPos is read in: if the
        # screen says 100 and typing 100 went somewhere else, the screen would
        # be lying. The goal carries the space's TF frame (machine_zero or
        # work_N) and motion_controller resolves it, axes included, and fills
        # what was not asked for with where the arm is IN THAT FRAME. A space
        # with no zero set is refused rather than silently taken as absolute.
        #
        # With the tool frame chosen the numbers are relative to the TCP, as
        # always, and no work space is involved.
        if st.active_frame == self._base_frame:
            if not st.work_origin_set:
                return False, ("the selected work space has no zero set; "
                               "set it with set_zero or switch to abs")
            goal.pose.header.frame_id = st.work_frame
            # MPOS PLACES THE FLANGE: the numbers are the flange's, as MPos
            # reads, whatever tool is fitted.
            if st.active_work_space == SystemState.WORK_SPACE_MACHINE:
                goal.tip_frame = self._flange_frame
        else:
            goal.pose.header.frame_id = st.active_frame

        (goal.pose.pose.position.x, goal.pose.pose.position.y,
         goal.pose.pose.position.z) = values

        goal.specified = mask
        # The quaternion is built from what there is; the angles not asked for
        # go in as zero and motion_controller replaces them with the current
        # ones before solving anything. It cannot be done better here: this
        # node does not know the arm's orientation, and asking TF would be a
        # second source of the same truth.
        qx, qy, qz, qw = rpy_to_quat(*[0.0 if a is None else a * DEG
                                       for a in rpy])
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._goal_cli.send_goal_async(goal)
        if path == MoveToPosition.Goal.PATH_LIN:
            self._log(EventLog.LEVEL_INFO,
                      f"going to {system} {raw} in a straight line")
        else:
            self._log(EventLog.LEVEL_INFO,
                      f"going to {system} {raw} by the free path")
        return True, f"{system} {raw}"
