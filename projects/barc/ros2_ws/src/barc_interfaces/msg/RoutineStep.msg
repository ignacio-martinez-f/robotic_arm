# One step of a routine: a move, a tool action or a logic step.
#
# A routine stopped being a plain list of positions the moment tool actions had to
# live in it. A gripper close has no pose, is not planned and is not travelled
# to, so squeezing it into a Waypoint would leave a message where half the
# fields are meaningless for half the entries.
#
# The action here is only STORED and SEQUENCED. routine_manager does not know what
# "close" means, motion_controller does not either: it forwards it to
# tool_manager, which is the one that knows what the fitted tool can do. The
# same string can mean different things on different tools, and that is fine.

uint8 KIND_MOVE=0
uint8 KIND_TOOL=1
uint8 KIND_LOGIC=2     # wait, wait_until, set, publish... (barc_routine_logic)
uint8 kind

# ===================== KIND_MOVE =====================
Waypoint point

uint8 MOTION_PTP=0        # point to point: free path, the fast default
uint8 MOTION_LIN=1        # straight line for the TCP
uint8 MOTION_CIRC=2       # arc through an auxiliary point
uint8 motion_type         # The industrial vocabulary, planned by MoveIt's Pilz
                          # planner. LIN and CIRC can fail where PTP succeeds:
                          # a straight line between two reachable points may
                          # itself be unreachable, and they do not look for
                          # alternatives. That strictness is the point.

geometry_msgs/Vector3 aux_position   # MOTION_CIRC: the point the arc passes
                                     # through, in the same frame as the target

float64 blend_radius      # [m] 0 stops on the point. Above zero the arm cuts
                          # the corner within that radius and does not stop,
                          # which is what keeps a multi-point move fluid.
                          # Blending happens INSIDE a segment; a tool action
                          # always ends one, since the arm has to be still.
float64 blend_percent     # (0, 45] the blend radius as a PERCENTAGE OF THE
                          # WAY to the nearer of the two points on either
                          # side, worked out when the routine runs, by whoever
                          # knows where the points are. 45 is the safe maximum
                          # (BLEND_MAX_PERCENT): at 50 the blends of two
                          # neighbouring corners touch, and Pilz refuses them.
                          # More than 45 is taken as 45. 0: not used, the blend
                          # is blend_radius.
float64 BLEND_MAX_PERCENT=45.0

# ===================== KIND_TOOL =====================
string action             # "open", "close", "activate"... whatever the fitted
                          # tool declares. Meaningless to routine_manager.
float64 value             # the action's argument (ToolArg), in its unit:
                          # how far to close, what percentage...
bool has_value            # whether the step gives one; without it the
                          # action's default
bool wait_for_completion  # false fires it and moves on

# ===================== KIND_LOGIC =====================
# A step of the routine's own logic, as barc_routine_logic compiles it: blocks
# are already FLAT here, turned into jumps, so this list is what runs and what
# /playback_state indexes. Expressions travel as their text; the runner
# parses them again with the same module, so both sides read one language.
# The format is barc_routine_manager's README, "Signals and logic".
uint8 OP_NONE=0           # a step that cannot run (its reason is in
                          # LoadRoutine's invalid_reasons)
uint8 OP_WAIT=1           # holds still `seconds`
uint8 OP_WAIT_UNTIL=2     # holds still until `condition`; with has_timeout,
                          # at `seconds` jumps to jump_to, or fails if -1
uint8 OP_SET=3            # names[i] = exprs[i], in order
uint8 OP_PUBLISH=4        # one message on each signal names[i], value exprs[i]
uint8 OP_END=5            # ends the routine, a success
uint8 OP_FAIL=6           # ends it as a failure, `text` the reason
uint8 OP_READ_POSE=7      # where the arm is now, into the pose names[0]
uint8 OP_JUMP=8           # goes on at jump_to
uint8 OP_BRANCH=9         # `if`: goes on at jump_to when `condition` is false
                          # (or unknown), at the next step when true
uint8 OP_LOOP=10          # the head of a `while`: into the next step while
                          # `condition` holds, out to jump_to when it does
                          # not or when exprs[0] (max_passes, if any) passes
                          # are done
uint8 OP_CALL=11          # runs the subroutine at jump_to: names[i] = exprs[i]
                          # are its arguments (evaluated here); its result,
                          # if any, goes into the variable `text`
uint8 OP_RETURN=12        # back to the step after the CALL, with the value
                          # exprs[0] if there is one
uint8 OP_MOVE_BY=13       # an incremental move from where the TCP is: names
                          # among x y z [m], roll pitch yaw [deg],
                          # velocity_scaling, acceleration_scaling, valued by
                          # exprs; `text` the frame (base or tool);
                          # motion_type LIN or PTP
uint8 OP_PAUSE=14         # pauses as the Pause button does; Play resumes
uint8 op

string condition          # OP_WAIT_UNTIL: a boolean expression
float64 seconds           # OP_WAIT: how long; OP_WAIT_UNTIL: the timeout
bool has_timeout          # OP_WAIT_UNTIL: whether `seconds` is one
string[] names            # OP_SET: variables; OP_PUBLISH: signals; OP_READ_POSE: the pose
string[] exprs            # one expression per name. OP_WAIT, OP_WAIT_UNTIL:
                          # exprs[0], if any, gives `seconds` when the step
                          # starts. KIND_MOVE too, for a COMPUTED point: the
                          # numbers that are expressions, named by where they
                          # go ("position.x", "orientation_rpy.yaw" [deg],
                          # "aux_position.z", "velocity_scaling",
                          # "dwell_time"...; "at": a pose, position and
                          # orientation whole), worked out when its segment is
                          # planned; the point carries 0 in their place
int32 jump_to             # OP_JUMP, OP_BRANCH, OP_LOOP, OP_CALL and a timed-out
                          # OP_WAIT_UNTIL: the index into the steps where the
                          # routine goes on; -1 none. The steps of the points
                          # end with an OP_JUMP to len(steps): the end of a lap
string text               # OP_FAIL: the reason, for the operator
string scope              # the subroutine the step belongs to; '' the points
string stop_when          # KIND_MOVE and OP_MOVE_BY: a GUARDED move, stopped
                          # along its path when this turns true; it is a
                          # segment of its own
string capture            # with stop_when: the pose variable that takes
                          # where the arm was when it fired (or arrived)

# ===================== ANY KIND =====================
string label              # what the step is, in a few words, for a list of
                          # steps ("wait_until deadman (timeout 10 s)", "home")
uint16 depth              # how deep in blocks it sits (0: the routine's own
                          # list; 1: inside an on_timeout...), for indenting
